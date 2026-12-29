"""固定系留手飞。启动后自动准备并派发一趟，Ctrl+C 申请结束并停用底座。"""
import argparse
import fcntl
import signal
import subprocess
import sys
import time
import uuid
from threading import Event

from console_protocol import PROTOCOL, catalog
from console_rpc import STATE, read, rpc, write


TASK = 'uav_manual_fixed'


def checked(board):
    if board.get('error'):
        raise ValueError(board['error'])
    if board.get('protocol') != PROTOCOL:
        raise ValueError('板端控制台版本不匹配')
    if board['state'] != 'stopped' and board.get('profile') != 'fixed':
        raise ValueError('当前并非固定系留底座，请核对网页会话')
    if board.get('active') and board['active']['taskId'] != TASK:
        raise ValueError('已有其他任务，不能接管')
    return board


def describe(board):
    active = board.get('active')
    if not active:
        return board['message']
    recording = active['checks'].get('recording', {})
    state = active['state']
    if state == 'prepared':
        return '本趟录包目录已确认，固定系留手飞准备完成'
    if state == 'running':
        return ' · '.join(filter(None, ['固定系留手飞中', recording.get('detail')]))
    return ' · '.join(filter(None, [active['message'], recording.get('detail')]))


def manual_task():
    task = next((t for t in catalog(fixed_only=True)['tasks'] if t['id'] == TASK), None)
    if (not task or not task['manual'] or task['automatic'] or task['attachProfile'] != 'fixed'
            or task.get('blocked')):
        raise ValueError('固定系留手飞配置不可用')
    return task


def run(stop, exchange, folder, *, simulated=False):
    def request(verb, **body):
        return checked(exchange(verb, body))

    def show(*parts):
        if simulated:
            print('【模拟】', *parts)
        else:
            print(*parts)

    board = request('status')
    owner = folder / 'manual_fixed.json'
    reconnect = board['state'] != 'stopped'
    if not reconnect:
        task = manual_task()
        if stop.is_set():
            return 0
        if simulated:
            show('仅测试终端和任务流程。未连接飞控或绞盘，不会录包，请勿解锁。')
        else:
            show('启动固定系留手飞。保持着地上锁、CH6 低位和系留线周围净空，底座检查通过后自动收线。')
        board = request('up', protocol=PROTOCOL, session=board['session'], id=uuid.uuid4().hex,
                        profile='fixed', confirmed=True)
        trip = dict(session=board['session'], id=uuid.uuid4().hex, taskId=TASK,
                    revision=task['revision'], mapKey=task['mapKey'])
        write(owner, trip)
    else:
        trip = read(owner, {})
        if trip.get('session') != board['session'] or trip.get('taskId') != TASK:
            raise ValueError('已有其他入口启动的固定底座，请从原入口操作')
        show('仅接回本次固定系留手飞，不补发准备或派发请求。确认着地上锁并关包后按 Ctrl+C 收尾。')

    session, key = trip['session'], trip['id']
    common = dict(protocol=PROTOCOL, session=session)
    previous, logs = (None, None), []
    stopping = False
    result = None
    while True:
        if board['session'] != session:
            raise ValueError('底座会话已变更，请重新核对')
        active = board.get('active')
        if active and active['id'] != key:
            raise ValueError('趟次已变更，不能接管')
        for row in board.get('logs', []):
            if row not in logs:
                show(row['time'], row['level'], row['text'])
        logs = board.get('logs', [])
        if board['state'] == 'stopped':
            if not stopping or board['message'] != '已关闭底座':
                raise ValueError('底座已停止，请核对日志。' + board['message'])
            show(board['message'])
            return int(bool(result and result['state'] == 'failed'))

        state = active['state'] if active else board['state']
        stopping = stopping or state == 'stopping'
        if not active and result is None:
            result = next((r for r in board.get('recent', []) if r['id'] == key), None)
            if result:
                show('本趟结束', result['message'], result['outDir'])
        if stop.is_set() and not trip.get('closing'):
            # 记录中断意图。启动尚未完成时等待控制套接字，绝不再派发。
            trip['closing'] = True
            write(owner, trip)
            show('已请求结束。等待着地上锁、绞盘 OFF、写零和 CH6 关包，请勿断电。')
        closing = trip.get('closing') or result is not None or state == 'finishing'
        message = describe(board)
        if stopping:
            message = '正在停用底座，等待板端确认关闭。'
        elif closing and state == 'ready':
            message = '本趟已结束，准备停用底座。' if result else '等待地面确认后停用底座。'
        if previous != (state, message):
            if not closing or not active or state == 'finishing':
                show(message)
            if state == 'running' and previous[0] != state and not closing:
                if simulated:
                    show('模拟手飞已就绪。请按一次 Ctrl+C 测试结束流程。')
                elif reconnect:
                    show('已接回运行中的手飞，请核对当前绞盘和录包状态。')
                else:
                    show('固定系留手飞已就绪，绞盘 AUTO。CH6 拨高录包，由飞手控制起降。')
                if not simulated:
                    show('录包目录', active['outDir'])
                    show('着地上锁、拨低 CH6 并等待关包后，按一次 Ctrl+C 结束。')
            previous = state, message

        if closing:
            if active and (active['canStop'] or active['canCancel']):
                board = request('stop' if active['canStop'] else 'cancel', **common, id=key)
                continue
            if state == 'ready' and board.get('manualAllowed'):
                board = request('down', **common, id=uuid.uuid4().hex, profile='fixed', confirmed=True)
                continue
        elif not reconnect and ((state == 'ready' and board.get('available')) or state == 'prepared'):
            task = manual_task()
            if task['revision'] != trip['revision'] or (active and active['revision'] != trip['revision']):
                raise ValueError('本趟任务版本已变化')
            verb = 'prepare' if state == 'ready' else 'submit'
            # 在请求发出前记录阶段，未确认的请求不重发。
            if trip.get(verb):
                raise ValueError('未收到本趟状态回执，请核对网页')
            trip[verb] = True
            write(owner, trip)
            if stop.is_set():
                continue
            board = request(verb, **common, id=key, taskId=TASK, revision=trip['revision'],
                            mapKey=trip['mapKey'], confirmed=True)
            continue

        time.sleep(.5)
        board = request('status')


def simulate(stop):
    # 与网页单测共用模拟硬件和真实状态机。所有回执写到临时目录，不访问控制套接字。
    from pathlib import Path
    from tempfile import TemporaryDirectory
    from unittest.mock import patch
    import console_session as cs
    from console_protocol import validate
    from test_console_session import Simulator

    app = None
    session = uuid.uuid4().hex

    def exchange(verb, body):
        nonlocal app
        if verb == 'up':
            validate(catalog(fixed_only=True), verb, body)
            app = cs.Session(Simulator(), 'fixed', session)
            return dict(protocol=PROTOCOL, state='starting', session=session, profile='fixed',
                        message='等待底座')
        if app is None:
            return dict(protocol=PROTOCOL, state='stopped', session=session)
        if verb == 'status':
            app.tick()
            if app.stop:
                return dict(protocol=PROTOCOL, state='stopped', session=session, message='已关闭底座')
        return app.command(verb, body)

    with TemporaryDirectory(prefix='manual-fixed-sim-') as folder:
        root = Path(folder)
        with patch.multiple(cs, STATE=root, TRIPS=root/'nav_test'):
            return run(stop, exchange, root, simulated=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument('--status', action='store_true', help='只查询实际板端状态')
    mode.add_argument('--simulate', action='store_true', help='模拟启动和 Ctrl+C 收尾，不访问设备')
    args = parser.parse_args()
    try:
        if args.status:
            board = checked(rpc('status', {}))
            print((board.get('active') or board)['state'], describe(board))
            return 0
        if not sys.stdin.isatty():
            parser.error('请使用 ssh -t 打开交互终端')
        # SIGINT 只登记收尾请求，避免中断正在等回执的 RPC。SSH 断开不会发停止指令。
        stop = Event()
        signal.signal(signal.SIGINT, lambda *_: stop.set())
        if args.simulate:
            return simulate(stop)
        STATE.mkdir(parents=True, exist_ok=True, mode=0o700)
        with (STATE / 'manual_fixed.lock').open('a') as lock:
            try:
                fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
            except BlockingIOError:
                raise ValueError('固定手飞终端已打开，请勿重复启动') from None
            return run(stop, rpc, STATE)
    except (OSError, ValueError, subprocess.SubprocessError) as exc:
        if args.simulate:
            print('【模拟】测试失败。', exc, file=sys.stderr)
            return 1
        print('操作未确认，未重发。请用 --status 或网页核对底座及绞盘状态。', exc, file=sys.stderr)
        return 1


if __name__ == '__main__':
    sys.exit(main())
