#!/usr/bin/env python3
"""SSH stdio 的 JSONL V1 网关。无对外监听端口，stdin 关闭只释放本次监看。"""
import base64
from contextlib import contextmanager
import fcntl
import json
import os
from pathlib import Path
import re
import selectors
import socket
import subprocess
import sys
import time

if not __package__:
    sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from tools.orange_task import archive, capture, diagnostics, job, plan, ugv_capture
import console_rpc as board
from map_manager.validator import unique
from map_manager.site import BCLEAR, MNPQ_MAP, require_executable

PROTOCOL = 1
MAX_LINE = 4*((archive.MAX_ARCHIVE+2)//3)+4096
SOCKET = board.STATE/'task-v1.sock'


def capabilities():
    sites = []
    for name in plan.MONITOR_SITES:
        try:
            site = plan.load_site(name, validate_routes=False, allow_unbound=True)
        except (OSError, ValueError, TypeError, KeyError):
            # 独立场地配置不可用不影响其余场地，实际导入会返回具体错误。
            continue
        info = dict(id=name, title='MN 单走廊调平' if name == plan.SITE else '双走廊 · B-clear',
                    mapId=site.uav['map_id'], mapSha256=site.uav['map_sha256'],
                    siteSignature=site.asset_signature)
        if site.ugv['map_id'] is None:
            info['blocked'] = '双走廊 B-clear 尚未绑定 M65 新地图 ID，仅可离线预览'
        sites.append(info)
    return dict(protocol=PROTOCOL, board=socket.gethostname(),
                features=['mn-level-map-v1', 'signed-task-v1', 'attach', 'map-pose', 'aisle-profiles-v1',
                          'diagnostics-v1', capture.FEATURE, ugv_capture.FEATURE],
                sites=sites)


@contextmanager
def locked(name):
    with (board.STATE/name).open('a') as stream:
        try:
            fcntl.flock(stream, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError as exc:
            raise ValueError('另有终端或任务占用，请先核对当前趟次') from exc
        yield stream


def channel(finish=None):
    with socket.socket(socket.AF_UNIX) as client:
        client.settimeout(2)
        client.connect(str(SOCKET))
        client.sendall(json.dumps(dict(finish=finish)).encode()+b'\n')
        with client.makefile('rb') as stream:
            line = stream.readline()
        if not line:
            raise ConnectionResetError('任务进程已关闭，未收到回执')
        data = json.loads(line)
    if 'error' in data:
        raise ValueError(data['error'])
    return data


def matches(view, params):
    return bool(view['session'] and view['tripId'] and params == job.identity(view))


def capture_ids():
    # 两种采集都在 mn_four.lock 内登记 ID，收尾后仍保留。查询活动会话会漏掉已结束的采集。
    return board.read(capture.current_file()), board.read(ugv_capture.current_file())


def running():
    """仅在任务进程不存在时检查是否有需接回的同次底座。"""
    try:
        return channel()
    except (ConnectionRefusedError, FileNotFoundError, ConnectionResetError, BrokenPipeError):
        # 仅查询可在退出边界回读已落盘的终态。收尾的命令通道不重试。
        pass
    result = board.read(board.STATE/'monitor-result.json', job.status())
    if result['state'] != 'unknown' and not Path(board.SOCKET).is_socket():
        return result
    view = board.rpc('status', {})
    if view.get('state') == 'stopped':
        return result if result['state'] != 'unknown' else job.status('failed', '原请求未确认，板端底座未运行')
    owner = board.read(board.STATE/'mn_four.json', {})
    flight = view.get('levelFlight') or {}
    if (owner.get('importDigest') and view.get('session') == owner.get('session')
            and flight.get('id') == owner.get('id') and flight.get('importDigest') == owner['importDigest']):
        execution = board.read(board.STATE/'monitor-plan.json', {})
        if plan.digest(execution.get('task')) == owner['importDigest']:
            return dict(job.status('running', '单趟操作进程已退出，仅允许接回当前底座'),
                        phase='RECOVER', tripId=owner['id'], session=owner['session'],
                        planId=execution['planId'])
    return job.status('unknown', '其他底座在运行或本趟记录不匹配，请核对原入口')


def spawn(request_id, lock, recover=False):
    # 锁与已监听的 socket 同时交给子进程，SSH 断线不会触发第二次启动。
    with socket.socket(socket.AF_UNIX) as server:
        SOCKET.unlink(missing_ok=True)
        server.bind(str(SOCKET))
        server.listen()
        with (board.STATE/'monitor-worker.log').open('ab') as output:
            return subprocess.Popen([sys.executable, '-uB', '-m', 'tools.orange_task.job',
                                     str(server.fileno()), request_id, 'recover' if recover else 'start'],
                                    cwd=plan.ROOT, pass_fds=(server.fileno(), lock.fileno()),
                                    stdin=subprocess.DEVNULL, stdout=output, stderr=output,
                                    start_new_session=True)


class Gateway:
    def __init__(self):
        self.clear_preview()
        self.operator = self.child = self.trip = None
        board.STATE.mkdir(mode=0o700, parents=True, exist_ok=True)
        self.ugv_capture = ugv_capture.Controller(locked)
        self.capture = capture.Controller(locked, guard=self.ugv_capture.ensure_idle)

    def close(self):
        self.capture.close()
        self.ugv_capture.close()
        self.release_task()

    def clear_preview(self):
        self.preview = self.payload = self.preview_capture_ids = None

    def release_task(self):
        if self.operator:
            self.operator.close()
            self.operator = None
        self.trip = None

    def acquire(self, trip):
        if self.operator is None:
            stream = (board.STATE/'monitor-client.lock').open('a')
            try:
                fcntl.flock(stream, fcntl.LOCK_EX | fcntl.LOCK_NB)
            except BlockingIOError as exc:
                stream.close()
                raise ValueError('已有操作员连接，当前只能旁观') from exc
            self.operator = stream
        self.trip = trip

    def snapshot(self):
        self.capture.reap()
        self.ugv_capture.reap()
        if self.child and self.child.poll() is not None:
            self.child = None
        view = running()
        view['attached'] = bool(self.operator and self.trip == view['tripId'] and view['state'] in job.ACTIVE)
        if not view['attached']:
            view.update(canFinish=False, armFreshMs=0)
        if view['state'] not in job.ACTIVE or view.get('phase') == 'RECOVER':
            self.release_task()
            view['attached'] = False
        return view

    def prepare(self, params):
        self.clear_preview()
        with locked('mn_four.lock'):
            self.ugv_capture.ensure_idle()
            if board.rpc('status', {}).get('state') != 'stopped':
                raise ValueError('请先结束当前底座。运行中仅允许接回本趟')
            payload = base64.b64decode(params['archive'], validate=True)
            task = plan.prepare(archive.verify(payload), signed=True)
            if task['profile'] in plan.LONG_PROFILES.values() or task['profile'] in plan.POINT_PROFILES:
                raise ValueError('该测试仅支持巡检终端，请使用板端已安装的任务')
            site = plan.task_site(task)
            if site.site_id == BCLEAR and site.ugv['map_id'] == MNPQ_MAP:
                from tools.orange_task.live_map import verify_replacement
                verify_replacement()
            preview = plan.compile_plan(task, site.mapping)
            self.preview_capture_ids = capture_ids()
            self.preview = preview
            self.payload = payload
            return self.preview

    def start(self, params):
        rid = params.get('requestId')
        if (not self.preview or self.preview['planId'] != params.get('planId')
                or params.get('confirmed') is not True or not isinstance(rid, str)
                or not re.fullmatch('[a-f0-9]{32}', rid)):
            raise ValueError('请先核对本次计划并明确确认')
        require_executable(self.preview['task']['site'])
        with locked('mn_four.lock') as lock:
            if self.preview_capture_ids != capture_ids():
                self.clear_preview()
                raise ValueError('预检后有新的建图采集，请重新核验巡检路线')
            self.ugv_capture.ensure_idle()
            if board.rpc('status', {}).get('state') != 'stopped':
                raise ValueError('已有底座或上次请求未确认，禁止重发')
            self.acquire(rid)
            try:
                requests = board.STATE/'monitor-requests'
                requests.mkdir(exist_ok=True)
                archive.exclusive(requests/rid, self.preview['planId'].encode())
                board.write(board.STATE/'monitor-plan.json', self.preview)
                (board.STATE/'monitor.orangetask').write_bytes(self.payload)
                board.write(board.STATE/'monitor-result.json', job.status('unknown', '启动回执未确认，请核对板端'))
                self.child = spawn(rid, lock)
            except Exception:
                self.close()
                raise
            finally:
                self.clear_preview()
        return self.snapshot()

    def call(self, op, params):
        if op in capture.FIELDS or op in ugv_capture.FIELDS:
            controller = self.capture if op in capture.FIELDS else self.ugv_capture
            result = controller.call(op, params)
            if op in ('captureStart', 'ugvCaptureStart'):
                self.clear_preview()
            return result
        fields = {'capabilities':set(), 'status':set(), 'import':{'archive'},
                  'start':{'planId','requestId','confirmed'}, 'attach':{'session','tripId'},
                  'finish':{'session','tripId'}, 'current':{'session','tripId'},
                  'events':{'session','tripId','after'}}
        if not isinstance(params, dict) or fields.get(op) != set(params):
            raise ValueError('未知操作或请求字段不符')
        if op == 'capabilities':
            return capabilities()
        if op == 'events':
            return diagnostics.read_events(board.STATE, **params)
        if op == 'import':
            return self.prepare(params)
        if op == 'start':
            return self.start(params)
        view = self.snapshot()
        if op == 'status':
            return view
        if view['state'] not in job.ACTIVE or not matches(view, params):
            raise ValueError('当前趟次或会话已变化，未执行请求')
        if op == 'attach':
            self.acquire(view['tripId'])
            if view['phase'] == 'RECOVER':
                try:
                    with locked('mn_four.lock') as lock:
                        if not matches(running(), params):
                            raise ValueError('接回期间底座发生变化')
                        self.child = spawn(view['tripId'], lock, recover=True)
                except Exception:
                    self.close()
                    raise
            return self.snapshot()
        if op == 'current':
            execution = board.read(board.STATE/'monitor-plan.json', {})
            if execution.get('planId') != view['planId']:
                raise ValueError('本趟计划记录不一致')
            return execution
        if not view['attached']:
            raise ValueError('请先接回原趟')
        if not view['canFinish']:
            raise ValueError('当前不能请求地面收尾，请核实着地上锁和任务状态')
        return dict(channel(params), attached=True)


def respond(api, line):
    rid = ''
    try:
        msg = json.loads(line, object_pairs_hook=unique)
        if (not isinstance(msg, dict) or set(msg) != {'id','op','params'}
                or not isinstance(msg['id'], str) or not msg['id']):
            raise ValueError('请求格式错误')
        rid = msg['id']
        return dict(id=rid, ok=True, data=api.call(msg['op'],msg['params']))
    except Exception as exc:
        return dict(id=rid, ok=False, error=str(exc)[:2048])


def emit(message):
    sys.stdout.buffer.write(archive.encode(message)+b'\n')
    sys.stdout.buffer.flush()


def serve(api):
    pending = bytearray()
    next_push = time.monotonic()
    with selectors.DefaultSelector() as selector:
        selector.register(sys.stdin, selectors.EVENT_READ)
        while True:
            if selector.select(max(0, next_push-time.monotonic())):
                chunk = os.read(sys.stdin.fileno(), 65536)
                if not chunk:
                    break
                pending.extend(chunk)
                while b'\n' in pending:
                    line, _, pending = pending.partition(b'\n')
                    if len(line) > MAX_LINE:
                        return
                    emit(respond(api, line))
                if len(pending) > MAX_LINE:
                    return
            if time.monotonic() >= next_push:
                try:
                    data = api.snapshot()
                except (ValueError, OSError) as exc:
                    data = job.status('unknown', '状态未确认 · '+str(exc))
                # 推送只可撤销或缩短当前提示，续期须主动查询并由客户端扣除往返时间。
                emit(dict(event='status', data=data))
                next_push = time.monotonic()+(.25 if data['state'] in job.ACTIVE else 1.5)


if __name__ == '__main__':
    os.umask(0o077)
    gateway = Gateway()
    try:
        serve(gateway)
    except (BrokenPipeError, ConnectionResetError):
        pass
    finally:
        gateway.close()
