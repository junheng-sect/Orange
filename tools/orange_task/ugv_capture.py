"""M65 独立录包 V1。共享手持采集的设备锁、操作权和下载清单校验。"""
import fcntl
import json
import math
import os
from pathlib import Path
import subprocess
import sys
import time

from . import capture, plan
import console_rpc as board

FEATURE = 'ugv-record-v1'
OPS = {'ugvCapture'+op[len('capture'):]: op for op in capture.FIELDS}
FIELDS = {op: capture.FIELDS[value] for op, value in OPS.items()}
FIELDS['ugvCaptureRetry'] = {'id'}
WAITING = ('unknown', 'retry')
ACTIVE = capture.ACTIVE + ('pulling',) + WAITING
FILES = ('newmap.bag', 'ugv_bag_meta.json')
ROOT = Path.home()/'.local/share/orange-monitor/ugv-v1'
MAPPING = Path.home()/'test_data/m65_mapping'
SHELL = '''sid=$1
set --
source /opt/ros/noetic/setup.bash && source devel/setup.bash && source scripts/ros_net.sh &&
exec python3 -uB -m tools.orange_task.ugv_capture "$sid"'''


def current_file():
    # 板端进程异常退出时，M65 仍可能独立录制。跨启动周期保留核对入口。
    return ROOT/'current.json'


def initial(sid, name):
    view = capture.initial(sid, name)
    return dict(view, name=name or '无人车采集 '+view['startedAt'],
                odomCount=None, message='正在检查小车和原始传感器')


def interrupted(view):
    if view['directory']:
        path = capture.data_folder(view['directory'], view['id'], MAPPING)
        state = board.read(path/'state.json')
        if state or (path/'ugv_bag_meta.json').is_file():
            sealed = not state or state.get('completed_stop')
            view.update(phase='retry' if sealed else 'unknown', files=[], pathM=None, distanceM=None,
                        message='采集进程已退出，请接回本次采集并核对车端状态，切勿重复开始')
            return
    capture.interrupted(view)


def check_pending(own=None):
    if MAPPING.is_symlink():
        raise ValueError('小车采集目录异常')
    if any(item.parent != own for item in MAPPING.glob('*/state.json')):
        raise ValueError('还有未收尾的小车录包，请在原入口核对并完成回传')


def spawn(folder, leases, recovery=None):
    MAPPING.mkdir(exist_ok=True, parents=True, mode=0o700)
    with (MAPPING/'.record.lock').open('a') as lock, (folder/'worker.log').open('ab') as output:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError as exc:
            raise ValueError('M65 已由其他录包入口占用') from exc
        check_pending(recovery)
        return subprocess.Popen(['bash', '-c', SHELL, 'monitor-m65', folder.name],
                                cwd=plan.ROOT, stdin=subprocess.DEVNULL, stdout=output,
                                stderr=output, start_new_session=True,
                                pass_fds=tuple(f.fileno() for f in (*leases, lock)))


def preflight():
    # 预检在已加载板端环境的子进程运行，与 JSONL 的 stdout 隔离。
    cmd = ['bash', '-c', SHELL, 'monitor-m65', 'check']
    res = subprocess.run(cmd, cwd=plan.ROOT, stdin=subprocess.DEVNULL,
                         capture_output=True, text=True, timeout=24)
    if res.returncode or not res.stdout.strip():
        raise ValueError('无法完成 M65 预检，请核对板端环境和连接')
    return json.loads(res.stdout.splitlines()[-1])


class Controller(capture.Controller):
    def __init__(self, locked):
        super().__init__(locked, sys.modules[__name__], self.ensure_idle)

    def ensure_idle(self):
        if self.status(''):
            raise ValueError('还有无人车采集会话，请先接回并完成收尾')
        check_pending()
        if MAPPING.is_dir() and (MAPPING/'.record.lock').exists():
            try:
                with (MAPPING/'.record.lock').open('rb') as lease:
                    fcntl.flock(lease, fcntl.LOCK_SH | fcntl.LOCK_NB)
            except BlockingIOError as exc:
                raise ValueError('M65 正在独立录包') from exc

    def check(self):
        try:
            self.check_idle()
            return preflight()
        except (OSError, ValueError, subprocess.SubprocessError) as exc:
            return dict(vehicle=False, lidar=False, imu=False, odom=False, tf=False, storage=False,
                        freeBytes=None, available=False, message='无人车预检未通过 · '+str(exc)[:500])

    def call(self, op, params):
        if not isinstance(params, dict) or set(params) != FIELDS[op]:
            raise ValueError('无人车采集请求字段不符')
        if op in OPS:
            return super().call(OPS[op], params)
        sid = params['id']
        folder = capture.session_path(sid, ROOT)
        view = self.status(sid)
        if not view or not view['attached'] or view['phase'] not in WAITING:
            raise ValueError('请先核对并接回需要重试的无人车采集')
        # 正常工作进程等待本机标记；若板端重启，须重新获得全部锁再恢复。
        with (folder/'worker.lock').open('rb') as lease:
            try:
                fcntl.flock(lease, fcntl.LOCK_EX | fcntl.LOCK_NB)
            except BlockingIOError:
                try:
                    capture.archive.exclusive(folder/'retry', b'')
                except FileExistsError:
                    pass
            else:
                dest = capture.data_folder(view['directory'], sid, MAPPING)
                with self.locked('mn_four.lock') as task, self.locked(capture.BASE_LOCK) as base, self.locked('start.lock'):
                    if board.rpc('status', {}).get('state') != 'stopped' or board.read(current_file()) != sid:
                        raise ValueError('底座或采集已变化，请刷新')
                    view.update(phase='checking', message='正在核对原录包', attached=False)
                    board.write(folder/'capture.json', view)
                    self.child = spawn(folder, (task, base, lease), recovery=dest)
        return self.status(sid)


def worker(sid, record=None):
    from .ugv_capture_device import collect
    folder = capture.session_path(sid, ROOT)
    path = folder/'capture.json'
    state = board.read(path)
    if not state or state['id'] != sid or state['phase'] != 'checking' or board.read(current_file()) != sid:
        raise ValueError('无人车采集会话未初始化')
    stop = folder/'stop'
    retry = folder/'retry'

    def update(phase, message, **metrics):
        if phase not in ACTIVE+capture.TERMINAL:
            raise ValueError('采集进度阶段非法')
        for key, value in metrics.items():
            state[key] = value if type(value) in (int, float) and math.isfinite(value) and value >= 0 else None
        state.update(phase=phase, message=message[:1024])
        board.write(path, state)

    recovering = bool(state['directory'])
    if recovering:
        out = capture.data_folder(state['directory'], sid, MAPPING)
    else:
        out = MAPPING/(time.strftime('%Y%m%d_%H%M%S_')+sid)
        out.mkdir(mode=0o700, exist_ok=False)
        state['directory'] = str(capture.data_folder(str(out), sid, MAPPING))
    while True:
        retry.unlink(missing_ok=True)
        if recovering:
            # 丢失的停止回执不能让下一次核实隐式重发旧请求。
            stop.unlink(missing_ok=True)
        update('checking', '正在核对车端录制情况' if recovering else '正在检查小车和原始传感器')
        try:
            phase, message, info = (record or collect)(out, update, stop.exists, recovering)
            if phase in ('saved', 'partial'):
                files = capture.manifest(str(out), sid, MAPPING, FILES)
                if [f['name'] for f in files] != list(FILES) or files[0]['size'] <= 0:
                    raise ValueError('录包清单不完整')
                meta = board.read(out/FILES[1])
                if (meta.get('size_bytes') != files[0]['size'] or meta.get('sha256') != files[0]['sha256']
                        or meta.get('session_id') != out.name or not meta.get('pulled')):
                    raise ValueError('本次录包与车端清单不符')
                info['bytes'] = files[0]['size']
                state['files'] = files
            update(phase, message, **info)
            return
        except Exception as exc:
            if not (out/'state.json').exists():
                update('failed', '无人车采集未完成，保留原始资料 · '+str(exc))
                return
            view = dict(state)
            interrupted(view)
            if view['phase'] == 'retry':
                notice = '车端已封包，回传未完成，恢复连接后请重试'
            else:
                notice = '车端状态不明，恢复连接后请核实原会话，勿重复开始'
            update(view['phase'], notice+' · '+str(exc), pathM=None, distanceM=None, bytes=None)
            while not retry.exists():
                time.sleep(.25)
            recovering = True


if __name__ == '__main__':
    os.umask(0o077)
    if sys.argv[1] == 'check':
        from .ugv_capture_device import probe
        print(json.dumps(probe(MAPPING)[0], ensure_ascii=False))
    else:
        worker(sys.argv[1])
