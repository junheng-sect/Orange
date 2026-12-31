"""手持录包 V1。网关只发起独立进程和写一次停止请求，SSH 不拥有采集生命周期。"""
from contextlib import redirect_stdout
import fcntl
import hashlib
import math
import os
from pathlib import Path
import re
import stat
import subprocess
import sys
import time
import unicodedata

from . import archive, plan
import console_rpc as board

FEATURE = 'handheld-record-v1'
FIELDS = {'captureCheck': set(), 'captureHistory': set(), 'captureStart': {'id', 'name'},
          'captureStatus': {'id'}, 'captureAttach': {'id'}, 'captureStop': {'id'}}
ACTIVE = ('checking', 'initializing', 'recording', 'stopping')
TERMINAL = ('saved', 'partial', 'failed')
FILES = ('raw.bag', 'meta.json', 'params.yaml', 'build_map.launch', 'build_map.log',
         'rosbag.log', 'roslaunch.log', 'voxelslam.yaml')
METRICS = ('elapsedS', 'pathM', 'distanceM', 'lidarCount', 'imuCount', 'bytes')
BASE_LOCK = Path('/tmp/orange-uav-base-%d.lock' % os.getuid())
ROOT = Path.home()/'.local/share/orange-monitor/handheld-v1'
MAPPING = Path.home()/'test_data/mapping'


def current_file():
    return board.STATE/'handheld-id'


def session_path(sid, root=None):
    root = ROOT if root is None else root
    if not isinstance(sid, str) or not re.fullmatch('[a-f0-9]{32}', sid):
        raise ValueError('采集会话编号无效')
    path = root/sid
    if root.is_symlink() or path.is_symlink():
        raise ValueError('采集会话目录异常')
    return path


def title(name):
    if (not isinstance(name, str) or len(name.strip()) > 64 or name.strip() in ('.', '..')
            or any(ch in '/\\' or unicodedata.category(ch) in ('Cc', 'Cs') for ch in name)):
        raise ValueError('采集名称限 64 个字符，不能包含路径符或控制字符')
    return name.strip()


def initial(sid, name):
    now = time.strftime('%Y-%m-%d %H:%M:%S')
    return dict(id=sid, name=name or '手持采集 '+now, startedAt=now, phase='checking',
                attached=False, directory='', files=[], message='正在检查手持采集环境',
                **dict.fromkeys(METRICS))


def data_folder(directory, sid, mapping=None):
    path = Path(directory)
    if (not path.is_absolute() or path.parent != (MAPPING if mapping is None else mapping) or
            not re.fullmatch(r'[0-9]{8}_[0-9]{6}_'+sid, path.name) or
            path.resolve() != path or not path.is_dir()):
        raise ValueError('本次录包目录不符')
    return path


def file_info(path):
    """只打开白名单内的一级常规文件。哈希期间及结束时核对文件身份与内容版本。"""
    if not stat.S_ISREG(path.lstat().st_mode):
        raise ValueError('采集文件不是常规文件 · '+path.name)
    digest = hashlib.sha256()
    with open(path, 'rb', opener=lambda p, f: os.open(p, f | os.O_NOFOLLOW | os.O_NONBLOCK)) as stream:
        before = os.fstat(stream.fileno())
        if not stat.S_ISREG(before.st_mode):
            raise ValueError('采集文件类型已变化')
        for block in iter(lambda: stream.read(1024*1024), b''):
            digest.update(block)
        after = path.lstat()
        if (not os.path.samestat(before, after) or before.st_size != after.st_size or
                before.st_mtime_ns != after.st_mtime_ns or before.st_ctime_ns != after.st_ctime_ns):
            raise ValueError('采集文件校验期间发生变化 · '+path.name)
    return dict(name=path.name, size=before.st_size, sha256=digest.hexdigest())


def manifest(directory, sid, mapping=None, allowed=FILES):
    folder = data_folder(directory, sid, mapping)
    files = []
    for name in allowed:
        try:
            files.append(file_info(folder/name))
        except FileNotFoundError:
            continue
    return files


def preflight():
    # gateway 的 stdout 专用于 JSONL。预检函数不能启动 ROS 节点或录制进程。
    with redirect_stdout(sys.stderr):
        from uav_mapping.build import monitor_preflight
        return monitor_preflight(out_root=MAPPING)


def spawn(folder, leases):
    # 采集名称绝不传给 shell 或组成文件名。仅经过格式校验的 ID 用于文件关联。
    shell = '''sid=$1
set --
source /opt/ros/noetic/setup.bash && source devel/setup.bash && source scripts/ros_net.sh &&
exec python3 -uB -m tools.orange_task.capture "$sid"'''
    with (folder/'worker.log').open('ab') as output:
        return subprocess.Popen(['bash', '-c', shell, 'monitor-handheld', folder.name],
                                cwd=plan.ROOT, stdin=subprocess.DEVNULL, stdout=output,
                                stderr=output, start_new_session=True,
                                pass_fds=tuple(f.fileno() for f in leases))


def interrupted(view):
    view.update(phase='failed', files=[], message='采集进程已退出，未确认录包完成，请核对板端记录')


def read_session(folder, spec=None):
    spec = spec or sys.modules[__name__]
    path = folder/'capture.json'
    if path.is_symlink():
        raise ValueError('采集会话记录异常')
    view = board.read(path)
    if view is None:
        return None
    sid = folder.name
    if view.get('id') != sid or view.get('phase') not in spec.ACTIVE+TERMINAL:
        raise ValueError('采集会话记录不匹配')
    if view['phase'] in spec.ACTIVE:
        # 只依赖继承的进程锁，不按 PID 发送信号。包含断电重启及 shell 环境加载失败。
        with (folder/'worker.lock').open('rb') as lease:
            try:
                fcntl.flock(lease, fcntl.LOCK_SH | fcntl.LOCK_NB)
            except BlockingIOError:
                if (folder/'stop').exists() and view['phase'] in ('checking', 'initializing', 'recording'):
                    view.update(phase='stopping', message='已请求停止，等待录包收尾')
            else:
                view = board.read(path)
                if view['phase'] in spec.ACTIVE:
                    spec.interrupted(view)
    if view.get('files'):
        # 会话记录可跨重启留存。旧包被搬走时仍列出历史，绝不跟随替换文件的符号链接。
        try:
            directory = data_folder(view['directory'], sid, spec.MAPPING)
            for entry in view['files']:
                if entry['name'] not in spec.FILES:
                    raise ValueError('清单文件名无效')
                info = (directory/entry['name']).lstat()
                if not stat.S_ISREG(info.st_mode) or info.st_size != entry['size']:
                    raise ValueError('采集文件已变化')
        except (OSError, ValueError):
            view.update(files=[], phase='failed', message='原录包已移动或发生变化，无法按原清单下载')
    return view


class Controller:
    """一个 SSH 连接的采集操作权。只读查询永不取得、转移操作权。"""
    def __init__(self, locked, spec=None, guard=None):
        self.spec = spec or sys.modules[__name__]
        self.guard = guard
        self.locked = locked
        self.owner = self.child = None
        self.sid = None

    def close(self):
        if self.owner:
            self.owner.close()
        self.owner = self.sid = None

    def reap(self):
        if self.child and self.child.poll() is not None:
            self.child = None

    def attach(self, folder):
        if self.sid != folder.name:
            self.close()
            owner = (folder/'operator.lock').open('a')
            try:
                fcntl.flock(owner, fcntl.LOCK_EX | fcntl.LOCK_NB)
            except BlockingIOError as exc:
                owner.close()
                raise ValueError('已有采集操作员，请先在原工作台断开') from exc
            self.owner, self.sid = owner, folder.name
        return self.status(folder.name)

    def status(self, sid):
        self.reap()
        current = board.read(self.spec.current_file())
        if sid == '' and not current:
            return None
        view = read_session(session_path(current if sid == '' else sid, self.spec.ROOT), self.spec)
        if view is None:
            return None
        active = view['phase'] in self.spec.ACTIVE
        if not active and view['id'] == self.sid:
            self.close()
        if sid == '' and not active:
            return None
        return dict(view, attached=active and view['id'] == self.sid == current)

    def history(self):
        sessions = []
        if self.spec.ROOT.is_dir():
            for item in self.spec.ROOT.iterdir():
                if item.is_symlink() or not item.is_dir() or not re.fullmatch('[a-f0-9]{32}', item.name):
                    continue
                try:
                    view = read_session(item, self.spec)
                except (OSError, ValueError, TypeError, KeyError, AttributeError):
                    continue
                if view and view['phase'] in TERMINAL:
                    sessions.append((view['startedAt'], item.stat().st_mtime_ns, dict(view, attached=False)))
        sessions.sort(key=lambda s: s[:2], reverse=True)
        return [item[2] for item in sessions]

    def check_idle(self):
        if self.guard:
            self.guard()
        for path in (board.STATE/'mn_four.lock', BASE_LOCK, board.STATE/'start.lock'):
            try:
                with path.open('rb') as lease:
                    fcntl.flock(lease, fcntl.LOCK_SH | fcntl.LOCK_NB)
            except FileNotFoundError:
                continue
            except BlockingIOError as exc:
                raise ValueError('巡检或采集已占用设备，请先在原入口收尾') from exc
        if board.rpc('status', {}).get('state') != 'stopped':
            raise ValueError('已有底座运行，请先在原入口收尾')

    def check(self):
        result = preflight()
        try:
            self.check_idle()
        except (ValueError, OSError) as exc:
            return dict(result, available=False, message='当前无法手持采集 · '+str(exc))
        return result

    def start(self, folder, name):
        sid = folder.name
        if folder.exists():
            # 启动回执丢失时绝不重复采集，也不隐式接回。
            existing = self.status(sid)
            if existing and (not name or name == existing['name']):
                return existing
            raise ValueError('该采集编号已使用，请核对原记录')
        # 底座入口在获取设备前也必须持有同一把 base 锁。start.lock 只保护启动交界。
        with self.locked('mn_four.lock') as task, self.locked(BASE_LOCK) as base, self.locked('start.lock'):
            if board.rpc('status', {}).get('state') != 'stopped':
                raise ValueError('底座未关闭，不能采集')
            if self.guard:
                self.guard()
            folder.mkdir(parents=True, mode=0o700, exist_ok=False)
            state = self.spec.initial(sid, name)
            with self.locked(folder/'worker.lock') as lease:
                board.write(folder/'capture.json', state)
                try:
                    board.write(self.spec.current_file(), sid)
                    self.attach(folder)
                    self.child = self.spec.spawn(folder, (task, base, lease))
                except Exception:
                    self.close()
                    board.write(folder/'capture.json', dict(state, phase='failed', message='采集进程启动失败'))
                    raise
        return self.status(sid)

    def call(self, op, params):
        if not isinstance(params, dict) or set(params) != FIELDS[op]:
            raise ValueError('采集请求字段不符')
        if op == 'captureCheck':
            return self.check()
        if op == 'captureHistory':
            return self.history()
        sid = params['id']
        if op == 'captureStatus':
            return self.status(sid)
        folder = session_path(sid, self.spec.ROOT)
        if op == 'captureStart':
            return self.start(folder, title(params['name']))
        view = self.status(sid)
        if op == 'captureStop' and view and view['phase'] in TERMINAL and (folder/'stop').exists():
            return view
        if not view or view['phase'] not in self.spec.ACTIVE or board.read(self.spec.current_file()) != sid:
            raise ValueError('采集会话已结束或不匹配，未执行请求')
        if op == 'captureAttach':
            return self.attach(folder)
        if not view['attached']:
            raise ValueError('请先接回本次采集')
        if view['phase'] in ('checking', 'initializing', 'recording'):
            # 独占写入即通知。worker 只查看自己目录下的标记，重复请求绝不涉及下一趟。
            try:
                archive.exclusive(folder/'stop', b'')
            except FileExistsError:
                pass
        return self.status(sid)


def worker(sid, record=None):
    """独占锁由网关通过 pass_fds 交接。回调前后均不依赖 SSH 或 ROS 任务底座。"""
    folder = session_path(sid)
    path = folder/'capture.json'
    state = board.read(path)
    if not state or state['id'] != sid or state['phase'] != 'checking':
        raise ValueError('采集会话未初始化')
    stop = folder/'stop'
    outcome = {}

    def update(event):
        phase = event['phase']
        if phase not in ACTIVE+TERMINAL:
            raise ValueError('采集进度阶段非法')
        if event.get('directory'):
            state['directory'] = str(data_folder(event['directory'], sid))
        for key in METRICS:
            if key in event:
                value = event[key]
                state[key] = value if type(value) in (int, float) and math.isfinite(value) and value >= 0 else None
        if phase in TERMINAL:
            outcome.update(phase=phase, message=event['message'])
            state.update(phase='stopping', message='正在核对本次录包文件')
        else:
            state.update(phase=phase, message=event['message'])
        board.write(path, state)

    try:
        if record is None:
            from uav_mapping.build import monitor_capture as record
        code = record(sid, update, out_root=MAPPING, stop_requested=stop.exists)
        if not outcome or (outcome['phase'] == 'saved' and code != 0):
            raise ValueError('采集退出码或收尾结果异常')
        if outcome['phase'] in ('saved', 'partial'):
            if not state['directory']:
                raise ValueError('未分配原始包目录')
            files = manifest(state['directory'], sid)
            sizes = {entry['name']:entry['size'] for entry in files}
            if not sizes.get('raw.bag') or state['bytes'] not in (None, sizes['raw.bag']):
                raise ValueError('未找到有效的原始包或文件大小已变化')
            if outcome['phase'] == 'saved' and not sizes.get('meta.json'):
                raise ValueError('未找到有效的采集记录')
            state.update(files=files, bytes=sizes.get('raw.bag'))
        state.update(outcome)
    except Exception as exc:
        state.update(phase='failed', files=[], message='手持采集未确认 · '+str(exc)[:1024])
    board.write(path, state)


if __name__ == '__main__':
    os.umask(0o077)
    worker(sys.argv[1])
