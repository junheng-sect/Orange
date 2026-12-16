"""固定锚点手飞入口的设备预检和分步骤终端。完整节点输出由 fusion 归档。"""
import argparse
from contextlib import contextmanager
import fcntl
import os
from pathlib import Path
import re
import signal
import socket
import subprocess
import sys
import threading
import time

import yaml

ROOT = Path(__file__).resolve().parents[1]
WEB_DIR = ROOT / 'tools' / 'car_web'
FIXED_CONFIG = ROOT / 'src/drivers/tether_winch_control/config/winch.yaml'
LEGACY_FUSION = ROOT / 'scripts/legacy/fusion.sh'
sys.path.insert(0, str(WEB_DIR))
sys.path.append(str(ROOT / "src/navigation/orange_gates/src"))
sys.path.append(str(ROOT / 'src/drivers/tether_winch_control/src'))  # Offline --describe.
from orange_gates import LIMITS
from winch import WinchClient, resolve_winch_config
from tether_winch_control.ownership import Authority


def show(message):
    print('[%s] %s' % (time.strftime('%H:%M:%S'), message), flush=True)


class Progress:
    def __init__(self):
        self.log = None
        self.last_line = ''
        self.ready = False
        self.levels = set()
        self.stopping = False

    def consume(self, raw):
        line = re.sub(r'\x1b\[[0-9;]*m', '', raw).strip()
        if not line:
            return
        self.last_line = line
        if '融合快速启动（日志：' in line:
            self.log = Path(line.split('融合快速启动（日志：', 1)[1].rstrip('）'))
        elif '步骤 3/3：等待节点注册' in line:
            show('步骤 3/3  等待起飞点定位和绞盘自动使能。请保持飞机静止。')
        elif '[ OK ] 桥接已输出里程计' in line:
            show('[ OK ] FAST-LIO 已输出本次起飞点里程计')
        elif '[ OK ] 录包节点已注册' in line:
            show('[ OK ] 通道 6 录包待命')
        elif re.match(r'^\[\d\d:\d\d:\d\d\] \[(WARN|FAIL)\]', line):
            if '收到 SIG' in line:
                self.stopping = True
                show('正在关闭绞盘和定位，等待日志归档……')
            elif '绕线器启动即发送备用' not in line:
                print(line, flush=True)
        elif '[ OK ] 链路节点已全部退出' in line:
            show('[ OK ] 本次节点已退出')
        elif '日志归档失败' in line or 'REQUIRED process' in line or 'process has died' in line or 'RLException' in line:
            show(line)
        elif not self.stopping and re.match(r'^\[core_watch [\d:]+\] (STALE|RESUMED|CLOCK JUMP|LAG|EV_RESID)\b', line):
            print(line, flush=True)
        elif not self.stopping:
            state = re.search(r'\bWinch (LOW|MID|HIGH|FAULT|DISABLED): (.+?) \(target duty: (.+?)\)', line)
            if not state:
                return
            mode, reason, duty = state.groups()
            if mode == 'FAULT' or (mode == 'DISABLED' and self.ready):
                self.ready = False
                self.levels.clear()
                show('[%s] 绞盘 %s' % (mode, reason))
            elif mode in ('LOW', 'MID', 'HIGH') and mode not in self.levels:
                label = {'LOW': '放线 / 静止', 'MID': '慢收', 'HIGH': '中收'}[mode]
                if not self.ready:
                    show('[ OK ] 绞盘自动控制已启用。降落上锁后按 Ctrl+C 结束。')
                show('%s %s，目标 DUTY=%s' % (mode, label, duty))
                self.levels.add(mode)
                self.ready = True


@contextmanager
def startup_lock(path):
    with open(path, 'a') as stream:
        try:
            fcntl.flock(stream, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError as exc:
            raise ValueError('已有定位或绞盘任务占用 %s' % path) from exc
        yield stream


def check_state(state):
    if not state or not state.connected or state.armed:
        raise ValueError('预收要求飞控已连接且上锁')
    if not -0.1 <= time.time() - state.header.stamp.to_sec() <= 2.0:
        raise ValueError('飞控状态已过期，停止预收')


@contextmanager
def prewind_guard():
    import rospy
    from mavros_msgs.msg import State

    nodes = subprocess.check_output(['rosnode', 'list'], text=True, timeout=3).splitlines()
    if {'/tether_winch_control', '/laserMapping', '/gravity_bridge'}.intersection(nodes):
        raise ValueError('已有绞盘或定位节点，不能预收')
    rospy.init_node('winch_prewind_check', anonymous=True, disable_signals=True)
    latest = None
    unsafe = False
    received = threading.Event()

    def update(msg):
        nonlocal latest, unsafe
        latest = msg
        unsafe = unsafe or msg.armed or not msg.connected
        received.set()

    def check():
        if unsafe:
            raise ValueError('预收期间飞控已解锁或连接中断')
        check_state(latest)

    sub = rospy.Subscriber('/mavros/state', State, update, queue_size=1)
    try:
        if not received.wait(2.0):
            raise ValueError('2 秒内未收到飞控状态，取消预收')
        check()
        yield check
    finally:
        sub.unregister()
        rospy.signal_shutdown('预收状态检查结束')


def prewind(client, duty, check):
    """A signal during the pulse still allows the final zero write."""
    authority = Authority()
    initial = authority.read()
    if initial['mode'] != 'auto':
        raise ValueError('绞盘已让权，请在手动控制页面点「归还板端」，成功后重新启动任务')
    epoch = initial.get('handoffs', 0)
    interrupted = None

    def stop(signum, _frame):
        nonlocal interrupted
        interrupted = signum

    def check_stop():
        if interrupted:
            raise SystemExit(128 + interrupted)
        check()

    def send(value):
        with authority.locked() as owner:
            if owner['mode'] != 'auto' or owner.get('handoffs', 0) != epoch:
                raise ValueError('绞盘已让权，预收中止')
            result = client.send_duty(value)
        if not result['online']:
            raise OSError('预收 DUTY=%s 写入失败：%s' % (value, result['error']))

    previous = {sig: signal.signal(sig, stop) for sig in (signal.SIGINT, signal.SIGTERM)}
    try:
        check_stop()
        show('[ OK ] 飞控已上锁，预收余线 DUTY=%d，持续 2.5 秒' % duty)
        try:
            start = next_send = time.monotonic()
            while time.monotonic() < start + 2.5:
                check_stop()
                if time.monotonic() >= next_send:
                    send(duty)
                    next_send = time.monotonic() + 0.8
                time.sleep(min(0.05, max(0, start + 2.5 - time.monotonic())))
        finally:
            show('预收结束，尝试写回 DUTY=0')
            send(0)
            show('[ OK ] 预收回落 DUTY=0 已通过 TCP 写出')
        check_stop()
        show('静置 0.5 秒后启动定位')
        time.sleep(0.5)
        check_stop()
    finally:
        for sig, handler in previous.items():
            signal.signal(sig, handler)
        if interrupted and sys.exc_info()[0] is None:
            raise SystemExit(128 + interrupted)


def probe_fixed_winch(host, port, timeout):
    # Only the empty, preflight handshake is retried. A Wi-Fi wakeup can outlast a DUTY write timeout.
    attempts = 3
    for attempt in range(1, attempts + 1):
        try:
            with socket.create_connection((host, port), timeout=max(2., timeout)):
                return
        except OSError as exc:
            if attempt == attempts:
                raise OSError(f'绞盘 {host}:{port} 连接失败（{attempts} 次 TCP 握手均失败，最后一次：{exc}）。请检查绞盘供电和 Wi-Fi。') from exc
            show(f'[WARN] 绞盘 {host}:{port} 第 {attempt}/{attempts} 次握手失败（{exc}），0.5 秒后重试')
            time.sleep(.5)


def prepare_winch(settings, env, prewind_duty, no_prewind):
    if settings['transport'] == 'tcp':
        host, port = resolve_winch_config(None, None, WEB_DIR, defaults_file=FIXED_CONFIG)
        socket.inet_pton(socket.AF_INET, host)
        probe_fixed_winch(host, port, LIMITS['winch']['tcp_timeout_s'])
        env.update(ORANGE_FIXED_WINCH_HOST=host, ORANGE_FIXED_WINCH_PORT=str(port))
        show('[ OK ] 绞盘 %s:%s TCP 已连通' % (host, port))
        if no_prewind:
            show('按 --no-prewind 跳过预收')
        else:
            with prewind_guard() as check:
                prewind(WinchClient(host, port, LIMITS['winch']['tcp_timeout_s']), prewind_duty, check)
    else:
        show('绞盘传输模式 %s，跳过预收' % settings['transport'])


def fixed_settings(high_duty=None):
    settings = yaml.safe_load(FIXED_CONFIG.read_text())
    controller = settings['controller']
    high = controller['high_duty'] if high_duty is None else high_duty
    mid = controller['mid_duty'] if high_duty is None else high_duty
    from tether_winch_control.controller import Config
    cfg = Config(**dict(controller, mid_duty=mid, high_duty=high))
    return settings, cfg, 220 if high_duty is None else min(220, high_duty)


def describe(cfg, duty, no_prewind):
    pulse = '跳过预收' if no_prewind else '上锁预收 DUTY=%d，持续 2.5 s，回 0 后静置 0.5 s' % duty
    return '固定锚点绞盘：放线 %d，慢收 %d，中收 %d，回落 %d；%s' % (
        cfg.low_duty, cfg.mid_duty, cfg.high_duty, cfg.fallback_duty, pulse)


def legacy_fusion():
    """预收前核对旧 ROS 安装和独立入口，避免交接时才发现缺包。"""
    import rospkg
    try:
        package = Path(rospkg.RosPack().get_path('tether_winch_control'))
        from tether_winch_control.msg import WinchStatus
    except (ImportError, rospkg.ResourceNotFound) as exc:
        raise ValueError('旧系留入口需要已构建的 tether_winch_control') from exc
    entry = LEGACY_FUSION
    if not (os.access(entry, os.X_OK) and entry.with_name('fusion_aux.launch').is_file()
            and (package / 'launch/tether_winch.launch').is_file()):
        raise ValueError('缺少旧系留启动文件')
    return str(entry)


def prepare_fixed(high_duty, no_prewind, nav_fusion=None):
    fusion = legacy_fusion()
    settings, cfg, duty = fixed_settings(high_duty)
    if nav_fusion is not None and (settings['transport'] != 'tcp' or cfg.fallback_duty != 0):
        raise ValueError('平台系留要求 TCP 绞盘、故障回落 DUTY=0')
    show(describe(cfg, duty, no_prewind))
    env = dict(os.environ, PYTHONUNBUFFERED='1')
    with startup_lock('/tmp/mid360s_fusion.lock') as lock:
        prepare_winch(settings, env, duty, no_prewind)
        if nav_fusion is not None:
            if no_prewind:
                with prewind_guard() as check:
                    check()
            # Keep the same supervised PID and exclusive lock from prewind through fusion.
            os.dup2(lock.fileno(), 200, inheritable=True)
            env['ORANGE_FUSION_INHERITED_LOCK'] = '1'
            os.execve(fusion, [fusion, '--winch', *nav_fusion], env)
    return env


def run(high_duty, no_prewind=False):
    env = prepare_fixed(high_duty, no_prewind)
    cmd = [str(LEGACY_FUSION), '--winch']
    if high_duty is not None:
        cmd.extend(['--winch-high-duty', str(high_duty)])
    cmd.extend(['--ev-mode', 'odom', '--bag-prefix', 'tether_fixed'])
    show('步骤 2/3  检查飞控并启动 FAST-LIO、绞盘和通道 6 录包。')
    progress = Progress()
    # fusion 统一收尾本次节点。单独会话确保终端 Ctrl+C 只转发一次。
    proc = None
    pending = None

    def forward(signum, _frame):
        nonlocal pending
        pending = signum
        if proc is not None:
            proc.send_signal(signum)

    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, forward)
    with subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, env=env,
                          start_new_session=True, text=True, errors='replace') as proc:
        if pending:
            proc.send_signal(pending)
        for line in proc.stdout:
            progress.consume(line)
        code = proc.wait()
    if progress.log:
        archived = ROOT / 'logs/fusion' / progress.log.name
        show('详细日志 %s' % (archived if archived.is_file() else progress.log))
    if code not in (0, 130, 143):
        show('[FAIL] 启动或运行失败（退出码 %d）。%s' % (code, progress.last_line))
    return code


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--no-prewind', action='store_true')
    parser.add_argument('--high-duty', type=int)
    parser.add_argument('--describe', action='store_true')
    parser.add_argument('--nav-fusion', nargs=argparse.REMAINDER, help=argparse.SUPPRESS)
    args = parser.parse_args()
    try:
        if args.describe:
            _, cfg, duty = fixed_settings(args.high_duty)
            print(describe(cfg, duty, args.no_prewind))
            rc = 0
        else:
            with startup_lock('/tmp/orange_tether_fixed_%s.lock' % os.getuid()):
                if args.nav_fusion is not None:
                    prepare_fixed(args.high_duty, args.no_prewind, args.nav_fusion)  # execs fusion
                else:
                    rc = run(args.high_duty, args.no_prewind)
    except (ValueError, TypeError, KeyError, OSError, subprocess.SubprocessError, yaml.YAMLError) as error:
        show('[FAIL] %s' % error)
        rc = 1
    if rc not in (0, 130, 143) and os.environ.get('TETHER_FIXED_OWN_TMUX') and sys.stdin.isatty():
        try:
            input('按回车关闭这个 tmux 会话 ')
        except (EOFError, KeyboardInterrupt):
            pass
    sys.exit(rc)
