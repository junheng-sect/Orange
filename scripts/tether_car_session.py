"""Own only the ROS processes spawned by this run."""

import argparse
from contextlib import contextmanager
import datetime
import fcntl
import ipaddress
import json
import math
import os
from pathlib import Path
import re
import signal
import socket
import subprocess
import sys
import threading
import time

ROOT = Path(__file__).resolve().parents[1]
SCRIPTS_DIR = ROOT / 'scripts'
WEB_DIR = ROOT / 'tools/car_web'
for _path in (SCRIPTS_DIR, WEB_DIR):
    if str(_path) not in sys.path:
        sys.path.insert(0, str(_path))
import tether_fixed_console as prewind_console
from winch import WinchClient, resolve_winch_config

PREWIND_DUTY = 220


def _normalize_car_endpoint(raw):
    value = raw.strip()
    for prefix in ('ws://', 'wss://'):
        if value.startswith(prefix):
            value = value[len(prefix):]
            break
    value = value.rstrip('/')
    if not value:
        return None
    return value if ':' in value else value + ':9090'


def resolve_car_endpoint(cli_car=None, env_file=None):
    if cli_car:
        endpoint = _normalize_car_endpoint(cli_car)
        if endpoint:
            return endpoint
    for key in ('CAR_HOST', 'CAR_ROSBRIDGE_URL'):
        if os.environ.get(key):
            endpoint = _normalize_car_endpoint(os.environ[key])
            if endpoint:
                return endpoint
    path = ROOT / '.env' if env_file is None else Path(env_file)
    if path.is_file():
        values = {}
        for line in path.read_text().splitlines():
            match = re.fullmatch(
                r"""\s*(?:export\s+)?(CAR_HOST|CAR_ROSBRIDGE_URL)\s*=\s*("[^"]*"|'[^']*'|[^\s#]*)\s*(?:#.*)?""",
                line,
            )
            if match:
                values[match.group(1)] = match.group(2).strip("'\"")
        for key in ('CAR_HOST', 'CAR_ROSBRIDGE_URL'):
            if values.get(key):
                endpoint = _normalize_car_endpoint(values[key])
                if endpoint:
                    return endpoint
    return 'spirit.local:9090'
SRC = ROOT / 'src'
RELOC = SRC / 'localization/drone_relocalization'
CAR = SRC / 'localization/car_bridge'
WINCH = SRC / 'drivers/tether_winch_control'
TOPICS = (
    '/fastlio/odom_world',
    '/drone_reloc/pose',
    '/drone_reloc/status',
    '/drone_reloc/result',
    '/car/pose',
    '/car/status',
    '/tf',
    '/tf_static',
    '/tether_winch_control/endpoints',
    '/tether_winch_control/status',
)


def options():
    p = argparse.ArgumentParser(description='车机协同绞盘：独立手持、飞行或接入现有定位')
    modes = p.add_mutually_exclusive_group()
    for name, help_text in [
        ('handheld', '手持定位（默认）'),
        ('flight', '融合飞行、通道 6 录包'),
        ('attach', '复用已有定位核心'),
    ]:
        modes.add_argument('--' + name, dest='mode', action='store_const', const=name, help=help_text)
    p.set_defaults(mode='handheld')
    p.add_argument(
        '--map',
        type=Path,
        default=Path.home() / 'test_data/mapping/20261114_101654_indoor_fly_raw_000001',
    )
    p.add_argument('--map-frame', type=Path, default=CAR / 'config/map_frame_indoor_fly.yaml')
    p.add_argument('--reloc-config', type=Path, default=RELOC / 'config/indoor.yaml')
    p.add_argument('--winch-config', type=Path, default=WINCH / 'config/winch_car.yaml')
    p.add_argument('--car', default=None, help='车端 rosbridge host[:port]，默认读取 CAR_HOST/.env 或 spirit.local:9090')
    p.add_argument('--mock', action='store_true', help='只模拟绞盘 TCP')
    p.add_argument('--no-prewind', action='store_true', help='跳过 --flight 起飞前预紧')
    p.add_argument('--no-record', action='store_true', help='关闭连续录包，保留 flight 的通道 6')
    p.add_argument('--verbose', action='store_true', help='每秒打印详细坐标、距离与径向速度')
    return p.parse_args()


MODE_LABELS = {'handheld': '手持', 'flight': '飞行', 'attach': '接入'}
LEVEL_LABELS = {'LOW': '放线 / 静止', 'MID': '慢收', 'HIGH': '中收'}
REASON_LABELS = {
    'waiting for drone localization status': '等待无人机重定位状态',
    'waiting for car localization status': '等待小车定位状态',
    'waiting for map -> drone_map static TF': '等待无人机统一坐标外参',
    'waiting for map -> car_map static TF': '等待小车统一坐标外参',
    'waiting for fresh time-aligned car and drone poses': '等待车机时间对齐位姿',
    'waiting for successful TCP fallback send': '等待绕线器 TCP 首次归零写入',
    'car: car offline': '小车离线（未连上 rosbridge）',
    'car: car localization unavailable': '小车定位不可用',
}


def format_reason(reason):
    text = (reason or '').strip()
    if text in REASON_LABELS:
        return REASON_LABELS[text]
    if text.startswith('waiting for TCP fallback send: '):
        return '等待绕线器 TCP 归零写入：%s' % text.split(': ', 1)[1]
    return text


class CoreLogTailer:
    """增量读取 fusion core.log，仅透传与固定原点控制台一致的关键事件。"""

    def __init__(self, path, emit=None, emit_raw=None):
        self.path = Path(path)
        self.emit = emit or prewind_console.show
        self.emit_raw = emit_raw or (lambda text: print(text, flush=True))
        self._offset = 0
        self._partial = ''
        self._seen_recorder = False

    def poll(self):
        if not self.path.is_file():
            return
        try:
            with self.path.open('r', encoding='utf-8', errors='replace') as stream:
                stream.seek(self._offset)
                chunk = stream.read()
                self._offset = stream.tell()
        except OSError:
            return
        if not chunk:
            return
        data = self._partial + chunk
        lines = data.splitlines(keepends=True)
        if lines and not lines[-1].endswith(('\n', '\r')):
            self._partial = lines.pop()
        else:
            self._partial = ''
        for raw in lines:
            self.consume_line(raw)

    def consume_line(self, raw):
        line = re.sub(r'\x1b\[[0-9;]*m', '', raw).strip()
        if not line:
            return
        if '[ OK ] 录包节点已注册' in line and not self._seen_recorder:
            self._seen_recorder = True
            self.emit('[ OK ] 通道 6 录包待命')
        elif re.match(r'^\[\d\d:\d\d:\d\d\] \[(WARN|FAIL)\]', line):
            if '收到 SIG' not in line and '绕线器启动即发送备用' not in line:
                self.emit_raw(line)
        elif re.match(r'^\[core_watch [\d:]+\] (STALE|RESUMED|CLOCK JUMP|LAG|EV_RESID)\b', line):
            self.emit_raw(line)


class CarConsole:
    """事件驱动的车机协同终端状态展示，对齐固定原点飞控制台风格。"""

    def __init__(self, mode, verbose=False, emit=None):
        self.mode = mode
        self.verbose = verbose
        self.emit = emit or prewind_console.show
        self.drone_ready = False
        self.car_ready = False
        self.ready = False
        self.levels = set()
        self.last_wait = None
        self.last_fault = None
        self.last_comm_error = ''
        self.waiting_status_shown = False

    def on_drone_status(self, data):
        if self.drone_ready or not isinstance(data, dict):
            return
        if data.get('valid') is True and data.get('state') == 'LOCALIZED':
            self.drone_ready = True
            name = data.get('map') or '未知'
            self.emit('[ OK ] 无人机重定位完成（地图 %s）' % name)

    def on_car_status(self, data):
        if self.car_ready or not isinstance(data, dict):
            return
        if all(data.get(k) is True for k in ('valid', 'online', 'map_ok', 'drone_map_ok')):
            self.car_ready = True
            name = data.get('map_name') or data.get('map_id') or '已标定'
            self.emit('[ OK ] 小车定位在线（地图 %s）' % name)

    def on_winch_missing(self):
        if self.verbose:
            self.emit('等待绞盘状态')
        elif not self.waiting_status_shown:
            self.waiting_status_shown = True
            self.emit('等待绞盘状态……')

    def on_winch_status(self, s, endpoints=None):
        self.waiting_status_shown = False
        comm_err = (s.communication_error or '').strip()
        if self.verbose:
            points = ''
            if endpoints and s.input_valid:
                points = ' '.join(
                    '%s=(%.3f,%.3f,%.3f)' % (name, v.position.x, v.position.y, v.position.z)
                    for name, v in zip(('车', '机'), endpoints.poses)
                )
            self.emit(
                '%s %s d=%.3f m vr=%.3f m/s 目标=%g 最近写出=%g %s %s'
                % (
                    s.mode,
                    points,
                    s.distance_m,
                    s.radial_velocity_mps,
                    s.target_duty,
                    s.last_sent_duty,
                    s.reason,
                    comm_err,
                )
            )
            return

        if comm_err and comm_err != self.last_comm_error and s.mode != 'FAULT':
            self.emit('[WARN] 绕线器通信异常：%s' % comm_err)
        self.last_comm_error = comm_err

        mode = s.mode
        reason = format_reason(s.reason)
        if mode == 'FAULT':
            detail = reason if not comm_err or comm_err in reason else '%s（%s）' % (reason, comm_err)
            if self.ready or detail != self.last_fault:
                self.ready = False
                self.levels.clear()
                self.last_fault = detail
                self.last_wait = None
                self.emit('[FAULT] 绞盘 %s' % (detail or '故障锁存'))
            return

        if mode == 'DISABLED':
            if self.ready:
                self.ready = False
                self.levels.clear()
                self.last_fault = None
                self.last_wait = reason
                self.emit('[DISABLED] 绞盘 %s' % (reason or '已停用'))
            elif reason and reason != self.last_wait:
                self.last_wait = reason
                self.emit('等待中：%s' % reason)
            return

        if mode in LEVEL_LABELS:
            self.last_wait = None
            self.last_fault = None
            if not self.ready:
                hint = '降落上锁后按 Ctrl+C 结束。' if self.mode == 'flight' else '按 Ctrl+C 结束。'
                self.emit('[ OK ] 绞盘自动控制已启用（联合页 /tether）。%s' % hint)
                self.ready = True
            if mode not in self.levels:
                dist = '（距离 %.2f m）' % s.distance_m if math.isfinite(s.distance_m) else ''
                self.emit('%s %s，目标 DUTY=%g%s' % (mode, LEVEL_LABELS[mode], s.target_duty, dist))
                self.levels.add(mode)


@contextmanager
def flight_prewind_guard():
    import rospy
    import rosnode
    from mavros_msgs.msg import State

    with prewind_console.startup_lock('/tmp/mid360s_fusion.lock'):
        active = set(rosnode.get_node_names())
        if {'/tether_winch_control', '/laserMapping', '/gravity_bridge'}.intersection(active):
            raise ValueError('已有绞盘或定位节点，不能预收')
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
            prewind_console.check_state(latest)

        sub = rospy.Subscriber('/mavros/state', State, update, queue_size=1)
        try:
            if not received.wait(2.0):
                raise ValueError('2 秒内未收到飞控状态，取消预收')
            check()
            yield check
        finally:
            sub.unregister()


def prepare_flight_prewind(args, cfg, host, port):
    if args.mode != 'flight':
        return
    transport = cfg.get('transport', 'tcp')
    if args.mock or transport != 'tcp':
        prewind_console.show('绞盘传输模式 %s，跳过预收' % ('mock' if args.mock else transport))
        return
    if args.no_prewind:
        prewind_console.show('按 --no-prewind 跳过预收')
        return
    timeout_sec = cfg.get('tcp', {}).get('timeout_sec', prewind_console.LIMITS['winch']['tcp_timeout_s'])
    try:
        with socket.create_connection((host, port), timeout=timeout_sec):
            pass
    except OSError as exc:
        raise OSError(
            '绞盘 %s:%s 连接失败（%s）。请检查供电、Wi-Fi 和设备地址。' % (host, port, exc)
        ) from exc
    prewind_console.show('[ OK ] 绞盘 %s:%s TCP 已连通' % (host, port))
    with flight_prewind_guard() as check:
        prewind_console.prewind(WinchClient(host, port, timeout_sec), PREWIND_DUTY, check)


class Session:
    def __init__(self, out):
        self.children = {}
        self.out = out
        self._closed = False

    def start(self, name, *cmd):
        with (self.out / (name + '.log')).open('w') as log:
            proc = subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        self.children[name] = proc

    def close(self):
        if self._closed:
            return
        self._closed = True
        alive = [name for name in ('winch', 'bag', 'bridge', 'reloc', 'core')
                 if name in self.children and self.children[name].poll() is None]
        if alive:
            prewind_console.show('正在关闭绞盘和定位，等待数据落盘……')
        timed_out = False
        for name in ('winch', 'bag', 'bridge', 'reloc', 'core'):
            proc = self.children.get(name)
            if proc is None or proc.poll() is not None:
                continue
            proc.send_signal(signal.SIGTERM if name == 'core' else signal.SIGINT)
            try:
                proc.wait(timeout=50 if name == 'core' else 25)
            except subprocess.TimeoutExpired:
                timed_out = True
                prewind_console.show('[WARN] 收尾未确认 %s (pid %d)' % (name, proc.pid))
                # Do not stop the external positioning dependencies before the winch exits.
                if name == 'winch':
                    raise RuntimeError('绞盘退出超时，请核对进程及设备')
        if 'bag' in self.children:
            os.sync()
        if alive and not timed_out:
            prewind_console.show('[ OK ] 本次节点已退出')


def run(args, session):
    import rospy
    import rosnode
    from nav_msgs.msg import Odometry
    from geometry_msgs.msg import PoseArray
    from std_msgs.msg import String
    from tether_winch_control.msg import WinchStatus
    from car_bridge import calib
    import yaml

    from tether_winch_control.car_controller import CarConfig
    from tether_winch_control.transport import make_transport

    cfg = yaml.safe_load(args.winch_config.read_text())
    controller = CarConfig(**cfg['controller'])
    env_args = []
    winch_host = None
    winch_port = None
    if not args.mock:
        host, port = resolve_winch_config(None, None, WEB_DIR, legacy_defaults=False)
        if not host:
            raise ValueError('请设置板端 WINCH_HOST 或 tools/car_web/winch.local.json')
        winch_host = str(ipaddress.IPv4Address(host))
        winch_port = port or 8080
        tcp = dict(cfg.get('tcp', {}), host=winch_host, port=winch_port)
        make_transport(
            'tcp', fallback_duty=controller.fallback_duty, **tcp
        )  # validates without opening a socket
        env_args = ['winch_host:=' + winch_host, 'winch_port:=' + str(winch_port)]
    if not args.map.is_dir() or not args.reloc_config.is_file():
        raise ValueError('地图目录或重定位配置不存在')
    site = calib.load(args.map_frame)
    if site['drone_map'] != args.map.name or site['map_car'] is None:
        raise ValueError('当前地图与已标定地图对不匹配')

    rospy.init_node('tether_car_session', anonymous=True, disable_signals=True)

    def nodes():
        return set(rosnode.get_node_names())

    def topics():
        return dict(rospy.get_published_topics('/'))

    def winch_in_use():
        return (
            '/tether_winch_control' in nodes()
            or 'tether_winch_control/WinchStatus' in topics().values()
        )

    if winch_in_use():
        raise ValueError('已有绞盘控制器在运行')
    existing = nodes()
    published = topics()
    has_reloc = '/drone_reloc' in existing or '/drone_reloc/status' in published
    has_bridge = '/car_bridge' in existing or '/car/status' in published
    mode_tag = MODE_LABELS.get(args.mode, args.mode)
    if args.mock:
        mode_tag += ' / mock'
    prewind_console.show(
        '步骤 1/3  车机协同绞盘（%s）：放线 %d，慢收 %d，中收 %d，回落 %d。'
        % (mode_tag, controller.low_duty, controller.mid_duty, controller.high_duty, controller.fallback_duty)
    )
    core_tailer = None
    if args.mode != 'attach':
        if has_reloc or has_bridge or '/fastlio/odom_world' in published:
            raise ValueError('定位组件已存在，使用 --attach 接入')
        prepare_flight_prewind(args, cfg, winch_host, winch_port)
        step2 = (
            '步骤 2/3  启动手持定位核心并等待里程计。请保持设备静止。'
            if args.mode == 'handheld'
            else '步骤 2/3  启动融合定位核心、重定位、车桥和通道 6 录包。请保持飞机静止。'
        )
        prewind_console.show(step2)
        cmd = (
            [ROOT / 'scripts/start_mid360s_fastlio.sh']
            if args.mode == 'handheld'
            else [ROOT / 'scripts/fusion.sh', '--no-winch', '--no-camera', '--ev-mode', 'odom']
        )
        session.start('core', *cmd)
        if args.mode == 'flight':
            core_tailer = CoreLogTailer(session.out / 'core.log')
    else:
        prewind_console.show('步骤 2/3  接入现有定位核心并核对地图与外参。')
    deadline = time.monotonic() + (5 if args.mode == 'attach' else 120)
    odom = None
    while odom is None:
        if core_tailer:
            core_tailer.poll()
        core_proc = session.children.get('core')
        if core_proc is not None and core_proc.poll() is not None:
            raise RuntimeError('定位核心已提前退出，见 ' + str(session.out / 'core.log'))
        remaining = deadline - time.monotonic()
        if remaining <= 0:
            raise RuntimeError('等待定位核心 /fastlio/odom_world 超时')
        try:
            odom = rospy.wait_for_message('/fastlio/odom_world', Odometry, timeout=min(1.0, remaining))
        except rospy.ROSException:
            continue
    if not -0.05 <= rospy.get_time() - odom.header.stamp.to_sec() <= 0.5:
        raise ValueError('定位核心时间戳无效')
    prewind_console.show('[ OK ] FAST-LIO 已输出里程计')

    # Check actual loaded identities before starting any missing component or transport.
    def status(topic):
        data = json.loads(rospy.wait_for_message(topic, String, timeout=4).data)
        if not -0.05 <= rospy.get_time() - data['stamp'] <= 2.5:
            raise ValueError(topic + ' 心跳过期')
        return data

    if has_reloc and status('/drone_reloc/status').get('map') != site['drone_map']:
        raise ValueError('正在运行的无人机重定位地图不匹配')
    if has_bridge:
        s = status('/car/status')
        if (
            s.get('calibration') != calib.signature(site)
            or not s.get('drone_map_ok')
            or s.get('map_id') is not None
            and str(s['map_id']) != str(site['car_map_id'])
        ):
            raise ValueError('正在运行的车桥地图或外参不匹配')
    if not args.no_record:
        session.start('bag', 'rosbag', 'record', '-O', session.out / 'tether.bag', *TOPICS)
    if not has_reloc:
        session.start(
            'reloc',
            'rosrun',
            'drone_relocalization',
            'relocalize',
            '--map',
            args.map,
            '--config',
            args.reloc_config,
            '--save',
            session.out,
        )
    car_endpoint = None
    if not has_bridge:
        car_endpoint = resolve_car_endpoint(args.car)
        session.start(
            'bridge',
            'rosrun',
            'car_bridge',
            'car_bridge',
            '--drone-map',
            args.map,
            '--frames',
            args.map_frame,
            '--car',
            car_endpoint,
        )
    if winch_in_use():
        raise ValueError('绞盘控制器在启动检查期间上线')
    session.start(
        'winch',
        'roslaunch',
        'tether_winch_control',
        'tether_winch.launch',
        'anchor_mode:=car',
        'config:=' + str(args.winch_config),
        'simulation_values:=' + str(args.mock).lower(),
        *env_args,
    )
    notes = []
    if car_endpoint:
        notes.append('小车 ' + car_endpoint)
    notes.append('连续录包关闭' if args.no_record else '连续录包已开启')
    prewind_console.show('[ OK ] 车机协同组件已启动（%s）' % '，'.join(notes))
    prewind_console.show('步骤 3/3  等待无人机重定位、小车定位和绞盘自动使能。')
    latest = {}
    console = CarConsole(args.mode, verbose=args.verbose)

    def update(m, key):
        latest[key] = (time.monotonic(), m)

    def update_json(m, key):
        try:
            latest[key] = (time.monotonic(), json.loads(m.data))
        except ValueError:
            pass

    _subscribers = [
        rospy.Subscriber('/tether_winch_control/status', WinchStatus, update, callback_args='status'),
        rospy.Subscriber('/drone_reloc/status', String, update_json, callback_args='drone_status'),
        rospy.Subscriber('/car/status', String, update_json, callback_args='car_status'),
    ]
    if args.verbose:
        _subscribers.append(
            rospy.Subscriber('/tether_winch_control/endpoints', PoseArray, update, callback_args='endpoints')
        )
    warned_dead = set()
    while not rospy.is_shutdown():
        if core_tailer:
            core_tailer.poll()
        for name, proc in session.children.items():
            if proc.poll() is not None:
                if args.mode == 'flight' and name != 'core':
                    if name not in warned_dead:
                        warned_dead.add(name)
                        prewind_console.show('[WARN] %s 已退出，定位核心持续运行（日志：%s）' % (name, session.out / (name + '.log')))
                else:
                    raise RuntimeError(name + ' 已退出，见 ' + str(session.out))
        now = time.monotonic()
        _, d_st = latest.get('drone_status', (0, None))
        _, c_st = latest.get('car_status', (0, None))
        if d_st:
            console.on_drone_status(d_st)
        if c_st:
            console.on_car_status(c_st)
        at, s = latest.get('status', (0, None))
        pt, p = latest.get('endpoints', (0, None))
        if s and now - at < 1.5:
            console.on_winch_status(s, p if (p and now - pt <= 0.5) else None)
        else:
            console.on_winch_missing()
        time.sleep(1.0 if args.verbose else 0.25)


def main():
    args = options()
    stamp = datetime.datetime.now().strftime('%Y%m%d_%H%M%S_%f')
    out = Path.home() / 'test_data/tether_car_test' / stamp
    rc = 0
    created_out = False
    try:
        with open('/tmp/orange-tether-car-%d.lock' % os.getuid(), 'a') as lock:
            try:
                fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
            except BlockingIOError as exc:
                raise ValueError('已有车机协同绞盘任务在运行') from exc
            out.mkdir(parents=True)
            created_out = True
            session = Session(out)

            def stop(*unused):
                raise KeyboardInterrupt

            signal.signal(signal.SIGTERM, stop)
            try:
                run(args, session)
            except KeyboardInterrupt:
                pass
            finally:
                signal.signal(signal.SIGINT, signal.SIG_IGN)
                signal.signal(signal.SIGTERM, signal.SIG_IGN)
                session.close()
    except SystemExit as exc:
        rc = exc.code if isinstance(exc.code, int) else 1
    except Exception as error:
        prewind_console.show('[FAIL] %s' % error)
        rc = 1
    if created_out:
        prewind_console.show('本次记录 %s' % out)
    if rc not in (0, 130, 143) and os.environ.get('TETHER_CAR_OWN_TMUX') and sys.stdin.isatty():
        try:
            input('按回车关闭这个 tmux 会话 ')
        except (EOFError, KeyboardInterrupt):
            pass
    sys.exit(rc)


if __name__ == '__main__':
    main()
