"""Own only the ROS processes spawned by this run."""

import argparse
from contextlib import contextmanager
import datetime
import fcntl
import ipaddress
import json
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
    return p.parse_args()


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
    timeout_sec = cfg.get('tcp', {}).get('timeout_sec', 0.5)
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

    def start(self, name, *cmd):
        with (self.out / (name + '.log')).open('w') as log:
            proc = subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        self.children[name] = proc
        print('启动', name, 'pid', proc.pid, flush=True)

    def close(self):
        for name in ('winch', 'bag', 'bridge', 'reloc', 'core'):
            proc = self.children.get(name)
            if proc is None or proc.poll() is not None:
                continue
            print('收尾', name, flush=True)
            proc.send_signal(signal.SIGTERM if name == 'core' else signal.SIGINT)
            try:
                proc.wait(timeout=50 if name == 'core' else 25)
            except subprocess.TimeoutExpired:
                print('收尾未确认', name, 'pid', proc.pid, file=sys.stderr)
                # Do not stop the external positioning dependencies before the winch exits.
                if name == 'winch':
                    raise RuntimeError('绞盘退出超时，请核对进程及设备')
        if 'bag' in self.children:
            os.sync()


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
    if args.mode != 'attach':
        if has_reloc or has_bridge or '/fastlio/odom_world' in published:
            raise ValueError('定位组件已存在，使用 --attach 接入')
        prepare_flight_prewind(args, cfg, winch_host, winch_port)
        cmd = (
            [ROOT / 'scripts/start_mid360s_fastlio.sh']
            if args.mode == 'handheld'
            else [ROOT / 'scripts/fusion.sh', '--no-winch', '--no-camera', '--ev-mode', 'odom']
        )
        session.start('core', *cmd)
    print('等待现有定位核心' if args.mode == 'attach' else '等待定位核心', flush=True)
    odom = rospy.wait_for_message(
        '/fastlio/odom_world', Odometry, timeout=5 if args.mode == 'attach' else 120
    )
    if not -0.05 <= rospy.get_time() - odom.header.stamp.to_sec() <= 0.5:
        raise ValueError('定位核心时间戳无效')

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
    latest = {}

    def update(m, key):
        latest[key] = (time.monotonic(), m)

    _subscribers = [
        rospy.Subscriber('/tether_winch_control/' + key, typ, update, callback_args=key)
        for key, typ in [('status', WinchStatus), ('endpoints', PoseArray)]
    ]
    print('联合页 /tether；退出用 Ctrl+C，飞行模式请着地上锁后结束。', flush=True)
    while not rospy.is_shutdown():
        for name, proc in session.children.items():
            if proc.poll() is not None:
                if args.mode == 'flight' and name != 'core':
                    print(name, '已退出，定位核心持续运行', file=sys.stderr)
                else:
                    raise RuntimeError(name + ' 已退出，见 ' + str(session.out))
        now = time.monotonic()
        at, s = latest.get('status', (0, None))
        pt, p = latest.get('endpoints', (0, None))
        if s and now - at < 1.5:
            points = ''
            if p and now - pt <= 0.5 and s.input_valid:
                points = ' '.join(
                    '%s=(%.3f,%.3f,%.3f)' % (name, v.position.x, v.position.y, v.position.z)
                    for name, v in zip(('车', '机'), p.poses)
                )
            print(
                '%s %s d=%.3f m vr=%.3f m/s 目标=%g 最近写出=%g %s %s'
                % (
                    s.mode,
                    points,
                    s.distance_m,
                    s.radial_velocity_mps,
                    s.target_duty,
                    s.last_sent_duty,
                    s.reason,
                    s.communication_error,
                ),
                flush=True,
            )
        else:
            print('等待绞盘状态', flush=True)
        time.sleep(1)


def main():
    args = options()
    stamp = datetime.datetime.now().strftime('%Y%m%d_%H%M%S_%f')
    out = Path.home() / 'test_data/tether_car_test' / stamp
    with open('/tmp/orange-tether-car-%d.lock' % os.getuid(), 'a') as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        out.mkdir(parents=True)
        print('本次记录', out, flush=True)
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


if __name__ == '__main__':
    main()
