#!/usr/bin/env python3
"""Lightweight modular stack manager for Orange L1/L2 base units."""
import argparse
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time
import yaml

ROOT = Path(__file__).resolve().parents[1]
SCRIPTS = ROOT / 'scripts'
NT_DIR = SCRIPTS / 'nav_test'
sys.path.insert(0, str(ROOT / 'src/navigation/orange_gates/src'))
from orange_gates import LIMITS, DIGEST
from orange_gates.policy import ERROR_POLICY_VERSION

TETHER_TEST2_MODULES = (
    'fusion',
    'reloc',
    'car_bridge',
    'recorder',
    'winch',
    'car_motion',
    'drone_gateway',
    'ego_planner',
)
ALL_MODULES = (*TETHER_TEST2_MODULES, 'camera_scan')

PROFILE_SPECS = {
    'tether_test2_base': dict(
        modules=list(TETHER_TEST2_MODULES),
        description='系留车机协同试飞完整底座（含 EGO 规划与 M65 跟进）',
        defaults=dict(
            send_to_mavros=True,
            ev_mode='pose',
            voxel_size='0.20',
            winch_anchor='car',
            winch_debug=False,
            winch_auto_enable=True,
            no_car_bag=False,
            bag_prefix='tether_test2',
            allow_planner_motion=True,
        ),
    ),
    'tether_fixed_base': dict(
        modules=['fusion', 'reloc', 'recorder', 'winch', 'drone_gateway'],
        description='固定锚点自动垂直起降底座（无 EGO，干净 master 独立启真实输出网关）',
        defaults=dict(
            send_to_mavros=True,
            ev_mode='pose',
            voxel_size='0.20',
            winch_anchor='fixed',
            winch_debug=False,
            winch_auto_enable=True,
            no_car_bag=True,
            bag_prefix='tether_fixed',
            allow_planner_motion=False,
        ),
    ),
    'handfly_winch_base': dict(
        modules=['fusion', 'recorder', 'winch'],
        description='固定锚点手飞收放线底座（定位 + 通道 6 录包 + 固定锚点绞盘）',
        defaults=dict(
            send_to_mavros=True,
            ev_mode='pose',
            voxel_size='0.20',
            winch_anchor='fixed',
            winch_debug=False,
            winch_auto_enable=True,
            no_car_bag=True,
            bag_prefix='tether_fixed',
        ),
    ),
    'debug_car_winch': dict(
        modules=['car_bridge', 'car_motion', 'winch'],
        description='板端单电调试底座（飞控/雷达断电，仅车桥 + M65 运动控制 + 调试态绞盘）',
        defaults=dict(
            winch_anchor='car',
            winch_debug=True,
            winch_auto_enable=False,
        ),
    ),
    'debug_lidar': dict(
        modules=['fusion', 'recorder'],
        description='无飞控手持雷达调试底座（send_to_mavros=false，不送飞控）',
        defaults=dict(
            send_to_mavros=False,
            ev_mode='pose',
            voxel_size='0.20',
            no_car_bag=True,
            bag_prefix='debug_lidar',
        ),
    ),
}
PROFILE_SPECS['tether_scan_base'] = dict(
    modules=list(ALL_MODULES),
    description='系留车机协同扫码底座（含 EGO、M65 与常驻 OV13855 扫码链路）',
    defaults=dict(PROFILE_SPECS['tether_test2_base']['defaults']),
)

PROFILES = {name: list(spec['modules']) for name, spec in PROFILE_SPECS.items()}

FREE_STOP_MODULES = {'car_bridge', 'car_motion', 'ego_planner', 'recorder', 'reloc', 'camera_scan'}
FCU_GUARDED_MODULES = {'fusion', 'drone_gateway', 'winch'}

DEFAULT_MAP = Path.home() / 'test_data/mapping/20261114_101654_indoor_fly_raw_000001'
DEFAULT_NAV_CONFIG = NT_DIR / 'indoor_fly_nav.yaml'
DEFAULT_RELOC_CONFIG = ROOT / 'src/localization/drone_relocalization/config/indoor.yaml'
DEFAULT_MAP_FRAME = ROOT / 'src/localization/car_bridge/config/map_frame_indoor_fly.yaml'


def state_root():
    custom = os.environ.get('ORANGE_STACK_STATE_DIR', '').strip()
    if custom:
        path = Path(custom).expanduser().resolve()
    else:
        path = Path('/tmp') / ('orange_stack_%d' % os.getuid())
    path.mkdir(parents=True, exist_ok=True)
    return path


def log_root():
    path = state_root() / 'logs'
    path.mkdir(parents=True, exist_ok=True)
    return path


def proc_starttime(pid):
    try:
        stat = Path('/proc/%d/stat' % int(pid)).read_text(encoding='utf-8')
        rparen = stat.rfind(')')
        if rparen < 0:
            return None
        fields = stat[rparen + 2:].split()
        # Field 22 overall -> index 19 after comm + state
        return int(fields[19])
    except (OSError, ValueError, IndexError):
        return None


def proc_alive(pid, starttime=None):
    try:
        pid = int(pid)
    except (TypeError, ValueError):
        return False
    if pid <= 0:
        return False
    cur_start = proc_starttime(pid)
    if cur_start is None:
        return False
    if starttime is not None and cur_start != int(starttime):
        return False
    try:
        stat = Path('/proc/%d/stat' % pid).read_text(encoding='utf-8')
        state = stat[stat.rfind(')') + 2:].split()[0]
        return state != 'Z'
    except (OSError, IndexError):
        return False


def unit_tag(module):
    return '%s:%s' % (state_root(), module)


def tagged_pids(module):
    """Find all live processes belonging to a managed module across roslaunch sessions."""
    needle = ('ORANGE_STACK_UNIT=' + unit_tag(module)).encode('utf-8')
    me = os.getpid()
    found = []
    try:
        entries = os.listdir('/proc')
    except OSError:
        return found
    for name in entries:
        if not name.isdigit():
            continue
        pid = int(name)
        if pid == me:
            continue
        try:
            raw = Path('/proc/%d/environ' % pid).read_bytes()
        except OSError:
            continue
        if needle in raw.split(b'\x00') and proc_alive(pid):
            found.append(pid)
    return found


def atomic_write_json(path, data):
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_suffix(path.suffix + '.tmp.%d' % os.getpid())
    tmp.write_text(json.dumps(data, ensure_ascii=False, indent=2), encoding='utf-8')
    os.replace(str(tmp), str(path))


def load_module_record(module):
    path = state_root() / ('%s.json' % module)
    if not path.is_file():
        return None
    try:
        return json.loads(path.read_text(encoding='utf-8'))
    except (OSError, ValueError):
        return None


def save_module_record(module, record):
    atomic_write_json(state_root() / ('%s.json' % module), record)


def remove_module_record(module):
    path = state_root() / ('%s.json' % module)
    try:
        path.unlink()
    except FileNotFoundError:
        pass


def record_alive_procs(record):
    if not record:
        return []
    alive = []
    for entry in record.get('procs', []):
        if proc_alive(entry.get('pid'), entry.get('starttime')):
            alive.append(entry)
    return alive


def module_running(module):
    rec = load_module_record(module)
    if not rec:
        return False
    procs = rec.get('procs', [])
    return bool(procs) and len(record_alive_procs(rec)) == len(procs)


def probe_fcu_state(timeout_s=2.0):
    """Return dict(connected, armed, on_ground, mode, fresh) without mutating ROS state."""
    try:
        import rospy
        from mavros_msgs.msg import ExtendedState, State
    except ImportError:
        return dict(connected=False, fresh=False, error='rospy unavailable')
    if not rospy.core.is_initialized():
        try:
            rospy.init_node('orange_stack_ctl', anonymous=True, disable_signals=True)
        except Exception as exc:
            return dict(connected=False, fresh=False, error=str(exc))
    got = {'state': None, 'ext': None}

    def _on_state(m):
        got['state'] = m

    def _on_ext(m):
        got['ext'] = m

    def recent(msg):
        # MAVROS can replay a latched State as soon as we subscribe. Receipt alone
        # does not confirm that this is a current FCU heartbeat.
        return (msg is not None and msg.header.stamp.to_sec() > 0
                and 0 <= (rospy.Time.now() - msg.header.stamp).to_sec() <= 2.0)

    s_sub = rospy.Subscriber('/mavros/state', State, _on_state, queue_size=1)
    e_sub = rospy.Subscriber('/mavros/extended_state', ExtendedState, _on_ext, queue_size=1)
    try:
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline and not (recent(got['state']) and recent(got['ext'])):
            time.sleep(0.05)
    finally:
        s_sub.unregister()
        e_sub.unregister()
    st = got['state']
    ext = got['ext']
    return dict(
        connected=bool(st and st.connected),
        armed=bool(st.armed) if st is not None else None,
        on_ground=bool(recent(ext) and ext.landed_state == ExtendedState.LANDED_STATE_ON_GROUND),
        mode=str(st.mode) if st is not None else '',
        fresh=recent(st) and recent(ext),
        ext_present=recent(ext),
    )


def check_stop_guard(module, meta=None, force=False, fcu_probe=None):
    """Per-module stop safety guard. Returns (allowed, reason)."""
    if module in FREE_STOP_MODULES:
        return True, 'free-stop module'
    if module not in FCU_GUARDED_MODULES:
        return True, 'unrestricted module'
    meta = meta or {}
    debug_only = ((module == 'drone_gateway' and meta.get('enable_output') is False)
                  or (module == 'fusion' and meta.get('send_to_mavros') is False)
                  or (module == 'winch' and (meta.get('mock') is True or
                      (meta.get('passive_only') is True and meta.get('auto_enable') is False))))
    fcu = (fcu_probe or probe_fcu_state)()
    if fcu.get('armed') is True:
        return False, '飞控已解锁（mode=%s），禁止停止 %s' % (fcu.get('mode', ''), module)
    if fcu.get('ext_present') and fcu.get('on_ground') is not True:
        return False, '飞控未确认着地，禁止停止 %s' % module
    if not (fcu.get('connected') is True and fcu.get('fresh') is True
            and fcu.get('armed') is False and fcu.get('on_ground') is True):
        if debug_only:
            return True, 'explicit debug module without hardware output'
        return False, '缺少新鲜的飞控连接、着地和上锁确认，禁止停止 %s' % module
    if module == 'drone_gateway' and fcu.get('mode') == 'OFFBOARD' and meta.get('enable_output', True):
        return False, '飞控仍处于 OFFBOARD 模式，禁止停止真实输出网关 %s' % module
    return True, 'FCU confirmed disarmed and on ground'


def build_base_env():
    env = dict(os.environ)
    pkg_path = env.get('ROS_PACKAGE_PATH', '')
    scripts_str = str(SCRIPTS)
    if scripts_str not in pkg_path.split(':'):
        env['ROS_PACKAGE_PATH'] = scripts_str + (':' + pkg_path if pkg_path else '')
    env.setdefault('PYTHONDONTWRITEBYTECODE', '1')
    return env


def _resolve_car_endpoint(explicit=None):
    if explicit:
        return explicit
    sys.path.insert(0, str(SCRIPTS))
    from tether_car_session import resolve_car_endpoint
    return resolve_car_endpoint()


def _resolve_winch_host_port(explicit_host=None, explicit_port=None, anchor='car'):
    if explicit_host:
        return explicit_host, int(explicit_port or 8080)
    if anchor == 'fixed':
        if os.environ.get('ORANGE_FIXED_WINCH_HOST'):
            return os.environ['ORANGE_FIXED_WINCH_HOST'], int(os.environ.get('ORANGE_FIXED_WINCH_PORT', '8080'))
        sys.path.insert(0, str(SCRIPTS))
        from tether_fixed_console import FIXED_CONFIG, WEB_DIR, resolve_winch_config
        host, port = resolve_winch_config(None, None, WEB_DIR, defaults_file=FIXED_CONFIG)
        if not host:
            raise ValueError('缺少固定锚点绞盘地址（可传 --winch-host 或设置 ORANGE_FIXED_WINCH_HOST）')
        return host, int(port or 8080)
    if os.environ.get('WINCH_HOST'):
        return os.environ['WINCH_HOST'], int(os.environ.get('WINCH_PORT', '8080'))
    sys.path.insert(0, str(SCRIPTS))
    from tether_fixed_console import WEB_DIR, resolve_winch_config
    host, port = resolve_winch_config(None, None, WEB_DIR)
    if not host:
        raise ValueError('缺少移动锚点绞盘地址（可传 --winch-host 或设置 WINCH_HOST）')
    return host, int(port or 8080)


def _prepare_nav_config(nav_config_path, map_dir, preview):
    doc = yaml.safe_load(Path(nav_config_path).read_text(encoding='utf-8'))
    cfg = doc['config']
    cfg['map_id'] = str(Path(map_dir).expanduser().resolve())
    cfg['thresholds_sha256'] = DIGEST
    cfg['error_policy_version'] = ERROR_POLICY_VERSION
    cfg['odom_timeout'] = LIMITS['localization']['odom_timeout_s']
    cfg['bounds_min'] = [*cfg['bounds_min'][:2], -0.20]
    cfg['takeoff_height'] = float(cfg.get('takeoff_height', 0.70))
    cfg['vertical_test_guard'] = True
    cfg['vertical_test_land_vel'] = float(cfg.get('vertical_test_land_vel', LIMITS['landing']['default_velocity_mps']))
    if not preview and cfg.get('deployment_verified') is not True:
        raise ValueError('导航配置 deployment_verified 不是 true，真实输出会被网关拒绝（离线预览加 --preview）')
    return doc, cfg


def _winch_auto_enable(opts):
    debug = bool(opts.get('winch_debug'))
    value = opts.get('winch_auto_enable')
    if debug and value:
        raise ValueError('绞盘被动调试不可与自动使能或飞行配方的自动使能默认值同用')
    return not debug if value is None else bool(value)


def build_module_specs(module, opts):
    """Return (list_of_proc_specs, meta_dict) for starting one base unit."""
    map_dir = str(Path(opts.get('map') or DEFAULT_MAP).expanduser().resolve())
    frames = str(Path(opts.get('frames') or DEFAULT_MAP_FRAME).expanduser().resolve())
    reloc_cfg = str(Path(opts.get('reloc_config') or DEFAULT_RELOC_CONFIG).expanduser().resolve())
    nav_cfg = str(Path(opts.get('nav_config') or DEFAULT_NAV_CONFIG).expanduser().resolve())
    preview = bool(opts.get('preview', False))
    env = build_base_env()

    if module == 'fusion':
        send_to_mavros = True if opts.get('send_to_mavros') is None else bool(opts.get('send_to_mavros'))
        ev_mode = opts.get('ev_mode') or 'pose'
        voxel_size = str(opts.get('voxel_size') or '0.20')
        cmd = [
            str(SCRIPTS / 'fusion.sh'),
            '--no-record', '--no-winch', '--no-camera',
            '--ev-mode', ev_mode,
            '--voxel-size', voxel_size,
        ]
        if not send_to_mavros:
            cmd.append('--no-mavros')
        if opts.get('allow_unsynced_clock'):
            cmd.append('--allow-unsynced-clock')
        return [dict(name='fusion', cmd=cmd, env=env, stop_sig=signal.SIGTERM, stop_timeout=45.0)], dict(
            send_to_mavros=send_to_mavros, ev_mode=ev_mode, voxel_size=voxel_size, opts=opts,
        )

    if module == 'reloc':
        save_dir = str(Path(opts.get('reloc_save_dir') or (state_root() / 'reloc')).resolve())
        cmd = ['rosrun', 'drone_relocalization', 'relocalize', '--map', map_dir, '--config', reloc_cfg, '--save', save_dir]
        return [dict(name='reloc', cmd=cmd, env=env, stop_sig=signal.SIGINT, stop_timeout=10.0)], dict(
            map_dir=map_dir, reloc_config=reloc_cfg, opts=opts,
        )

    if module == 'car_bridge':
        car_ep = _resolve_car_endpoint(opts.get('car'))
        cmd = [
            'roslaunch', 'car_bridge', 'car_bridge.launch',
            'drone_map:=%s' % map_dir,
            'frames:=%s' % frames,
            'car_rosbridge:=%s' % car_ep,
        ]
        return [dict(name='car_bridge', cmd=cmd, env=env, stop_sig=signal.SIGINT, stop_timeout=10.0)], dict(
            car_rosbridge=car_ep, map_dir=map_dir, frames=frames, opts=opts,
        )

    if module == 'recorder':
        bag_dir = str(Path(opts.get('bag_dir') or (Path.home() / 'test_data/bags')).expanduser().resolve())
        bag_prefix = opts.get('bag_prefix') or 'tether_test2'
        rec_env = dict(env, RC_BAG_DIR=bag_dir, RC_BAG_PREFIX=bag_prefix)
        procs = [dict(
            name='rc_bag_recorder',
            cmd=[str(SCRIPTS / 'rc_record/start_rc_record.sh')],
            env=rec_env,
            stop_sig=signal.SIGINT,
            stop_timeout=20.0,
        )]
        if not opts.get('no_car_bag', False):
            car_ep = _resolve_car_endpoint(opts.get('car'))
            procs.append(dict(
                name='car_bag_recorder',
                cmd=[
                    sys.executable, '-uB', str(NT_DIR / 'car_bag_recorder.py'), 'watch',
                    '--car', car_ep,
                    '--dynamic-session',
                    '--bag-dir', bag_dir,
                    '--prefix', bag_prefix,
                    '--state-dir', str(state_root() / 'car_bag_state'),
                ],
                env=env,
                stop_sig=signal.SIGINT,
                stop_timeout=35.0,
            ))
        return procs, dict(bag_dir=bag_dir, bag_prefix=bag_prefix, car_bag=not opts.get('no_car_bag', False), opts=opts)

    if module == 'winch':
        anchor = opts.get('winch_anchor') or 'car'
        if anchor not in ('car', 'fixed'):
            raise ValueError('winch_anchor 只能是 car 或 fixed（收到：%s）' % anchor)
        mock_winch = bool(opts.get('mock_winch', False))
        winch_debug = bool(opts.get('winch_debug', False))
        auto_enable = _winch_auto_enable(opts)
        high_duty = opts.get('winch_high_duty')
        if high_duty is not None:
            high_duty = int(high_duty)
            if anchor != 'fixed':
                raise ValueError('--winch-high-duty 仅适用于固定锚点（anchor=fixed）')
            if not 1 <= high_duty <= 500:
                raise ValueError('--winch-high-duty 必须在 1..500 之间')
        winch_env = dict(env)
        cmd = ['roslaunch', 'tether_winch_control', 'tether_winch.launch', 'anchor_mode:=%s' % anchor]
        if winch_debug:
            cmd.append('passive_only:=true')
        if not auto_enable:
            cmd.append('auto_enable:=false')
        if high_duty is not None:
            cmd.append('high_duty:=%d' % high_duty)
        host = port = None
        if mock_winch:
            cmd.append('simulation_values:=true')
        else:
            host, port = _resolve_winch_host_port(opts.get('winch_host'), opts.get('winch_port'), anchor=anchor)
            if anchor == 'fixed':
                winch_env['ORANGE_FIXED_WINCH_HOST'] = host
                winch_env['ORANGE_FIXED_WINCH_PORT'] = str(port)
            else:
                winch_env['WINCH_HOST'] = host
                winch_env['WINCH_PORT'] = str(port)
        return [dict(name='winch', cmd=cmd, env=winch_env, stop_sig=signal.SIGINT, stop_timeout=15.0)], dict(
            anchor_mode=anchor, mock=mock_winch, debug_mode=winch_debug, auto_enable=auto_enable,
            passive_only=winch_debug,
            high_duty=high_duty, host=host, port=port, opts=opts,
        )

    if module == 'car_motion':
        car_ep = _resolve_car_endpoint(opts.get('car'))
        hb_timeout = str(opts.get('car_hb_timeout') or LIMITS['car']['heartbeat_timeout_s'])
        cmd = [
            'roslaunch', 'car_motion', 'car_motion.launch',
            'car_rosbridge:=%s' % car_ep,
            'frames:=%s' % frames,
            'heartbeat_timeout_s:=%s' % hb_timeout,
        ]
        return [dict(name='car_motion', cmd=cmd, env=env, stop_sig=signal.SIGINT, stop_timeout=10.0)], dict(
            car_rosbridge=car_ep, frames=frames, opts=opts,
        )

    if module == 'drone_gateway':
        doc, _ = _prepare_nav_config(nav_cfg, map_dir, preview)
        resolved_cfg = state_root() / 'navigation.base.yaml'
        planner_motion = opts.get('allow_planner_motion', True)
        enable_output = 'false' if preview else 'true'
        cmd = [
            'roslaunch', 'drone_navigation', 'gateway_stack.launch',
            'config:=%s' % resolved_cfg,
            'enable_output:=%s' % enable_output,
            'require_planner:=false',
            'allow_planner_motion:=%s' % ('true' if planner_motion else 'false'),
            'allow_short_goals:=true',
        ]
        return [dict(name='drone_gateway', cmd=cmd, env=env, stop_sig=signal.SIGINT, stop_timeout=15.0,
                     nav_yaml=(resolved_cfg, doc))], dict(
            enable_output=(not preview), config=str(resolved_cfg), nav_config=nav_cfg, map_dir=map_dir, opts=opts,
            allow_planner_motion=planner_motion,
        )

    if module == 'ego_planner':
        _, cfg = _prepare_nav_config(nav_cfg, map_dir, preview)
        if opts.get('live_grid_only'):
            if opts.get('prior_grid') or opts.get('prior_sha'):
                raise ValueError('--live-grid-only 不能与 --prior-grid/--prior-sha 同用')
            prior_grid, prior_sha = '', ''
        else:
            from drone_mapping.prior_grid import verify
            prior_grid = Path(opts.get('prior_grid') or Path(map_dir) / 'prior_grid.bin').expanduser().resolve()
            if not prior_grid.is_file():
                raise ValueError('缺少先验栅格 %s；仅实时栅格须显式指定 --live-grid-only' % prior_grid)
            prior_sha = verify(Path(map_dir), prior_grid)
            if opts.get('prior_sha') and opts['prior_sha'] != prior_sha:
                raise ValueError('先验栅格的地图 SHA-256 与 --prior-sha 不符')
            prior_grid = str(prior_grid)
        cmd = [
            'roslaunch', 'drone_navigation', 'planner_stack.launch',
            'max_vel:=%s' % cfg.get('max_vel', 0.5),
            'max_acc:=%s' % cfg.get('max_acc', 0.5),
            'max_vel_z:=%s' % cfg.get('max_vel_z', -1),
            'max_acc_z:=%s' % cfg.get('max_acc_z', -1),
            'prior_grid_file:=%s' % (prior_grid or ''),
            'prior_map_sha256:=%s' % (prior_sha or ''),
        ]
        return [dict(name='ego_planner', cmd=cmd, env=env, stop_sig=signal.SIGINT, stop_timeout=15.0)], dict(
            map_dir=map_dir, nav_config=nav_cfg, prior_grid=prior_grid, prior_sha=prior_sha, opts=opts,
        )

    if module == 'camera_scan':
        cmd = ['roslaunch', str(ROOT / 'tools/uav/tether_scan_camera.launch')]
        return [dict(name='camera_scan', cmd=cmd, env=env, stop_sig=signal.SIGINT, stop_timeout=25.0)], dict(
            layout='qr_top_tag_bottom', pose_topic='/tether_test4/target_tag_pose', opts=opts,
        )

    raise ValueError('未知模块：%s' % module)


def spawn_module(module, opts, reuse=True):
    # Resolving specs is read-only with respect to running modules. In particular,
    # don't overwrite the live gateway YAML while deciding whether it can be reused.
    specs, meta = build_module_specs(module, opts)
    if reuse and module_running(module):
        rec = load_module_record(module)
        actual = rec.get('meta', {})
        for key, wanted in meta.items():
            if key != 'opts' and (key not in actual or actual[key] != wanted):
                hint = ''
                if actual.get('debug_mode') is True or actual.get('send_to_mavros') is False or actual.get('enable_output') is False:
                    hint = '；当前为调试态，请先执行 stack_ctl.py down %s 后再切换' % module
                raise RuntimeError('%s 配置冲突：%s（运行中 %r，请求 %r）%s；请在地面确认后切换'
                                   % (module, key, actual.get(key), wanted, hint))
        print('[REUSE] %s 已在运行（pid=%s）' % (module, [p['pid'] for p in rec['procs']]), flush=True)
        return rec
    # A dead launch parent can leave live, independently sessioned ROS nodes.
    if load_module_record(module) is not None or tagged_pids(module):
        if not stop_module(module):
            raise RuntimeError('无法安全清理 %s 残留进程，已取消启动' % module)

    started = []
    for spec in specs:
        if 'nav_yaml' in spec:
            path, doc = spec['nav_yaml']
            path.write_text(yaml.safe_dump(doc, allow_unicode=True), encoding='utf-8')
        log_path = log_root() / ('%s_%s.log' % (module, spec['name']))
        proc_env = dict(spec['env'], ORANGE_STACK_UNIT=unit_tag(module))
        log_file = open(log_path, 'a', encoding='utf-8')
        try:
            proc = subprocess.Popen(
                spec['cmd'],
                stdin=subprocess.DEVNULL,
                stdout=log_file,
                stderr=subprocess.STDOUT,
                env=proc_env,
                start_new_session=True,
                close_fds=True,
            )
        finally:
            log_file.close()
        st = proc_starttime(proc.pid)
        started.append(dict(
            name=spec['name'],
            pid=proc.pid,
            pgid=proc.pid,
            starttime=st,
            cmd=spec['cmd'],
            stop_sig=int(spec.get('stop_sig', signal.SIGINT)),
            stop_timeout=float(spec.get('stop_timeout', 15.0)),
            log_file=str(log_path),
        ))
    record = dict(module=module, started_at=time.time(), meta=meta, procs=started)
    save_module_record(module, record)
    print('[ UP  ] %s 已启动（pid=%s）' % (module, [p['pid'] for p in started]), flush=True)
    return record


def _terminate_proc_entry(entry):
    pid = int(entry['pid'])
    st = entry.get('starttime')
    if not proc_alive(pid, st):
        return True
    sig = signal.Signals(int(entry.get('stop_sig', int(signal.SIGINT))))
    timeout = float(entry.get('stop_timeout', 15.0))
    pgid = int(entry.get('pgid') or pid)
    try:
        os.killpg(pgid, sig)
    except ProcessLookupError:
        return True
    except OSError:
        try:
            os.kill(pid, sig)
        except ProcessLookupError:
            return True
    deadline = time.monotonic() + timeout
    next_resend = time.monotonic() + 5.0
    while time.monotonic() < deadline:
        if not proc_alive(pid, st):
            return True
        if time.monotonic() >= next_resend:
            try:
                os.killpg(pgid, sig)
            except OSError:
                pass
            next_resend = time.monotonic() + 5.0
        time.sleep(0.1)
    # Escalate to SIGTERM then SIGKILL on the process group.
    for esc, wait_s in ((signal.SIGTERM, 5.0), (signal.SIGKILL, 2.0)):
        if not proc_alive(pid, st):
            return True
        try:
            os.killpg(pgid, esc)
        except OSError:
            pass
        end = time.monotonic() + wait_s
        while time.monotonic() < end:
            if not proc_alive(pid, st):
                return True
            time.sleep(0.1)
    return not proc_alive(pid, st)


def _reap_tagged(module, sig=signal.SIGINT, timeout_s=8.0):
    pids = tagged_pids(module)
    if not pids:
        return True
    for pid in pids:
        try:
            os.kill(pid, sig)
        except OSError:
            pass
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        if not tagged_pids(module):
            return True
        time.sleep(0.1)
    for esc, wait_s in ((signal.SIGTERM, 3.0), (signal.SIGKILL, 2.0)):
        rem = tagged_pids(module)
        if not rem:
            return True
        for pid in rem:
            try:
                os.kill(pid, esc)
            except OSError:
                pass
        end = time.monotonic() + wait_s
        while time.monotonic() < end:
            if not tagged_pids(module):
                return True
            time.sleep(0.1)
    return not tagged_pids(module)


def stop_module(module, force=False, fcu_probe=None):
    rec = load_module_record(module)
    alive_tagged = tagged_pids(module)
    if rec is None and not alive_tagged:
        print('[DOWN ] %s 未运行' % module, flush=True)
        return True
    alive = record_alive_procs(rec) if rec else []
    if not alive and not alive_tagged:
        remove_module_record(module)
        print('[DOWN ] %s 已退出（已清理状态）' % module, flush=True)
        return True
    if not force:
        allowed, reason = check_stop_guard(module, (rec or {}).get('meta'), force=False, fcu_probe=fcu_probe)
        if not allowed:
            print('[BLOCK] 拒绝停止 %s：%s' % (module, reason), file=sys.stderr, flush=True)
            return False
    ok = True
    # Stop child processes in reverse order (e.g., car_bag_recorder before rc_bag_recorder).
    for entry in reversed((rec or {}).get('procs', [])):
        if not _terminate_proc_entry(entry):
            ok = False
            print('[WARN ] %s 子进程 %s (pid=%s) 未在超时内退出' % (module, entry['name'], entry['pid']),
                  file=sys.stderr, flush=True)
    # Reap any roslaunch-spawned child nodes in separate sessions carrying ORANGE_STACK_UNIT.
    if not _reap_tagged(module):
        ok = False
        print('[WARN ] %s 仍有带标记的子进程未退出：%s' % (module, tagged_pids(module)),
              file=sys.stderr, flush=True)
    if ok:
        remove_module_record(module)
        print('[DOWN ] %s 已停止' % module, flush=True)
    return ok


def wait_module_ready(module, timeout_s=30.0):
    """Wait until a module's primary ROS topics/services are available."""
    import rospy
    from nav_msgs.msg import Odometry
    from geometry_msgs.msg import PoseStamped
    from std_msgs.msg import String
    if not rospy.core.is_initialized():
        rospy.init_node('orange_stack_ctl', anonymous=True, disable_signals=True)
    deadline = time.monotonic() + timeout_s

    def _check_alive():
        rec = load_module_record(module)
        if rec is not None and not module_running(module):
            raise RuntimeError('模块 %s 在就绪前已退出' % module)

    if module == 'camera_scan':
        import rosservice
        if str(ROOT) not in sys.path:
            sys.path.insert(0, str(ROOT))
        from tools.uav.camera_scan_health import CameraScanTelemetry, SERVICES

        telemetry = CameraScanTelemetry()
        missing = set(SERVICES)
        try:
            while time.monotonic() < deadline:
                _check_alive()
                state = telemetry.snapshot()
                try:
                    online = set(rosservice.get_service_list())
                except rosservice.ROSServiceIOException:
                    online = set()
                missing = set(SERVICES) - online
                if state['ok'] and not missing:
                    return True
                time.sleep(.10)
            detail = telemetry.snapshot()['detail']
            raise TimeoutError('等待 camera_scan 超时：%s；缺失服务 %s' %
                               (detail, ', '.join(sorted(missing)) or '无'))
        finally:
            telemetry.close()

    if module == 'fusion':
        got = []
        sub = rospy.Subscriber('/fastlio/odom_world', Odometry, lambda m: got.append(m), queue_size=1)
        try:
            while time.monotonic() < deadline and not got:
                _check_alive()
                time.sleep(0.1)
        finally:
            sub.unregister()
        if not got:
            raise TimeoutError('等待 fusion /fastlio/odom_world 超时')
        return True

    if module == 'reloc':
        got = {'status': None, 'pose': None}
        s1 = rospy.Subscriber('/drone_reloc/status', String, lambda m: got.__setitem__('status', m.data), queue_size=1)
        s2 = rospy.Subscriber('/drone_reloc/pose', PoseStamped, lambda m: got.__setitem__('pose', m), queue_size=1)
        try:
            while time.monotonic() < deadline:
                _check_alive()
                if got['status'] and got['pose'] is not None:
                    try:
                        st = json.loads(got['status'])
                        if st.get('valid') is True and st.get('state') == 'LOCALIZED':
                            return True
                    except ValueError:
                        pass
                time.sleep(0.1)
        finally:
            s1.unregister()
            s2.unregister()
        raise TimeoutError('等待 reloc LOCALIZED 超时')

    if module == 'car_bridge':
        got = []
        sub = rospy.Subscriber('/car/status', String, lambda m: got.append(m.data), queue_size=1)
        try:
            while time.monotonic() < deadline and not got:
                _check_alive()
                time.sleep(0.1)
        finally:
            sub.unregister()
        if not got:
            raise TimeoutError('等待 car_bridge /car/status 超时')
        return True

    if module == 'recorder':
        while time.monotonic() < deadline:
            _check_alive()
            try:
                rospy.wait_for_service('/recorder/set_session', timeout=0.5)
                return True
            except rospy.ROSException:
                time.sleep(0.1)
        raise TimeoutError('等待 recorder /recorder/set_session 超时')

    if module == 'winch':
        while time.monotonic() < deadline:
            _check_alive()
            try:
                rospy.wait_for_service('/tether_winch_control/prewind', timeout=0.5)
                return True
            except rospy.ROSException:
                time.sleep(0.1)
        raise TimeoutError('等待 winch /tether_winch_control/prewind 超时')

    if module == 'car_motion':
        while time.monotonic() < deadline:
            _check_alive()
            try:
                rospy.wait_for_service('/car_motion/plan_check', timeout=0.5)
                rospy.wait_for_service('/car_motion/stop', timeout=0.5)
                return True
            except rospy.ROSException:
                time.sleep(0.1)
        raise TimeoutError('等待 car_motion 服务超时')

    if module == 'drone_gateway':
        got = {'in': None, 'gw': None}
        s1 = rospy.Subscriber('/drone_nav/input_status', String, lambda m: got.__setitem__('in', m.data), queue_size=1)
        s2 = rospy.Subscriber('/drone_nav/gateway_status', String, lambda m: got.__setitem__('gw', m.data), queue_size=1)
        try:
            while time.monotonic() < deadline:
                _check_alive()
                try:
                    rospy.wait_for_service('/drone_nav/configure_run', timeout=0.2)
                    srv_ok = True
                except rospy.ROSException:
                    srv_ok = False
                if srv_ok and got['gw']:
                    return True
                time.sleep(0.1)
        finally:
            s1.unregister()
            s2.unregister()
        raise TimeoutError('等待 drone_gateway /drone_nav/configure_run 与状态超时')

    if module == 'ego_planner':
        import rosnode
        from std_msgs.msg import Bool
        meta = (load_module_record(module) or {}).get('meta', {})
        need_prior = meta.get('opts', {}).get('live_grid_only') is not True
        while time.monotonic() < deadline:
            _check_alive()
            try:
                if (rosnode.rosnode_ping('/drone_0_ego_planner_node', max_count=1, verbose=False)
                        and rosnode.rosnode_ping('/waypoint_manager', max_count=1, verbose=False)
                        and rosnode.rosnode_ping('/trajectory_executor', max_count=1, verbose=False)):
                    rospy.wait_for_service('/drone_nav/check_trajectory', timeout=0.5)
                    topics = dict(rospy.get_published_topics())
                    if '/drone_nav/execute_route/status' in topics:
                        if not need_prior or rospy.wait_for_message(
                                '/drone_nav/prior_grid_ready', Bool, timeout=0.5).data:
                            return True
            except Exception:
                pass
            time.sleep(0.15)
        raise TimeoutError('等待 ego_planner 规划与执行服务%s超时' % ('及 prior_grid_ready' if need_prior else ''))

    raise ValueError('未知模块：%s' % module)


def expand_targets(targets, skip=()):
    skip_set = set(skip or ())
    ordered = []
    for t in targets:
        if t in PROFILES:
            for m in PROFILES[t]:
                if m not in skip_set and m not in ordered:
                    ordered.append(m)
        elif t in ALL_MODULES:
            if t not in skip_set and t not in ordered:
                ordered.append(t)
        else:
            raise ValueError('未知目标或配方：%s（可选配方：%s；可选模块：%s）'
                             % (t, ', '.join(PROFILES), ', '.join(ALL_MODULES)))
    return ordered


def collect_status():
    summary = {}
    for mod in ALL_MODULES:
        rec = load_module_record(mod)
        if not rec:
            summary[mod] = dict(running=False, pids=[], state='STOPPED')
            continue
        procs = rec.get('procs', [])
        alive = record_alive_procs(rec)
        running = bool(procs) and len(alive) == len(procs)
        summary[mod] = dict(
            running=running,
            pids=[p['pid'] for p in alive],
            expected_procs=len(procs),
            state='RUNNING' if running else ('DEGRADED' if alive else 'DEAD'),
            started_at=rec.get('started_at'),
            meta={k: v for k, v in rec.get('meta', {}).items() if k != 'opts'},
        )
    return summary


def resolve_profile_opts(targets, cli_opts):
    """Merge selected profile defaults with explicit CLI overrides (None means unset)."""
    profile_defaults = {}
    profile_source = {}
    for target in targets:
        spec = PROFILE_SPECS.get(target)
        if not spec:
            continue
        for key, val in spec.get('defaults', {}).items():
            if key in profile_defaults and profile_defaults[key] != val:
                if cli_opts.get(key) is None:
                    raise ValueError('组合配方冲突：%s 与 %s 对 %s 的默认值不一致（%r vs %r），请拆分启动或显式指定参数'
                                     % (profile_source[key], target, key, profile_defaults[key], val))
            else:
                profile_defaults[key] = val
                profile_source[key] = target

    resolved = dict(
        send_to_mavros=True,
        ev_mode='pose',
        voxel_size='0.20',
        winch_anchor='car',
        winch_debug=False,
        winch_auto_enable=None,
        winch_high_duty=None,
        no_car_bag=False,
        bag_prefix='tether_test2',
    )
    resolved.update(profile_defaults)
    for key, val in cli_opts.items():
        if val is not None:
            resolved[key] = val
    resolved['winch_auto_enable'] = _winch_auto_enable(resolved)
    return resolved


PNC_MODES = ('lower', 'laser', 'car_lower', 'car')
PNC_RECEIPT = Path.home() / '.cache' / 'orange' / 'test6-owner.json'


def pnc_operation(backend, mode):
    if backend == 'vendor' and mode is None:
        return 'vendor'
    if backend == 'orange' and mode in PNC_MODES:
        return mode
    raise ValueError('控制器或运行模式无效，请重新选择')


def run_pnc(operation):
    # A child keeps rospy initialization separate from stack_ctl's readiness probes.
    return subprocess.call([sys.executable, '-uB', str(NT_DIR / 'pnc_control.py'), operation])


def release_before_stop(modules):
    if 'car_motion' in modules and PNC_RECEIPT.exists():
        if run_pnc('release') or PNC_RECEIPT.exists():
            print('[BLOCK] OrangePNC 释放未确认，保留底座供复核', flush=True)
            return False
    return True


def cmd_up(args):
    skip = [s.strip() for s in (args.skip or '').split(',') if s.strip()]
    modules = expand_targets(args.targets, skip=skip)
    operation = None
    if args.pnc_backend or args.pnc_mode:
        if 'car_motion' not in modules or args.no_wait:
            raise ValueError('控制器准备需要启动并等待 M65 运动控制模块')
        operation = pnc_operation(args.pnc_backend, args.pnc_mode)
        if 'debug_car_winch' in args.targets and operation in ('lower', 'laser'):
            raise ValueError('小车调试底座仅允许空车模式')
    cli_opts = dict(
        map=args.map,
        frames=args.frames,
        reloc_config=args.reloc_config,
        nav_config=args.nav_config,
        car=args.car,
        bag_dir=args.bag_dir,
        bag_prefix=args.bag_prefix,
        ev_mode=args.ev_mode,
        voxel_size=args.voxel_size,
        preview=args.preview,
        mock_winch=args.mock_winch,
        no_car_bag=True if args.no_car_bag else (False if args.with_car_bag else None),
        send_to_mavros=False if args.no_mavros else None,
        winch_debug=True if args.winch_debug else None,
        winch_auto_enable=False if args.winch_no_auto_enable else None,
        winch_high_duty=args.winch_high_duty,
        live_grid_only=args.live_grid_only,
        allow_unsynced_clock=args.allow_unsynced_clock,
        winch_host=args.winch_host,
        winch_port=args.winch_port,
        winch_anchor=args.winch_anchor,
        prior_grid=args.prior_grid,
        prior_sha=args.prior_sha,
    )
    opts = resolve_profile_opts(args.targets, cli_opts)
    # The scan profile is shared. Preserve its camera checks and the recorder
    # lamp, but finish starting flight modules when optional recording is down.
    optional_recording = args.targets == ['tether_scan_base']
    for mod in modules:
        try:
            spawn_module(mod, opts, reuse=True)
        except (OSError, RuntimeError, subprocess.SubprocessError) as exc:
            if mod != 'recorder' or not optional_recording:
                raise
            from orange_gates.events import format_warning
            print(format_warning('1003', '录包模块启动失败，' + str(exc), source='O03'), flush=True)
            continue
        if not args.no_wait:
            # Stage ordering: wait for fusion odom before reloc, reloc before L2.
            if mod == 'fusion' and any(m in modules for m in ('reloc', 'winch', 'drone_gateway')):
                wait_module_ready('fusion', timeout_s=args.timeout)
            elif mod == 'reloc' and any(m in modules for m in ('winch', 'drone_gateway', 'ego_planner')):
                wait_module_ready('reloc', timeout_s=args.timeout)
    if not args.no_wait:
        for mod in modules:
            if mod == 'recorder' and optional_recording:
                continue
            wait_module_ready(mod, timeout_s=args.timeout)
    if operation:
        print('[READY] 底座模块已启动，正在准备所选控制器', flush=True)
        return run_pnc(operation)
    return 0


def cmd_down(args):
    skip = [s.strip() for s in (args.skip or '').split(',') if s.strip()]
    modules = list(reversed(expand_targets(args.targets, skip=skip)))
    # Reject the entire request before signalling even the first free-stop unit.
    if len(modules) > 1 and not args.force:
        fcu = None
        for mod in modules:
            if mod not in FCU_GUARDED_MODULES:
                continue
            rec = load_module_record(mod)
            if not (record_alive_procs(rec) or tagged_pids(mod)):
                continue
            if fcu is None:
                fcu = probe_fcu_state()
            allowed, reason = check_stop_guard(mod, (rec or {}).get('meta'), fcu_probe=lambda: fcu)
            if not allowed:
                print('[BLOCK] 整组未停止：%s' % reason, file=sys.stderr, flush=True)
                return 1
    if not release_before_stop(modules):
        return 1
    for mod in modules:
        # Recheck at the point of action: a slow shutdown can outlive preflight.
        if not stop_module(mod, force=args.force):
            return 1
    return 0


def cmd_restart(args):
    mod = args.module
    if mod not in ALL_MODULES:
        raise ValueError('restart 仅支持单个模块：%s' % ', '.join(ALL_MODULES))
    if not release_before_stop([mod]):
        return 1
    prev = load_module_record(mod)
    opts = dict(prev.get('meta', {}).get('opts', {})) if prev else {}
    if not stop_module(mod, force=args.force):
        return 1
    spawn_module(mod, opts, reuse=False)
    if not args.no_wait:
        wait_module_ready(mod, timeout_s=args.timeout)
    return 0


def _format_meta_brief(mod, meta):
    if not meta:
        return ''
    parts = []
    if mod == 'fusion':
        parts.append('send_to_mavros=%s' % meta.get('send_to_mavros'))
        parts.append('ev=%s' % meta.get('ev_mode'))
        parts.append('voxel=%s' % meta.get('voxel_size'))
    elif mod == 'winch':
        parts.append('anchor=%s' % meta.get('anchor_mode'))
        if meta.get('debug_mode'):
            parts.append('debug=True')
        if meta.get('mock'):
            parts.append('mock=True')
        if meta.get('auto_enable') is False:
            parts.append('auto_enable=False')
        if meta.get('high_duty') is not None:
            parts.append('high_duty=%s' % meta.get('high_duty'))
    elif mod == 'drone_gateway':
        parts.append('enable_output=%s' % meta.get('enable_output'))
    elif mod == 'recorder':
        parts.append('car_bag=%s' % meta.get('car_bag'))
        parts.append('prefix=%s' % meta.get('bag_prefix'))
    return ('  [' + ', '.join(parts) + ']') if parts else ''


def cmd_status(args):
    summary = collect_status()
    if args.json:
        print(json.dumps(summary, ensure_ascii=False, indent=2))
        return 0
    for mod in ALL_MODULES:
        info = summary[mod]
        brief = _format_meta_brief(mod, info.get('meta'))
        print('%-14s %-9s pids=%s%s' % (mod, info['state'], info['pids'], brief))
    return 0


def cmd_profiles(args):
    if args.json:
        print(json.dumps(PROFILE_SPECS, ensure_ascii=False, indent=2))
        return 0
    for name, spec in PROFILE_SPECS.items():
        print('%-20s %s' % (name, spec['description']))
        print('  modules : %s' % ', '.join(spec['modules']))
        defaults = ', '.join('%s=%s' % (k, v) for k, v in spec['defaults'].items())
        print('  defaults: %s' % defaults)
    return 0


def cmd_wait(args):
    modules = expand_targets(args.targets)
    for mod in modules:
        wait_module_ready(mod, timeout_s=args.timeout)
        print('[READY] %s' % mod, flush=True)
    return 0


def build_parser():
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest='cmd', required=True)

    p_up = sub.add_parser('up', help='启动指定配方或模块（已运行的模块自动热补齐复用）')
    p_up.add_argument('targets', nargs='+', help='配方名（如 tether_test2_base / tether_scan_base / tether_fixed_base）或模块名列表')
    p_up.add_argument('--skip', default='', help='逗号分隔的跳过模块列表')
    p_up.add_argument('--map', default=str(DEFAULT_MAP))
    p_up.add_argument('--frames', default=str(DEFAULT_MAP_FRAME))
    p_up.add_argument('--reloc-config', default=str(DEFAULT_RELOC_CONFIG))
    p_up.add_argument('--nav-config', default=str(DEFAULT_NAV_CONFIG))
    p_up.add_argument('--car', default=None)
    p_up.add_argument('--pnc-backend', choices=('orange', 'vendor'))
    p_up.add_argument('--pnc-mode', choices=PNC_MODES)
    p_up.add_argument('--bag-dir', default=None)
    p_up.add_argument('--bag-prefix', default=None)
    p_up.add_argument('--ev-mode', default=None)
    p_up.add_argument('--voxel-size', default=None)
    p_up.add_argument('--no-mavros', action='store_true', help='无飞控调试模式（fusion send_to_mavros=false）')
    p_up.add_argument('--winch-host', default=None)
    p_up.add_argument('--winch-port', type=int, default=None)
    p_up.add_argument('--winch-anchor', choices=('car', 'fixed'), default=None)
    p_up.add_argument('--winch-high-duty', type=int, default=None)
    p_up.add_argument('--winch-debug', action='store_true', help='被动调试：绞盘只允许零档，拒绝使能与预收')
    p_up.add_argument('--winch-no-auto-enable', action='store_true', help='显式向绞盘传入 auto_enable:=false')
    p_up.add_argument('--prior-grid', default=None)
    p_up.add_argument('--prior-sha', default='')
    p_up.add_argument('--preview', action='store_true')
    p_up.add_argument('--mock-winch', action='store_true')
    car_bag_group = p_up.add_mutually_exclusive_group()
    car_bag_group.add_argument('--no-car-bag', action='store_true')
    car_bag_group.add_argument('--with-car-bag', action='store_true')
    p_up.add_argument('--live-grid-only', action='store_true')
    p_up.add_argument('--allow-unsynced-clock', action='store_true')
    p_up.add_argument('--no-wait', action='store_true')
    p_up.add_argument('--timeout', type=float, default=60.0)

    p_down = sub.add_parser('down', help='按模块分级停止守卫逆序停止配方或模块')
    p_down.add_argument('targets', nargs='+', help='配方名或模块名列表')
    p_down.add_argument('--skip', default='')
    p_down.add_argument('--force', action='store_true', help='跳过安全守卫（仅调试/应急使用）')

    p_restart = sub.add_parser('restart', help='仅重启单个模块，不波及其他底座')
    p_restart.add_argument('module')
    p_restart.add_argument('--force', action='store_true')
    p_restart.add_argument('--no-wait', action='store_true')
    p_restart.add_argument('--timeout', type=float, default=45.0)

    p_status = sub.add_parser('status', help='查看 L1/L2 各受管模块状态')
    p_status.add_argument('--json', action='store_true')

    p_profiles = sub.add_parser('profiles', help='查看所有内置底座配方与默认配置')
    p_profiles.add_argument('--json', action='store_true')

    p_wait = sub.add_parser('wait', help='等待指定配方或模块达到健康就绪态')
    p_wait.add_argument('targets', nargs='+')
    p_wait.add_argument('--timeout', type=float, default=60.0)
    return parser


def main(argv=None):
    parser = build_parser()
    args = parser.parse_args(argv)
    try:
        if args.cmd == 'up':
            return cmd_up(args)
        if args.cmd == 'down':
            return cmd_down(args)
        if args.cmd == 'restart':
            return cmd_restart(args)
        if args.cmd == 'status':
            return cmd_status(args)
        if args.cmd == 'profiles':
            return cmd_profiles(args)
        if args.cmd == 'wait':
            return cmd_wait(args)
        return 2
    except Exception as exc:
        print('[FAIL] stack_ctl: %s' % exc, file=sys.stderr, flush=True)
        return 1


if __name__ == '__main__':
    raise SystemExit(main())
