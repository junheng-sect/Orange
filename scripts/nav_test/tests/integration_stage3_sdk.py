#!/usr/bin/env python3
"""Stage-3 isolated loopback acceptance suite on a dedicated ROS master (port 11463):
Runs 3 distinct composable L3 missions consecutively on ONE resident base stack (zero base restarts):
  1. Refactored tether_test2 (nav_tether_test2.py --attach-base)
  2. Composable continuous_follow (2 segments x 0.50 m) with a recorder session switch
  3. Composable inspection_shuttle (2 drone_map waypoints + 0.60 m car shuttle rendezvous)
Checks live base PIDs, CH6/M65 bag pairing, and the actual setpoint topic in each drone bag
from armed OFFBOARD entry to disarm. Unprepared ground intervals intentionally have no stream.
"""
import json
import os
from pathlib import Path
import subprocess
import sys
import threading
import time

import rosbag
import rospy
from std_msgs.msg import String

ROOT = Path(__file__).resolve().parents[3]
SCRIPTS = ROOT / 'scripts'
NT_DIR = SCRIPTS / 'nav_test'
TESTS_DIR = Path(__file__).resolve().parent
for _p in (SCRIPTS, NT_DIR, TESTS_DIR, ROOT / 'src/drivers/tether_winch_control/test'):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

import stack_ctl  # noqa: E402
from car_bag_recorder import CarBagWatcher  # noqa: E402
from integration_stage1_modular import (  # noqa: E402
    RealWsMockM65,
    SimWorld,
    WinchTcpServer,
    _MockCarBagBackend,
    auto_arm_when_waiting,
    run_mission_subprocess,
    wait_until,
    write_test_frames,
    write_test_nav_yaml,
)
from mission_sdk import (  # noqa: E402
    RecorderSession,
    WinchSkill,
    configure_gateway_run,
    verify_reloc_ready,
)
from vertical_profile import MAP  # noqa: E402
from drone_relocalization.cache import cache_key  # noqa: E402
from drone_relocalization.settings import load as load_reloc_config  # noqa: E402


def _launch_proc(cmd, log_path):
    fh = open(log_path, 'w', encoding='utf-8')
    proc = subprocess.Popen(cmd, stdout=fh, stderr=subprocess.STDOUT, start_new_session=True)
    return proc, fh


def _arm_and_record_when_waiting(world, log_path, stop_evt):
    """Simulate real pilot: flip CH6 to start recording once WAIT_ARM appears, then arm."""
    while not stop_evt.is_set():
        if log_path.is_file():
            txt = log_path.read_text(encoding='utf-8', errors='ignore')
            if '地面人工解锁' in txt:
                world.ch6_high = True
                time.sleep(0.5)
                with world.lock:
                    world.armed = True
                return
        time.sleep(0.05)


def _assert_paired_bag(out_dir, prefix):
    drone_bags = sorted(Path(out_dir).glob(prefix + '_*.bag'))
    car_bags = sorted(Path(out_dir).glob('car_m65_*.bag'))
    assert len(drone_bags) == len(car_bags) == 1, f'expected one bag pair: {drone_bags}, {car_bags}'
    d_seq = drone_bags[0].stem.rsplit('_', 1)[-1]
    c_seq = car_bags[0].stem.rsplit('_', 1)[-1]
    assert d_seq == c_seq, f'bag seq mismatch: {drone_bags[0].name} vs {car_bags[0].name}'
    return drone_bags[0].name, car_bags[0].name


def _check_flight_stream(bag_path):
    state, setpoint = '/mavros/state', '/mavros/setpoint_raw/local'
    start = end = None
    stamps = []
    with rosbag.Bag(str(bag_path)) as bag:
        for topic, msg, stamp in bag.read_messages(topics=[state, setpoint]):
            ts = stamp.to_sec()
            if topic == setpoint:
                stamps.append(ts)
            elif msg.armed and msg.mode == 'OFFBOARD':
                assert end is None, f'second OFFBOARD entry in {bag_path}'
                if start is None:
                    start = ts
            elif start is not None and end is None:
                assert not msg.armed, f'left OFFBOARD before disarm in {bag_path}'
                end = ts
    assert start is not None and end is not None, f'incomplete OFFBOARD window in {bag_path}'
    window = [start, *(t for t in stamps if start <= t <= end), end]
    count = len(window) - 2
    gap = max(b - a for a, b in zip(window, window[1:]))
    assert count >= 50 and gap < 0.10, f'{bag_path}: {count} setpoints, max gap {gap:.4f}s'
    return dict(samples=count, max_gap_s=gap)


def main():
    assert os.environ.get('ROS_MASTER_URI') == 'http://127.0.0.1:11463', os.environ.get('ROS_MASTER_URI')
    out_root = Path(sys.argv[1]).resolve()
    out_root.mkdir(parents=True, exist_ok=True)
    os.environ['ORANGE_STACK_STATE_DIR'] = str(out_root / 'stack_state')
    os.environ['ORANGE_WINCH_STATE_DIR'] = str(out_root / 'winch_authority')

    map_dir = out_root / 'maps' / MAP
    map_dir.mkdir(parents=True, exist_ok=True)
    (map_dir / 'meta.json').write_text('{}')
    (map_dir / 'map_world.pcd').write_bytes(b'synthetic map bytes for stage3 sdk acceptance')
    map_key = cache_key(
        (map_dir / 'meta.json').read_bytes(),
        str(map_dir / 'map_world.pcd'),
        load_reloc_config(str(stack_ctl.DEFAULT_RELOC_CONFIG)),
    )
    frames_path = out_root / 'frames.yaml'
    nav_yaml = out_root / 'nav.yaml'
    write_test_frames(frames_path)
    write_test_nav_yaml(nav_yaml, map_dir)

    rospy.init_node('stage3_sdk_acceptance', disable_signals=True)
    winch_srv = WinchTcpServer()
    m65 = RealWsMockM65()
    world = SimWorld(m65, map_dir, map_key=map_key)

    car_watcher = CarBagWatcher(
        m65.endpoint,
        bag_dir=out_root / 'run1_tether_test2',
        prefix='tether_test2',
        state_dir=out_root / 'car_bag_state',
        recorder_factory=lambda name: _MockCarBagBackend(name),
        log_fn=lambda msg: print('[car_bag] ' + msg, flush=True),
        dynamic_session=True,
    )
    sub_sess = rospy.Subscriber('/rc_record/session', String, lambda m: car_watcher.events.put(('session', m.data)), queue_size=20)
    sub_path = rospy.Subscriber('/rc_record/bag_path', String, lambda m: car_watcher.events.put(('path', m.data)), queue_size=50)
    sub_stat = rospy.Subscriber('/rc_record/status', String, lambda m: car_watcher.events.put(('status', m.data)), queue_size=50)
    watcher_stop = threading.Event()
    watcher_thread = threading.Thread(target=lambda: [car_watcher.drain() for _ in iter(lambda: watcher_stop.wait(0.05), True)], daemon=True)
    watcher_thread.start()

    base_modules = ['recorder', 'winch', 'car_motion', 'drone_gateway', 'ego_planner']
    base_opts = dict(
        map=str(map_dir),
        frames=str(frames_path),
        nav_config=str(nav_yaml),
        car=m65.endpoint,
        bag_dir=str(out_root / 'run1_tether_test2'),
        bag_prefix='tether_test2',
        winch_host='127.0.0.1',
        winch_port=winch_srv.port,
        winch_anchor='car',
        no_car_bag=True,
        live_grid_only=True,
        preview=False,
    )
    metrics = {}
    try:
        print('=== [0] Starting shared resident base stack once ===', flush=True)
        for mod in base_modules:
            stack_ctl.spawn_module(mod, base_opts, reuse=True)
        for mod in base_modules:
            stack_ctl.wait_module_ready(mod, timeout_s=30.0)
        wait_until(lambda: world.car_motion_status.get('stopped') is True, 8.0, 'car_motion stationary')
        wait_until(lambda: world.winch_status is not None and world.winch_status.mode == 'LOW', 10.0, 'winch auto LOW')
        wait_until(lambda: world.nav_input_status.get('state') == 'READY', 8.0, 'nav_inputs READY')
        wait_until(lambda: world.gateway_status.get('real_output') is True, 8.0, 'gateway real_output')
        initial_pids = {m: stack_ctl.load_module_record(m)['procs'][0]['pid'] for m in base_modules}

        # =====================================================================
        # [1] Refactored tether_test2 (composable FollowFlight)
        # =====================================================================
        print('=== [1] Run 1: refactored tether_test2 (--attach-base) ===', flush=True)
        r1 = out_root / 'run1_tether_test2'
        r1.mkdir(parents=True, exist_ok=True)
        verify_reloc_ready(str(map_dir), expected_key=map_key)
        RecorderSession(str(r1), 'tether_test2').activate()
        configure_gateway_run(0.70, 0.12, str(map_dir), vertical_test_guard=True, allow_short_goals=True)
        WinchSkill(anchor_mode='car', enabled=False, permit_topic=None, subscribe=False).prewind(
            duty=220, duration_sec=0.4, settle_sec=0.2, check_car_stopped=True,
        )
        world.ch6_high = True
        proc, fh, log1 = run_mission_subprocess(r1, frames_path, height=0.70, distance=0.60, land_vel=0.12)
        arm_stop = threading.Event()
        threading.Thread(target=auto_arm_when_waiting, args=(world, log1, arm_stop), daemon=True).start()
        try:
            rc = proc.wait(timeout=90.0)
        finally:
            arm_stop.set()
            fh.close()
        assert rc == 0, f'Run1 tether_test2 failed (rc={rc}):\n' + log1.read_text()
        world.ch6_high = False
        wait_until(lambda: len(list(r1.glob('car_m65_*.bag'))) == 1, 10.0, 'run1 paired bag')
        metrics['run1_bags'] = _assert_paired_bag(r1, 'tether_test2')
        f1 = json.loads(next(r1.glob('flight_*.json')).read_text())
        assert f1['end'] == 'SUCCEEDED', f1
        with world.lock:
            world.mode = 'POSCTL'
            world.armed = False

        # =====================================================================
        # [2] Composable continuous_follow (2 segments x 0.50 m) on SAME base
        #     Continues physically from Run 1's parked position (no teleport).
        # =====================================================================
        print('=== [2] Run 2: composable continuous_follow (2 x 0.50 m) ===', flush=True)
        r2 = out_root / 'run2_continuous_follow'
        r2.mkdir(parents=True, exist_ok=True)
        log2 = r2 / 'mission.log'
        cmd2 = [
            sys.executable, '-uB', str(NT_DIR / 'mission_sdk/examples/continuous_follow.py'),
            '--attach-base', '--map', str(map_dir), '--reloc-config', str(stack_ctl.DEFAULT_RELOC_CONFIG),
            '--frames', str(frames_path), '--out', str(r2),
            '--height', '0.75', '--step-distance', '0.50', '--steps', '2',
            '--hover', '0.5', '--delay', '1.0', '--land-vel', '0.15',
            '--skip-prewind',
        ]
        wait_until(lambda: world.car_motion_status.get('stopped') is True, 8.0, 'car stationary before run2')
        goals_before_r2 = m65.goal_count
        proc2, fh2 = _launch_proc(cmd2, log2)
        arm_stop2 = threading.Event()
        threading.Thread(target=_arm_and_record_when_waiting, args=(world, log2, arm_stop2), daemon=True).start()
        try:
            rc2 = proc2.wait(timeout=120.0)
        finally:
            arm_stop2.set()
            fh2.close()
        assert rc2 == 0, f'Run2 continuous_follow failed (rc={rc2}):\n' + log2.read_text()
        world.ch6_high = False
        wait_until(lambda: len(list(r2.glob('car_m65_*.bag'))) == 1, 10.0, 'run2 paired bag')
        metrics['run2_bags'] = _assert_paired_bag(r2, 'continuous_follow')
        f2 = json.loads(next(r2.glob('flight_*.json')).read_text())
        assert f2['end'] == 'SUCCEEDED', f2
        assert len(f2['follow_segments']) == 2, f2
        assert m65.goal_count - goals_before_r2 == 2, (m65.goal_count, goals_before_r2)
        with world.lock:
            world.mode = 'POSCTL'
            world.armed = False

        # =====================================================================
        # [3] Composable inspection_shuttle (2 waypoints + 0.60 m shuttle)
        #     Continues physically from Run 2's parked position (~x=1.60 m).
        # =====================================================================
        print('=== [3] Run 3: composable inspection_shuttle (2 wps + 0.60 m shuttle) ===', flush=True)
        r3 = out_root / 'run3_inspection_shuttle'
        r3.mkdir(parents=True, exist_ok=True)
        wait_until(lambda: world.car_motion_status.get('stopped') is True, 8.0, 'car stationary before run3')
        with m65.lock:
            x3, y3 = float(m65.x), float(m65.y)
        wp1 = f'{x3 + 0.35:.2f},{y3 + 0.35:.2f},0.70,0'
        wp2 = f'{x3 + 0.65:.2f},{y3 - 0.25:.2f},0.70,0'
        log3 = r3 / 'mission.log'
        cmd3 = [
            sys.executable, '-uB', str(NT_DIR / 'mission_sdk/examples/inspection_shuttle.py'),
            '--attach-base', '--map', str(map_dir), '--reloc-config', str(stack_ctl.DEFAULT_RELOC_CONFIG),
            '--frames', str(frames_path), '--out', str(r3),
            '--waypoint', wp1, '--waypoint', wp2,
            '--height', '0.70', '--shuttle-distance', '0.60',
            '--waypoint-hold', '0.3', '--hover', '0.5', '--delay', '1.0', '--land-vel', '0.14',
            '--skip-prewind',
        ]
        goals_before_r3 = m65.goal_count
        proc3, fh3 = _launch_proc(cmd3, log3)
        arm_stop3 = threading.Event()
        threading.Thread(target=_arm_and_record_when_waiting, args=(world, log3, arm_stop3), daemon=True).start()
        try:
            rc3 = proc3.wait(timeout=120.0)
        finally:
            arm_stop3.set()
            fh3.close()
        assert rc3 == 0, f'Run3 inspection_shuttle failed (rc={rc3}):\n' + log3.read_text()
        world.ch6_high = False
        wait_until(lambda: len(list(r3.glob('car_m65_*.bag'))) == 1, 10.0, 'run3 paired bag')
        metrics['run3_bags'] = _assert_paired_bag(r3, 'inspection_shuttle')
        f3 = json.loads(next(r3.glob('flight_*.json')).read_text())
        assert f3['end'] == 'SUCCEEDED', f3
        assert len(f3['inspection_samples']) == 2, f3
        assert m65.goal_count - goals_before_r3 == 1, (m65.goal_count, goals_before_r3)

        metrics['offboard_setpoints'] = {
            key: _check_flight_stream(path / metrics[key][0])
            for key, path in [('run1_bags', r1), ('run2_bags', r2), ('run3_bags', r3)]
        }
        # Verify ZERO base module restarts across all 3 distinct composable missions
        assert all(stack_ctl.module_running(m) for m in base_modules), 'a resident base process exited'
        final_pids = {m: stack_ctl.load_module_record(m)['procs'][0]['pid'] for m in base_modules}
        assert final_pids == initial_pids, f'Base PIDs changed: {initial_pids} -> {final_pids}'
        metrics['base_pids'] = final_pids
        (out_root / 'stage3_metrics.json').write_text(json.dumps(metrics, indent=2, ensure_ascii=False))
        print('PASS STAGE-3 SDK ACCEPTANCE:', json.dumps(metrics, ensure_ascii=False), flush=True)
    finally:
        watcher_stop.set()
        watcher_thread.join(timeout=1.0)
        sub_sess.unregister()
        sub_path.unregister()
        sub_stat.unregister()
        for mod in reversed(base_modules):
            try:
                stack_ctl.stop_module(mod, force=True, timeout_s=5.0)
            except Exception:
                pass
        world.close()
        m65.close()
        winch_srv.close()


if __name__ == '__main__':
    main()
