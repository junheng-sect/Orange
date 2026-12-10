#!/usr/bin/env python3
"""Stage-2 isolated loopback end-to-end acceptance suite on a CLEAN ROS Master (NO EGO EVER STARTED):
  1. handfly_winch_base -> tether_fixed_base hot upgrade:
     - Starts recorder + winch(fixed, real TCP) via handfly_winch_base profile defaults,
       verifies serial prewind (check_car_stopped=False), then upgrades to tether_fixed_base
       reusing recorder + winch PIDs while adding real-output drone_gateway with ZERO EGO params.
  2. tether_fixed_base clean-master real-output gateway + 2 consecutive vertical runs:
     - Asserts /drone_0_ego_planner_node/grid_map/nav_radius & nav_half_height DO NOT EXIST.
     - Uses the public fixed attach shell on the second run (PIDs unchanged, CH6 bags separated).
     - Injects old inflation params and an unexpected planner_goal during OFFBOARD hover;
       the vertical-only gateway must reject it without interrupting the setpoint stream.
  3. debug_car_winch board-only power (no FCU) -> stop guard -> hot upgrade to tether_test2_base:
     - Starts car_bridge + car_motion + winch(debug_mode=True, auto_enable=False) with FCU offline;
     - Verifies winch stays DISABLED, direct upgrade to tether_test2_base is rejected on winch conflict,
       stop_module('winch') succeeds without FCU while FCU armed=True still blocks it,
       and upgrading after down winch reuses car_bridge + car_motion PIDs unchanged.
  4. debug_lidar no-FCU debug mode guard & flight conflict rejection.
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
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import String

ROOT = Path(__file__).resolve().parents[3]
SCRIPTS = ROOT / 'scripts'
NT_DIR = SCRIPTS / 'nav_test'
TESTS_DIR = Path(__file__).resolve().parent
for _p in (SCRIPTS, NT_DIR, TESTS_DIR, ROOT / 'src/drivers/tether_winch_control/test'):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

import stack_ctl  # noqa: E402
from integration_stage1_modular import (  # noqa: E402
    RealWsMockM65,
    SimWorld,
    WinchTcpServer,
    auto_arm_when_waiting,
    wait_until,
    write_test_frames,
    write_test_nav_yaml,
)
from tether_base_client import (  # noqa: E402
    configure_gateway_run,
    switch_recorder_session,
    trigger_winch_prewind,
    verify_reloc_ready,
)
from vertical_profile import MAP  # noqa: E402
from drone_relocalization.cache import cache_key  # noqa: E402
from drone_relocalization.settings import load as load_reloc_config  # noqa: E402


def run_fixed_mission_subprocess(out_dir, height, hover, delay, land_vel):
    log_path = Path(out_dir) / 'fixed_mission.log'
    cmd = [
        sys.executable, '-uB', str(NT_DIR / 'nav_indoor_takeoff_land.py'),
        '--attach-base',
        '--tether-fixed',
        '--height', str(height),
        '--hover', str(hover),
        '--delay', str(delay),
        '--land-vel', str(land_vel),
        '--out', str(out_dir),
    ]
    f = open(log_path, 'w', encoding='utf-8')
    proc = subprocess.Popen(cmd, stdout=f, stderr=subprocess.STDOUT, start_new_session=True)
    return proc, f, log_path


def main():
    assert os.environ.get('ROS_MASTER_URI') == 'http://127.0.0.1:11462', os.environ.get('ROS_MASTER_URI')
    out_root = Path(sys.argv[1]).resolve()
    out_root.mkdir(parents=True, exist_ok=True)
    os.environ['ORANGE_STACK_STATE_DIR'] = str(out_root / 'stack_state')
    os.environ['ORANGE_WINCH_STATE_DIR'] = str(out_root / 'winch_authority')

    map_dir = out_root / 'maps' / MAP
    map_dir.mkdir(parents=True, exist_ok=True)
    (map_dir / 'meta.json').write_text('{}')
    (map_dir / 'map_world.pcd').write_bytes(b'synthetic map bytes for stage2 fixed base')
    map_key = cache_key(
        (map_dir / 'meta.json').read_bytes(),
        str(map_dir / 'map_world.pcd'),
        load_reloc_config(str(stack_ctl.DEFAULT_RELOC_CONFIG)),
    )
    frames_path = out_root / 'frames.yaml'
    nav_yaml = out_root / 'nav.yaml'
    write_test_frames(frames_path)
    write_test_nav_yaml(nav_yaml, map_dir)

    rospy.init_node('stage2_acceptance_harness', disable_signals=True)

    # Confirm CLEAN ROS master: ZERO EGO inflation parameters exist anywhere.
    assert not rospy.has_param('/drone_0_ego_planner_node/grid_map/nav_radius'), 'Master is not clean!'
    assert not rospy.has_param('/drone_0_ego_planner_node/grid_map/nav_half_height'), 'Master is not clean!'

    winch_srv = WinchTcpServer()
    m65 = RealWsMockM65()
    world = SimWorld(m65, map_dir, map_key=map_key)
    rc_state = {'val': ''}
    sub_rc = rospy.Subscriber('/rc_record/status', String, lambda m: rc_state.__setitem__('val', m.data), queue_size=4)
    goal_pub = rospy.Publisher('/drone_nav/planner_goal', PoseStamped, queue_size=2)
    metrics = {}

    try:
        # =========================================================================
        # [1] handfly_winch_base -> serial prewind -> hot-upgrade tether_fixed_base
        # =========================================================================
        print('=== [1] handfly_winch_base -> tether_fixed_base hot upgrade (NO EGO) ===', flush=True)
        run1_dir = out_root / 'fixed_run1'
        run1_dir.mkdir(parents=True, exist_ok=True)

        hf_opts = stack_ctl.resolve_profile_opts(['handfly_winch_base'], dict(
            map=str(map_dir),
            frames=str(frames_path),
            nav_config=str(nav_yaml),
            bag_dir=str(run1_dir),
            winch_host='127.0.0.1',
            winch_port=winch_srv.port,
        ))
        assert hf_opts['winch_anchor'] == 'fixed' and hf_opts['no_car_bag'] is True
        for mod in ('recorder', 'winch'):
            stack_ctl.spawn_module(mod, hf_opts, reuse=True)
            stack_ctl.wait_module_ready(mod, timeout_s=25.0)
        wait_until(lambda: world.winch_status is not None and world.winch_status.mode == 'LOW', 10.0, 'fixed winch LOW')
        hf_pids = {m: stack_ctl.load_module_record(m)['procs'][0]['pid'] for m in ('recorder', 'winch')}

        # Handfly prewind (check_car_stopped=False) on resident fixed winch.
        pw_hf = trigger_winch_prewind(duty=220, duration_sec=0.5, settle_sec=0.2, check_car_stopped=False)
        assert pw_hf['writes_sent'] >= 2, pw_hf

        # Upgrade to tether_fixed_base: MUST hot-reuse recorder & winch and bring up real-output drone_gateway WITHOUT EGO!
        tf_opts = stack_ctl.resolve_profile_opts(['tether_fixed_base'], dict(
            map=str(map_dir),
            frames=str(frames_path),
            nav_config=str(nav_yaml),
            bag_dir=str(run1_dir),
            winch_host='127.0.0.1',
            winch_port=winch_srv.port,
            preview=False,
        ))
        for mod in ('recorder', 'winch', 'drone_gateway'):
            stack_ctl.spawn_module(mod, tf_opts, reuse=True)
            stack_ctl.wait_module_ready(mod, timeout_s=25.0)
        for mod in ('recorder', 'winch'):
            assert stack_ctl.load_module_record(mod)['procs'][0]['pid'] == hf_pids[mod], \
                'handfly -> tether_fixed unexpectedly restarted %s!' % mod
        wait_until(lambda: world.nav_input_status.get('state') == 'READY', 8.0, 'nav_inputs READY')
        wait_until(lambda: world.gateway_status.get('real_output') is True, 8.0, 'real_output gateway without EGO')
        # Re-assert NO EGO params exist on master!
        assert not rospy.has_param('/drone_0_ego_planner_node/grid_map/nav_radius')
        assert not rospy.has_param('/drone_0_ego_planner_node/grid_map/nav_half_height')

        fixed_pids = {m: stack_ctl.load_module_record(m)['procs'][0]['pid']
                      for m in ('recorder', 'winch', 'drone_gateway')}
        metrics['handfly_to_fixed_hot_upgrade'] = 'PASS (reused recorder/winch PIDs, real_output gateway up with zero EGO)'
        print('[PASS] handfly_to_fixed_hot_upgrade', flush=True)

        # =========================================================================
        # [2] tether_fixed_base: Two consecutive vertical runs + unplanned EGO goal guard
        # =========================================================================
        print('=== [2] tether_fixed_base Run 1 (0.55 m / 0.10 m/s) ===', flush=True)
        verify_reloc_ready(str(map_dir), expected_key=map_key, timeout_s=5.0)
        switch_recorder_session(str(run1_dir), 'tether_fixed', timeout_s=5.0)
        gw1 = configure_gateway_run(0.55, 0.10, str(map_dir), vertical_test_guard=True,
                                    allow_short_goals=False, reset_aborted=True)
        assert gw1['run_seq'] == 1
        trigger_winch_prewind(duty=220, duration_sec=0.5, settle_sec=0.2, check_car_stopped=False)
        wait_until(lambda: world.winch_status is not None and world.winch_status.mode == 'LOW', 8.0, 'winch LOW run1')

        world.ch6_high = True
        wait_until(lambda: 'state=REC' in rc_state['val'], 6.0, 'CH6 REC run1')
        proc1, f1, log1 = run_fixed_mission_subprocess(run1_dir, 0.55, 0.8, 1.0, 0.10)
        stop1 = threading.Event()
        arm1 = threading.Thread(target=auto_arm_when_waiting, args=(world, log1, stop1), daemon=True)
        arm1.start()
        rc1 = proc1.wait(timeout=90.0)
        stop1.set()
        f1.close()
        assert rc1 == 0, 'Fixed Run 1 failed (rc=%s):\n%s' % (rc1, log1.read_text(errors='ignore'))
        wait_until(lambda: not world.armed and world.mode == 'POSCTL', 6.0, 'Run 1 disarmed & POSCTL')
        world.ch6_high = False
        wait_until(lambda: 'state=IDLE' in rc_state['val'], 8.0, 'CH6 IDLE run1')

        fjson1 = sorted(run1_dir.glob('flight_*.json'))
        assert fjson1, 'No flight JSON for fixed Run 1'
        r1_data = json.loads(fjson1[-1].read_text())
        assert r1_data['end'] == 'SUCCEEDED', r1_data
        assert r1_data.get('planner_map_check_skipped') is True
        bags1 = sorted(run1_dir.glob('tether_fixed_*.bag'))
        assert len(bags1) == 1
        with rosbag.Bag(str(bags1[0]), 'r') as b:
            assert b.get_message_count() > 0

        print('=== [2b] tether_fixed_base Run 2 (0.80 m / 0.16 m/s) + accidental planner_goal guard ===', flush=True)
        run2_dir = out_root / 'fixed_run2'
        log2 = run2_dir / 'nav_test.log'
        cmd = [str(SCRIPTS / 'nav_test_indoor_takeoff_land.sh'), '--attach-base', '--map', str(map_dir),
               '--out', str(run2_dir), '--height', '0.80', '--hover', '2.0', '--delay', '1.0', '--land-vel', '0.16']
        proc2 = subprocess.Popen(cmd, start_new_session=True)
        wait_until(lambda: world.gateway_status.get('run_seq') == 2 or proc2.poll() is not None, 15., 'fixed attach configure')
        assert proc2.poll() is None and world.gateway_status['allow_planner_motion'] is False
        world.ch6_high = True
        wait_until(lambda: 'state=REC' in rc_state['val'], 6.0, 'CH6 REC run2')
        stop2 = threading.Event()
        arm2 = threading.Thread(target=auto_arm_when_waiting, args=(world, log2, stop2), daemon=True)
        arm2.start()

        # Wait until Run 2 enters HOVER (OFFBOARD airborne), then inject an unexpected /drone_nav/planner_goal!
        wait_until(lambda: world.mode == 'OFFBOARD' and world.gateway_status.get('takeoff') == 'DONE',
                   25.0, 'Run 2 hover reached')
        world.start_sp_monitor()
        # ROS parameters survive stopping EGO. Plausible old values must not authorize motion.
        rospy.set_param('/drone_0_ego_planner_node/grid_map/nav_radius', 0.5)
        rospy.set_param('/drone_0_ego_planner_node/grid_map/nav_half_height', 0.5)
        rejects = world.gateway_status['rejected_planner_goals']
        bad_goal = PoseStamped()
        bad_goal.header.stamp = rospy.Time.now()
        bad_goal.header.frame_id = 'drone_odom'
        bad_goal.header.seq = 1
        bad_goal.pose.position.x = 1.0
        bad_goal.pose.position.z = 0.8
        bad_goal.pose.orientation.w = 1.0
        goal_pub.publish(bad_goal)
        wait_until(lambda: world.gateway_status['rejected_planner_goals'] > rejects, 3.,
                   'fixed gateway rejected goal despite old inflation params')
        time.sleep(0.8)
        sp_gap, sp_n = world.stop_sp_monitor()
        assert sp_n >= 20 and sp_gap < 0.08, 'Setpoint interrupted on missing-EGO goal rejection: gap=%.4f n=%d' % (sp_gap, sp_n)

        rc2 = proc2.wait(timeout=90.0)
        stop2.set()
        assert rc2 == 0, 'Fixed Run 2 failed (rc=%s):\n%s' % (rc2, log2.read_text(errors='ignore'))
        wait_until(lambda: not world.armed and world.mode == 'POSCTL', 6.0, 'Run 2 disarmed & POSCTL')
        world.ch6_high = False
        wait_until(lambda: 'state=IDLE' in rc_state['val'], 8.0, 'CH6 IDLE run2')

        fjson2 = sorted(run2_dir.glob('flight_*.json'))
        r2_data = json.loads(fjson2[-1].read_text())
        assert r2_data['end'] == 'SUCCEEDED', r2_data
        assert r2_data['tether_fixed'] is True and '绞盘串行预收通过' in log2.read_text()
        bags2 = sorted(run2_dir.glob('test_indoor_takeoff_land_*.bag'))
        assert len(bags2) == 1
        for mod in ('recorder', 'winch', 'drone_gateway'):
            assert stack_ctl.load_module_record(mod)['procs'][0]['pid'] == fixed_pids[mod], \
                '%s PID changed across runs!' % mod

        metrics['tether_fixed_base_two_runs'] = (
            'PASS (run1=0.55m/0.10, run2=0.80m/0.16, no-EGO goal rejected cleanly, max_sp_gap=%.4fs, PIDs unchanged)'
            % sp_gap
        )
        print('[PASS] tether_fixed_base_two_runs: ' + metrics['tether_fixed_base_two_runs'], flush=True)

        # Cleanly stop fixed base units while disarmed on ground and shut down SimWorld
        # so Scenario 3 runs on a genuinely FCU-less, LIO-less, reloc-less master!
        for mod in ('drone_gateway', 'winch', 'recorder'):
            assert stack_ctl.stop_module(mod, force=False) is True
        world.close()

        # =========================================================================
        # [3] debug_car_winch (real FCU/LIO absent) -> stop guard -> hot upgrade
        # =========================================================================
        print('=== [3] debug_car_winch (real no-FCU/no-LIO master) + stop guard + hot upgrade ===', flush=True)
        obs = {'car_bridge': {}, 'car_motion': {}, 'winch': None}
        from tether_winch_control.msg import WinchStatus
        sub_cb = rospy.Subscriber('/car/status', String, lambda m: obs.__setitem__('car_bridge', json.loads(m.data)), queue_size=4)
        sub_cm = rospy.Subscriber('/car_motion/status', String, lambda m: obs.__setitem__('car_motion', json.loads(m.data)), queue_size=4)
        sub_w = rospy.Subscriber('/tether_winch_control/status', WinchStatus, lambda m: obs.__setitem__('winch', m), queue_size=4)
        armed_probe = lambda: dict(connected=True, armed=True, on_ground=False, mode='OFFBOARD', fresh=True, ext_present=True)
        no_fcu_probe = lambda: dict(connected=False, armed=False, on_ground=False, mode='', fresh=False, ext_present=False)

        try:
            dbg_car_opts = stack_ctl.resolve_profile_opts(['debug_car_winch'], dict(
                map=str(map_dir),
                frames=str(frames_path),
                car=m65.endpoint,
                winch_host='127.0.0.1',
                winch_port=winch_srv.port,
            ))
            assert dbg_car_opts['winch_debug'] is True and dbg_car_opts['winch_auto_enable'] is False
            for mod in ('car_bridge', 'car_motion', 'winch'):
                stack_ctl.spawn_module(mod, dbg_car_opts, reuse=True)
                stack_ctl.wait_module_ready(mod, timeout_s=25.0)
            wait_until(lambda: obs['car_bridge'].get('online') is True, 8.0, 'real car_bridge online')
            wait_until(lambda: obs['car_motion'].get('online') is True, 8.0, 'car_motion online')
            wait_until(lambda: obs['winch'] is not None and obs['winch'].mode == 'DISABLED', 6.0,
                       'debug winch stays DISABLED (auto_enable=False)')
            car_pids = {m: stack_ctl.load_module_record(m)['procs'][0]['pid'] for m in ('car_bridge', 'car_motion')}

            # Direct upgrade to tether_test2_base MUST reject debug winch config conflict.
            t2_opts = stack_ctl.resolve_profile_opts(['tether_test2_base'], dict(
                map=str(map_dir),
                frames=str(frames_path),
                car=m65.endpoint,
                winch_host='127.0.0.1',
                winch_port=winch_srv.port,
            ))
            conflict_caught = False
            try:
                stack_ctl.spawn_module('winch', t2_opts, reuse=True)
            except RuntimeError as exc:
                conflict_caught = 'stack_ctl.py down winch' in str(exc)
            assert conflict_caught, 'Expected debug->flight winch conflict!'

            # Armed FCU still blocks stopping debug winch; REAL no-FCU probe allows stopping debug winch!
            assert stack_ctl.stop_module('winch', force=False, fcu_probe=armed_probe) is False
            assert stack_ctl.stop_module('winch', force=False) is True

            # Hot-upgrade to tether_test2_base car + winch units: car_bridge & car_motion keep exact PIDs!
            for mod in ('car_bridge', 'car_motion', 'winch'):
                stack_ctl.spawn_module(mod, t2_opts, reuse=True)
                stack_ctl.wait_module_ready(mod, timeout_s=25.0)
            for mod in ('car_bridge', 'car_motion'):
                assert stack_ctl.load_module_record(mod)['procs'][0]['pid'] == car_pids[mod], \
                    'debug_car_winch -> tether_test2_base restarted %s!' % mod
            assert stack_ctl.load_module_record('winch')['meta']['debug_mode'] is False
            assert stack_ctl.load_module_record('winch')['meta']['auto_enable'] is True
        finally:
            sub_cb.unregister()
            sub_cm.unregister()
            sub_w.unregister()

        metrics['debug_car_winch_hot_upgrade'] = (
            'PASS (real car_bridge+car_motion+debug winch up without FCU/LIO, auto_enable=False, real no-FCU down winch ok, car PIDs reused)'
        )
        print('[PASS] debug_car_winch_hot_upgrade', flush=True)

        # =========================================================================
        # [4] debug_lidar no-FCU guard & flight conflict
        # =========================================================================
        print('=== [4] debug_lidar profile spec & stop guard verification ===', flush=True)
        dl_opts = stack_ctl.resolve_profile_opts(['debug_lidar'], dict(bag_dir=str(out_root / 'lidar_dbg')))
        f_specs, f_meta = stack_ctl.build_module_specs('fusion', dl_opts)
        r_specs, r_meta = stack_ctl.build_module_specs('recorder', dl_opts)
        assert '--no-mavros' in f_specs[0]['cmd'] and f_meta['send_to_mavros'] is False
        assert len(r_specs) == 1 and r_meta['car_bag'] is False
        assert stack_ctl.check_stop_guard('fusion', f_meta, fcu_probe=no_fcu_probe)[0] is True
        assert stack_ctl.check_stop_guard('fusion', f_meta, fcu_probe=armed_probe)[0] is False
        metrics['debug_lidar_profile'] = 'PASS (--no-mavros, no car_bag, no-FCU stop allowed, armed blocked)'
        print('[PASS] debug_lidar_profile', flush=True)

        print('\n================ STAGE 2 ACCEPTANCE SUMMARY ================', flush=True)
        for k, v in metrics.items():
            print('  %-32s : %s' % (k, v), flush=True)
        print('============================================================', flush=True)
        (out_root / 'stage2_metrics.json').write_text(json.dumps(metrics, ensure_ascii=False, indent=2))
        return 0
    finally:
        sub_rc.unregister()
        for mod in reversed(stack_ctl.ALL_MODULES):
            try:
                stack_ctl.stop_module(mod, force=True)
            except Exception:
                pass
        world.close()
        m65.close()
        winch_srv.close()


if __name__ == '__main__':
    raise SystemExit(main())
