#!/usr/bin/env python3
"""Stage-4 isolated loopback acceptance suite on a dedicated ROS master (port 11464):
Verifies the full web dual-pane backend stack end-to-end on real ROS Noetic nodes:
  1. Monitor.snapshot()['stackHealth'] + board_stack.merge_module_lamps() live green lamps.
  2. board_tasks.verify_idle(attach_base=True) unblocks CONFLICT_NODES while legacy stays guarded.
  3. board_tasks.supervise() dispatches 2 consecutive attach-base trips with different parameters
     (tether_test2 -> continuous_follow) on ONE resident base without restarting base modules,
     verifying all 4 closure checks (configureRun, prewind, carStop, recording pairing) + recent.json.
  4. board_stack single-module restart of ego_planner refreshes only ego_planner PID.
  5. board_stack down is blocked by FCU guard while armed/OFFBOARD and succeeds once disarmed on ground.
"""
import json
import os
from pathlib import Path
import subprocess
import sys
import threading
import time
from unittest.mock import patch

import rospy
from std_msgs.msg import String

ROOT = Path(__file__).resolve().parents[3]
SCRIPTS = ROOT / 'scripts'
NT_DIR = SCRIPTS / 'nav_test'
TESTS_DIR = Path(__file__).resolve().parent
WM_DIR = ROOT / 'tools/warehouse_monitor'
for _p in (SCRIPTS, NT_DIR, TESTS_DIR, WM_DIR, ROOT / 'src/drivers/tether_winch_control/test'):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

import stack_ctl  # noqa: E402
import board_stack  # noqa: E402
import board_tasks  # noqa: E402
import monitor as wm_monitor  # noqa: E402
from task_dispatch import CONTINUOUS_FOLLOW, catalog, vertical_profile  # noqa: E402
from car_bag_recorder import CarBagWatcher  # noqa: E402
from integration_stage1_modular import (  # noqa: E402
    RealWsMockM65,
    SimWorld,
    WinchTcpServer,
    _MockCarBagBackend,
    wait_until,
    write_test_frames,
    write_test_nav_yaml,
)
from vertical_profile import MAP  # noqa: E402
from drone_relocalization.cache import cache_key  # noqa: E402
from drone_relocalization.settings import load as load_reloc_config  # noqa: E402


def _register_synthetic_unit(module, pid, meta):
    rec = dict(
        module=module,
        started_at=time.time(),
        meta=meta,
        procs=[dict(name=module, pid=pid, pgid=pid, starttime=stack_ctl.proc_starttime(pid),
                    cmd=['synthetic'], stop_sig=2, stop_timeout=5.0, log_file='')],
    )
    stack_ctl.save_module_record(module, rec)


def _auto_arm_on_wait_arm(world, rid, stop_evt):
    while not stop_evt.is_set():
        rec = board_tasks.get_record(rid)
        if rec and rec.get('state') == 'wait_arm':
            world.ch6_high = True
            time.sleep(0.5)
            with world.lock:
                world.armed = True
            return
        time.sleep(0.1)


def main():
    assert os.environ.get('ROS_MASTER_URI') == 'http://127.0.0.1:11464', os.environ.get('ROS_MASTER_URI')
    out_root = Path(sys.argv[1]).resolve()
    out_root.mkdir(parents=True, exist_ok=True)
    os.environ['ORANGE_STACK_STATE_DIR'] = str(out_root / 'stack_state')
    os.environ['ORANGE_WINCH_STATE_DIR'] = str(out_root / 'winch_authority')

    maps_root = out_root / 'maps'
    map_dir = maps_root / MAP
    map_dir.mkdir(parents=True, exist_ok=True)
    (map_dir / 'meta.json').write_text('{}')
    (map_dir / 'map_world.pcd').write_bytes(b'synthetic map bytes for stage4 web acceptance')
    info = (map_dir / 'map_world.pcd').stat()
    map_key = f'{MAP}-{info.st_mtime_ns}-{info.st_size}'
    import hashlib
    map_sha = hashlib.sha256((map_dir / 'map_world.pcd').read_bytes()).hexdigest()
    reloc_cache_key = cache_key(
        (map_dir / 'meta.json').read_bytes(),
        str(map_dir / 'map_world.pcd'),
        load_reloc_config(str(stack_ctl.DEFAULT_RELOC_CONFIG)),
    )
    frames_path = out_root / 'frames.yaml'
    nav_yaml = out_root / 'nav.yaml'
    write_test_frames(frames_path)
    write_test_nav_yaml(nav_yaml, map_dir)

    rospy.init_node('stage4_web_acceptance', disable_signals=True)
    winch_srv = WinchTcpServer()
    m65 = RealWsMockM65()
    world = SimWorld(m65, map_dir, map_key=reloc_cache_key)

    car_watcher = CarBagWatcher(
        m65.endpoint,
        bag_dir=out_root / 'init_bags',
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
    watcher_thread = threading.Thread(
        target=lambda: [car_watcher.drain() for _ in iter(lambda: watcher_stop.wait(0.05), True)], daemon=True
    )
    watcher_thread.start()

    real_base = ['recorder', 'winch', 'car_motion', 'drone_gateway', 'ego_planner']
    base_opts = dict(
        map=str(map_dir),
        frames=str(frames_path),
        nav_config=str(nav_yaml),
        car=m65.endpoint,
        bag_dir=str(out_root / 'init_bags'),
        bag_prefix='tether_test2',
        winch_host='127.0.0.1',
        winch_port=winch_srv.port,
        winch_anchor='car',
        no_car_bag=True,
        live_grid_only=True,
        preview=False,
    )
    mon = wm_monitor.Monitor(maps_root)
    mon.subscribe()
    metrics = {}
    try:
        print('=== [1] Starting managed base modules & verifying Monitor.stackHealth ===', flush=True)
        for mod in real_base:
            stack_ctl.spawn_module(mod, base_opts, reuse=True)
        for mod in real_base:
            stack_ctl.wait_module_ready(mod, timeout_s=30.0)
        # The fixture supplies the recorder's car-bag companion in-process above
        # instead of starting a second watcher against the same files.
        rec = stack_ctl.load_module_record('recorder')
        rec['meta']['car_bag'] = True
        stack_ctl.save_module_record('recorder', rec)
        # Register synthetic live records for fusion/reloc/car_bridge backed by SimWorld's live PID.
        _register_synthetic_unit('fusion', os.getpid(), dict(send_to_mavros=True, ev_mode='pose', voxel_size='0.20'))
        _register_synthetic_unit('reloc', os.getpid(), dict(map_dir=str(map_dir)))
        _register_synthetic_unit('car_bridge', os.getpid(), dict(car_rosbridge=m65.endpoint, map_dir=str(map_dir)))

        wait_until(lambda: world.car_motion_status.get('stopped') is True, 8.0, 'car_motion stationary')
        wait_until(lambda: world.winch_status is not None and world.winch_status.mode == 'LOW', 10.0, 'winch auto LOW')
        wait_until(lambda: world.nav_input_status.get('state') == 'READY', 8.0, 'nav_inputs READY')
        wait_until(lambda: world.gateway_status.get('real_output') is True, 8.0, 'gateway real_output')

        def _health_ready():
            snap = mon.snapshot({})
            sh = snap['stackHealth']
            return all(sh[m]['ok'] for m in stack_ctl.ALL_MODULES)

        wait_until(_health_ready, 10.0, 'monitor stackHealth ready')
        merged = board_stack.merge_module_lamps(board_stack.collect_modules(), mon.snapshot({})['stackHealth'])
        for mod in stack_ctl.ALL_MODULES:
            assert merged[mod]['lamp'] == 'ready', (mod, merged[mod])
        metrics['stack_lamps_ok'] = True

        # Prepare synthetic catalog pointing to our test map_dir
        cat = catalog(WM_DIR)
        cat['maps'][MAP] = dict(key=map_key, sha256=map_sha)
        board_tasks_state = out_root / 'board_tasks_state'
        board_stack_state = out_root / 'board_stack_state'
        nav_out_root = out_root / 'trips'

        def _script_cmd_for_test(task, damper_deg=None, vertical=None, attach_base=False, out_dir=None, follow=None, skip_prewind=False):
            cmd = orig_script_cmd(task, damper_deg, vertical, attach_base=attach_base, out_dir=out_dir, follow=follow, skip_prewind=skip_prewind)
            if attach_base and task['id'] == vertical_profile.TETHER_FOLLOW:
                cmd += ['--map', str(map_dir), '--frames', str(frames_path)]
            elif attach_base and task['id'] == CONTINUOUS_FOLLOW:
                idx_m = cmd.index('--map')
                cmd[idx_m + 1] = str(map_dir)
                idx_f = cmd.index('--frames')
                cmd[idx_f + 1] = str(frames_path)
                cmd += ['--delay', '1.0']
            return cmd

        orig_script_cmd = board_tasks.script_command
        initial_pids = {m: stack_ctl.load_module_record(m)['procs'][0]['pid'] for m in real_base}

        with patch.object(board_tasks, 'STATE', board_tasks_state), \
                patch.object(board_tasks, 'MAPS', maps_root), \
                patch.object(board_tasks, 'NAV_OUT_ROOT', nav_out_root), \
                patch.object(board_tasks, 'catalog', return_value=cat), \
                patch.object(board_tasks, 'script_command', side_effect=_script_cmd_for_test), \
                patch.object(board_tasks, 'session_exists', return_value=True), \
                patch.object(board_tasks, 'tmux') as tmux_t, \
                patch.object(board_stack, 'STATE', board_stack_state), \
                patch.object(rospy, 'init_node'):
            tmux_t.return_value.returncode = 1  # no nav/nav12 sessions

            print('=== [2] Verifying CONFLICT_NODES is bypassed for attach_base and guarded for legacy ===', flush=True)
            t2_task = next(t for t in cat['tasks'] if t['id'] == vertical_profile.TETHER_FOLLOW)
            board_tasks.verify_idle(attach_base=True, task=t2_task)
            legacy_blocked = False
            try:
                board_tasks.verify_idle(attach_base=False, task=t2_task)
            except ValueError as exc:
                legacy_blocked = '常驻底座正在运行' in str(exc)
            assert legacy_blocked, 'legacy verify_idle did not block while managed base runs'
            metrics['conflict_nodes_bypass_ok'] = True

            # === [3] Trip 1: tether_test2 via board_tasks.supervise() ===
            print('=== [3] Trip #1: tether_test2 (H=0.70, D=0.60, V=0.12) via board_tasks ===', flush=True)
            rid1 = 'a' * 32
            tmux_t.reset_mock()
            tmux_t.return_value.returncode = 0
            with patch.object(board_tasks, 'session_exists', side_effect=lambda: tmux_t.called):
                res1 = board_tasks.rpc('submit', dict(
                    id=rid1, taskId=vertical_profile.TETHER_FOLLOW, mapKey=map_key,
                    confirmAuto=True, attachBase=True, remaining=120, boot=board_tasks.BOOT,
                    vertical=dict(height=0.70, distance=0.60, land_vel=0.12),
                ))
            assert 'error' not in res1, res1
            tmux_t.return_value.returncode = 1
            arm_stop1 = threading.Event()
            threading.Thread(target=_auto_arm_on_wait_arm, args=(world, rid1, arm_stop1), daemon=True).start()
            try:
                board_tasks.supervise(rid1)
            finally:
                arm_stop1.set()
            world.ch6_high = False
            rec1 = board_tasks.get_record(rid1)
            assert rec1['state'] == 'done', rec1
            out1 = Path(rec1['outDir'])
            wait_until(lambda: len(list(out1.glob('car_m65_*.bag'))) == 1, 10.0, 'trip1 paired bag')
            snap1 = board_tasks.rpc('status', {'id': rid1})
            c1 = snap1['request']['checks']
            assert c1['configureRun']['state'] == 'ok', c1
            assert c1['prewind']['state'] == 'ok', c1
            assert c1['carStop']['state'] == 'ok', c1
            assert c1['recording']['state'] == 'ok' and c1['recording']['sha256Ok'], c1
            metrics['trip1_checks'] = c1
            with world.lock:
                world.mode = 'POSCTL'
                world.armed = False

            # === [4] Trip 2: continuous_follow with different parameters on SAME base ===
            print('=== [4] Trip #2: continuous_follow (H=0.80, step=0.50, steps=2, V=0.15) ===', flush=True)
            wait_until(lambda: world.car_motion_status.get('stopped') is True, 8.0, 'car stationary before trip2')
            rid2 = 'b' * 32
            tmux_t.reset_mock()
            tmux_t.return_value.returncode = 0
            with patch.object(board_tasks, 'session_exists', side_effect=lambda: tmux_t.called):
                res2 = board_tasks.rpc('submit', dict(
                    id=rid2, taskId=CONTINUOUS_FOLLOW, mapKey=map_key,
                    confirmAuto=True, attachBase=True, remaining=120, boot=board_tasks.BOOT,
                    follow=dict(height=0.80, step_distance=0.50, steps=2, hover=0.5, land_vel=0.15),
                ))
            assert 'error' not in res2, res2
            tmux_t.return_value.returncode = 1
            arm_stop2 = threading.Event()
            threading.Thread(target=_auto_arm_on_wait_arm, args=(world, rid2, arm_stop2), daemon=True).start()
            try:
                board_tasks.supervise(rid2)
            finally:
                arm_stop2.set()
            world.ch6_high = False
            rec2 = board_tasks.get_record(rid2)
            assert rec2['state'] == 'done', rec2
            out2 = Path(rec2['outDir'])
            wait_until(lambda: len(list(out2.glob('car_m65_*.bag'))) == 1, 10.0, 'trip2 paired bag')
            snap2 = board_tasks.rpc('status', {'id': rid2})
            assert len(snap2['recent']) == 2, snap2['recent']
            assert snap2['recent'][0]['checks']['recording']['paired'], snap2['recent'][0]
            assert snap2['recent'][1]['checks']['recording']['paired'], snap2['recent'][1]
            metrics['trip2_checks'] = snap2['request']['checks']
            cfg2 = metrics['trip2_checks']['configureRun']
            assert metrics['trip2_checks']['carStop']['allowLanding'] is True, metrics['trip2_checks']
            assert cfg2['state'] == 'ok' and cfg2['runSeq'] > c1['configureRun']['runSeq'], cfg2
            assert (cfg2['height'], cfg2['landVel']) == (0.80, 0.15), cfg2

            after_trips_pids = {m: stack_ctl.load_module_record(m)['procs'][0]['pid'] for m in real_base}
            assert after_trips_pids == initial_pids, (initial_pids, after_trips_pids)
            metrics['pids_zero_change_across_trips'] = True

            # === [5] Single-module restart of ego_planner via board_stack ===
            print('=== [5] Single-module restart of ego_planner via board_stack ===', flush=True)
            with patch.object(board_stack, 'tmux') as tmux_s, \
                    patch.object(board_stack, 'session_exists', side_effect=lambda: tmux_s.called):
                tmux_s.return_value.returncode = 0
                rst_snap = board_stack.rpc('restart', {'module': 'ego_planner', 'boot': board_stack.BOOT})
                assert 'error' not in rst_snap, rst_snap
                rc_rst = board_stack.run_job(rst_snap['job']['id'])
                assert rc_rst == 0, board_stack.load_job()
            after_rst_pids = {m: stack_ctl.load_module_record(m)['procs'][0]['pid'] for m in real_base}
            assert after_rst_pids['ego_planner'] != initial_pids['ego_planner'], 'ego_planner PID should change'
            for m in ('recorder', 'winch', 'car_motion', 'drone_gateway'):
                assert after_rst_pids[m] == initial_pids[m], f'{m} PID should not change on ego_planner restart'
            metrics['ego_planner_single_restart_ok'] = True

            # === [6] FCU stop guard blocks down while armed/OFFBOARD, allows once disarmed ===
            print('=== [6] Verifying board_stack down respects FCU stop guard (never --force) ===', flush=True)
            # Remove synthetic records pointing to our own PID before testing down
            for syn in ('fusion', 'reloc', 'car_bridge'):
                stack_ctl.remove_module_record(syn)
            with world.lock:
                world.armed = True
                world.mode = 'OFFBOARD'
                world.landed = 2
            time.sleep(0.3)
            with patch.object(board_stack, 'tmux') as tmux_s, \
                    patch.object(board_stack, 'session_exists', side_effect=lambda: tmux_s.called):
                tmux_s.return_value.returncode = 0
                blk_snap = board_stack.rpc('down', {'target': 'all', 'boot': board_stack.BOOT})
                assert 'error' not in blk_snap, blk_snap
                rc_blk = board_stack.run_job(blk_snap['job']['id'])
                assert rc_blk == 1, rc_blk
                blk_job = board_stack.load_job()
                assert blk_job['state'] == 'blocked', blk_job
                assert stack_ctl.module_running('drone_gateway'), 'drone_gateway must survive blocked down'
            metrics['fcu_guard_blocked_ok'] = True

            with world.lock:
                world.armed = False
                world.mode = 'POSCTL'
                world.landed = 1
            time.sleep(0.3)
            with patch.object(board_stack, 'tmux') as tmux_s, \
                    patch.object(board_stack, 'session_exists', side_effect=lambda: tmux_s.called):
                tmux_s.return_value.returncode = 0
                ok_snap = board_stack.rpc('down', {'target': 'all', 'boot': board_stack.BOOT})
                assert 'error' not in ok_snap, ok_snap
                rc_down = board_stack.run_job(ok_snap['job']['id'])
                assert rc_down == 0, board_stack.load_job()
            assert not any(stack_ctl.module_running(m) for m in real_base)
            metrics['clean_down_ok'] = True

        (out_root / 'stage4_metrics.json').write_text(json.dumps(metrics, indent=2, ensure_ascii=False))
        print('PASS STAGE-4 WEB STACK ACCEPTANCE:', json.dumps(metrics, ensure_ascii=False), flush=True)
    finally:
        watcher_stop.set()
        watcher_thread.join(timeout=1.0)
        sub_sess.unregister()
        sub_path.unregister()
        sub_stat.unregister()
        for syn in ('fusion', 'reloc', 'car_bridge'):
            stack_ctl.remove_module_record(syn)
        for mod in reversed(real_base):
            try:
                stack_ctl.stop_module(mod, force=True)
            except Exception:
                pass
        world.close()
        m65.close()
        winch_srv.close()


if __name__ == '__main__':
    main()
