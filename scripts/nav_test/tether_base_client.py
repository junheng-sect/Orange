#!/usr/bin/env python3
"""L3 base-attach CLI backed by mission_sdk (reloc check, RecorderSession, DroneSkill, WinchSkill, CarMotionClient)."""
import argparse
import json
import os
from pathlib import Path
import subprocess
import sys
import time

import rospy
from std_msgs.msg import String

_NT_DIR = str(Path(__file__).resolve().parent)
if _NT_DIR not in sys.path:
    sys.path.insert(0, _NT_DIR)

from mission_sdk import (  # noqa: E402
    CAR_STATUS_MAX_AGE,
    DEFAULT_HEARTBEAT_TIMEOUT_S,
    HEARTBEAT_PERIOD_S,
    RELOC_POSE_MAX_AGE,
    RELOC_STATUS_MAX_AGE,
    CarMotionClient,
    RecorderSession,
    WinchSkill,
    configure_gateway_run,
    switch_recorder_session,
    trigger_winch_prewind,
    verify_reloc_ready,
)
from mission_sdk.entry import trip_lock
from tether_m65 import TripError  # noqa: E402,F401  (re-exported for backward compatibility)


def cmd_prewind_only(args):
    rospy.init_node('tether_handfly_attach', anonymous=True, disable_signals=True)
    recorder = RecorderSession(
        args.out,
        args.prefix,
        timeout_s=args.timeout,
        enabled=bool(args.out and not args.no_recorder_session),
    )
    if recorder.enabled:
        out_dir = Path(args.out).expanduser().resolve()
        out_dir.mkdir(parents=True, exist_ok=True)
        rec_info = switch_recorder_session(str(out_dir), args.prefix, timeout_s=args.timeout)
        tag = '（活动包未封口，延后至下一新包生效）' if rec_info['deferred'] else '（立即生效）'
        print('[ OK ] 录包会话切换成功%s：%s / %s' % (tag, out_dir, args.prefix), flush=True)
    if not args.skip_prewind:
        pw_info = trigger_winch_prewind(
            duty=args.prewind_duty,
            duration_sec=args.prewind_duration,
            settle_sec=args.prewind_settle,
            check_car_stopped=bool(args.check_car_stopped),
            timeout_s=max(args.timeout, 15.0),
        )
        print('[ OK ] 绞盘串行预收通过：%s（writes=%d）' % (pw_info['message'], pw_info['writes_sent']), flush=True)
    if not args.watch:
        return 0

    from tether_winch_control.msg import WinchStatus
    last_winch = {'key': None}

    def _on_winch(msg):
        key = (msg.mode, bool(msg.enabled), msg.reason, msg.communication_error)
        if key != last_winch['key']:
            last_winch['key'] = key
            print('[%s] 绞盘状态：mode=%s enabled=%s duty=%s reason=%s'
                  % (time.strftime('%H:%M:%S'), msg.mode, msg.enabled, msg.target_duty,
                     msg.communication_error or msg.reason), flush=True)

    print('[ OK ] 已附着到常驻手飞绞盘底座；降落上锁后按 Ctrl+C 退出（不关闭底座）', flush=True)
    s1 = rospy.Subscriber('/tether_winch_control/status', WinchStatus, _on_winch, queue_size=5)
    recorder.watch(on_status=lambda text: print('[%s] 录包状态：%s' % (time.strftime('%H:%M:%S'), text), flush=True))
    try:
        while not rospy.is_shutdown():
            time.sleep(0.2)
    except KeyboardInterrupt:
        print('\n[ OK ] 退出手飞监视，常驻底座保持运行', flush=True)
    finally:
        s1.unregister()
        recorder.close()
    return 0


def cmd_prepare_run(args, *, allow_short_goals=True, default_check_car=True):
    rospy.init_node('tether_base_prepare_run', anonymous=True, disable_signals=True)
    from drone_relocalization.cache import cache_key
    from drone_relocalization.settings import load
    map_path = Path(args.map).expanduser().resolve()
    try:
        expected_key = cache_key((map_path / 'meta.json').read_bytes(),
                                 str(map_path / 'map_world.pcd'), load(args.reloc_config))
    except (OSError, ValueError) as exc:
        raise RuntimeError('无法计算本地地图指纹：%s' % exc) from exc
    if args.expected_map_key and args.expected_map_key != expected_key:
        raise ValueError('--expected-map-key 与本地地图指纹不符')

    reloc_info = verify_reloc_ready(args.map, expected_key=expected_key, timeout_s=args.timeout)
    print('[ OK ] 跨趟重定位三项核验通过（map=%s, status_age=%.2fs, pose_age=%.2fs）'
          % (reloc_info['map'], reloc_info['status_age_s'], reloc_info['pose_age_s']), flush=True)

    fixed = args.cmd in ('attach-fixed', 'prepare-fixed')
    status = json.loads(rospy.wait_for_message('/drone_nav/gateway_status', String, timeout=args.timeout).data)
    if status.get('allow_planner_motion') is not (not fixed):
        raise RuntimeError('网关的规划运动许可与本趟底座不匹配，拒绝开趟')

    if not args.no_recorder_session:
        try:
            rec_info = switch_recorder_session(args.out, args.prefix, timeout_s=args.timeout)
            tag = '（活动包未封口，延后至下一新包生效）' if rec_info['deferred'] else '（立即生效）'
            print('[ OK ] 录包会话切换成功%s：%s / %s' % (tag, args.out, args.prefix), flush=True)
        except (RuntimeError, OSError, rospy.ServiceException, rospy.ROSException) as exc:
            print('本趟录包会话切换未确认 ' + str(exc), flush=True)

    gw_info = configure_gateway_run(
        args.height,
        args.land_vel,
        str(Path(args.map).expanduser().resolve()),
        vertical_test_guard=True,
        allow_short_goals=allow_short_goals,
        reset_aborted=True,
        timeout_s=args.timeout,
    )
    print('[ OK ] 网关地面装参与回读通过（run_seq=%d, height=%.2fm, land_vel=%.2fm/s）'
          % (gw_info['run_seq'], gw_info['takeoff_height'], gw_info['vertical_test_land_vel']), flush=True)

    if not args.skip_prewind:
        check_car = default_check_car and (not getattr(args, 'no_car_check', False))
        pw_info = trigger_winch_prewind(
            duty=args.prewind_duty,
            duration_sec=args.prewind_duration,
            settle_sec=args.prewind_settle,
            check_car_stopped=check_car,
            timeout_s=max(args.timeout, 15.0),
        )
        print('[ OK ] 绞盘串行预收通过：%s（writes=%d）' % (pw_info['message'], pw_info['writes_sent']), flush=True)
    return 0


def run_locked(args):
    # A watch with neither prewind nor recorder switch is strictly read-only.
    if args.cmd == 'prewind' and args.skip_prewind and (not args.out or args.no_recorder_session):
        return cmd_prewind_only(args)
    with trip_lock() as lease:
        if args.cmd == 'prewind':
            return cmd_prewind_only(args)
        if args.cmd == 'prepare-run':
            return cmd_prepare_run(args, allow_short_goals=True, default_check_car=True)
        if args.cmd == 'prepare-fixed':
            return cmd_prepare_run(args, allow_short_goals=False, default_check_car=False)

        out = Path(args.out)
        out.mkdir(parents=True, exist_ok=True)
        # tee retains the caller's stdout, never the trip lock. Only the task
        # holds the write end after exec, so its exit also terminates the logger.
        logger = subprocess.Popen(['tee', '-a', '--', str(out / 'nav_test.log')],
                                  stdin=subprocess.PIPE, start_new_session=True)
        os.dup2(logger.stdin.fileno(), 1)
        os.dup2(logger.stdin.fileno(), 2)
        logger.stdin.close()
        if args.cmd == 'attach-fixed':
            cmd_prepare_run(args, allow_short_goals=False, default_check_car=False)
            rospy.signal_shutdown('准备完成，转入固定锚点垂直起降任务')
            mission = str(Path(__file__).with_name('nav_indoor_takeoff_land.py'))
            cmd = [
                sys.executable, '-uB', mission, '--attach-base', '--tether-fixed',
                '--out', args.out, '--height', str(args.height),
                '--hover', str(args.hover), '--delay', str(args.delay),
                '--land-vel', str(args.land_vel),
            ]
            os.set_inheritable(lease.fileno(), True)
            os.execv(sys.executable, cmd)

        cmd_prepare_run(args, allow_short_goals=True, default_check_car=True)
        rospy.signal_shutdown('准备完成，转入飞行任务')
        mission = str(Path(__file__).with_name('nav_tether_test2.py'))
        os.set_inheritable(lease.fileno(), True)
        os.execv(sys.executable, [sys.executable, '-uB', mission, '--attach-base',
                                  '--frames', args.frames, '--out', args.out, '--height', str(args.height),
                                  '--distance', str(args.distance), '--land-vel', str(args.land_vel)])


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest='cmd', required=True)
    p = argparse.ArgumentParser(add_help=False)
    p.add_argument('--map', required=True)
    p.add_argument('--reloc-config', default='')
    p.add_argument('--expected-map-key', default='')
    p.add_argument('--out', required=True)
    p.add_argument('--prefix', default='tether_test2')
    p.add_argument('--height', type=float, required=True)
    p.add_argument('--land-vel', type=float, required=True)
    p.add_argument('--prewind-duty', type=int, default=220)
    p.add_argument('--prewind-duration', type=float, default=2.5)
    p.add_argument('--prewind-settle', type=float, default=0.5)
    p.add_argument('--skip-prewind', action='store_true')
    p.add_argument('--no-car-check', action='store_true')
    p.add_argument('--no-recorder-session', action='store_true')
    p.add_argument('--timeout', type=float, default=8.0)
    sub.add_parser('prepare-run', parents=[p], help='核验地图、切换录包会话、地面装参与串行预收（移动锚点）')
    run = sub.add_parser('attach-run', parents=[p], help='准备成功后在同一 PID 中运行 tether_test2 任务')
    run.add_argument('--frames', required=True)
    run.add_argument('--distance', type=float, required=True)

    sub.add_parser('prepare-fixed', parents=[p], help='核验地图、切换录包会话、地面装参与固定锚点串行预收')
    fixed_run = sub.add_parser('attach-fixed', parents=[p], help='准备成功后在同一 PID 中运行固定锚点垂直起降任务')
    fixed_run.add_argument('--hover', type=float, default=3.0)
    fixed_run.add_argument('--delay', type=float, default=3.0)
    fixed_run.add_argument('--tether-fixed', action='store_true', help=argparse.SUPPRESS)  # legacy; always fixed

    pw = sub.add_parser('prewind', help='面向 handfly_winch_base：可选切换录包会话并触发常驻绞盘串行预收')
    pw.add_argument('--out', default='')
    pw.add_argument('--prefix', default='tether_fixed')
    pw.add_argument('--prewind-duty', type=int, default=220)
    pw.add_argument('--prewind-duration', type=float, default=2.5)
    pw.add_argument('--prewind-settle', type=float, default=0.5)
    pw.add_argument('--skip-prewind', action='store_true')
    pw.add_argument('--check-car-stopped', action='store_true')
    pw.add_argument('--no-recorder-session', action='store_true')
    pw.add_argument('--watch', action='store_true', help='预收后持续只读监视绞盘与录包状态，Ctrl+C 退出不关底座')
    pw.add_argument('--timeout', type=float, default=8.0)

    args = parser.parse_args(argv)
    try:
        return run_locked(args)
    except Exception as exc:
        print('[FAIL] 底座开趟准备失败：%s' % exc, file=sys.stderr, flush=True)
        return 1


if __name__ == '__main__':
    raise SystemExit(main())
