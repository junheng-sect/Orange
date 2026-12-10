#!/usr/bin/env python3
"""Observe M65 behavior after closing the goal sender's WebSocket without /navi_stop.

The observer stays connected and can request a verified emergency stop. This is a
WebSocket close handshake, NOT a test of silent network loss or whole-board power
failure. Default: preflight only; real motion requires --confirm-real-car.
"""
import argparse
from contextlib import contextmanager
import json
import math
from pathlib import Path
import signal
import sys
import time

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
for _p in (ROOT / 'scripts', ROOT / 'src/navigation/car_motion/src', ROOT / 'src/localization/car_bridge/src'):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

from car_bridge import calib  # noqa: E402
from car_motion.m65_core import GOAL, NAV, REST_S, M65Link, MotionError, check_corridor, pose_msg, rotate  # noqa: E402
from tether_car_session import resolve_car_endpoint  # noqa: E402

MIN_PROBE_DISTANCE_M = 0.20
MAX_PROBE_DISTANCE_M = 0.60
MOTION_START_SPEED_MPS = 0.03
MOTION_START_DISP_M = 0.03
ARRIVAL_TOL_M = 0.12
DEFAULT_OBSERVE_TIMEOUT_S = 15.0
DEFAULT_MOTION_START_TIMEOUT_S = 6.0


def normalize_ws_url(endpoint):
    text = str(endpoint or '').strip()
    if not text:
        raise ValueError('car_rosbridge 不能为空')
    return text if text.startswith(('ws://', 'wss://')) else ('ws://' + text)


def validate_probe_distance(distance):
    val = float(distance)
    if not math.isfinite(val) or not (MIN_PROBE_DISTANCE_M <= val <= MAX_PROBE_DISTANCE_M):
        raise ValueError('边界探测距离必须在 [%.2f, %.2f] m 之间（收到 %r）'
                         % (MIN_PROBE_DISTANCE_M, MAX_PROBE_DISTANCE_M, distance))
    return val


@contextmanager
def termination_guard(enabled):
    # Never do socket I/O in a signal handler or interrupt an in-progress stop.
    received = None
    previous = {}

    def notify(signum, _frame):
        nonlocal received
        received = signum

    def check():
        if received is not None:
            raise InterruptedError('收到 %s，终止探测' % signal.Signals(received).name)

    try:
        if enabled:
            for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
                previous[sig] = signal.signal(sig, notify)
        yield check
    finally:
        for sig, handler in previous.items():
            signal.signal(sig, handler)


def observation(link, after=None, rest_s=REST_S):
    with link.lock:
        # check() requires a healthy connection, matching map and fresh pose AND odometry.
        pose = link.check().copy()
        snap = link.snapshot()
        speed = snap['speed_mps']
        if speed is None or not math.isfinite(speed) or not np.isfinite(pose).all():
            raise MotionError('观察端缺少有效位姿或里程计速度')
        nav = link.latest.get(NAV)
        return pose, abs(speed), link.stopped(after, rest_s=rest_s), nav[1].get('status') if nav else None


def run_probe(url, map_id, distance, *, confirm_real_car=False, observe_timeout_s=DEFAULT_OBSERVE_TIMEOUT_S,
              motion_start_timeout_s=DEFAULT_MOTION_START_TIMEOUT_S, rest_s=REST_S,
              connect=None, max_overshoot_m=0.15):
    distance = validate_probe_distance(distance)
    if not all(math.isfinite(t) and t > 0 for t in (rest_s, motion_start_timeout_s, observe_timeout_s)):
        raise ValueError('探测时限与停稳时间须为有限正数')
    ws_url = normalize_ws_url(url)
    sender = M65Link(ws_url, map_id, connect=connect)
    observer = M65Link(ws_url, map_id, connect=connect)
    report = dict(url=ws_url, map_id=str(map_id), distance_m=distance, dry_run=not confirm_real_car,
                  disconnect_kind='sender_websocket_close', emergency_stopped=False, emergency_reason='', samples=[])
    stop_required = False
    with termination_guard(confirm_real_car) as check_cancel:
        try:
            sender.connect(timeout=2.0)
            observer.connect(timeout=2.0)
            ready_deadline = time.monotonic() + max(4.0, rest_s + 1.5)
            last_err = '等待 M65 定位与停稳状态'
            while time.monotonic() < ready_deadline:
                check_cancel()
                try:
                    start, goal = sender.capture(distance, require_drive=True)
                    if not observation(observer)[2]:
                        raise MotionError('观察端尚未确认停稳')
                    break
                except MotionError as exc:
                    last_err = str(exc)
                    time.sleep(0.05)
            else:
                raise MotionError('起始停稳/状态预检未就绪：%s' % last_err)

            sender.checked_plan(check_cancel, stage='preflight')
            report.update(start_xyyaw=start.tolist(), goal_xyyaw=goal.tolist(), preflight=dict(sender.report))
            if not confirm_real_car:
                report['verdict'] = 'DRY_RUN_PASSED'
                return report

            # Planning can take seconds. Recheck both ends before dispatch. Once a send
            # is attempted, even a write exception does not prove the goal was not received.
            if not observation(observer)[2]:
                raise MotionError('发车前观察端未确认停稳')
            with sender.lock:
                sender.require_drive_mode()
                sender.check()
                if not sender.stopped():
                    raise MotionError('发车前小车未停稳')
                check_cancel()
                stop_required = True
                sender.sent = True
                sender.sent_at = time.monotonic()
                sender._send(dict(op='publish', topic=GOAL, msg=pose_msg(goal)))
            report['goal_sent_wall'] = time.time()

            deadline = time.monotonic() + motion_start_timeout_s
            while time.monotonic() < deadline:
                check_cancel()
                pose, speed, _, _ = observation(observer)
                check_corridor(start, pose, distance)
                if speed >= MOTION_START_SPEED_MPS or np.linalg.norm(pose[:2] - start[:2]) >= MOTION_START_DISP_M:
                    break
                time.sleep(0.02)
            else:
                report.update(verdict='NEVER_STARTED_MOVING', emergency_reason='未观测到起步，撤销目标并复核停车')
                return report

            disconnect_pose = pose
            sender.close()  # normal WebSocket Close, deliberately no /navi_stop
            since = time.monotonic()
            report.update(disconnect_wall=time.time(), disconnect_pose_xyyaw=pose.tolist(),
                          displacement_at_disconnect_m=float(np.linalg.norm(pose[:2] - start[:2])))
            peak_speed = speed
            while True:
                check_cancel()
                pose, speed, stopped, nav_status = observation(observer, since, rest_s)
                elapsed = time.monotonic() - since
                forward_x = float(rotate(pose[:2] - start[:2], -start[2])[0])
                peak_speed = max(peak_speed, speed)
                report['samples'].append(dict(t_since_disconnect_s=round(elapsed, 3), x=round(float(pose[0]), 4),
                                              y=round(float(pose[1]), 4), yaw=round(float(pose[2]), 4),
                                              forward_x_m=round(forward_x, 4), speed_mps=round(speed, 4), nav_status=nav_status))
                goal_error = float(np.linalg.norm(pose[:2] - goal[:2]))
                report.update(final_pose_xyyaw=pose.tolist(), total_displacement_m=round(float(np.linalg.norm(pose[:2] - start[:2])), 4),
                              post_disconnect_displacement_m=round(float(np.linalg.norm(pose[:2] - disconnect_pose[:2])), 4),
                              final_goal_error_m=round(goal_error, 4), peak_speed_mps=round(peak_speed, 4),
                              observe_elapsed_s=round(elapsed, 3))
                check_corridor(start, pose, distance)
                if forward_x > distance + max_overshoot_m:
                    raise MotionError('超过最大允许前冲距离')
                if stopped:
                    stop_required = False
                    report['verdict'] = 'CONTINUED_TO_GOAL' if goal_error <= ARRIVAL_TOL_M else 'AUTO_STOPPED_ON_DISCONNECT'
                    return report
                if elapsed >= observe_timeout_s:
                    report.update(verdict='STILL_MOVING_AT_TIMEOUT', emergency_reason='观察超时，未确认停稳')
                    return report
                time.sleep(0.05)
        except (Exception, KeyboardInterrupt) as exc:
            if not stop_required:
                raise
            report.update(verdict='EMERGENCY_STOPPED', emergency_reason=str(exc) or '用户中断')
            return report
        finally:
            if stop_required:
                try:
                    confirmed, detail = observer.stop_and_verify(timeout_s=4.0)
                except Exception as exc:
                    confirmed, detail = False, str(exc)
                report.update(emergency_stopped=bool(confirmed), emergency_stop_confirmed=bool(confirmed),
                              emergency_stop_detail=detail)
                if not confirmed:
                    report['verdict'] = 'STOP_UNCONFIRMED'
                    print('停车未确认，请现场急停并复核：%s' % detail, file=sys.stderr, flush=True)
            try:
                sender.close()
            finally:
                observer.close()


def build_parser():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--car', default=None, help='车端 rosbridge host[:port]，默认读 CAR_HOST/.env 或 spirit.local:9090')
    p.add_argument('--frames', default=str(ROOT / 'src/localization/car_bridge/config/map_frame_indoor_fly.yaml'),
                   help='包含 car_map_id 的标定 YAML 路径')
    p.add_argument('--map-id', default=None, help='直接指定 car_map_id（覆盖 --frames）')
    p.add_argument('--distance', type=float, default=0.40,
                   help='探测前进距离，硬限 [%.2f, %.2f] m，默认 0.40 m' % (MIN_PROBE_DISTANCE_M, MAX_PROBE_DISTANCE_M))
    p.add_argument('--observe-timeout', type=float, default=DEFAULT_OBSERVE_TIMEOUT_S)
    p.add_argument('--confirm-real-car', action='store_true', help='显式允许真车短距移动；默认只做预检')
    p.add_argument('--out', default='', help='可选 JSON 报告落盘路径')
    return p


def main(argv=None):
    args = build_parser().parse_args(argv)
    map_id = args.map_id
    if not map_id:
        site = calib.load(args.frames)
        if site.get('car_map_id') is None:
            raise SystemExit('标定文件未配置 car_map_id：%s' % args.frames)
        map_id = str(site['car_map_id'])
    endpoint = resolve_car_endpoint(args.car)
    report = run_probe(endpoint, map_id, args.distance, confirm_real_car=args.confirm_real_car,
                       observe_timeout_s=args.observe_timeout)
    text = json.dumps(report, ensure_ascii=False, indent=2)
    if args.out:
        out_path = Path(args.out).expanduser().resolve()
        out_path.parent.mkdir(parents=True, exist_ok=True)
        out_path.write_text(text, encoding='utf-8')
    print(text, flush=True)
    return 0 if report['verdict'] in ('DRY_RUN_PASSED', 'CONTINUED_TO_GOAL', 'AUTO_STOPPED_ON_DISCONNECT') else 1


if __name__ == '__main__':
    raise SystemExit(main())
