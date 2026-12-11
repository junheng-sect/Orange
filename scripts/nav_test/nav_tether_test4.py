#!/usr/bin/env python3
"""静止 M65 车顶四点系留到点扫码，等高返航并对准慢降。"""
import argparse
import math
from pathlib import Path

import numpy as np

from nav_indoor3 import load_route, verify_map
from nav_tether_test3 import (DELAY_S, HOVER_S, ROOF_SETTLE_S, ROOF_XY_TOL, ROUTE_MIN_ABOVE_ROOF, SHELF_YAW_DEG,
                              TetherFourPointMission, load_tether_four_point_route)
from vertical_profile import (MAP, MAX_MAP_Z, SCAN_PARAMETERS, SCAN_SAVE_FRAMES_VALUES,
                              TETHER_SCAN, arguments, validate_scan_save_frames, validate_web)


MAX_LANDING_RETRIES = 3


class _LandingDrift(Exception):
    """Only a confirmed descent crossing the roof XY limit can enter recovery."""

    def __init__(self, error, limit):
        self.error = error
        super().__init__('车顶水平误差 %.1f mm 超过 %.0f mm' % (error * 1000, limit * 1000))


class TetherScanMission(TetherFourPointMission):
    task_name = TETHER_SCAN
    task_label = '系流test4'

    def __init__(self, *, save_frames='off', scanner=None, **kwargs):
        from mission_sdk import ShelfScannerSkill

        super().__init__(**kwargs)
        self._landing_start = None
        self._landing_yaw = None
        self._recovering = False
        self.save_frames = validate_scan_save_frames(save_frames)
        self.scanner = scanner if scanner is not None else ShelfScannerSkill(
            self.drone, clock=self._clock, say_fn=self._say,
        )
        self.ctx.add_abort_hook(self.scanner.cancel_active_decode)
        self.ctx.add_cleanup_hook(self.scanner.close)

    def activate_scanner(self, setup):
        setup.callback(self.scanner.close)
        self.scanner.activate_session(self.out_dir, self.save_frames)

    def _create_records(self):
        super()._create_records()
        self.journal.record.update(self.scanner.record_setup(SHELF_YAW_DEG, MAX_MAP_Z))
        self.journal.record.update(
            fixed_route=dict(yaw_deg=SHELF_YAW_DEG, map_id=self.drone.cfg['map_id'],
                             points=[dict(name=name, xyz=list(xyz)) for name, xyz in self.route]),
            map_sha256=load_route()['map_sha256'],
        )
        self.journal.flight.update(goal_record=Path(self.journal.record_path).name,
                                   scan_save_frames=self.save_frames, barcode_session_dir=self.scanner.session_dir)
        self.journal.save()

    def _preflight(self):
        result = super()._preflight()
        self.scanner.verify_ground_ready(self.ctx.guard, self.out_dir)
        return result

    def _guard(self):
        from mission_sdk import MissionAbort

        super()._guard()
        problem = self.scanner.preflight_stream_problem(self.drone.s.phase)
        if problem:
            raise MissionAbort(problem)
        if self._recovering:
            self._check_retry_clearance()

    def _roof_limit_exceeded(self, error, limit, descending):
        s = self.drone.s
        if (descending and s.phase in ('LAND_REQUEST', 'LANDING') and s.land_requested
                and s.land_confirmed_at is not None and s.get('gateway_status', 'land') == 'DESCENDING'):
            raise _LandingDrift(error, limit)
        super()._roof_limit_exceeded(error, limit, descending)

    def _pre_land_check(self):
        from mission_sdk import MissionAbort

        super()._pre_land_check()
        if self.drone.s.phase != 'LAND_REQUEST':
            return
        p, yaw, _ = self.drone.pose()
        if self._landing_start is None:
            self._landing_start, self._landing_yaw = p.copy(), float(yaw)
            self.journal.flight.update(landing_start_odom=p.tolist(), landing_start_yaw_rad=float(yaw))
        elif not self._retry_aligned():
            raise MissionAbort('重试下降前已偏离首次慢降起点')

    def _check_retry_clearance(self):
        from mavros_msgs.msg import ExtendedState
        from mission_sdk import MissionAbort

        s, fc = self.drone.s, self.drone.fc
        height = fc.agl()
        r, t = self.drone.reference
        map_height = (r @ self.drone.pose()[0] + t)[2] - self.home_map[2]
        if (s.disarmed_at is not None or not s.fcu.armed or s.fcu.mode != 'OFFBOARD'
                or not fc.ext_fresh() or fc.landed != ExtendedState.LANDED_STATE_IN_AIR
                or height is None or not (height > ROUTE_MIN_ABOVE_ROOF and map_height > ROUTE_MIN_ABOVE_ROOF)):
            raise MissionAbort('慢降偏移后未确认仍在空中且高于车顶 20 cm，禁止复飞')
        self.car.landing_allowed()

    def _pause_descent(self):
        import rospy
        from drone_navigation.srv import PauseLanding
        from mission_sdk import MissionAbort

        s = self.drone.s
        self.ctx.guard()
        status = s.st['gateway_status']
        if (status.get('state') != 'READY' or status.get('land') != 'DESCENDING'
                or status.get('vertical_aborted') is not False or status.get('land_limit_reached')
                or status.get('land_z_velocity_only') or status.get('land_disarm_requests')
                or not all(k in status for k in ('run_seq', 'land_session', 'stamp'))):
            raise MissionAbort('网关未确认可暂停的下降状态，禁止复飞')
        session = dict(run_seq=status['run_seq'], land_session=status['land_session'])
        pause = rospy.ServiceProxy('/drone_nav/pause_landing', PauseLanding)
        reply = self.drone.service_call('pause_landing', pause, guard=self.ctx.guard,
                                        status_stamp=status['stamp'], **session)
        if not reply.success:
            raise MissionAbort('网关拒绝暂停下降：' + reply.message)
        until = self._clock.monotonic() + 1.
        while True:
            self.ctx.guard()
            current = s.st['gateway_status']
            if (current.get('state') != 'READY' or current.get('vertical_aborted') is not False
                    or any(current.get(k) != v for k, v in session.items())
                    or current.get('land') not in ('DESCENDING', 'PAUSED')):
                raise MissionAbort('暂停下降时网关状态或降落会话改变')
            if current['land'] == 'PAUSED' and current.get('stamp', 0.) > status['stamp']:
                break
            if self._clock.monotonic() >= until:
                raise MissionAbort('未收到本次暂停下降确认，禁止复飞')
            self._clock.sleep(.02)
        with s.lock:
            s.land_requested = False
            s.land_confirmed_at = None
        self.drone.stage_deadline = None
        self.ctx.phase('ROUTE')
        return session

    def _retry_aligned(self):
        from drone_navigation.core import wrap

        p, yaw, speed = self.drone.pose()
        return (np.linalg.norm(p[:2] - self._landing_start[:2]) <= ROOF_XY_TOL
                and abs(p[2] - self._landing_start[2]) <= ROOF_XY_TOL
                and np.linalg.norm(p[:2] - self._roof_odom()[:2]) <= ROOF_XY_TOL
                and abs(wrap(yaw - self._landing_yaw)) <= math.radians(5) and speed <= .10)

    def _return_to_landing_start(self, retry):
        from mission_sdk import MissionAbort

        self._recovering = True
        self.roof_approach = False
        session = self._pause_descent()
        self.journal.flight['landing_attempts'][-1].update(
            paused_wall=self._clock.time(), pause_session=session, pause_state=self.drone.snapshot())
        # Short EGO legs need a settled start. Do not send a goal while still descending.
        deadline = self._clock.monotonic() + 3.
        since = None
        while True:
            self.ctx.guard()
            status = self.drone.s.st['gateway_status']
            if status.get('land') != 'PAUSED' or any(status.get(k) != v for k, v in session.items()):
                raise MissionAbort('等待悬停时网关已退出暂停状态')
            now = self._clock.monotonic()
            if self.drone.pose()[2] <= .05 and abs(self.drone.fc.descent()) <= .05:
                since = now if since is None else since
                if now - since >= .25:
                    break
            else:
                since = None
            if now >= deadline:
                raise MissionAbort('暂停下降后未停稳，禁止复飞')
            self._clock.sleep(.04)
        self.drone.fly_to(self._landing_start, self._landing_yaw, name='慢降重试 %d 回到首次降落起点' % retry,
                          guard=self.ctx.guard, check_segment=True, max_map_z=MAX_MAP_Z)
        self.roof_approach = True
        self._wait_retry_aligned(0., stopped=True)
        self.drone.reprepare(guard=self.ctx.guard)
        self.drone.anchor_hold(self._roof_odom()[:2], self._landing_yaw, guard=self.ctx.guard)
        self._wait_retry_aligned(ROOF_SETTLE_S, stopped=False)
        self._recovering = False

    def _wait_retry_aligned(self, seconds, *, stopped):
        from mission_sdk import MissionAbort

        deadline = self._clock.monotonic() + 10.
        since = None
        while self._clock.monotonic() < deadline:
            self.ctx.guard(stopped=stopped)
            now = self._clock.monotonic()
            if self._retry_aligned():
                since = now if since is None else since
                if now - since >= seconds:
                    return
            else:
                since = None
            self._clock.sleep(.04)
        raise MissionAbort('回到慢降起点后未满足对准及停稳条件')

    def _land_on_roof(self):
        from mission_sdk import MissionAbort

        flight = self.journal.flight
        attempts = flight['landing_attempts'] = []
        for attempt in range(1, MAX_LANDING_RETRIES + 2):
            entry = dict(attempt=attempt, start_wall=self._clock.time())
            attempts.append(entry)
            try:
                super()._land_on_roof()
            except _LandingDrift as drift:
                entry.update(result='drift', error_m=drift.error, state=self.drone.snapshot(),
                             drift_wall=self._clock.time())
                if attempt > MAX_LANDING_RETRIES:
                    raise MissionAbort('%s，已用完 %d 次慢降重试' % (drift, MAX_LANDING_RETRIES)) from drift
                self._say('%s，慢降重试 %d/%d，先暂停并返回首次降落起点' %
                          (drift, attempt, MAX_LANDING_RETRIES))
                self._return_to_landing_start(attempt)
                entry['realigned_wall'] = self._clock.time()
            else:
                entry.update(result='landed', end_wall=self._clock.time())
                return

    def fly_route_waypoints(self):
        for index, (name, xyz) in enumerate(self.route):
            if index:
                self.drone.reprepare(guard=self.ctx.guard)
            self.drone.fly_to_map(xyz, SHELF_YAW_DEG, name=name, guard=self.ctx.guard,
                                  hold_s=0., max_map_z=MAX_MAP_Z)
            last = index == len(self.route) - 1
            finish = xyz if last else self.route[index + 1][1]
            moved = self.scanner.scan_waypoint(
                index, name, xyz, finish, hold_s=self.params['hold'],
                min_map_z=self.home_map[2] + ROUTE_MIN_ABOVE_ROOF, max_map_z=MAX_MAP_Z,
                ctx=self.ctx, journal=self.journal,
            )
            if last and moved:
                self.drone.reprepare(guard=self.ctx.guard)
                self.drone.fly_to_map(xyz, SHELF_YAW_DEG, name='返回右下观察点', guard=self.ctx.guard,
                                      max_map_z=MAX_MAP_Z)


def main(argv=None):
    root = Path(__file__).resolve().parents[2]
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    arguments(parser, SCAN_PARAMETERS)
    parser.add_argument('--scan-save-frames', choices=SCAN_SAVE_FRAMES_VALUES, default='off')
    parser.add_argument('--attach-base', action='store_true', default=True, help='附着 tether_scan_base（默认）')
    parser.add_argument('--map', default=str(Path.home() / 'test_data/mapping' / MAP))
    parser.add_argument('--frames', default=str(root / 'src/localization/car_bridge/config/map_frame_indoor_fly.yaml'))
    parser.add_argument('--reloc-config', default=str(root / 'src/localization/drone_relocalization/config/indoor.yaml'))
    parser.add_argument('--out', default='')
    parser.add_argument('--skip-prewind', action='store_true')
    parser.add_argument('--no-recorder-session', action='store_true')
    parser.add_argument('--dry-run', action='store_true')
    args = parser.parse_args(argv)
    try:
        validate_web(TETHER_SCAN, {key: getattr(args, key) for key in SCAN_PARAMETERS})
        route = load_tether_four_point_route(args.low_z)
        if Path(args.map).expanduser().resolve().name != MAP:
            raise ValueError('四点扫码需要地图 ' + MAP)
    except ValueError as error:
        parser.error(str(error))

    if args.dry_run:
        print('系流test4 DRY RUN · tether_scan_base · 车顶起飞 %.2f m · 观察 %.1f s/点 · 存图=%s · 慢降 %.2f m/s'
              % (args.height, args.hold, args.scan_save_frames, args.land_vel))
        print(' → '.join('%s %.3f m' % (name, xyz[2]) for name, xyz in route)
              + ' → 车顶等高返航 %.3f m · 对准 50 mm / 1 s · 慢降偏离 80 mm 时满足净空条件最多重试 3 次' % args.low_z)
        return 0

    import rospy
    from mission_sdk import MissionAbort, say
    from mission_sdk.entry import run_example

    args.hover, args.delay = HOVER_S, DELAY_S
    try:
        verify_map(Path(args.map).expanduser(), load_route())
        return run_example(args, TETHER_SCAN, TetherScanMission, prepare_mission=TetherScanMission.activate_scanner,
                           low_z=args.low_z, hold_s=args.hold, save_frames=args.scan_save_frames)
    except (ImportError, KeyError, MissionAbort, OSError, RuntimeError, ValueError, rospy.ROSException) as error:
        say(TETHER_SCAN + ' 地面终止：' + str(error))
        return 1


if __name__ == '__main__':
    raise SystemExit(main())
