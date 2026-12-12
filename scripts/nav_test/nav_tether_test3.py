#!/usr/bin/env python3
"""静止 M65 车顶起飞，四点系留巡检，等高返航并对准慢降。"""
import argparse
import math
from pathlib import Path
import time

import numpy as np

from nav_indoor3 import load_route, verify_map
from vertical_profile import FOUR_POINT_PARAMETERS, MAP, MAX_MAP_Z, TETHER_FOUR_POINT, arguments, validate_web

TASK_NAME = TETHER_FOUR_POINT
SHELF_YAW_DEG = -89.5
UPPER_Z = 1.350
HOVER_S = DELAY_S = 3.0
ROUTE_MIN_ABOVE_ROOF = .20
ROOF_XY_TOL = .05
ROOF_SETTLE_S = 1.0
ROOF_APPROACH_XY_TOL = .10
LANDING_XY_TOL = .08


def load_tether_four_point_route(low_z):
    """Use the measured shelf XY positions with test3 heights for flight and web preview."""
    if not 0 < low_z <= UPPER_Z:
        raise ValueError(f'四点巡检下排航点高度须大于 0 且不超过 {UPPER_Z:.3f} m')
    route = load_route()
    if route['map_id'] != MAP or route['yaw_deg'] != SHELF_YAW_DEG:
        raise ValueError('四点巡检地图或货架航向与 indoor3_route.yaml 不一致')
    points = route['points']
    if [point['name'] for point in points] != ['左下', '左上', '右上', '右下']:
        raise ValueError('四点巡检需要按左下、左上、右上、右下排列')
    result = []
    for point in points:
        x, y, z = point['xyz']
        if not all(math.isfinite(v) for v in (x, y, z)):
            raise ValueError('四点巡检航点坐标须为有限数值')
        name = point['name']
        target_z = low_z if name.endswith('下') else UPPER_Z
        result.append((name, (x, y, target_z)))
    return result


class TetherFourPointMission:
    """The optional on_waypoint(name, xyz_map) hook samples during the guarded hold."""

    task_name = TASK_NAME
    task_label = '系流test3'

    def __init__(self, *, drone, car, winch, recorder=None, journal=None,
                 height=.50, low_z=.95, hold_s=3., hover_s=HOVER_S, delay_s=DELAY_S,
                 land_vel=.10, out_dir='', on_waypoint=None, clock=time, say_fn=None):
        from mission_sdk import MissionContext, say

        params = dict(height=height, low_z=low_z, hold=hold_s, land_vel=land_vel)
        self.params = self._parameters(params, hover_s, delay_s)
        self.route = load_tether_four_point_route(low_z)
        self.drone, self.car, self.winch = drone, car, winch
        self.journal = journal if journal is not None else drone.journal
        self.hover_s, self.delay_s = hover_s, delay_s
        self.out_dir = out_dir
        self.on_waypoint = on_waypoint
        self._clock = clock
        self._say = say_fn or say
        self.home = self.home_map = self.home_yaw = self.car0 = None
        self.roof_approach = False

        self.ctx = MissionContext(self.task_name, drone, self.journal, clock=clock, say_fn=self._say)
        drone.fc.before_takeoff_airborne = self._on_early_liftoff
        self.ctx.add_input_check(winch.problem)
        self.ctx.add_input_check(car.problem)
        self.ctx.add_runtime_guard(self._guard)
        self.ctx.add_abort_hook(self._on_abort)
        self.ctx.add_cleanup_hook(car.close)
        self.ctx.add_cleanup_hook(winch.close)
        if recorder is not None:
            self.ctx.add_cleanup_hook(recorder.close)

    def _parameters(self, params, hover_s, delay_s):
        return validate_web(self.task_name, params)

    def _on_early_liftoff(self):
        if self.drone.s.phase in ('COUNTDOWN', 'OFFBOARD_ENTRY', 'TAKEOFF'):
            self.drone.s.stop('发出起飞请求前已离地')

    def _ground_check(self):
        from drone_navigation.core import wrap
        from mission_sdk import MissionAbort

        p, yaw, speed = self.drone.pose()
        if (speed > .10 or np.linalg.norm(p - self.home) > .05
                or abs(wrap(yaw - self.home_yaw)) > math.radians(5)):
            raise MissionAbort('地面预检后飞机未停稳或起飞位姿已改变')
        return p

    def _roof_map(self, car_pose, map_z=None):
        r, t = self.drone.reference
        roof = r @ self.car.target_above(car_pose, self.home[2], 0.) + t
        # The gateway descends vertically in odom. Preserve the roof's odom XY
        # even if the frozen map axes have a small tilt.
        z = self.params['low_z'] if map_z is None else map_z
        return roof + r[:, 2] * ((z - roof[2]) / r[2, 2])

    def _roof_odom(self):
        r, t = self.drone.reference
        return r.T @ (self._roof_map(self.car.check()) - t)

    def _guard(self):
        from drone_navigation.core import wrap
        from mission_sdk import MissionAbort

        if self.home is not None:
            phase = self.drone.s.phase
            if phase in ('COUNTDOWN', 'OFFBOARD_ENTRY'):
                self._ground_check()
            p, _, _ = self.drone.pose()
            r, t = self.drone.reference
            z = (r @ p + t)[2]
            if z > MAX_MAP_Z:
                raise MissionAbort('超过室内地图限高 1.70 m')
            if phase == 'ROUTE' and z < self.home_map[2] + ROUTE_MIN_ABOVE_ROOF:
                raise MissionAbort('航线高度低于车顶上方 0.20 m')
            if phase in ('TAKEOFF', 'HOVER') and np.linalg.norm(p[:2] - self.home[:2]) > .15:
                raise MissionAbort('起飞或悬停期间水平偏离起飞点超过 15 cm')
            car_pose = self.car.check()
            if not self.car.stopped():
                raise MissionAbort('M65 未保持停车')
            if (not np.isfinite(car_pose).all() or np.linalg.norm(car_pose[:2] - self.car0[:2]) > .05
                    or abs(wrap(car_pose[2] - self.car0[2])) > math.radians(5)):
                raise MissionAbort('M65 相对起始车姿偏移超过 5 cm 或 5°，或位姿无效')
            if self.roof_approach:
                roof = self.car.target_above(car_pose, self.home[2], 0.)
                error = float(np.linalg.norm(p[:2] - roof[:2]))
                descending = phase == 'LANDING' or self.drone.s.land_requested
                if descending:
                    flight = self.journal.flight
                    flight['landing_max_xy_error_m'] = max(flight['landing_max_xy_error_m'], error)
                    limit = LANDING_XY_TOL
                else:
                    limit = ROOF_XY_TOL if phase == 'LAND_REQUEST' else ROOF_APPROACH_XY_TOL
                if error > limit + 1e-9:
                    self._roof_limit_exceeded(error, limit, descending)
        self.winch.guard()

    def _roof_limit_exceeded(self, error, limit, descending):
        from mission_sdk import MissionAbort

        raise MissionAbort('车顶水平误差 %.1f mm 超过 %.0f mm' % (error * 1000, limit * 1000))

    def _land_on_roof(self):
        self.drone.land(test_name=self.task_name, guard=self.ctx.guard, pre_land_check=self._pre_land_check,
                        prepare_mode='ready_only')

    def _on_abort(self, _reason):
        try:
            self.winch.publish_permit(False)
        finally:
            stop = self.car.stop_and_verify()
            self.journal.flight['car_abort_stop'] = stop
            self._say(stop)

    def _pre_land_check(self):
        self.car.landing_allowed()
        if self.drone.s.phase == 'LAND_REQUEST':
            self._say('[ OK ] 本趟小车已复核停车，允许车顶下降')

    def _create_records(self):
        self.journal.create(
            self.out_dir, self.task_name, self.drone.cfg['map_id'], self.drone.real,
            route=[(*xyz, SHELF_YAW_DEG) for _, xyz in self.route],
            holds=[self.params['hold']] * len(self.route),
            extra_flight=dict(parameters=self.params, landing_xy_limit_m=LANDING_XY_TOL,
                              landing_max_xy_error_m=0.),
        )

    def _preflight(self):
        from drone_navigation.core import heading
        from mission_sdk import MissionAbort
        from nav_indoor_takeoff_land import verify_vertical_profile

        self.ctx.phase('PREFLIGHT')
        args = argparse.Namespace(height=self.params['height'], land_vel=self.params['land_vel'])
        verify_vertical_profile(self.drone, args, self.journal)
        self.ctx.guard()
        self.drone.require_disarmed_ground_start()
        r, t = self.drone.freeze_reference()
        if r[2, 2] <= 0:
            raise MissionAbort('地图坐标系与飞控竖直方向不一致')
        self.car.bind_drone_frame(self.drone.reference)
        p, yaw, _ = self.drone.pose()
        self.car0 = self.car.capture(0.)
        if not np.isfinite(self.car0).all():
            raise MissionAbort('M65 起始位姿无效')
        self.home, self.home_yaw = p.copy(), yaw
        self.home_map = r @ self.home + t
        self._ground_check()
        self.car.capture_roof_offset(self.home, yaw, self.car0, max_yaw_diff_deg=None)
        home_yaw_map = math.degrees(heading(r, yaw))
        self.journal.flight.update(
            home_map=self.home_map.tolist(), home_yaw_map_deg=home_yaw_map,
            car0=self.car0.tolist(), roof_yaw_offset_deg=math.degrees(self.car.roof_yaw_offset),
        )
        if self.params['low_z'] < self.home_map[2] + .25:
            raise MissionAbort('下排航点和返航高度须高于车顶至少 0.25 m')

        takeoff_pt = self.home + [0., 0., self.params['height']]
        takeoff_map = r @ takeoff_pt + t
        roof_map = self._roof_map(self.car0)
        names = ['起飞终点', *(name for name, _ in self.route), '车顶等高返航']
        targets_map = [takeoff_map, *(xyz for _, xyz in self.route), roof_map]
        if any(xyz[2] > MAX_MAP_Z for xyz in targets_map):
            raise MissionAbort('预计航点超过室内地图限高 1.70 m')
        targets = [r.T @ (xyz - t) for xyz in targets_map]
        self.drone.check_targets_bounds(targets, names)
        self.drone.check_ground_map(
            targets, names, self.home, guard=self.ctx.guard, ground_check=self._ground_check,
            skip_if_no_planner=False, defer_unknown_targets=False,
        )
        self.journal.flight['return_goal_map'] = roof_map.tolist()
        self.journal.save()
        return takeoff_map[2], targets[-1]

    def _wait_roof_settled(self, seconds, yaw=None):
        roof = self._roof_odom()
        self.drone.wait_settled(
            self._roof_odom, ROOF_XY_TOL, height_ref_z=roof[2], target_height=0.,
            yaw_ref=self.home_yaw if yaw is None else yaw, seconds=seconds, speed_limit=.10,
            guard=self.ctx.guard, stopped=seconds == 0.,
        )

    def _confirm_ground_mode(self):
        from mission_sdk import MissionAbort

        self.roof_approach = False
        deadline = self._clock.monotonic() + 8.
        self._say('已着地上锁，等待网关自动切回 POSCTL')
        while True:
            self.ctx.guard()
            fcu = self.drone.s.fcu
            if fcu.armed or not self.drone.fc.on_ground():
                raise MissionAbort('等待 POSCTL 期间飞控着地上锁状态发生变化')
            if fcu.mode == 'POSCTL':
                self.journal.flight['posctl_confirmed_wall'] = self._clock.time()
                return
            if (self.drone.s.get('gateway_status', 'postflight_mode') == 'unconfirmed'
                    or self._clock.monotonic() >= deadline):
                raise MissionAbort('已着地上锁，自动切回 POSCTL 未确认')
            self._clock.sleep(.05)

    def _observe_waypoint(self, name, xyz):
        self.on_waypoint(name, xyz)

    def fly_route_waypoints(self):
        for index, (name, xyz) in enumerate(self.route):
            if index:
                self.drone.reprepare(guard=self.ctx.guard)
            self.drone.fly_to_map(
                xyz, SHELF_YAW_DEG, name=name, guard=self.ctx.guard, check_segment=False,
                hold_s=self.params['hold'], max_map_z=MAX_MAP_Z,
            )
            if self.on_waypoint is not None:
                self.drone.service_call('on_waypoint', self._observe_waypoint, name, xyz,
                                        guard=self.ctx.guard, stopped=True)

    def _execute(self):
        takeoff_map_z, return_goal = self._preflight()
        self.drone.wait_arm(
            self.task_label + ' 预检通过，POSCTL 地面人工解锁',
            test_name=self.task_name, guard=self.ctx.guard, ground_check=self._ground_check,
        )
        self.drone.takeoff(
            self.params['height'], takeoff_map_z, delay_s=self.delay_s,
            min_odom_z=self.home[2] + ROUTE_MIN_ABOVE_ROOF,
            test_name=self.task_name, guard=self.ctx.guard, pre_takeoff_check=self.winch.require_ready,
        )
        self.drone.hover(self.hover_s, test_name=self.task_name, guard=self.ctx.guard)
        self.ctx.phase('ROUTE')
        self.fly_route_waypoints()
        self._return_and_land(return_goal, self.home_yaw)
        self.journal.record.update(end='SUCCEEDED', end_wall=self._clock.time())
        self.journal.save()

    def _return_and_land(self, return_goal, landing_yaw):
        self.drone.reprepare(guard=self.ctx.guard)
        self.drone.fly_to(return_goal, landing_yaw, name='车顶等高返航', guard=self.ctx.guard,
                          max_map_z=MAX_MAP_Z)
        self.roof_approach = True
        self._say('车顶对准，等待水平误差 50 mm 内连续停稳 1 s')
        self.ctx.guard(stopped=True)
        roof = self._roof_odom()
        if np.linalg.norm(self.drone.pose()[0][:2] - roof[:2]) > ROOF_XY_TOL + 1e-9:
            self.drone.reprepare(guard=self.ctx.guard)
            self.drone.fly_to(roof, landing_yaw, name='车顶落点微调', guard=self.ctx.guard,
                              check_segment=True, max_map_z=MAX_MAP_Z)
        self._wait_roof_settled(0., landing_yaw)
        self.drone.reprepare(guard=self.ctx.guard)
        self.drone.anchor_hold(self._roof_odom()[:2], landing_yaw, guard=self.ctx.guard)
        self._wait_roof_settled(ROOF_SETTLE_S, landing_yaw)
        self._land_on_roof()
        self._confirm_ground_mode()

    def run_once(self):
        return self.ctx.run_once(self._execute, create_records=self._create_records)


def main(argv=None):
    root = Path(__file__).resolve().parents[2]
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    arguments(parser, FOUR_POINT_PARAMETERS)
    parser.add_argument('--attach-base', action='store_true', default=True, help='附着 tether_test2_base（默认）')
    parser.add_argument('--map', default=str(Path.home() / 'test_data/mapping' / MAP))
    parser.add_argument('--frames', default=str(root / 'src/localization/car_bridge/config/map_frame_indoor_fly.yaml'))
    parser.add_argument('--reloc-config', default=str(root / 'src/localization/drone_relocalization/config/indoor.yaml'))
    parser.add_argument('--out', default='')
    parser.add_argument('--skip-prewind', action='store_true')
    parser.add_argument('--no-recorder-session', action='store_true')
    parser.add_argument('--dry-run', action='store_true')
    args = parser.parse_args(argv)
    try:
        validate_web(TASK_NAME, {key: getattr(args, key) for key in FOUR_POINT_PARAMETERS})
        route = load_tether_four_point_route(args.low_z)
        if Path(args.map).expanduser().resolve().name != MAP:
            raise ValueError('四点巡检需要地图 ' + MAP)
    except ValueError as exc:
        parser.error(str(exc))
    if args.dry_run:
        print('系流test3 DRY RUN · tether_test2_base · 车顶起飞 %.2f m · 四点悬停 %.1f s/点 · 慢降 %.2f m/s'
              % (args.height, args.hold, args.land_vel))
        print(' → '.join('%s %.3f m' % (name, xyz[2]) for name, xyz in route)
              + ' → 车顶等高返航 %.3f m · 对准 50 mm / 1 s · 慢降守卫 80 mm' % args.low_z)
        return 0

    import rospy
    from mission_sdk import MissionAbort, say
    from mission_sdk.entry import run_example

    args.hover, args.delay = HOVER_S, DELAY_S
    try:
        verify_map(Path(args.map).expanduser(), load_route())
        return run_example(args, TASK_NAME, TetherFourPointMission, low_z=args.low_z, hold_s=args.hold)
    except (MissionAbort, OSError, RuntimeError, ValueError, rospy.ROSException) as exc:
        say(TASK_NAME + ' 地面终止：' + str(exc))
        return 1


if __name__ == '__main__':
    raise SystemExit(main())
