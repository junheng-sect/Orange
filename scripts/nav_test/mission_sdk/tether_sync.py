"""Mission lifecycle shared by both M65 navigation modes."""
from argparse import Namespace
import json
import math
import threading
import time

import numpy as np
import rospy

from drone_navigation.core import wrap
from nav_forward import path_of
from nav_indoor_takeoff_land import verify_vertical_profile
from vertical_profile import DEFAULT_FOLLOW_PROFILE, MAX_MAP_Z, TETHER_SYNC
from .roof_follow import RoofFollow, summarize
from .trip_grid import TripGrid
from .runtime import MissionAbort, MissionContext, say


class FollowSupport:
    """Shared telemetry checks, fault reporting and concurrent stop for moving-roof missions."""

    def _abort(self, reason):
        flight = self.journal.flight
        if flight is not None:
            flight['first_fault'] = self.follow.first_fault or dict(
                source='mission_guard', reason=reason, phase=self.drone.s.phase,
                ros=flight.get('end_ros'), monotonic=time.monotonic())
        if (self.drone.s.phase in ('PREFLIGHT', 'WAIT_ARM') and not self.car.sent
                and self.drone.fc.on_ground() and self.drone.s.fcu is not None
                and not self.drone.s.fcu.armed):
            return
        outcome = []

        def stop_car():
            try:
                outcome.append(self.car.stop_and_verify())
            except Exception as exc:
                outcome.append('停车未确认：' + str(exc))

        thread = threading.Thread(target=stop_car, name=self.task + '-stop-car', daemon=True)
        thread.start()
        try:
            self.follow.abort()
        finally:
            self.winch.publish_permit(False)
        thread.join(12.)
        g = self.drone.s.st.get('gateway_status', {})
        cancel = g.get('first_follow_cancel') or g.get('first_cancel')
        if flight is not None and cancel:
            flight['gateway_first_cancel'] = g['first_cancel']
            flight['gateway_first_follow_cancel'] = g.get('first_follow_cancel')
            flight['gateway_cancel_count'] = g.get('cancel_count')
            if (cancel.get('during_follow') and cancel['ros'] <= (flight.get('end_ros') or 0.)
                    and cancel['monotonic'] < flight['first_fault']['monotonic']):
                flight['first_fault'] = dict(cancel, source='gateway_cancel', phase=self.drone.s.phase,
                                             reason=cancel.get('gateway_fault') or '收到随动取消')
        self.journal.flight['car_abort_stop'] = outcome[0] if outcome else '停车复核超时'
        self.journal.flight['drone_abort_stop'] = dict(requested=True, state=g.get('state'),
                                                       reason=g.get('reason'), roof_follow=g.get('roof_follow'))
        self._record_follow()
        say(self.journal.flight['car_abort_stop'])

    def _record_follow(self):
        samples = list(self.follow.samples)
        self.journal.flight['follow'] = dict(
            columns=['ros_time', 'along_m', 'cross_m', 'roof_mps', 'reference_mps', 'drone_mps',
                     'pose_age_s', 'twist_age_s'] + self.extra_columns,
            samples=samples, metrics=summarize(samples))

    def _wait(self, condition, limit, reason):
        deadline = time.monotonic() + limit
        while time.monotonic() < deadline:
            self.ctx.guard()
            if condition():
                return
            time.sleep(.02)
        raise MissionAbort(reason)

    def _inputs_ready(self, z=None):
        try:
            self.follow.require_inputs(self.home[2] if z is None else z)
            return True
        except MissionAbort:
            return False


class TetherSyncMission(FollowSupport):
    task = TETHER_SYNC
    distance = 1.
    destination = 'B'
    route_label = '直达路径'
    arm_prompt = '地面预检通过，POSCTL 地面人工解锁'
    extra_columns = []

    def __init__(self, *, drone, car, winch, recorder, journal, height, hover_s, delay_s,
                 land_vel, out_dir, car_mode, follow_profile=DEFAULT_FOLLOW_PROFILE):
        self.drone, self.car, self.winch, self.journal = drone, car, winch, journal
        self.height, self.hover_s, self.delay_s, self.land_vel = height, hover_s, delay_s, land_vel
        self.out_dir, self.car_mode = out_dir, car_mode
        self.home = self.home_yaw = self.car_start = None
        self.landing_armed = False
        self.grid = TripGrid(drone.cfg['map_id'], out_dir, self.task)
        self.entry_path = None
        self.follow = RoofFollow(drone, car, height, follow_profile, check_service=self.grid.check_name)
        self.drone.on_gateway_stop = self.follow.guard_cancel
        self.ctx = MissionContext(self.task, drone, journal)
        self.drone.fc.before_takeoff_airborne = self._on_early_liftoff
        self.ctx.add_input_check(winch.problem)
        self.ctx.add_input_check(car.problem)
        self.ctx.add_runtime_guard(self.grid.guard)
        self.ctx.add_runtime_guard(self._guard)
        self.ctx.add_abort_hook(self._abort)
        for close in (self.follow.close, self.grid.close, recorder.close, car.close, winch.close):
            self.ctx.add_cleanup_hook(close)

    def _on_early_liftoff(self):
        if self.drone.s.phase in ('COUNTDOWN', 'OFFBOARD_ENTRY', 'TAKEOFF'):
            self.drone.s.stop('发出起飞请求前已离地')

    def _roof(self, pose=None):
        return self.car.target_above(self.car.check() if pose is None else pose, self.home[2], self.height)

    def _ground_check(self):
        p, yaw, speed = self.drone.pose()
        if speed > .10 or np.linalg.norm(p - self.home) > .05 or abs(wrap(yaw - self.home_yaw)) > math.radians(5):
            raise MissionAbort('地面预检后飞机起飞位姿已改变')
        return p

    def _cruise_yaw_ok(self, yaw):
        return abs(wrap(yaw - self.home_yaw)) <= math.radians(8.)

    def _guard(self):
        self.follow.guard()
        if self.home is None:
            return
        phase = self.drone.s.phase
        r, t = self.drone.reference
        p, yaw, _ = self.drone.pose()
        if (r @ p + t)[2] > MAX_MAP_Z:
            raise MissionAbort('超过室内地图限高 1.70 m')
        self.car.check()
        if phase in ('COUNTDOWN', 'OFFBOARD_ENTRY'):
            self._ground_check()
        if phase in ('TAKEOFF', 'HOVER') and np.linalg.norm(p[:2] - self.home[:2]) > .15:
            raise MissionAbort('车顶起飞或起飞悬停期间偏离起飞点')
        if phase == 'ROUTE' and (abs(p[2] - self.home[2] - self.height) > .10
                                 or not self._cruise_yaw_ok(yaw)):
            raise MissionAbort('随动期间飞机偏离巡航高度或起飞航向')
        if self.landing_armed:
            self.car.landing_allowed()
            error = np.linalg.norm(p[:2] - self._roof()[:2])
            limit = .08 if phase == 'LANDING' or self.drone.s.land_requested else .05
            if error > limit:
                raise MissionAbort('车顶降落偏差 %.1f mm，超过 %.0f mm' % (1e3 * error, 1e3 * limit))
        self.winch.guard()

    def _prepare_route(self):
        from .car import rotate

        backend = self.car.backend
        reply = self.drone.service_call('prepare_motion', backend.prepare_motion,
                                        guard=self.ctx.guard, mode=self.car_mode,
                                        distance=1., lease_id=backend.lease_id)
        if not reply.success:
            raise MissionAbort(reply.message)
        start = np.asarray(reply.start_xyyaw)
        if self.car_start is not None:
            if (np.linalg.norm(start[:2] - self.car_start[:2]) > .02
                    or abs(wrap(start[2] - self.car_start[2])) > math.radians(2.)):
                raise MissionAbort('M65 起飞后偏离地面预检起点')
        report = json.loads(reply.report_json)
        xy = np.asarray(report['plan_map'])
        # Check against the first pose's nominal heading and each nondegenerate
        # segment heading, so a small local steering arc is included.
        path = [self._roof(start)]
        for a, b in zip(xy, xy[1:]):
            delta = b - a
            tangent = math.atan2(delta[1], delta[0]) if np.linalg.norm(delta) >= .05 else start[2]
            path.extend((self._roof(np.r_[a, tangent]), self._roof(np.r_[b, tangent]),
                         self._roof(np.r_[b, start[2]])))
        endpoint = self._roof(reply.goal_xyyaw)
        path.append(endpoint)
        r, t = self.drone.reference
        if any((r @ p + t)[2] > MAX_MAP_Z for p in path):
            raise MissionAbort('预计空中走廊超过地图限高')
        self.drone.check_targets_bounds(path, ['车顶走廊'] * len(path))
        if self.drone.s.phase == 'ROUTE':
            path.insert(0, self.drone.pose()[0])
        if self.drone.s.phase == 'PREFLIGHT':
            self.grid.check_entry(path, self.drone, self.ctx.guard, warmup=True)
            self.entry_path = path
        else:
            result = self.drone.service_call('check_trajectory', self.grid.path, path_of(path), guard=self.ctx.guard)
            if not result.valid:
                raise MissionAbort('空中走廊预检未通过：' + result.reason)
        axis = np.linalg.solve(self.car.car_from_odom[:2, :2], rotate([1., 0.], start[2]))
        self.journal.flight.setdefault('routes', []).append(dict(
            phase=self.drone.s.phase, car=report, takeoff_yaw=self.home_yaw,
            corridor_odom=[p.tolist() for p in path]))
        self.journal.save()
        return start, axis / np.linalg.norm(axis)

    def _before_capture(self):
        # test5 starts wherever the car is parked.
        pass

    def _park_heading(self, parked):
        return self.home_yaw

    def _execute(self):
        self.ctx.phase('PREFLIGHT')
        verify_vertical_profile(self.drone, Namespace(height=self.height, land_vel=self.land_vel), self.journal)
        self.drone.require_disarmed_ground_start()
        self._before_capture()
        self.journal.flight['grid_namespace'] = self.grid.name
        self.grid.start(self.ctx.guard)
        r, t = self.drone.freeze_reference()
        self.car.bind_drone_frame(self.drone.reference)
        self.home, self.home_yaw, _ = self.drone.pose()
        self.car_start = self.car.capture(self.distance)
        self.car.capture_roof_offset(self.home, self.home_yaw, self.car_start, max_yaw_diff_deg=5.)
        self.follow.setup()
        self._wait(lambda: self._inputs_ready(), 3., '未获得已对时的车位姿和车速')
        self._ground_check()
        self._prepare_route()
        takeoff = self.home + [0., 0., self.height]
        say('M65 电机锁已关闭，%s及净空通过' % self.route_label)
        self.drone.wait_arm(self.arm_prompt, test_name=self.task,
                            guard=self.ctx.guard, ground_check=self._ground_check)
        self.drone.takeoff(self.height, (r @ takeoff + t)[2], delay_s=self.delay_s,
                           min_odom_z=self.home[2] + .30, test_name=self.task,
                           guard=self.ctx.guard, pre_takeoff_check=self.winch.require_ready,
                           clearance_check=lambda: self.grid.check_entry(self.entry_path, self.drone, self.ctx.guard))
        self.drone.hover(self.hover_s, test_name=self.task, guard=self.ctx.guard)
        self.ctx.phase('ROUTE')
        _, axis = self._prepare_route()
        self.follow.start(self.home[2], self.home_yaw, axis, self.ctx.guard)
        self._wait(lambda: self.follow.clearance_ready.is_set()
                   and self.drone.s.get('gateway_status', 'roof_follow_streaming') is True
                   and self.drone.s.get('gateway_status', 'follow_profile') == self.follow.profile,
                   1.5, '未确认网关随动配置、指令流和运行期净空')
        self.journal.flight['gateway_follow_profile'] = self.follow.profile
        self.drone.wait_settled(self._roof, .05, height_ref_z=self.home[2], target_height=self.height,
                                yaw_ref=self.home_yaw, seconds=.20, speed_limit=.10,
                                guard=self.ctx.guard, timeout_s=3., stopped=False)
        parked = self.car.go_to(self.ctx.guard, distance=self.distance)
        self.car.landing_allowed()
        say('M65 已到达 %s 并复核停车，等待飞机对准车顶' % self.destination)
        self.journal.flight['m65'] = self.car.report
        landing_yaw = self._park_heading(parked)
        self.follow.parked = self._roof(parked)
        self._wait(lambda: np.linalg.norm(self.follow.reference[1]) <= .01
                   and np.linalg.norm(self.follow.reference[0] - self.follow.parked[:2]) <= .015,
                   10., '停车后随动参考未对准')
        self.drone.wait_settled(self._roof, .05, height_ref_z=self.home[2], target_height=self.height,
                                yaw_ref=landing_yaw, seconds=0., speed_limit=.10,
                                guard=self.ctx.guard, stopped=False)
        self.follow.finish(self.ctx.guard)
        self._record_follow()
        self.drone.anchor_hold(self._roof()[:2], landing_yaw, guard=self.ctx.guard)
        self.drone.wait_settled(self._roof, .05, height_ref_z=self.home[2], target_height=self.height,
                                yaw_ref=landing_yaw, seconds=1., speed_limit=.10,
                                guard=self.ctx.guard, stopped=False)
        self.landing_armed = True
        say('[ OK ] 本趟小车已复核停车，允许车顶下降')
        self.drone.land(test_name=self.task, guard=self.ctx.guard,
                        pre_land_check=self.car.landing_allowed, prepare_mode='ready_only')
        self.landing_armed = False
        self._wait(lambda: (self.drone.fc.on_ground() and not self.drone.s.fcu.armed
                            and self.drone.s.fcu.mode == 'POSCTL'), 8., '着地上锁后未确认 POSCTL')

    def _create_records(self):
        self.journal.create(self.out_dir, self.task, self.drone.cfg['map_id'], self.drone.real,
                            extra_flight=dict(car_mode=self.car_mode, follow_profile=self.follow.profile, distance_m=self.distance,
                                              height_m=self.height, land_vel_mps=self.land_vel))

    def run_once(self):
        return self.ctx.run_once(self._execute, create_records=self._create_records)
