"""Mission lifecycle shared by both M65 navigation modes."""
from orange_gates import LIMITS
FOLLOW = LIMITS['follow']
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
from .runtime import MissionAbort, MissionContext, check_map_height, say


class FollowSupport:
    """Shared telemetry checks, fault reporting and concurrent stop for moving-roof missions."""

    def _abort(self, reason):
        flight = self.journal.flight
        if flight is not None and flight.get('end') != 'INTERRUPTED':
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
        wait_started = time.monotonic()
        thread.join(LIMITS['car']['stop_wait_s'])
        if not outcome:
            self.ctx.warn('0818', '停车复核超时', source='M29', metric='stop_wait', actual=time.monotonic() - wait_started,
                          limit=LIMITS['car']['stop_wait_s'], unit='s')
        g = self.drone.s.st.get('gateway_status', {})
        cancel = g.get('first_follow_cancel') or g.get('first_cancel')
        if flight is not None and cancel:
            flight['gateway_first_cancel'] = g['first_cancel']
            flight['gateway_first_follow_cancel'] = g.get('first_follow_cancel')
            flight['gateway_cancel_count'] = g.get('cancel_count')
            if (flight.get('first_fault') and cancel.get('during_follow') and cancel['ros'] <= (flight.get('end_ros') or 0.)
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
        if isinstance(getattr(self.follow, 'carry_samples', None), list) and self.follow.carry_samples:
            self.journal.flight['carry_samples'] = list(self.follow.carry_samples)
        self.journal.flight['follow'] = dict(
            columns=['ros_time', 'along_m', 'cross_m', 'roof_mps', 'reference_mps', 'drone_mps',
                     'pose_age_s', 'twist_age_s'] + self.extra_columns,
            samples=samples, metrics=summarize(samples))

    def _wait(self, condition, limit, reason, *, source='F29', code='0876'):
        started = time.monotonic()
        deadline = started + limit
        while time.monotonic() < deadline:
            self.ctx.guard()
            if condition():
                return
            time.sleep(.02)
        if self.drone.s.phase == 'LANDING' and self.drone.fc.on_ground() and not self.drone.s.fcu.armed and self.car.arrived:
            self.ctx.warn('0821', reason, source='F32', metric='wait_elapsed', actual=time.monotonic()-started, limit=limit, unit='s')
            return
        timing = dict(metric='wait_elapsed', actual=time.monotonic()-started, limit=limit, unit='s')
        if source == 'F02':
            self.ctx.record_state(source, reason, **timing)
        else:
            self.ctx.warn(code, reason, source=source, **timing)
        while True:
            self.ctx.guard()
            if condition():
                return
            time.sleep(.04)

    def _inputs_ready(self, z=None):
        try:
            self.follow.require_inputs(self.home[2] if z is None else z)
            return True
        except MissionAbort:
            return False

    def _ground_check(self):
        p, yaw, speed = self.drone.pose()
        speed_ready = self._ground_speed_ready(speed)
        valid = True
        for key, label, actual, unit in (
                ('ground_motion_m', '起飞点位移', float(np.linalg.norm(p - self.home)), 'm'),
                ('ground_yaw_deg', '起飞朝向变化', math.degrees(abs(wrap(yaw - self.home_yaw))), '°')):
            limit = LIMITS['readiness'][key]
            if actual > limit:
                valid = False
                extra = dict(metric=key, actual=actual, limit=limit, unit=unit)
                if self.drone.s.phase in ('PREFLIGHT', 'WAIT_ARM'):
                    self.ctx.record_state('F08', '等待重新确认' + label, **extra)
                else:
                    self.ctx.warn('0871', label + '超限，等待人工处置', source='D20', **extra)
        return p if valid and speed_ready else None

    def _ground_speed_ready(self, speed):
        if speed > FOLLOW['ground_speed_mps']:
            reason = '归位前飞机未停稳' if self.home is None else '地面预检后飞机未停稳'
            self.ctx.warn('0829', reason, source='F01', metric='ground_speed', actual=speed,
                          limit=FOLLOW['ground_speed_mps'], unit='m/s')
            return False
        return True

    def _capture_when_ready(self, *, before_approach=False):
        # Only the successful sample becomes the reference for this stage.
        while True:
            p, yaw, speed = self.drone.pose()
            pose = self.car.check()
            offset = self.car.capture_roof_offset(p, yaw, pose, warn=self.ctx.warn)
            ready = self._ground_speed_ready(speed) and offset is not None
            if offset is not None and before_approach:
                for axis, value, limit in zip('xy', offset, (.325, .275)):
                    if abs(value) > limit:
                        self.ctx.warn('0831', '飞机实测位置超出 M65 车顶投影，等待复核', source='F01',
                                      metric='roof_offset_' + axis, actual=abs(value), limit=limit, unit='m')
                        ready = False
            if ready and self.car.stopped():
                return p, yaw, pose
            self.ctx.guard()
            time.sleep(.04)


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

    def _guard(self):
        self.follow.guard()
        if self.home is None:
            return
        phase = self.drone.s.phase
        r, t = self.drone.reference
        p, yaw, _ = self.drone.pose()
        actual_z = float((r @ p + t)[2])
        check_map_height(actual_z, MAX_MAP_Z)
        gap = MAX_MAP_Z-actual_z
        if gap < LIMITS['navigation']['boundary_warn_m']:
            self.ctx.warn('0506', '接近室内地图限高', source='F17', metric='map_height_gap', actual=gap,
                          limit=LIMITS['navigation']['boundary_warn_m'], minimum=True, unit='m')
        self.car.check()
        self.winch.guard()
        if phase in ('COUNTDOWN', 'OFFBOARD_ENTRY') and not self.ctx.waiting_for_operator:
            if self._ground_check() is None:
                self.ctx.wait_for_operator('地面起飞条件已失效，本次解锁不再触发起飞')

    def _prepare_route(self):
        from .car import rotate

        backend = self.car.backend
        reply = self.drone.service_call('prepare_motion', backend.prepare_motion,
                                        guard=self.ctx.guard, mode=self.car_mode,
                                        distance=1., lease_id=backend.lease_id)
        if not reply.success:
            raise MissionAbort(reply.message)
        start = np.asarray(reply.start_xyyaw)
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
        self.car.capture(self.distance)
        self.home, self.home_yaw, self.car_start = self._capture_when_ready()
        self.follow.setup()
        self._wait(lambda: self._inputs_ready(), LIMITS['readiness']['carry_wait_s'], '未获得已对时的车位姿和车速',
                   source='F02')
        while self._ground_check() is None:
            self.ctx.guard()
            time.sleep(.04)
        self._prepare_route()
        takeoff = self.home + [0., 0., self.height]
        say('M65 电机锁已关闭，%s及净空通过' % self.route_label)
        self.drone.wait_arm(self.arm_prompt, test_name=self.task,
                            guard=self.ctx.guard, ground_check=self._ground_check)
        self.drone.takeoff(self.height, (r @ takeoff + t)[2], delay_s=self.delay_s,
                           min_odom_z=self.home[2] + LIMITS['takeoff']['min_height_m'], test_name=self.task,
                           guard=self.ctx.guard, pre_takeoff_check=self.winch.require_ready,
                           clearance_check=lambda: self.grid.check_entry(self.entry_path, self.drone, self.ctx.guard))
        self.drone.hover(self.hover_s, test_name=self.task, guard=self.ctx.guard)
        self.ctx.phase('ROUTE')
        _, axis = self._prepare_route()
        self.follow.start(self.home[2], self.home_yaw, axis, self.ctx.guard)
        self._wait(lambda: self.follow.clearance_ready.is_set()
                   and self.drone.s.get('gateway_status', 'roof_follow_streaming') is True
                   and self.drone.s.get('gateway_status', 'follow_profile') == self.follow.profile,
                   FOLLOW['handoff_timeout_s'], '未确认网关随动配置、指令流和运行期净空', source='F19', code='0815')
        self.journal.flight['gateway_follow_profile'] = self.follow.profile
        self.drone.wait_settled(self._roof, LIMITS['roof_landing']['alignment_xy_m'], height_ref_z=self.home[2], target_height=self.height,
                                yaw_ref=self.home_yaw, seconds=FOLLOW['dispatch_settle_s'],
                                speed_limit=LIMITS['roof_landing']['alignment_speed_mps'],
                                guard=self.ctx.guard, timeout_s=FOLLOW['dispatch_timeout_s'], alignment_code='0814', stopped=False)
        parked = self.ctx.move_car(self.car, self.winch, follow=self.follow, grid=self.grid, distance=self.distance)
        self.car.landing_allowed()
        say('M65 已到达 %s 并复核停车，等待飞机对准车顶' % self.destination)
        self.journal.flight['m65'] = self.car.report
        landing_yaw = self._park_heading(parked)
        self.follow.parked = self._roof(parked)
        self._wait(lambda: np.linalg.norm(self.follow.reference[1]) <= FOLLOW['park_speed_mps']
                   and np.linalg.norm(self.follow.reference[0] - self.follow.parked[:2]) <= FOLLOW['park_error_m'],
                   FOLLOW['park_timeout_s'], '停车后随动参考未对准')
        self.drone.wait_settled(self._roof, LIMITS['roof_landing']['alignment_xy_m'], height_ref_z=self.home[2], target_height=self.height,
                                yaw_ref=landing_yaw, seconds=0.,
                                yaw_limit_deg=LIMITS['roof_landing']['alignment_yaw_deg'],
                                speed_limit=LIMITS['roof_landing']['alignment_speed_mps'],
                                guard=self.ctx.guard, stopped=False)
        self.follow.finish(self.ctx.guard)
        self._record_follow()
        say('[ OK ] 本趟小车已复核停车，允许车顶下降')
        self.ctx.skills.land_on_roof(self._roof, landing_yaw, check_parked=self.car.landing_allowed,
                                     roof_map_z=(r @ self.home + t)[2])
        self._wait(lambda: (self.drone.fc.on_ground() and not self.drone.s.fcu.armed
                            and self.drone.s.fcu.mode == 'POSCTL'), LIMITS['landing']['posctl_timeout_s'], '着地上锁后未确认 POSCTL', code='0821')

    def _create_records(self):
        self.journal.create(self.out_dir, self.task, self.drone.cfg['map_id'], self.drone.real,
                            extra_flight=dict(car_mode=self.car_mode, follow_profile=self.follow.profile, distance_m=self.distance,
                                              height_m=self.height, land_vel_mps=self.land_vel))

    def run_once(self):
        return self.ctx.run_once(self._execute, create_records=self._create_records)
