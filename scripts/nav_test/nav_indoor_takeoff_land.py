#!/usr/bin/env python3
"""Single, pilot-armed vertical flight above the measured indoor takeoff point (composable L3 SDK)."""
import argparse
import math
from pathlib import Path
import time

import numpy as np
import rospy

from drone_navigation.core import check_goal_bounds, wrap
from mission_sdk import DroneSkill, FlightJournal, MissionAbort, MissionContext, WinchSkill
import nav_outdoor_full as _nav_full
from nav_outdoor_full import Stopped, run_full, say
from vertical_profile import MAP, MAX_MAP_Z, PARAMETERS, TASK, arguments, validate

_REAL_TIME = time


def verify_vertical_profile(drone, args, journal, *, expected_map=None):
    """Shared ground configuration check for indoor vertical & tether missions."""
    map_name = MAP if expected_map is None else expected_map
    if getattr(args, 'no_planner', False) and drone.s.get('gateway_status', 'allow_planner_motion') is not False:
        raise MissionAbort('固定锚点底座未确认禁用规划运动')
    configured = drone.cfg.get('vertical_test_land_vel')
    reported = drone.s.get('gateway_status', 'vertical_test_land_vel')
    if configured != args.land_vel or reported != args.land_vel:
        raise MissionAbort(f'降落速度不一致（m/s）：任务 {args.land_vel}，配置 {configured}，网关 {reported}')
    if (Path(drone.cfg['map_id']).name != map_name
            or drone.cfg.get('vertical_test_guard') is not True
            or drone.cfg.get('takeoff_height') != args.height
            or drone.s.get('gateway_status', 'vertical_test_height') != args.height
            or drone.cfg.get('max_vel_z') != 0.3
            or drone.cfg.get('max_acc_z') != 0.3
            or drone.cfg.get('allow_unknown_above') is not False):
        raise MissionAbort('室内地图、网关起飞高度或竖直限制与本趟配置不一致')
    journal.flight['MPC_TKO_RAMP_T'] = drone.sample_param('MPC_TKO_RAMP_T', timeout_s=1.0)
    journal.save()


class VerticalFlight:
    """tether_test1 / indoor vertical takeoff-hover-land composed from DroneSkill + WinchSkill."""

    test_name = record_prefix = TASK
    record_parameters = tuple(PARAMETERS)
    route = names = holds = ()
    dynamic_route = False

    def __init__(self, args, cfg, state, buf, prepare, check, client, fc,
                 prepare_takeoff=None, takeoff=None, land=None, set_mode=None):
        self.a = args
        self.cfg = cfg
        self.s = state
        self.fc = fc
        self.tether_fixed = bool(getattr(args, 'tether_fixed', False))
        self.home = None
        self.home_yaw = None

        clock = time if time is not _REAL_TIME else _nav_full.time
        self.journal = FlightJournal(clock=clock)
        self.drone = DroneSkill(
            cfg, state, buf, fc,
            prepare=prepare, check=check, client=client,
            prepare_takeoff=prepare_takeoff, takeoff=takeoff, land=land, set_mode=set_mode,
            journal=self.journal,
            real_output=not bool(getattr(args, 'preview', False)),
            use_planner=not bool(getattr(args, 'no_planner', False)),
            clock=clock,
            say_fn=say,
        )
        self.winch_skill = WinchSkill(
            anchor_mode='fixed',
            enabled=self.tether_fixed,
            state=state,
            clock=clock,
        )
        self.ctx = MissionContext(self.test_name, self.drone, self.journal, clock=clock, say_fn=say)
        self.fc.before_takeoff_airborne = self._on_early_liftoff
        self.ctx.add_input_check(self.winch_skill.problem)
        self.ctx.add_runtime_guard(self._guard_vertical_and_winch)
        self.ctx.add_abort_hook(self._on_abort)
        self.ctx.add_cleanup_hook(self.winch_skill.close)

    # ------------------------------------------------------------------ Compatibility views ---

    @property
    def flight(self):
        return self.journal.flight

    @property
    def record(self):
        return self.journal.record

    @property
    def flight_path(self):
        return self.journal.flight_path

    @property
    def record_path(self):
        return self.journal.record_path

    @property
    def winch(self):
        return self.winch_skill.status

    @property
    def winch_owner(self):
        return self.winch_skill.owner

    @property
    def permit(self):
        return self.winch_skill.permit

    def on_winch(self, message):
        self.winch_skill.on_status(message)

    def inputs_problem(self):
        with self.s.lock:
            return self.ctx.inputs_problem()

    def dispatch_takeoff(self, service):
        return self.drone.dispatch_takeoff(service, pre_check=self.winch_skill.require_ready)

    # ------------------------------------------------------------------ Geometry & Guards ---

    def _on_early_liftoff(self):
        if self.s.phase in ('COUNTDOWN', 'OFFBOARD_ENTRY', 'TAKEOFF'):
            self.s.stop('发出起飞请求前已离地')

    def _remember_home(self, position, yaw):
        self.home, self.home_yaw = position.copy(), yaw
        r, t = self.drone.reference
        self.journal.flight.update(
            home_odom=position.tolist(),
            home_map=(r @ position + t).tolist(),
            home_yaw_rad=yaw,
        )

    def _ground_geometry(self):
        p, yaw, speed = self.s.pose()
        if speed > 0.1:
            raise MissionAbort('地面未静止')
        if self.home is None:
            self._remember_home(p, yaw)
        elif np.linalg.norm(p - self.home) > 0.05:
            raise MissionAbort('地面预检后起飞位置移动超过 5 cm')
        return p

    def _expected_takeoff_map_z(self):
        return self.journal.flight['home_map'][2] + self.drone.reference[0][2, 2] * self.a.height

    def _check_takeoff_endpoint(self, phase):
        target = self.home.copy()
        target[2] += self.a.height
        rise = float(target[2] - self.home[2])
        self.journal.flight[phase + '_takeoff_endpoint'] = dict(
            home_odom_z=float(self.home[2]),
            target_odom_z=float(target[2]),
            relative_height_m=rise,
        )
        if rise < PARAMETERS['height']['min'] - 1e-9:
            raise MissionAbort('预计起飞终点相对平台高度不足')
        if self._expected_takeoff_map_z() > MAX_MAP_Z:
            raise MissionAbort('预计起飞终点超过室内地图限高 1.70 m')
        return target

    def _guard_vertical_and_winch(self):
        if self.home is None:
            return
        p, _, _ = self.s.pose()
        if self.s.phase in ('COUNTDOWN', 'OFFBOARD_ENTRY'):
            self._ground_geometry()
        if self.s.phase in ('TAKEOFF', 'HOVER', 'LAND_REQUEST', 'LANDING'):
            drift = float(np.linalg.norm(p[:2] - self.home[:2]))
            self.journal.flight['max_horizontal_drift_m'] = max(
                drift, self.journal.flight['max_horizontal_drift_m']
            )
            if drift > 0.15:
                raise MissionAbort('原地起降水平偏移 %.3f m，超过 0.15 m' % drift)
            if (self.drone.reference[0] @ p + self.drone.reference[1])[2] > MAX_MAP_Z:
                raise MissionAbort('超过室内地图限高 1.70 m')
        self.winch_skill.guard()

    def _check_hover_stable(self):
        p, yaw, speed = self.s.pose()
        if (abs(p[2] - self.home[2] - self.a.height) > 0.10
                or speed > 0.1
                or abs(wrap(yaw - self.home_yaw)) > math.radians(5)):
            raise MissionAbort('原地悬停高度、速度或航向未稳定，取消慢降')

    def _on_abort(self, reason):
        self.winch_skill.publish_permit(False)
        say('原地起降中止：' + reason)

    # ------------------------------------------------------------------ Composable Mission ---

    def _create_records(self):
        self.journal.create(
            self.a.out,
            self.test_name,
            self.cfg['map_id'],
            self.drone.real,
            extra_flight=dict(
                parameters={key: getattr(self.a, key) for key in self.record_parameters},
                tether_fixed=self.tether_fixed,
                max_horizontal_drift_m=0.0,
                MPC_TKO_RAMP_T=None,
            ),
        )

    def _execute(self):
        # 1. Ground preflight & reference freeze
        self.ctx.phase('PREFLIGHT')
        verify_vertical_profile(self.drone, self.a, self.journal)
        self.ctx.guard()
        self.drone.require_disarmed_ground_start()
        r, t = self.drone.freeze_reference()
        start_pos = self._ground_geometry()
        expected = self._check_takeoff_endpoint('preflight')
        self.drone.check_targets_bounds([expected], ['预计起飞终点'])
        self.drone.check_ground_map(
            [expected], ['预计起飞终点'], start_pos,
            guard=self.ctx.guard, ground_check=self._ground_geometry,
        )
        self.journal.record.update(
            goals_odom=[], goal_yaw_odom_deg=[],
            transform_rotation=r.tolist(), transform_translation=t.tolist(),
            max_vel=self.cfg['max_vel'], max_acc=self.cfg['max_acc'],
        )
        self.journal.flight.update(
            transform_rotation=r.tolist(), transform_translation=t.tolist(),
            start_ground=self.drone.snapshot(),
            goal_record=Path(self.journal.record_path).name,
        )
        self.journal.save()

        # 2. Wait for pilot arming in POSCTL on ground
        with self.s.lock:
            self.winch_skill.require_ready()
        ready = '固定锚点绞盘已就绪。' if self.tether_fixed else ''
        prompt = ready + '起飞点预检通过。通道 6 开录包，在 POSCTL 地面人工解锁，本次只原地起降一趟。'
        self.drone.wait_arm(prompt, test_name=self.test_name, guard=self.ctx.guard, ground_check=self._ground_geometry)
        p, yaw, _ = self.s.pose()
        self._remember_home(p, yaw)
        min_odom_z = float(p[2]) + PARAMETERS['height']['min']
        self.drone.check_targets_bounds([self._check_takeoff_endpoint('armed')], ['解锁时预计起飞终点'])
        self.journal.save()

        # 3. Takeoff -> Hover -> Slow OFFBOARD Land
        self.drone.takeoff(
            self.a.height,
            self._expected_takeoff_map_z(),
            delay_s=self.a.delay,
            min_odom_z=min_odom_z,
            test_name=self.test_name,
            guard=self.ctx.guard,
            pre_takeoff_check=self.winch_skill.require_ready,
            on_stable=lambda pos: self.journal.flight.__setitem__(
                'takeoff_stable_relative_height_m', float(pos[2] - self.home[2])
            ),
        )
        self.ctx.phase('HOVER')
        self.journal.flight['hover_start_wall'] = time.time()
        try:
            self.drone.pause(self.a.hover, guard=self.ctx.guard)
            self._check_hover_stable()
            self.journal.flight['hover_completed'] = True
        finally:
            self.journal.flight['hover_end_wall'] = time.time()
            self.journal.save()

        self.drone.land(
            test_name=self.test_name,
            guard=self.ctx.guard,
            pre_land_check=self._check_hover_stable,
            prepare_mode='ready_only',
        )
        self.journal.record.update(end='SUCCEEDED', end_wall=time.time())
        self.journal.save()

    def run_once(self):
        return self.ctx.run_once(self._execute, create_records=self._create_records)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    arguments(parser)
    parser.add_argument('--tether-fixed', action='store_true')
    parser.add_argument('--attach-base', action='store_true',
                        help='附着到无 EGO 底座（tether_fixed_base），跳过 /drone_nav/check_trajectory 体素预检')
    parser.add_argument('--out', required=True)
    a = parser.parse_args(rospy.myargv()[1:])
    validate({key: getattr(a, key) for key in PARAMETERS})
    a.preview = False
    a.no_planner = bool(a.attach_base)
    a.tether_fixed = a.tether_fixed or a.attach_base
    return run_full(a, VerticalFlight, TASK)


if __name__ == '__main__':
    try:
        raise SystemExit(main())
    except (Stopped, ValueError, rospy.ROSException) as error:
        say('原地起降中止：' + str(error))
        raise SystemExit(1)
