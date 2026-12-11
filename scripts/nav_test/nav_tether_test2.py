#!/usr/bin/env python3
"""飞行与 M65 单目标跟进，停车后以实测车姿重建车顶落点（组合式 L3 SDK 实现）。"""
import argparse
import math
from pathlib import Path
import signal
import time

import numpy as np
import rospy

from drone_navigation.core import check_goal_bounds, wrap
from mission_sdk import (
    CarSkill,
    DroneSkill,
    FlightJournal,
    MissionAbort,
    MissionContext,
    WinchSkill,
    compute_target_above_car,
)
import nav_indoor_takeoff_land as vertical
from nav_outdoor_full import run_full, say
from tether_test2_entry import interrupt_task, open_trip
from vertical_profile import FOLLOW_PARAMETERS, MAX_MAP_Z, PARAMETERS, TETHER_FOLLOW, arguments, validate_web


FORWARD_XY_TOLERANCE = 0.10
ROOF_XY_TOLERANCE = 0.05
ROOF_SETTLE_SEC = 1.0
HOVER_SPEED_LIMIT = 0.10
FOLLOW_XY_TOLERANCE = 0.15
FOLLOW_SPEED_LIMIT = 0.20


class FollowFlight:
    """tether_test2 mission composed from DroneSkill + CarSkill + WinchSkill (no inheritance)."""

    test_name = record_prefix = TETHER_FOLLOW
    record_parameters = (*PARAMETERS, 'distance')
    route = ()
    dynamic_route = True

    def __init__(self, args, cfg, state, buf, prepare, check, client, fc,
                 prepare_takeoff=None, takeoff=None, land=None, set_mode=None):
        self.a = args
        self.cfg = cfg
        self.s = state
        self.fc = fc
        self.home = None
        self.home_yaw = None
        self.roof_offset = None
        self.forward_goal = None
        self.landing_goal = None
        self.car_from_odom = None
        self.step = ''
        self.aligned = False

        self.journal = FlightJournal(clock=time)
        self.drone = DroneSkill(
            cfg, state, buf, fc,
            prepare=prepare, check=check, client=client,
            prepare_takeoff=prepare_takeoff, takeoff=takeoff, land=land, set_mode=set_mode,
            journal=self.journal,
            real_output=not bool(getattr(args, 'preview', False)),
            use_planner=True,
            clock=time,
            say_fn=say,
        )
        self.winch_skill = WinchSkill(
            anchor_mode='car',
            enabled=True,
            state=state,
            clock=time,
        )
        if getattr(args, 'attach_base', False):
            self.car_skill = CarSkill.from_base(
                args.frames,
                heartbeat_timeout_s=getattr(args, 'car_hb_timeout', 0.8),
                task_id=self.test_name,
                map_name=vertical.MAP,
            )
        else:
            self.car_skill = CarSkill.from_legacy(args.frames, open_fn=open_trip)
        self.car = self.car_skill.backend
        self.site = self.car_skill.site

        self.ctx = MissionContext(self.test_name, self.drone, self.journal, clock=time, say_fn=say)
        self.fc.before_takeoff_airborne = self._on_early_liftoff
        self.ctx.add_input_check(self.winch_skill.problem)
        self.ctx.add_input_check(self.car_skill.problem)
        self.ctx.add_runtime_guard(self._guard_follow_and_winch)
        self.ctx.add_abort_hook(self._on_abort)
        self.ctx.add_cleanup_hook(self.car_skill.close)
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

    def target_above(self, car):
        return compute_target_above_car(
            self.car_from_odom, self.roof_offset, self.home[2], self.a.height, car
        )

    # ------------------------------------------------------------------ Geometry & Guards ---

    def _on_early_liftoff(self):
        if self.s.phase in ('COUNTDOWN', 'OFFBOARD_ENTRY', 'TAKEOFF'):
            self.s.stop('发出起飞请求前已离地')

    def _set_step(self, step):
        self.step = step
        self.journal.flight.setdefault('tether_steps', []).append(dict(step=step, wall=time.time()))
        self.journal.save()
        say('系流test2 动作：' + step)

    def _remember_home(self, position, yaw):
        self.home, self.home_yaw = position.copy(), yaw
        r, t = self.drone.reference
        self.journal.flight.update(
            home_odom=position.tolist(),
            home_map=(r @ position + t).tolist(),
            home_yaw_rad=yaw,
        )
        car = self.car_skill.capture(self.a.distance)
        self.car_from_odom = self.car_skill.bind_drone_frame(self.drone.reference)
        self.roof_offset = self.car_skill.capture_roof_offset(position, yaw, car, max_yaw_diff_deg=5.0)
        self.forward_goal = self.car_skill.forward_goal_odom(self.home, car, self.a.distance, self.a.height)
        self.journal.flight.update(
            roof_offset_car_xy=self.roof_offset.tolist(),
            m65=self.car_skill.report,
            forward_goal_odom=self.forward_goal.tolist(),
        )
        check_goal_bounds([self.forward_goal], self.cfg, ['沿初始车头方向的空中终点'])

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

    def _height_yaw_ok(self, p, yaw, *, yaw_tolerance_deg=5.0):
        return (abs(p[2] - self.home[2] - self.a.height) <= 0.10
                and abs(wrap(yaw - self.home_yaw)) <= math.radians(yaw_tolerance_deg))

    def _guard_follow_and_winch(self):
        if self.home is None:
            return
        p, yaw, speed = self.s.pose()
        if self.s.phase in ('COUNTDOWN', 'OFFBOARD_ENTRY'):
            self._ground_geometry()
        if (self.drone.reference[0] @ p + self.drone.reference[1])[2] > MAX_MAP_Z:
            raise MissionAbort('超过室内地图限高 1.70 m')
        car = self.car_skill.check()
        if self.s.phase in ('TAKEOFF', 'HOVER') and np.linalg.norm(p[:2] - self.home[:2]) > 0.15:
            raise MissionAbort('车顶起飞或悬停期间偏离起飞点')
        if self.s.phase == 'ROUTE':
            if not self._height_yaw_ok(p, yaw, yaw_tolerance_deg=8.0):
                raise MissionAbort('飞机偏离前飞高度或起飞航向')
            d = self.forward_goal[:2] - self.home[:2]
            along = np.clip(np.dot(p[:2] - self.home[:2], d) / np.dot(d, d), 0.0, 1.0)
            if np.linalg.norm(p[:2] - self.home[:2] - along * d) > 0.15:
                raise MissionAbort('飞机偏离前飞直线')
            if self.step == '小车跟进' and (
                np.linalg.norm(p[:2] - self.forward_goal[:2]) > FOLLOW_XY_TOLERANCE + 1e-9
                or speed > FOLLOW_SPEED_LIMIT
            ):
                raise MissionAbort('小车跟进期间飞机未保持到点悬停')
        if self.landing_goal is not None:
            error = np.linalg.norm(p[:2] - self.target_above(car)[:2])
            if error > 0.10 + 1e-9:
                raise MissionAbort('车顶落点误差 %.3f m 超过 10 cm' % error)
            if self.aligned and error > ROOF_XY_TOLERANCE + 1e-9:
                raise MissionAbort('车顶落点误差 %.2f mm 超过下降许可 %.0f mm' % (
                    error * 1000, ROOF_XY_TOLERANCE * 1000
                ))
        self.winch_skill.guard()

    def _check_hover_stable(self):
        p, yaw, speed = self.s.pose()
        if not self._height_yaw_ok(p, yaw) or speed > HOVER_SPEED_LIMIT:
            raise MissionAbort('原地悬停高度、速度或航向未稳定，取消慢降')

    def _pre_land_check(self):
        if not (self.car_skill.arrived and self.car_skill.parked is not None and self.aligned):
            raise MissionAbort('路线没有全部成功，不自动降落')
        self.car_skill.landing_allowed()
        if self.s.pose()[2] > HOVER_SPEED_LIMIT:
            raise MissionAbort('下降请求前飞机未停稳')
        self._check_hover_stable()
        if self.s.phase == 'LAND_REQUEST':
            say('[ OK ] 本趟小车已复核停车，允许车顶下降')

    def _on_abort(self, reason):
        self.winch_skill.publish_permit(False)
        if (self.s.phase == 'PREFLIGHT' and not self.car_skill.sent and self.fc.on_ground()
                and self.s.fcu is not None and not self.s.fcu.armed):
            say('系流test2 中止：%s；地面预检未通过，保持上锁' % reason)
            return
        stop = self.car_skill.stop_and_verify()
        self.journal.flight['car_abort_stop'] = stop
        say('系流test2 中止：%s；禁止自动下降，请飞手接管' % reason)
        say(stop)

    # ------------------------------------------------------------------ Composable Mission ---

    def _create_records(self):
        self.journal.create(
            self.a.out,
            self.test_name,
            self.cfg['map_id'],
            self.drone.real,
            holds=(0.0, 0.0),
            extra_flight=dict(
                parameters={key: getattr(self.a, key) for key in self.record_parameters},
                tether_fixed=False,
                max_horizontal_drift_m=0.0,
                MPC_TKO_RAMP_T=None,
            ),
        )

    def _execute(self):
        # 1. Ground preflight: drone + car plan/clearance check
        self.ctx.phase('PREFLIGHT')
        vertical.verify_vertical_profile(self.drone, self.a, self.journal)
        self.ctx.guard()
        self.drone.require_disarmed_ground_start()
        r, t = self.drone.freeze_reference()
        start_pos = self._ground_geometry()
        expected = self._check_takeoff_endpoint('preflight')
        targets = np.vstack([expected, self.forward_goal])
        names = ['预计起飞终点', '前飞终点']
        self.drone.check_targets_bounds(targets, names)
        self.drone.check_ground_map(
            targets, names, start_pos,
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
        self.car_skill.plan_check(self.ctx.guard, preflight=True)
        self.ctx.guard()
        self.car_skill.require_drive_mode()
        say('地面上锁预检：M65 电机锁已关闭，直达路径及净空通过，飞机前飞停稳后重新规划')

        # 2. Wait for pilot arming & lock armed takeoff home
        prompt = '移动锚点绞盘已就绪。通道 6 开录包，在 POSCTL 地面人工解锁；小车等待飞机前飞停稳。'
        self.drone.wait_arm(prompt, test_name=self.test_name, guard=self.ctx.guard, ground_check=self._ground_geometry)
        p, yaw, _ = self.s.pose()
        self._remember_home(p, yaw)
        min_odom_z = float(p[2]) + PARAMETERS['height']['min']
        self.drone.check_targets_bounds([self._check_takeoff_endpoint('armed')], ['解锁时预计起飞终点'])
        self.journal.save()

        # 3. Takeoff -> Hover -> Forward -> Car Follow -> Roof Align -> Land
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
        self.drone.hover(self.a.hover, test_name=self.test_name, guard=self.ctx.guard)
        self._check_hover_stable()

        self.ctx.phase('ROUTE')
        self._set_step('飞机前飞')
        self.drone.fly_to(
            self.forward_goal, self.home_yaw,
            name='前飞 %g m' % self.a.distance,
            guard=self.ctx.guard,
            check_segment=True,
            max_map_z=MAX_MAP_Z,
        )
        self.drone.wait_settled(
            self.forward_goal, FORWARD_XY_TOLERANCE,
            height_ref_z=self.home[2], target_height=self.a.height,
            yaw_ref=self.home_yaw, seconds=1.0, speed_limit=HOVER_SPEED_LIMIT,
            guard=self.ctx.guard,
        )
        self.journal.flight['forward_settled_wall'] = time.time()

        self._set_step('小车跟进')
        parked = self.car_skill.go_to(lambda: self.ctx.guard(stopped=True))
        self.landing_goal = self.target_above(parked)
        self.journal.flight.update(landing_goal_odom=self.landing_goal.tolist())

        self._set_step('停车对准')
        self.ctx.guard(stopped=True)
        if np.linalg.norm(self.s.pose()[0][:2] - self.landing_goal[:2]) > ROOF_XY_TOLERANCE + 1e-9:
            self.drone.reprepare(guard=self.ctx.guard)
            self.ctx.guard()
            self.drone.fly_to(
                self.landing_goal, self.home_yaw,
                name='车顶落点微调',
                guard=self.ctx.guard,
                check_segment=True,
                max_map_z=MAX_MAP_Z,
                roof_alignment=True,
            )
        roof_target = lambda: self.target_above(self.car_skill.check())
        self.drone.wait_settled(
            roof_target, ROOF_XY_TOLERANCE,
            height_ref_z=self.home[2], target_height=self.a.height,
            yaw_ref=self.home_yaw, seconds=0.0, speed_limit=HOVER_SPEED_LIMIT,
            guard=self.ctx.guard,
        )
        self.drone.reprepare(guard=self.ctx.guard)
        self.drone.anchor_hold(roof_target()[:2], self.home_yaw, guard=self.ctx.guard)
        self.drone.wait_settled(
            roof_target, ROOF_XY_TOLERANCE,
            height_ref_z=self.home[2], target_height=self.a.height,
            yaw_ref=self.home_yaw, seconds=ROOF_SETTLE_SEC, speed_limit=HOVER_SPEED_LIMIT,
            guard=self.ctx.guard, stopped=False,
        )
        self.aligned = True
        self.journal.flight['aligned_wall'] = time.time()
        self.journal.save()

        self.drone.land(
            test_name=self.test_name,
            guard=self.ctx.guard,
            pre_land_check=self._pre_land_check,
            prepare_mode='ready_only',
        )
        self.journal.record.update(end='SUCCEEDED', end_wall=time.time())
        self.journal.save()

    def run_once(self):
        return self.ctx.run_once(self._execute, create_records=self._create_records)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    arguments(parser, FOLLOW_PARAMETERS)
    parser.add_argument('--frames', required=True)
    parser.add_argument('--out', required=True)
    parser.add_argument('--attach-base', action='store_true',
                        help='附着到常驻 L1/L2 底座运行（经 car_motion 与底座接口编排，退出不关底座）')
    parser.add_argument('--car-hb-timeout', type=float, default=0.8,
                        help='--attach-base 模式下 car_motion 任务心跳超时（秒）')
    args = parser.parse_args(rospy.myargv()[1:])
    validate_web(TETHER_FOLLOW, {key: getattr(args, key) for key in FOLLOW_PARAMETERS})
    args.delay = args.hover = 3.0
    args.preview = False
    signal.signal(signal.SIGTERM, interrupt_task)
    signal.signal(signal.SIGHUP, interrupt_task)
    return run_full(args, FollowFlight, TETHER_FOLLOW)


if __name__ == '__main__':
    try:
        raise SystemExit(main())
    except Exception as error:
        say('系流test2 中止：' + str(error))
        raise SystemExit(1)
