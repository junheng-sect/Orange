#!/usr/bin/env python3
"""Composable L3 mission: multi-step continuous follow (N x [drone forward -> car follow] -> roof land)."""
import argparse
import math
from pathlib import Path
import sys
import time

import numpy as np
import rospy

_NT_DIR = str(Path(__file__).resolve().parents[2])
if _NT_DIR not in sys.path:
    sys.path.insert(0, _NT_DIR)

from drone_navigation.core import wrap  # noqa: E402
from mission_sdk import (  # noqa: E402
    MissionAbort,
    MissionContext,
    say,
)
from mission_sdk.entry import run_example, validate_profile
import nav_indoor_takeoff_land as vertical  # noqa: E402
from vertical_profile import MAX_MAP_Z, PARAMETERS  # noqa: E402

TASK_NAME = 'continuous_follow'
FORWARD_XY_TOL = 0.10
ROOF_XY_TOL = 0.05
ROOF_SETTLE_S = 1.0
HOVER_SPEED_LIMIT = 0.10
FOLLOW_XY_TOL = 0.15
FOLLOW_SPEED_LIMIT = 0.20


class ContinuousFollowMission:
    """Multi-step follow mission composed from DroneSkill + CarSkill + WinchSkill + RecorderSession."""

    def __init__(self, *, drone, car, winch, recorder=None, journal=None,
                 height=0.70, step_distance=0.60, steps=2, hover_s=2.0,
                 delay_s=3.0, land_vel=0.10, out_dir='', clock=time, say_fn=say):
        validate_profile(height, hover_s, delay_s, land_vel, step_distance, steps=steps)
        self.drone = drone
        self.car = car
        self.winch = winch
        self.recorder = recorder
        self.journal = journal if journal is not None else drone.journal
        self.height = float(height)
        self.step_distance = float(step_distance)
        self.steps = int(steps)
        self.hover_s = float(hover_s)
        self.delay_s = float(delay_s)
        self.land_vel = float(land_vel)
        self.out_dir = out_dir
        self._clock = clock
        self._say = say_fn

        self.home = None
        self.home_yaw = None
        self.corridor_start = None
        self.corridor_end = None
        self.landing_goal = None
        self.step_label = ''
        self.aligned = False

        self.ctx = MissionContext(TASK_NAME, drone, self.journal, clock=clock, say_fn=say_fn)
        drone.fc.before_takeoff_airborne = self._on_early_liftoff
        self.ctx.add_input_check(self.winch.problem)
        self.ctx.add_input_check(self.car.problem)
        self.ctx.add_runtime_guard(self._guard)
        self.ctx.add_abort_hook(self._on_abort)
        self.ctx.add_cleanup_hook(self.car.close)
        self.ctx.add_cleanup_hook(self.winch.close)
        if self.recorder is not None:
            self.ctx.add_cleanup_hook(self.recorder.close)

    def _on_early_liftoff(self):
        if self.drone.s.phase in ('COUNTDOWN', 'OFFBOARD_ENTRY', 'TAKEOFF'):
            self.drone.s.stop('发出起飞请求前已离地')

    def _ground_check(self):
        p, _, speed = self.drone.s.pose()
        if speed > 0.10:
            raise MissionAbort('地面未静止')
        if self.home is not None and np.linalg.norm(p - self.home) > 0.05:
            raise MissionAbort('地面预检后起飞位置移动超过 5 cm')
        return p

    def _height_yaw_ok(self, p, yaw):
        return (abs(p[2] - self.home[2] - self.height) <= 0.10
                and abs(wrap(yaw - self.home_yaw)) <= math.radians(5))

    def _guard(self):
        if self.home is None:
            return
        p, yaw, speed = self.drone.s.pose()
        if self.drone.s.phase in ('COUNTDOWN', 'OFFBOARD_ENTRY'):
            self._ground_check()
        if (self.drone.reference[0] @ p + self.drone.reference[1])[2] > MAX_MAP_Z:
            raise MissionAbort('超过室内地图限高 1.70 m')
        car_pose = self.car.check()
        if self.drone.s.phase in ('TAKEOFF', 'HOVER') and np.linalg.norm(p[:2] - self.home[:2]) > 0.15:
            raise MissionAbort('起飞或悬停期间偏离起飞点')
        if self.drone.s.phase == 'ROUTE':
            if not self._height_yaw_ok(p, yaw):
                raise MissionAbort('连续跟随期间偏离高度或航向')
            if self.corridor_start is not None and self.corridor_end is not None:
                d = self.corridor_end[:2] - self.corridor_start[:2]
                if float(np.dot(d, d)) > 1e-6:
                    along = np.clip(np.dot(p[:2] - self.corridor_start[:2], d) / np.dot(d, d), 0.0, 1.0)
                    if np.linalg.norm(p[:2] - self.corridor_start[:2] - along * d) > 0.15:
                        raise MissionAbort('飞机偏离本段前飞直线走廊')
            if self.step_label == 'car_follow' and (
                np.linalg.norm(p[:2] - self.corridor_end[:2]) > FOLLOW_XY_TOL + 1e-9
                or speed > FOLLOW_SPEED_LIMIT
            ):
                raise MissionAbort('小车跟进期间飞机未保持到点悬停')
        if self.landing_goal is not None:
            err = np.linalg.norm(p[:2] - self.car.target_above(car_pose, self.home[2], self.height)[:2])
            if err > 0.10 + 1e-9:
                raise MissionAbort('车顶落点误差 %.3f m 超过 10 cm' % err)
            if self.aligned and err > ROOF_XY_TOL + 1e-9:
                raise MissionAbort('车顶落点误差超限（>5 cm）')
        self.winch.guard()

    def _on_abort(self, reason):
        self.winch.publish_permit(False)
        if not (self.drone.s.phase == 'PREFLIGHT' and not self.car.sent
                and self.drone.fc.on_ground() and self.drone.s.fcu and not self.drone.s.fcu.armed):
            stop = self.car.stop_and_verify()
            self.journal.flight['car_abort_stop'] = stop
            self._say(stop)

    def _pre_land_check(self):
        self.car.landing_allowed()
        if self.drone.s.phase == 'LAND_REQUEST':
            self._say('[ OK ] 本趟小车已复核停车，允许车顶下降')

    def _create_records(self):
        self.journal.create(
            self.out_dir, TASK_NAME, self.drone.cfg['map_id'], self.drone.real,
            extra_flight=dict(
                parameters=dict(height=self.height, step_distance=self.step_distance,
                                steps=self.steps, hover=self.hover_s, land_vel=self.land_vel),
                follow_segments=[],
            ),
        )

    def _execute(self):
        self.ctx.phase('PREFLIGHT')
        args_ns = argparse.Namespace(height=self.height, land_vel=self.land_vel, no_planner=False)
        vertical.verify_vertical_profile(self.drone, args_ns, self.journal)
        self.ctx.guard()
        self.drone.require_disarmed_ground_start()
        self.drone.freeze_reference()
        self.car.bind_drone_frame(self.drone.reference)
        p, yaw, _ = self.drone.s.pose()
        self.home, self.home_yaw = p.copy(), yaw
        car0 = self.car.capture(self.step_distance)
        self.car.capture_roof_offset(self.home, self.home_yaw, car0)
        takeoff_pt = self.home + np.array([0.0, 0.0, self.height])
        first_goal = self.car.forward_goal_odom(self.home, car0, self.step_distance, self.height)
        self.drone.check_targets_bounds([takeoff_pt, first_goal], ['起飞终点', '第1段前飞终点'])
        self.drone.check_ground_map(
            [takeoff_pt, first_goal], ['起飞终点', '第1段前飞终点'], self.home,
            guard=self.ctx.guard, ground_check=self._ground_check,
        )
        self.car.plan_check(self.ctx.guard, preflight=True, distance=self.step_distance)
        self.car.require_drive_mode()

        self.drone.wait_arm(
            '连续跟随预检通过（%d 段 × %.2f m），POSCTL 地面人工解锁' % (self.steps, self.step_distance),
            test_name=TASK_NAME, guard=self.ctx.guard, ground_check=self._ground_check,
        )
        p, yaw, _ = self.drone.s.pose()
        self.home, self.home_yaw = p.copy(), yaw
        car0 = self.car.capture(self.step_distance)
        self.car.capture_roof_offset(self.home, self.home_yaw, car0)
        home_map_z = float((self.drone.reference[0] @ self.home + self.drone.reference[1])[2])
        expected_map_z = home_map_z + float(self.drone.reference[0][2, 2]) * self.height
        if expected_map_z > MAX_MAP_Z:
            raise MissionAbort('预计起飞终点超过室内地图限高 1.70 m')

        self.drone.takeoff(
            self.height, expected_map_z,
            delay_s=self.delay_s, min_odom_z=float(self.home[2]) + PARAMETERS['height']['min'],
            test_name=TASK_NAME, guard=self.ctx.guard, pre_takeoff_check=self.winch.require_ready,
        )
        self.drone.hover(self.hover_s, test_name=TASK_NAME, guard=self.ctx.guard)

        self.ctx.phase('ROUTE')
        current_car = car0
        for idx in range(1, self.steps + 1):
            if idx > 1:
                self.drone.reprepare(guard=self.ctx.guard)
            base_odom = self.drone.s.pose()[0].copy()
            seg_goal = self.car.forward_goal_odom(
                self.car.target_above(current_car, self.home[2], self.height),
                current_car, self.step_distance, 0.0,
            )
            self.corridor_start, self.corridor_end = base_odom, seg_goal
            self.step_label = 'drone_forward'
            self.drone.fly_to(
                seg_goal, self.home_yaw,
                name='连续跟随 #%d 前飞 %.2f m' % (idx, self.step_distance),
                guard=self.ctx.guard, check_segment=True, max_map_z=MAX_MAP_Z,
            )
            self.drone.wait_settled(
                seg_goal, FORWARD_XY_TOL,
                height_ref_z=self.home[2], target_height=self.height,
                yaw_ref=self.home_yaw, seconds=1.0, speed_limit=HOVER_SPEED_LIMIT,
                guard=self.ctx.guard,
            )
            self.step_label = 'car_follow'
            parked = self.car.go_to(lambda: self.ctx.guard(stopped=True), distance=self.step_distance)
            current_car = parked
            self.journal.flight['follow_segments'].append(dict(
                segment=idx, forward_goal_odom=seg_goal.tolist(), parked_map=parked.tolist(),
            ))
            self.journal.save()

        self.step_label = 'roof_align'
        self.corridor_start = self.corridor_end = None
        self.landing_goal = self.car.target_above(current_car, self.home[2], self.height)
        self.journal.flight['landing_goal_odom'] = self.landing_goal.tolist()
        if np.linalg.norm(self.drone.s.pose()[0][:2] - self.landing_goal[:2]) > ROOF_XY_TOL + 1e-9:
            self.drone.reprepare(guard=self.ctx.guard)
            self.drone.fly_to(
                self.landing_goal, self.home_yaw,
                name='末段车顶落点微调', guard=self.ctx.guard, check_segment=True, max_map_z=MAX_MAP_Z,
            )
        roof_fn = lambda: self.car.target_above(self.car.check(), self.home[2], self.height)
        self.drone.wait_settled(
            roof_fn, ROOF_XY_TOL, height_ref_z=self.home[2], target_height=self.height,
            yaw_ref=self.home_yaw, seconds=0.0, speed_limit=HOVER_SPEED_LIMIT, guard=self.ctx.guard,
        )
        self.drone.reprepare(guard=self.ctx.guard)
        self.drone.wait_settled(
            roof_fn, ROOF_XY_TOL, height_ref_z=self.home[2], target_height=self.height,
            yaw_ref=self.home_yaw, seconds=ROOF_SETTLE_S, speed_limit=HOVER_SPEED_LIMIT, guard=self.ctx.guard,
        )
        self.aligned = True
        self.drone.land(
            test_name=TASK_NAME, guard=self.ctx.guard,
            pre_land_check=self._pre_land_check, prepare_mode='ready_only',
        )
        self.journal.record.update(end='SUCCEEDED', end_wall=self._clock.time())
        self.journal.save()

    def run_once(self):
        return self.ctx.run_once(self._execute, create_records=self._create_records)


def run_continuous_follow(args):
    validate_profile(args.height, args.hover, args.delay, args.land_vel, args.step_distance, steps=args.steps)
    if args.dry_run:
        print('连续跟随 DRY RUN：车顶起飞 %.2f m → %d 段 × %.2f m（飞机前飞+小车跟进）→ 车顶 5 cm 对准慢降（%.2f m/s）'
              % (args.height, args.steps, args.step_distance, args.land_vel))
        return 0
    return run_example(args, TASK_NAME, ContinuousFollowMission, step_distance=args.step_distance, steps=args.steps)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--height', type=float, default=0.70)
    ap.add_argument('--step-distance', type=float, default=0.60)
    ap.add_argument('--steps', type=int, default=2)
    ap.add_argument('--hover', type=float, default=2.0)
    ap.add_argument('--delay', type=float, default=3.0)
    ap.add_argument('--land-vel', type=float, default=0.10)
    ap.add_argument('--frames', default='')
    ap.add_argument('--map', default='')
    ap.add_argument('--reloc-config', default='')
    ap.add_argument('--out', default='')
    ap.add_argument('--attach-base', action='store_true')
    ap.add_argument('--skip-prewind', action='store_true')
    ap.add_argument('--no-recorder-session', action='store_true')
    ap.add_argument('--dry-run', action='store_true')
    return run_continuous_follow(ap.parse_args(argv))


if __name__ == '__main__':
    raise SystemExit(main(rospy.myargv()[1:]))
