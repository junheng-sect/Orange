#!/usr/bin/env python3
"""Composable L3 mission: waypoint inspection + car shuttle rendezvous and roof landing."""
import argparse
import math
from pathlib import Path
import sys
import threading
import time

import numpy as np
import rospy

_NT_DIR = str(Path(__file__).resolve().parents[2])
if _NT_DIR not in sys.path:
    sys.path.insert(0, _NT_DIR)

from mission_sdk import (  # noqa: E402
    MissionAbort,
    MissionContext,
    say,
)
from mission_sdk.entry import run_example, validate_profile
import nav_indoor_takeoff_land as vertical  # noqa: E402
from vertical_profile import MAX_MAP_Z, PARAMETERS  # noqa: E402

TASK_NAME = 'inspection_shuttle'
RENDEZVOUS_XY_TOL = 0.10
ROOF_XY_TOL = 0.05
ROOF_SETTLE_S = 1.0
HOVER_SPEED_LIMIT = 0.10
FOLLOW_XY_TOL = 0.15
FOLLOW_SPEED_LIMIT = 0.20
WAYPOINT_SAMPLE_TIMEOUT_S = 5.0


def parse_waypoint(text):
    parts = [float(x) for x in str(text).split(',')]
    if len(parts) not in (3, 4) or not all(math.isfinite(v) for v in parts):
        raise ValueError('巡检航点格式须为 x,y,z[,yaw_deg]，收到 %r' % (text,))
    return tuple(parts) if len(parts) == 4 else (parts[0], parts[1], parts[2], 0.0)


class InspectionShuttleMission:
    """Takeoff from roof -> inspect drone_map waypoints -> fly to shuttle point -> car rendezvous -> land."""

    def __init__(self, *, drone, car, winch, waypoints, recorder=None, journal=None,
                 height=0.70, shuttle_distance=0.80, waypoint_hold_s=1.0,
                 hover_s=1.0, delay_s=3.0, land_vel=0.10, out_dir='',
                 on_waypoint=None, clock=time, say_fn=say):
        validate_profile(height, hover_s, delay_s, land_vel, shuttle_distance, waypoint_hold=waypoint_hold_s)
        if not waypoints:
            raise ValueError('巡检接驳要求至少 1 个巡检航点')
        self.drone = drone
        self.car = car
        self.winch = winch
        self.recorder = recorder
        self.journal = journal if journal is not None else drone.journal
        self.waypoints = [tuple(map(float, wp)) for wp in waypoints]
        self.height = float(height)
        self.shuttle_distance = float(shuttle_distance)
        self.waypoint_hold_s = float(waypoint_hold_s)
        self.hover_s = float(hover_s)
        self.delay_s = float(delay_s)
        self.land_vel = float(land_vel)
        self.out_dir = out_dir
        self.on_waypoint = on_waypoint
        self._clock = clock
        self._say = say_fn

        self.home = None
        self.home_yaw = None
        self.shuttle_goal = None
        self.landing_goal = None
        self.stage = ''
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

    def _guard(self):
        if self.home is None:
            return
        p, _, speed = self.drone.s.pose()
        if self.drone.s.phase in ('COUNTDOWN', 'OFFBOARD_ENTRY'):
            self._ground_check()
        if (self.drone.reference[0] @ p + self.drone.reference[1])[2] > MAX_MAP_Z:
            raise MissionAbort('巡检接驳超过室内地图限高 1.70 m')
        car_pose = self.car.check()
        if self.drone.s.phase in ('TAKEOFF', 'HOVER') and np.linalg.norm(p[:2] - self.home[:2]) > 0.15:
            raise MissionAbort('起飞或悬停期间偏离起飞点')
        if self.stage == 'car_shuttle' and (
            np.linalg.norm(p[:2] - self.shuttle_goal[:2]) > FOLLOW_XY_TOL + 1e-9
            or speed > FOLLOW_SPEED_LIMIT
        ):
            raise MissionAbort('小车接驳期间飞机未保持在接驳点悬停')
        if self.landing_goal is not None:
            err = np.linalg.norm(p[:2] - self.car.target_above(car_pose, self.home[2], self.height)[:2])
            if err > 0.10 + 1e-9:
                raise MissionAbort('车顶接驳落点误差 %.3f m 超过 10 cm' % err)
            if self.aligned and err > ROOF_XY_TOL + 1e-9:
                raise MissionAbort('车顶接驳落点误差超限（>5 cm）')
        self.winch.guard()

    def _on_abort(self, reason):
        self.winch.publish_permit(False)
        if not (self.drone.s.phase == 'PREFLIGHT' and not self.car.sent
                and self.drone.fc.on_ground() and self.drone.s.fcu and not self.drone.s.fcu.armed):
            self.journal.flight['car_abort_stop'] = self.car.stop_and_verify()

    def _create_records(self):
        self.journal.create(
            self.out_dir, TASK_NAME, self.drone.cfg['map_id'], self.drone.real,
            route=self.waypoints,
            extra_flight=dict(
                parameters=dict(height=self.height, shuttle_distance=self.shuttle_distance,
                                waypoint_hold_s=self.waypoint_hold_s, land_vel=self.land_vel),
                inspection_samples=[],
            ),
        )

    def _sample_waypoint(self, idx, wp, pose):
        """Read-only sampling: a late worker cannot advance the mission or update its journal."""
        self.ctx.guard(stopped=True)
        deadline = self._clock.monotonic() + WAYPOINT_SAMPLE_TIMEOUT_S
        done, result = threading.Event(), {}

        def sample():
            try:
                result['value'] = self.on_waypoint(idx, wp, pose)
            except BaseException as exc:
                result['error'] = exc
            finally:
                done.set()

        threading.Thread(target=sample, name='waypoint-sample', daemon=True).start()
        while True:
            finished = done.wait(0.01)
            self.ctx.guard(stopped=True)
            if self._clock.monotonic() >= deadline:
                raise MissionAbort('巡检点 #%d 采样超时，本轮终止' % idx)
            if finished:
                if 'error' in result:
                    raise MissionAbort('巡检点 #%d 采样失败：%s' % (idx, result['error'])) from result['error']
                return result['value']
            self._clock.sleep(0.03)

    def _execute(self):
        self.ctx.phase('PREFLIGHT')
        args_ns = argparse.Namespace(height=self.height, land_vel=self.land_vel, no_planner=False)
        vertical.verify_vertical_profile(self.drone, args_ns, self.journal)
        self.ctx.guard()
        self.drone.require_disarmed_ground_start()
        r, t = self.drone.freeze_reference()
        self.car.bind_drone_frame(self.drone.reference)
        p, yaw, _ = self.drone.s.pose()
        self.home, self.home_yaw = p.copy(), yaw
        car0 = self.car.capture(self.shuttle_distance)
        self.car.capture_roof_offset(self.home, self.home_yaw, car0)
        self.shuttle_goal = self.car.forward_goal_odom(self.home, car0, self.shuttle_distance, self.height)

        takeoff_pt = self.home + np.array([0.0, 0.0, self.height])
        wp_odom = [((np.array(wp[:3], float) - t) @ r) for wp in self.waypoints]
        for idx, wp in enumerate(self.waypoints, 1):
            if wp[2] > MAX_MAP_Z:
                raise MissionAbort('巡检航点 #%d 超过室内地图限高 1.70 m' % idx)
        targets = [takeoff_pt, *wp_odom, self.shuttle_goal]
        names = ['起飞终点', *('巡检点#%d' % i for i in range(1, len(wp_odom) + 1)), '车顶接驳点']
        self.drone.check_targets_bounds(targets, names)
        self.drone.check_ground_map(targets, names, self.home, guard=self.ctx.guard, ground_check=self._ground_check)
        self.car.plan_check(self.ctx.guard, preflight=True, distance=self.shuttle_distance)
        self.car.require_drive_mode()

        self.drone.wait_arm(
            '巡检接驳预检通过（%d 个巡检点 + %.2f m 接驳），POSCTL 地面人工解锁'
            % (len(self.waypoints), self.shuttle_distance),
            test_name=TASK_NAME, guard=self.ctx.guard, ground_check=self._ground_check,
        )
        p, yaw, _ = self.drone.s.pose()
        self.home, self.home_yaw = p.copy(), yaw
        car0 = self.car.capture(self.shuttle_distance)
        self.car.capture_roof_offset(self.home, self.home_yaw, car0)
        self.shuttle_goal = self.car.forward_goal_odom(self.home, car0, self.shuttle_distance, self.height)
        home_map_z = float((r @ self.home + t)[2])
        expected_map_z = home_map_z + float(r[2, 2]) * self.height
        if expected_map_z > MAX_MAP_Z:
            raise MissionAbort('预计起飞终点超过室内地图限高 1.70 m')

        self.drone.takeoff(
            self.height, expected_map_z,
            delay_s=self.delay_s, min_odom_z=float(self.home[2]) + PARAMETERS['height']['min'],
            test_name=TASK_NAME, guard=self.ctx.guard, pre_takeoff_check=self.winch.require_ready,
        )
        self.drone.hover(self.hover_s, test_name=TASK_NAME, guard=self.ctx.guard)

        self.ctx.phase('ROUTE')
        self.stage = 'inspect'
        for idx, wp in enumerate(self.waypoints, 1):
            if idx > 1:
                self.drone.reprepare(guard=self.ctx.guard)
            self.drone.fly_to_map(
                wp[:3], wp[3],
                name='巡检点 #%d' % idx, guard=self.ctx.guard,
                hold_s=self.waypoint_hold_s, max_map_z=MAX_MAP_Z,
            )
            pose = self.drone.s.pose()
            sample = dict(waypoint=idx, target_map=list(wp), pose_odom=pose[0].tolist())
            if self.on_waypoint is not None:
                sample['callback'] = self._sample_waypoint(idx, wp, pose)
            self.journal.flight['inspection_samples'].append(sample)
            self.journal.save()

        self.stage = 'goto_shuttle'
        self.drone.reprepare(guard=self.ctx.guard)
        self.drone.fly_to(
            self.shuttle_goal, self.home_yaw,
            name='飞往接驳点上空', guard=self.ctx.guard, check_segment=True, max_map_z=MAX_MAP_Z,
        )
        self.drone.wait_settled(
            self.shuttle_goal, RENDEZVOUS_XY_TOL,
            height_ref_z=self.home[2], target_height=self.height,
            yaw_ref=self.home_yaw, seconds=1.0, speed_limit=HOVER_SPEED_LIMIT, guard=self.ctx.guard,
        )

        self.stage = 'car_shuttle'
        parked = self.car.go_to(lambda: self.ctx.guard(stopped=True), distance=self.shuttle_distance)
        self.landing_goal = self.car.target_above(parked, self.home[2], self.height)
        self.journal.flight['landing_goal_odom'] = self.landing_goal.tolist()

        self.stage = 'roof_align'
        if np.linalg.norm(self.drone.s.pose()[0][:2] - self.landing_goal[:2]) > ROOF_XY_TOL + 1e-9:
            self.drone.reprepare(guard=self.ctx.guard)
            self.drone.fly_to(
                self.landing_goal, self.home_yaw,
                name='接驳车顶落点微调', guard=self.ctx.guard, check_segment=True, max_map_z=MAX_MAP_Z,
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
            pre_land_check=self.car.landing_allowed, prepare_mode='ready_only',
        )
        self.journal.record.update(end='SUCCEEDED', end_wall=self._clock.time())
        self.journal.save()

    def run_once(self):
        return self.ctx.run_once(self._execute, create_records=self._create_records)


def run_inspection_shuttle(args):
    validate_profile(args.height, args.hover, args.delay, args.land_vel, args.shuttle_distance,
                     waypoint_hold=args.waypoint_hold)
    waypoints = [parse_waypoint(wp) for wp in (args.waypoint or ['0.5,0.4,0.7,0', '0.8,0.0,0.7,0'])]
    if args.dry_run:
        print('巡检接驳 DRY RUN：车顶起飞 %.2f m → 巡检 %d 点 %s → 小车接驳 %.2f m → 车顶慢降（%.2f m/s）'
              % (args.height, len(waypoints), waypoints, args.shuttle_distance, args.land_vel))
        return 0
    return run_example(args, TASK_NAME, InspectionShuttleMission, waypoints=waypoints,
                       shuttle_distance=args.shuttle_distance, waypoint_hold_s=args.waypoint_hold)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--waypoint', action='append', default=[], help='drone_map 巡检航点 x,y,z[,yaw_deg]（可重复）')
    ap.add_argument('--height', type=float, default=0.70)
    ap.add_argument('--shuttle-distance', type=float, default=0.80)
    ap.add_argument('--waypoint-hold', type=float, default=1.0)
    ap.add_argument('--hover', type=float, default=1.0)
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
    return run_inspection_shuttle(ap.parse_args(argv))


if __name__ == '__main__':
    raise SystemExit(main(rospy.myargv()[1:]))
