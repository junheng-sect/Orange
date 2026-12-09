#!/usr/bin/env python3
"""飞行与 M65 单目标跟进，停车后以实测车姿重建车顶落点。"""
import argparse
import math
import signal
import time

import numpy as np
import rospy

from drone_navigation.core import check_goal_bounds, heading
from nav_indoor_takeoff_land import VerticalFlight
from nav_outdoor_full import Stopped, run_full, say
from tether_m65 import TripError, rotate, wrap
from tether_test2_entry import interrupt_task, open_trip
from vertical_profile import FOLLOW_PARAMETERS, MAX_MAP_Z, TETHER_FOLLOW, arguments, validate_web


FORWARD_XY_TOLERANCE = .10
ROOF_XY_TOLERANCE = .05
ROOF_SETTLE_SEC = 1.
HOVER_SPEED_LIMIT = .10
FOLLOW_XY_TOLERANCE = .15
FOLLOW_SPEED_LIMIT = .20


class FollowFlight(VerticalFlight):
    test_name = record_prefix = TETHER_FOLLOW
    record_parameters = (*VerticalFlight.record_parameters, 'distance')
    dynamic_route = True
    anchor_mode = 'car'
    anchor_label = '移动锚点'
    arm_prompt = '移动锚点绞盘已就绪。通道 6 开录包，在 POSCTL 地面人工解锁；小车等待飞机前飞停稳。'

    def __init__(self, *args):
        super().__init__(*args)
        self.car, self.site = open_trip(self.a.frames)
        self.roof_offset = self.forward_goal = self.landing_goal = None
        self.step = ''
        self.aligned = False
        self.check_segments = True
        self.names = ('前飞 %g m' % self.a.distance, '车顶落点微调')
        self.holds = (0., 0.)

    def inputs_problem(self):
        reason = super().inputs_problem()
        if reason:
            return reason
        try:
            with self.car.lock:
                self.car.check()
                if self.car.start is None and not self.car.stopped():
                    return '等待 M65 连续静止 2 s'
        except TripError as error:
            return str(error)
        return ''

    def remember_home(self, position, yaw):
        super().remember_home(position, yaw)
        car = self.car.capture(self.a.distance)  # Re-sample the stationary car with the armed takeoff point.
        # car_drone maps drone_map to the M65 map. Save the actual takeoff point in car body XY.
        drone_from_odom = np.eye(4)
        drone_from_odom[:3, :3], drone_from_odom[:3, 3] = self.reference
        self.car_from_odom = self.site['car_drone'] @ drone_from_odom
        body = self.car_from_odom @ np.r_[position, 1.]
        car_yaw = heading(self.car_from_odom[:3,:3], yaw)
        if abs(wrap(car_yaw-car[2])) > math.radians(5):
            raise Stopped('车机起飞航向不一致（超过 5°）')
        self.roof_offset = rotate(body[:2]-car[:2], -car[2])
        forward_yaw = heading(self.car_from_odom[:3, :3].T, car[2])
        forward_xy = rotate([self.a.distance, 0.], forward_yaw)
        self.forward_goal = self.home + np.r_[forward_xy, self.a.height]
        self.flight.update(roof_offset_car_xy=self.roof_offset.tolist(), m65=self.car.report,
                           forward_goal_odom=self.forward_goal.tolist())
        check_goal_bounds([self.forward_goal], self.cfg, ['沿初始车头方向的空中终点'])

    def target_above(self, car):
        xy = rotate(self.roof_offset, car[2]) + car[:2]
        # Solve at touchdown height, then climb vertically in odom above that landing point.
        tf = self.car_from_odom
        ground_xy = np.linalg.solve(tf[:2, :2], xy - tf[:2, 3] - tf[:2, 2]*self.home[2])
        return np.r_[ground_xy, self.home[2]+self.a.height]

    def preflight_targets(self):
        super().preflight_targets()
        return [self.forward_goal], ['前飞终点']

    def preflight(self):
        super().preflight()
        self.car.checked_plan(self.guard, preflight=True)
        self.guard()
        self.car.require_drive_mode()
        say('地面上锁预检：M65 电机锁已关闭，直达路径及净空通过，飞机前飞停稳后重新规划')

    def set_step(self, step):
        self.step = step
        self.flight.setdefault('tether_steps', []).append(dict(step=step, wall=time.time()))
        self.save()
        say('系流test2 动作：' + step)

    def height_yaw_ok(self, p, yaw):
        return (abs(p[2]-self.home[2]-self.a.height) <= .10
                and abs(wrap(yaw-self.home_yaw)) <= math.radians(5))

    def guard_geometry(self):
        if self.home is None:
            return
        p, yaw, speed = self.s.pose()
        if self.s.phase in ('COUNTDOWN', 'OFFBOARD_ENTRY'):
            self.ground_geometry()
        if (self.reference[0] @ p + self.reference[1])[2] > MAX_MAP_Z:
            raise Stopped('超过室内地图限高 1.70 m')
        car = self.car.check()
        if self.s.phase in ('TAKEOFF', 'HOVER') and np.linalg.norm(p[:2]-self.home[:2]) > .15:
            raise Stopped('车顶起飞或悬停期间偏离起飞点')
        if self.s.phase == 'ROUTE':
            if not self.height_yaw_ok(p, yaw):
                raise Stopped('飞机偏离前飞高度或起飞航向')
            d = self.forward_goal[:2]-self.home[:2]
            along = np.clip(np.dot(p[:2]-self.home[:2], d)/np.dot(d,d), 0., 1.)
            if np.linalg.norm(p[:2]-self.home[:2]-along*d) > .15:
                raise Stopped('飞机偏离前飞直线')
            if self.step == '小车跟进' and (np.linalg.norm(p[:2]-self.forward_goal[:2]) > FOLLOW_XY_TOLERANCE+1e-9
                                        or speed > FOLLOW_SPEED_LIMIT):
                raise Stopped('小车跟进期间飞机未保持到点悬停')
        if self.landing_goal is not None:
            error = np.linalg.norm(p[:2]-self.target_above(car)[:2])
            if error > .10+1e-9:
                raise Stopped('车顶落点误差 %.3f m 超过 10 cm' % error)
            if self.aligned and error > ROOF_XY_TOLERANCE+1e-9:
                raise Stopped('车顶落点误差 %.2f mm 超过下降许可 %.0f mm' %
                              (error * 1000, ROOF_XY_TOLERANCE * 1000))

    def send_translation(self, target):
        i = len(self.record['legs'])
        r, t = self.reference
        gm = r @ target + t
        if gm[2] > MAX_MAP_Z:
            raise Stopped('预计平移终点超过室内限高')
        check_goal_bounds([target], self.cfg, [self.names[i]])
        self.goals = [self.forward_goal, target]
        self.yaws = [self.home_yaw, self.home_yaw]
        self.send_leg(i, target, gm, heading(r, self.home_yaw))

    def wait_settled(self, target, tolerance, *, seconds, roof=False):
        until, since = time.monotonic()+10., None
        while time.monotonic() < until:
            self.guard(stopped=True)
            p, yaw, speed = self.s.pose()
            actual = self.target_above(self.car.check()) if roof else target
            ok = (self.height_yaw_ok(p, yaw) and speed <= HOVER_SPEED_LIMIT and
                  np.linalg.norm(p[:2]-actual[:2]) <= tolerance+1e-9)
            now = time.monotonic()
            since = (now if since is None else since) if ok else None
            if since is not None and now-since >= seconds:
                return
            time.sleep(.04)
        raise Stopped('飞机未达到 %.0f cm 对准及停稳条件' % (100*tolerance))

    def fly_route(self):
        self.phase('HOVER')
        self.pause(self.a.hover)
        self.check_return()
        self.phase('ROUTE')
        self.set_step('飞机前飞')
        self.send_translation(self.forward_goal)
        self.wait_settled(self.forward_goal, FORWARD_XY_TOLERANCE, seconds=1.)
        self.flight['forward_settled_wall'] = time.time()
        self.set_step('小车跟进')
        parked = self.car.navigate(lambda: self.guard(stopped=True))
        self.landing_goal = self.target_above(parked)
        self.flight.update(landing_goal_odom=self.landing_goal.tolist())
        self.set_step('停车对准')
        self.guard(stopped=True)
        if np.linalg.norm(self.s.pose()[0][:2]-self.landing_goal[:2]) > ROOF_XY_TOLERANCE+1e-9:
            self.reprepare()
            self.guard()
            self.send_translation(self.landing_goal)
        # Reprepare inside the roof tolerance, then time the hold used for landing.
        self.wait_settled(self.landing_goal, ROOF_XY_TOLERANCE, roof=True, seconds=0.)
        self.reprepare()
        self.wait_settled(self.landing_goal, ROOF_XY_TOLERANCE, roof=True, seconds=ROOF_SETTLE_SEC)
        self.aligned = True
        self.flight['aligned_wall'] = time.time()
        self.save()

    def route_finished(self):
        return self.car.arrived and self.car.parked is not None and self.aligned

    def prepare_for_landing(self):
        super().prepare_for_landing()
        self.guard()
        if self.s.pose()[2] > HOVER_SPEED_LIMIT:
            raise Stopped('下降请求前飞机未停稳')
        self.check_return()

    def report_abort(self):
        reason = self.flight.get('reason', '流程中断')
        if (self.s.phase == 'PREFLIGHT' and not self.car.sent and self.fc.on_ground()
                and self.s.fcu is not None and not self.s.fcu.armed):
            say('系流test2 中止：%s；地面预检未通过，保持上锁' % reason)
            return
        say('系流test2 中止：%s；禁止自动下降，请飞手接管' % reason)
        stop = self.car.stop_and_verify()
        self.flight['car_abort_stop'] = stop
        self.save()
        say(stop)

    def run_once(self):
        try:
            return super().run_once()
        finally:
            self.car.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    arguments(parser, FOLLOW_PARAMETERS)
    parser.add_argument('--frames', required=True)
    parser.add_argument('--out', required=True)
    args = parser.parse_args(rospy.myargv()[1:])
    validate_web(TETHER_FOLLOW, {key: getattr(args, key) for key in FOLLOW_PARAMETERS})
    args.delay = args.hover = 3.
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
