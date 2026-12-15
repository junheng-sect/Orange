#!/usr/bin/env python3
"""P → Q → P。车端只收本地地图下的点表，飞机按融合后的车顶位置随动。"""
import argparse
import json
import sys
import time
from math import radians, degrees
import numpy as np
from mission_shelf_scan import ROOT, show_score
from math_util import rz, wrap

sys.path.insert(0, str(ROOT/'scripts/nav_test'))


def legs(number):
    path, = (ROOT/'src/navigation').glob(f'*/config/tether_test{number}.json')
    data = json.loads(path.read_text())
    points = data['points']
    if number == 7:
        return [points]
    q = data['breaks'][data['labels'].index('Q')]
    return [points[:q+1], points[q:]]


class Roof:
    def __init__(self, uav):
        self.uav = uav
        *p, a = uav.pose('map')
        *car, heading = uav.pose('map', car=True)
        self.offset = rz(-radians(heading)) @ np.subtract(p, car)
        self.yaw_offset = a-heading
        self.z, self.fixed_yaw = p[2]+.70, None

    def point(self):
        *car, heading = self.uav.pose('map', car=True)
        x, y, _ = car + rz(radians(heading)) @ self.offset
        a = heading+self.yaw_offset if self.fixed_yaw is None else self.fixed_yaw
        return x, y, self.z, degrees(wrap(radians(a)))

    def follow(self, car, paths, pauses):
        uav = self.uav
        def track():
            uav.send_follow(*self.point())
        uav.guard('HOVER')
        track()
        uav.wait(lambda: uav.state == 'FOLLOWING', 2, 'HOVER')
        for path, pause in zip(paths, pauses):
            uav.guard('FOLLOWING')
            track()
            car.send_path(path)
            # 每段重新确认发车，忽略 rosbridge 中尚未送达的上一段 IDLE。
            seen_moving = car.state == 'MOVING'
            deadline = time.monotonic()+90
            rest = None
            while rest is None or time.monotonic() < rest:
                uav.guard('FOLLOWING')
                track()
                if time.monotonic() > deadline:
                    raise TimeoutError('小车未到站')
                if rest is not None:
                    time.sleep(1/15)
                elif car.wait_arrived(1/15):
                    rest = time.monotonic()+pause
                state = car.state
                if car._closed or (seen_moving and state == 'IDLE'):
                    raise RuntimeError('小车任务中断')
                seen_moving = seen_moving or state == 'MOVING'
        uav.stop()
        uav.wait(lambda: uav.state == 'HOVER', 2, 'FOLLOWING')


def run(paths, mission, scan=False):
    import rospy
    from ugv_client import UGVClient
    from uav_client import UAVClient
    from winch_client import WinchClient
    rospy.init_node('mission_test7' if scan else 'mission_test6', disable_signals=True)
    uav, winch = UAVClient(), WinchClient()
    scanner = None
    if scan:
        from shelf_scan import ShelfScan
        scanner = ShelfScan(uav)
    uav.wait(lambda: uav.fcu.connected and uav.ext.landed_state == 1)
    if uav.fcu.armed:
        raise RuntimeError('载机归位前请保持上锁')
    winch.mode('OFF')
    with UGVClient() as car:
        try:
            car.send_goal(*paths[0][0])
            deadline = time.monotonic()+90
            while not car.wait_arrived(.1):
                if rospy.is_shutdown() or car._closed or time.monotonic() > deadline or uav.fcu.armed:
                    raise RuntimeError('已取消载机归位')
            show_score(car.loc_score)
            uav.wait_ready()
            uav.pose('map', car=True)
            uav.pose('map')
            uav.wait_arm()
            roof = Roof(uav)
            uav.takeoff(.70)
            rospy.sleep(3.)
            winch.mode('AUTO')
            mission(uav, car, roof, paths, scanner)
            uav.land(.10)
        except BaseException:
            try:
                car.stop()
            finally:
                uav.stop()
            raise
        finally:
            winch.mode('OFF')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--dry-run', action='store_true')
    args = parser.parse_args()
    paths = legs(6)
    print('归位 P → 人工解锁 → 起飞 0.70 m → 悬停 3 s → AUTO → P→Q 停 2 s → Q→P 停 1 s → 悬停 → 慢降 → OFF')
    for path in paths:
        print(len(path), '点', path[0], '→', path[-1])
    if not args.dry_run:
        run(paths, lambda uav, car, roof, legs, scan: roof.follow(car, legs, (2., 1.)))


if __name__ == '__main__':
    main()
