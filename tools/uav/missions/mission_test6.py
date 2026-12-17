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
from trip_progress import report

sys.path.insert(0, str(ROOT))


def legs(number):
    path = ROOT / 'config' / f'tether_test{number}.json'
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
            uav.confirm_roof('FOLLOWING')
            track()
            report('FOLLOWING', '车顶随动')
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


def run(paths, mission, scan=False, *, standalone=False, ugv_client_cls=None, before_home=None):
    import rospy
    rospy.init_node('mission_test7' if scan else 'mission_test6', disable_signals=True)
    if standalone:
        from dll_observer import cli_observer
        with cli_observer('uav_test7' if scan else 'uav_test6'):
            return fly(paths, mission, scan, ugv_client_cls, before_home)
    return fly(paths, mission, scan, ugv_client_cls, before_home)


def fly(paths, mission, scan, ugv_client_cls=None, before_home=None):
    import rospy
    if ugv_client_cls is None:
        from tools.ugv.ugv_client import UGVClient as ugv_client_cls
    from uav_client import UAVClient
    from winch_client import WinchClient
    uav, winch = UAVClient(roof_follow=True), WinchClient()
    scanner = None
    if scan:
        from shelf_scan import ShelfScan
        scanner = ShelfScan(uav)
    uav.wait(lambda: uav.fcu.connected and uav.ext.landed_state == 1)
    if uav.fcu.armed:
        raise RuntimeError('载机归位前请保持上锁')
    if not scan:
        # 预紧在建立车端连接之前完成，中断时由 prewind 自行发零。
        print('test6 | 系留线预紧，归零静置后归位 P', flush=True)
        report('PREWIND', '系留线预紧')
        winch.prewind()
        if rospy.is_shutdown() or not uav.fcu.connected or uav.fcu.armed or uav.ext.landed_state != 1:
            raise InterruptedError('预紧后取消载机归位')
    winch.mode('OFF')
    with ugv_client_cls() as car:
        if before_home:
            before_home(car)
            if rospy.is_shutdown() or not uav.fcu.connected or uav.fcu.armed or uav.ext.landed_state != 1:
                raise InterruptedError('开包后飞控状态变化，已取消载机归位')
        try:
            report('HOME', '载机归位 P1' if scan else '载机归位 P')
            car.send_goal(*paths[0][0])
            deadline = time.monotonic()+90
            while not car.wait_arrived(.1):
                if rospy.is_shutdown() or car._closed or time.monotonic() > deadline or uav.fcu.armed:
                    raise RuntimeError('已取消载机归位')
            show_score(car.loc_score)
            uav.wait_ready()
            uav.pose('map', car=True)
            uav.pose('map')
            # 两个任务都在停稳、上锁时绑定本趟偏置，转场与返顶共用同一个 Roof。
            roof = Roof(uav)
            uav.prepare_roof(roof.offset)
            station = 'test7 | P1' if scan else 'test6 | P'
            print(f'{station} 点车顶偏置已确认，shaped-pva 随动就绪', flush=True)
            if before_home:
                car.check_ready()
                uav.wait_arm(prompt='请保持 CH6 高位录包，在 POSCTL 人工解锁')
            else:
                uav.wait_arm()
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


def main(*, standalone=False):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--dry-run', action='store_true')
    args = parser.parse_args()
    paths = legs(6)
    print('着地上锁 → 系留线预紧一次 → 归零静置 → 归位 P → 确认 shaped-pva → 人工解锁 → 起飞 0.70 m → '
          '悬停 3 s → AUTO → P→Q 停 2 s → Q→P 停 1 s → 悬停 → 慢降 → OFF')
    for path in paths:
        print(len(path), '点', path[0], '→', path[-1])
    if not args.dry_run:
        run(paths, lambda uav, car, roof, legs, scan: roof.follow(car, legs, (2., 1.)), standalone=standalone)


if __name__ == '__main__':
    import sys
    from contextlib import nullcontext
    from trip_progress import standalone_lease
    with (nullcontext() if '--dry-run' in sys.argv or '--help' in sys.argv else standalone_lease()):
        main(standalone=True)
