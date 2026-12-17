#!/usr/bin/env python3
"""双车位同步巡检。观察点与转场高度均以 drone_map 为准。"""
import argparse
from mission_shelf_scan import route, inspect
from mission_test6 import legs, run
from math_util import rotation, xyz
from p2_landing import return_target, ROOF


def scan_stations(uav, car, roof, paths, scanner):
    import rospy

    def transform(parent, child):
        tf = uav.buf.lookup_transform(parent, child, rospy.Time()).transform
        return rotation(tf.rotation), xyz(tf.translation)

    points = route()
    # 车顶偏置保留在车体系，扫码朝向在转场期间保持不变。
    _, _, z, a = uav.pose()
    _, _, map_z, map_a = uav.pose('map')
    roof.z = map_z + (1.35-z)
    roof.fixed_yaw = map_a-a + points[0][1][-1]

    def transfer_target():
        # 车顶目标在 map，扫码和路径排序都在 drone_map。
        r, t = transform('drone_map', 'map')
        return r @ roof.point()[:3] + t

    inspect(uav, scanner, points[:2], retry=True, transfer=transfer_target)
    uav.goto(*roof.point(), frame='map')
    roof.follow(car, paths, (1.,))
    inspect(uav, scanner, points[2:], retry=True)
    roof.fixed_yaw = None
    # P2 的车顶目标只计算一次。P1 转场和扫码点仍用原来的 map / drone_map。
    goal = return_target(uav.pose('map', car=True), roof.offset, roof.yaw_offset,
                         transform('drone_odom', 'map'), transform('drone_map', 'drone_odom'), 1.35)
    print('test7 | P2 返顶，恢复航向后对准车顶，水平误差 ≤ %.0f cm 连续 %.1f s' %
          (100*ROOF['alignment_xy_m'], ROOF['alignment_duration_s']), flush=True)
    uav.goto(*goal, frame='drone_odom')


def main(*, standalone=False):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--dry-run', action='store_true')
    args = parser.parse_args()
    paths, points = legs(7), route()
    print('保持上锁 → CH6 开包确认 → P1 归位 → 确认 shaped-pva → 人工解锁 → 起飞 0.70 m → 悬停 3 s → AUTO → 左站', points[:2])
    print('回车顶 1.35 m → 固定扫码航向，轮速前馈随动 P1→P2', len(paths[0]), '点 → 悬停 → 右站', points[2:])
    print('经右下回 P2 车顶 → 恢复起飞时的相对车头航向 → 水平对准 ≤ %g cm 连续 %g s → 固定车顶 XY 一次慢降 → OFF'
          % (100*ROOF['alignment_xy_m'], ROOF['alignment_duration_s']))
    print('跨站去重，结合下一航点排序。每点停稳 1 s、观察 2 s，漏码原地补扫 1 次，服务超时不重试')
    if not args.dry_run:
        from functools import partial
        import json
        import yaml
        from mission_shelf_scan import ROOT
        from ugv_bridge.ros_client import UGVRosClient
        from test7_recording import wait_recording
        track = json.loads((ROOT/'config/tether_test7.json').read_text())
        pnc = yaml.safe_load((ROOT/'tools/ugv/pnc.yaml').read_text())
        run(paths, scan_stations, scan=True, standalone=standalone,
            ugv_client_cls=partial(UGVRosClient, track, pnc), before_home=wait_recording)


if __name__ == '__main__':
    import sys
    from contextlib import nullcontext
    from trip_progress import standalone_lease
    with (nullcontext() if '--dry-run' in sys.argv or '--help' in sys.argv else standalone_lease()):
        main(standalone=True)
