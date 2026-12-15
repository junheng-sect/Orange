#!/usr/bin/env python3
"""双车位同步巡检。观察点与转场高度均以 drone_map 为准。"""
import argparse
from mission_shelf_scan import route, inspect
from mission_test6 import legs, run


def scan_stations(uav, car, roof, paths, scanner):
    points = route()
    # 车顶偏置保留在车体系，扫码朝向在转场期间保持不变。
    _, _, z, a = uav.pose()
    _, _, map_z, map_a = uav.pose('map')
    roof.z = map_z + (1.35-z)
    roof.fixed_yaw = map_a-a + points[0][1][-1]
    inspect(uav, scanner, points[:2], retry=True)
    uav.goto(*roof.point(), frame='map')
    roof.follow(car, paths, (1.,))
    inspect(uav, scanner, points[2:], retry=True)
    roof.fixed_yaw = None  # P2 以当前车头和起飞时的相对航向返顶
    uav.goto(*roof.point(), frame='map')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--dry-run', action='store_true')
    args = parser.parse_args()
    paths, points = legs(7), route()
    print('P1 归位 → 人工解锁 → 起飞 0.70 m → 悬停 3 s → AUTO → 左站', points[:2])
    print('回车顶 1.35 m → 随动 P1→P2', len(paths[0]), '点 → 悬停 → 右站', points[2:])
    print('回 P2 车顶 → 恢复起飞时的相对车头航向 → 慢降 → OFF')
    print('两站均先停稳 1 s、观察 2 s，每个标签漏码时原地补扫 1 次，服务超时不重试')
    if not args.dry_run:
        run(paths, scan_stations, scan=True)


if __name__ == '__main__':
    main()
