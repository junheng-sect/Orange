#!/usr/bin/env python3
"""小车静止，四点观察和扫码。"""
import argparse
import sys
from pathlib import Path
import yaml

BASE = Path(__file__).resolve().parents[1]
ROOT = BASE.parents[1]
sys.path.insert(0, str(BASE))


def route():
    cfg = yaml.safe_load((ROOT/'scripts/nav_test/indoor3_route.yaml').read_text())
    return [(p['name'], (*p['xyz'][:2], h, cfg['yaw_deg']))
            for p, h in zip(cfg['points'], (.95, 1.35, 1.35, .95))]


def show_score(score):
    if score is None:
        print('暂未收到小车定位匹配度')
    else:
        print(f'小车定位匹配度 {score:.2f}' + ('，偏低，请核对重定位' if score < .6 else ''))


def inspect(uav, scan, points, retry=False):
    for name, point in points:
        uav.goto(*point)
        scan.scan_here(name, point[-1], retry=retry)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--dry-run', action='store_true')
    args = parser.parse_args()
    points = route()
    print('人工解锁 → 倒计时 → 起飞 0.50 m → 悬停 3 s → 扫码 → 返回车顶 → 慢降', points)
    if args.dry_run:
        return
    import rospy
    from std_msgs.msg import Float32
    from uav_client import UAVClient
    from shelf_scan import ShelfScan
    rospy.init_node('mission_shelf_scan', disable_signals=True)
    uav = UAVClient()
    scan = ShelfScan(uav)
    try:
        show_score(rospy.wait_for_message('/car/loc_score', Float32, timeout=2).data)
    except rospy.ROSException:
        show_score(None)
    uav.wait_ready()
    uav.pose()
    uav.wait_arm()
    x, y, z, a = uav.pose()
    try:
        uav.takeoff(.50)
        rospy.sleep(3.)
        inspect(uav, scan, points)
        uav.goto(x, y, z+.50, a)
        uav.land(.10)
    except BaseException:
        uav.stop()
        raise


if __name__ == '__main__':
    main()
