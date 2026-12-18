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
    cfg = yaml.safe_load((ROOT/'config/indoor3_route.yaml').read_text())
    return [(p['name'], (*p['xyz'][:2], h, cfg['yaw_deg']))
            for p, h in zip(cfg['points'], (.95, 1.35, 1.35, .95))]


def show_score(score):
    if score is None:
        print('暂未收到小车定位匹配度')
    else:
        print(f'小车定位匹配度 {score:.2f}' + ('，偏低，请核对重定位' if score < .6 else ''))


def inspect(uav, scan, points, retry=False, transfer=None):
    for i, (name, point) in enumerate(points):
        uav.goto(*point)
        last = i == len(points)-1
        if not last:
            finish = points[i+1][1][:3]
        else:
            finish = transfer() if transfer else point[:3]
        moved = scan.scan_here(name, point[-1], finish, retry=retry)
        if last and transfer is None and moved:
            uav.goto(*point)  # 最后一批读码后经右下观察点返顶。


def main(*, standalone=False):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--dry-run', action='store_true')
    args = parser.parse_args()
    points = route()
    print('人工解锁 → 倒计时 → 起飞 0.50 m → 悬停 3 s → 四点扫码 → 经右下返回车顶 → 慢降', points)
    print('整趟按标签去重，每点结合下一航点排序，漏码不补扫')
    if args.dry_run:
        return
    import rospy
    rospy.init_node('mission_shelf_scan', disable_signals=True)
    if standalone:
        from dll_observer import cli_observer
        with cli_observer('uav_test4'):
            return fly(points)
    fly(points)


def fly(points):
    import rospy
    from std_msgs.msg import Float32
    from uav_client import UAVClient
    from shelf_scan import ShelfScan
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
    import sys
    from contextlib import nullcontext
    from trip_progress import standalone_lease
    with (nullcontext() if '--dry-run' in sys.argv or '--help' in sys.argv else standalone_lease()):
        main(standalone=True)
