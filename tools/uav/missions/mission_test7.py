#!/usr/bin/env python3
"""多站同步巡检。默认使用双车位、四个观察点，飞行高度以 uav_map 为准。"""
import argparse
import json
from pathlib import Path
import sys

import yaml

BASE = Path(__file__).resolve().parents[1]
ROOT = BASE.parents[1]
sys.path.insert(0, str(BASE))
from p2_landing import ROOF
from skills import MissionContext, home_ugv, land_on_roof, mission_guard, prewind, takeoff_from_ugv
from tether_inspection import InspectionPlan, inspect_stations
from test7_recording import wait_recording

sys.path.append(str(ROOT/'src/localization/map_manager/src'))
from map_manager.site import load_site
from map_manager.validator import digest


def load_plan(route=None, track=None, *, site=None, **options):
    site = site or load_site()
    cfg, data = site.route(route, track)
    return build_plan(cfg, data, **options)


def build_plan(cfg, data, **options):
    if data.get('uav_map_sha256') and data['uav_map_sha256'] != cfg.get('map_sha256'):
        raise ValueError('车轨与无人机地图指纹不匹配')
    if 'stations' in cfg:
        stations = [[(p['name'], (*p['xyz'], p['yaw_deg'] if 'yaw_deg' in p else cfg['yaw_deg']))
                     for p in station] for station in cfg['stations']]
    else:
        # 旧配置的 xyz.z 是标签高度，不能直接作为飞机观察高度。
        heights = (.95, 1.35, 1.35, .95)
        if len(cfg['points']) != len(heights):
            raise ValueError('非默认四点路线请按 stations 分站填写观察点')
        points = [(p['name'], (*p['xyz'][:2], h, cfg['yaw_deg'])) for p, h in zip(cfg['points'], heights)]
        stations = [points[:2], points[2:]]
    path = data['points']
    ends = data.get('breaks', [0] if len(path) == 1 else [0, len(path)-1])
    if (not path or len(ends) != len(stations) or ends[0] != 0 or ends[-1] != len(path)-1
            or not all(type(i) is int for i in ends) or ends != sorted(set(ends))):
        raise ValueError('车轨分段与站点不匹配')
    legs = [path[a:b+1] for a, b in zip(ends, ends[1:])]
    return InspectionPlan(stations, legs, tuple(path[0]), {k: data[k] for k in ('map_id', 'floor_id')}, **options)


def run_test7(ctx, plan):
    with mission_guard(ctx):
        prewind(ctx)
        wait_recording(ctx.ugv, feedback=ctx.feedback, check_cancel=ctx.check_cancel)
        ctx.uav.require_site()
        home_ugv(ctx, plan.home_pose)
        roof = takeoff_from_ugv(ctx, height=plan.takeoff_z, hover_s=3.)
        inspect_stations(ctx, plan, roof)
        land_on_roof(ctx, roof, height=plan.return_z, land_vel=plan.land_vel, precision=True)


def fly(plan, site):
    import rospy
    from shelf_scan import ShelfScan
    from uav_client import UAVClient
    from ugv_bridge.ros_client import UGVRosClient
    from winch_client import WinchClient
    pnc = yaml.safe_load((ROOT/'tools/ugv/pnc.yaml').read_text())
    uav, winch = UAVClient(relative_follow=True), WinchClient()
    uav.bind_site(site)
    scanner = ShelfScan(uav)
    with UGVRosClient(plan.track_meta, pnc) as ugv:
        run_test7(MissionContext(uav, ugv, winch, scanner, cancelled=rospy.is_shutdown), plan)


def main(*, standalone=False):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--dry-run', action='store_true')
    parser.add_argument('--site')
    parser.add_argument('--route', type=Path)
    parser.add_argument('--track', type=Path)
    parser.add_argument('--takeoff-z', type=float, default=.70)
    parser.add_argument('--transfer-z', type=float, default=1.35)
    parser.add_argument('--return-z', type=float, default=1.35)
    args = parser.parse_args()
    import os
    site = load_site(args.site)
    cfg, data = site.route(args.route, args.track)
    revision = digest([site.signature, cfg, data])
    if not args.dry_run and os.environ.get('ORANGE_ROUTE_REVISION', revision) != revision:
        raise RuntimeError('任务准备后配置已变化，拒绝派发')
    print('场地',site.site_id,site.signature,'路线',revision)
    plan = build_plan(cfg, data, takeoff_z=args.takeoff_z, transfer_z=args.transfer_z,
                     return_z=args.return_z)
    print('定位就绪、着地上锁 → 每趟预紧一次 → 归零静置 OFF → CH6 开包确认 → P1 归位 → 确认 shaped-pva → '
          f'人工解锁 → 起飞 {plan.takeoff_z:.2f} m → 悬停 3 s → AUTO')
    for i, station in enumerate(plan.stations, 1):
        if i > 1:
            print(f'回车顶 {plan.transfer_z:g} m → 固定扫码航向，轮速前馈随动 P{i-1}→P{i}',
                  len(plan.ugv_legs[i-2]), '点 → 悬停')
        print(('左站', '右站')[i-1] if len(plan.stations) == 2 else f'P{i}', station)
    print(f'经{plan.stations[-1][-1][0]}回 P{len(plan.stations)} 车顶 {plan.return_z:g} m → 恢复起飞时的相对车头航向 → '
          '水平对准 ≤ %g cm 连续 %g s → 固定车顶 XY 一次慢降 → OFF'
          % (100*ROOF['alignment_xy_m'], ROOF['alignment_duration_s']))
    print('跨站去重，结合下一航点排序。每点停稳 1 s、观察 2 s，漏码原地补扫 1 次，服务超时不重试')
    if args.dry_run:
        return
    import rospy
    rospy.init_node('mission_test7', disable_signals=True)
    if standalone:
        from dll_observer import cli_observer
        with cli_observer('uav_test7', site):
            return fly(plan, site)
    return fly(plan, site)


if __name__ == '__main__':
    from contextlib import nullcontext
    from trip_progress import standalone_lease
    with (nullcontext() if '--dry-run' in sys.argv or '--help' in sys.argv else standalone_lease()):
        main(standalone=True)
