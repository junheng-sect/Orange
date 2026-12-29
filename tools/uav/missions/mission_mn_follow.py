"""点 1 单程车载起降。只接受底座已确认的任务和已绑定的车机地图。"""
import math
import os
import sys
from pathlib import Path

from map_manager.roof import load_roof
from map_manager.four_stations import FOUR_TASKS, flight_site
from map_manager.site import BCLEAR, load_site
from orange_gates import LIMITS
from ugv_bridge.ros_client import RoofObstacle
from roof_route import Corridor, climb, confirmed_endpoint, require_stationary
from skills import (MissionContext, RoofBinding, check_ground, follow_leg, land_on_roof,
                    mission_guard, prewind)
from test7_recording import wait_recording

TASK = 'uav_mn_follow'


def healthy_auto(inputs):
    return (inputs.get('/winch/state').data in ('LOW', 'MID', 'HIGH')
            and inputs.get('/winch/duty').data >= 0
            and math.isfinite(inputs.get('/winch/distance').data)
            and inputs.localized())


def run(ctx, route, corridor, inputs):
    uav, ugv = ctx.uav, ctx.ugv
    height = route['height_map_m']
    target = None
    auto = False
    ground_check = True
    cancelled = ctx.cancelled

    def monitor():
        if cancelled():
            return True
        uav.require_site()
        if auto and not healthy_auto(inputs):
            raise RuntimeError('车机定位或绞盘 AUTO 回执异常')
        if target is not None:
            confirmed_endpoint(ugv, target)
        elif ground_check:
            require_stationary(ugv)
        return False

    with mission_guard(ctx):
        ctx.cancelled = monitor
        prewind(ctx)
        wait_recording(ugv, feedback=ctx.feedback, check_cancel=ctx.check_cancel, task=TASK)
        check_ground(ctx)
        uav.wait_follow_ready()
        ctx.winch.mode('AUTO')
        uav.wait(lambda: healthy_auto(inputs), LIMITS['readiness']['connect_s'])
        auto = True
        check_ground(ctx)
        offset, angle = uav.measure_roof_offset()
        roof = RoofBinding(tuple(offset), angle)
        def path():
            return corridor.check(require_stationary(ugv),
                                  roof.offset, uav.transform('uav_odom','map'))
        path()
        climb(uav, height)
        uav.wait_arm(prompt='请保持 CH6 高位录包，在 POSCTL 人工解锁')
        uav.takeoff(climb(uav, height))
        uav.hover(route['hover_s'])
        if abs(uav.pose('map')[2]-height) > uav.c.arrival_m:
            raise RuntimeError('起飞高度未达到离地目标，禁止发车')
        points = path()
        relative_z = height-uav.pose('map', ugv=True)[2]
        ground_check = False
        last_receipt = None

        def receipt():
            nonlocal last_receipt
            state = ugv.check_ride()
            if state and state != last_receipt:
                last_receipt = state
                message = '小车直行，保持车顶随动' if state == 'MOVING' else '小车到站，正在核实连续停稳'
                ctx.feedback('FOLLOWING', message, ugv_state=state, roof_token=ugv.roof_token)

        try:
            # 车端回执和连续停稳已经由 wait_arrived 校验，与空车同一时序。
            follow_leg(ctx, roof, points, height=relative_z, height_frame='ugv_base',
                       check_ride=receipt, pause_s=0.)
        except RoofObstacle:
            # follow_leg 已请求停车并退出随动。只有本趟遇障且反馈健康才保留 AUTO。
            ctx.check_cancel()
            ctx.feedback('OBSTACLE', '小车遇障，路线已取消。请核实停车和悬停，飞手接管，绞盘保持 AUTO')
            return False
        target = points[-1]
        ctx.check_cancel()
        ctx.feedback('ROOF_ALIGN', '终点停稳确认，开始对准车顶')
        land_on_roof(ctx, roof, height, height_frame='map', precision=True,
                     land_vel=LIMITS['landing']['default_velocity_mps'])
    return True


def main():
    from ugv_bridge.ros_client import UGVRosClient
    execute(TASK, load_roof, Corridor, UGVRosClient, run)


def execute(task, loader, corridor_type, car_type, mission):
    import rospy
    from base_inputs import Inputs
    from uav_client import UAVClient
    from uav_mapping.prior_grid import verify
    from winch_client import WinchClient

    imported = bool(os.getenv('ORANGE_IMPORT_DIGEST'))
    site = load_site(os.environ['ORANGE_SITE'], validate_routes=not imported)
    if site.site_id == BCLEAR and not (imported and task in FOUR_TASKS):
        raise RuntimeError('B-clear 仅可执行本趟签名巡检')
    if site.site_id != BCLEAR and ('four_stations' in site.paths) != (task in FOUR_TASKS):
        raise RuntimeError('当前场地与车顶任务不匹配')
    route, track, revision = loader(site)
    if (not os.environ.get('ORANGE_BASE_SESSION') or not os.environ.get('ORANGE_TRIP_FOLDER')
            or os.environ.get('ORANGE_ROUTE_REVISION') != revision):
        raise RuntimeError('须经网页底座确认本趟车顶任务')
    site = flight_site(site, track)
    prior = site.verify_map(site.mapping)
    if 'virtual_walls' not in site.uav:
        verify(site.mapping, prior)
    corridor = corridor_type(site, track, prior)
    rospy.init_node('mission_'+task[4:], disable_signals=True)
    inputs = Inputs(site.mapping)
    uav = UAVClient(relative_follow=True)
    uav.bind_site(site)
    if 'press_policy' in track.get('planning', {}):
        from four_route import check_long_flight
        check_long_flight(site, track, Path(os.environ['ORANGE_TRIP_FOLDER']), rospy.get_param)
    if uav.c.press_policy != track.get('planning', {}).get('press_policy', 'standard'):
        raise RuntimeError('降落策略与本趟任务不一致')
    if (getattr(uav.c, 'warehouse_min_m', None) != site.uav['warehouse_min_m']
            or uav.c.warehouse_max_m != site.uav['warehouse_max_m']
            or (track.get('control_point_bounds') and list(uav.c.bounds_min) != site.uav['local_min_m'])
            or list(uav.c.bounds_max) != site.uav['local_max_m']):
        raise RuntimeError('未加载本仓库的飞行边界')
    if 'planning' in track:
        ceiling = track['planning'].get('ego_ceil_z_m')
        grid = rospy.get_param('/uav_ego/grid_map')
        from four_route import matches_prior
        if not matches_prior(site, track['planning'], grid) or (ceiling is not None and (
                grid['virtual_ceil_height'] != ceiling or grid['map_size_z'] + grid['ground_height'] != ceiling)):
            raise RuntimeError('EGO 高度范围或先验与本趟任务不一致')
    if task in FOUR_TASKS:
        import json
        from console_rpc import exchange
        from winch_custody import TripWinch
        if json.loads(os.environ.get('ORANGE_STATION_POLICY', 'null')) != corridor.policy:
            raise RuntimeError('站位、避障或绞盘托管策略与底座不符，禁止派发')
        winch = TripWinch(task, exchange)
    else:
        winch = WinchClient()
    with car_type(track, corridor.pnc) as ugv:
        ctx = MissionContext(uav, ugv, winch, cancelled=rospy.is_shutdown)
        if not mission(ctx, route, corridor, inputs):
            sys.exit(1)
