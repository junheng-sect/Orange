"""MN 货架任务只组合归位、起飞、巡检和返顶动作。"""
import os
from functools import partial

from map_manager.four_stations import FOUR as TASK, FOUR_20, LEVEL_ONLY_TASKS, load_four
from orange_gates import LIMITS
from base_inputs import PILOT_TAKEOVER_EXIT
from ugv_bridge.ros_client import RoofObstacle
from four_route import FourCorridor, StationCar, arrive_s29, check_continuous_home, station_exit
from mission_mn_follow import execute
from roof_route import require_stationary
from skills import (PilotTakeover, home_ugv, land_on_roof, mission_guard, prewind, takeoff_from_ugv)
from station_inspection import HoverInspection, StationMonitor
from tether_inspection import inspect_stations
from test7_recording import wait_recording
from tools.uav.station_gate import StationFault


def run(ctx, route, corridor, inputs, *, task=TASK, capture_photos=True, trigger=None):
    monitor = StationMonitor(ctx, inputs)
    plan = HoverInspection(route, corridor, monitor, trigger or (task == FOUR_20 and capture_photos))
    ctx.base_winch = True
    with monitor, mission_guard(ctx):
        start = require_stationary(ctx.ugv)
        if ctx.ugv.route.get('terminal_aisle') or 'virtual_walls' in ctx.ugv.route.get('planning', {}):
            # 发车前先按当前车机实测关系核对起降、系留与规划窗口，首站仍重新绑定。
            ctx.uav.wait_follow_ready()
            offset, angle = ctx.uav.measure_roof_offset()
            corridor.check(start, offset, plan.odom())
            plan.climb()
            ctx.feedback('HOME_CHECK', '实测车顶偏置 (%.3f, %.3f, %.3f) m，机车相对航向 %.1f°，全程复核通过'
                         % (*offset, angle))
        else:
            corridor.check(start)
        if plan.pace.motion or ctx.ugv.route.get('home_profile'):
            check_continuous_home(ctx.ugv.route, start, ctx.ugv.pnc)
        prewind(ctx)
        def photo_check(guard):
            seconds = min(p['hover_s'] for s in plan.stations for p in s['targets'])
            ctx.feedback('PHOTO_PRECHECK', f'已开包，发车前复核相机新帧和保存条件（{seconds:g} 秒）')
            try:
                trigger.probe(guard, seconds)
            except RuntimeError as exc:
                ctx.feedback('PHOTO_PRECHECK_FAILED', f'拍照自检失败，未发车，请拨低 CH6 · {exc}')
                raise
        options = dict(before_departure=photo_check) if trigger else {}
        wait_recording(ctx.ugv, feedback=ctx.feedback, check_cancel=ctx.check_cancel, task=task, **options)
        monitor.in_transit = True
        home_ugv(ctx, ctx.ugv.route['points'][1], approach=arrive_s29)
        monitor.arrived()
        roof = takeoff_from_ugv(ctx, plan.climb, route['initial_hover_s'],
                                before_bind=monitor.enable_auto, before_arm=plan.before_arm,
                                prompt=f"{plan.stations[0]['name']} 停稳，绞盘 AUTO 已确认。保持 CH6 高位，在 POSCTL 人工解锁")
        try:
            inspect_stations(ctx, plan, roof, visit=plan.visit, transfer_leg=plan.transfer)
        except RoofObstacle as exc:
            ctx.check_cancel()
            ctx.feedback('OBSTACLE', f'{exc}。请核实停车与悬停，飞手接管，底座监护绞盘')
            return False
        ctx.permit()
        last = plan.stations[-1]
        return_z = station_exit(last)['xyz'][2]
        # 最高行结束的整面任务先逐行回到低位。保持站位监护，回收不产生巡检或采集事件。
        for target in plan.track.get('return_via', ()):
            corridor.check_station(len(plan.stations)-1, ctx.ugv.confirmed(), roof.offset, plan.odom())
            ctx.feedback('RETURN_ROW', f"末站回收，沿原列下降至 {target['name']}（不计点）",
                         target=target['xyz'])
            ctx.permit()
            ctx.uav.goto(*target['xyz'], plan.yaw, frame='map')
            ctx.permit()
            return_z = target['xyz'][2]
        if task in LEVEL_ONLY_TASKS or plan.track.get('control_point_bounds') or plan.track.get('imported'):
            # 末点悬停期间车姿可能变化。用本趟绑定及最新停稳回执复查下降通道。
            corridor.check_station(len(plan.stations)-1, ctx.ugv.confirmed(), roof.offset, plan.odom())
        plan.check_entry(len(plan.stations)-1, roof)
        ctx.feedback('ROOF_ALIGN', f"{last['name']} 已停稳，恢复起飞相对航向并精准返顶")
        land_on_roof(ctx, roof, return_z, height_frame='map',
                     precision=True, land_vel=LIMITS['landing']['default_velocity_mps'])
    return True


def main(task=TASK, *, route_loader=None):
    trigger = None
    try:
        if 'ORANGE_PHOTO_FD' in os.environ:
            from tools.uav.photo_trigger import PhotoTrigger
            trigger = PhotoTrigger(int(os.environ.pop('ORANGE_PHOTO_FD')))
        execute(task, route_loader or partial(load_four, task=task), FourCorridor, partial(StationCar, mn_obstacles=True),
                partial(run, task=task, trigger=trigger,
                        capture_photos=os.environ.get('ORANGE_CAPTURE_PHOTOS', '1') == '1'))
    except StationFault as exc:
        from trip_progress import report
        report('STATION_FAULT', str(exc))
        raise
    except PilotTakeover as exc:
        print(str(exc), flush=True)
        raise SystemExit(PILOT_TAKEOVER_EXIT)
    finally:
        if trigger:
            trigger.close()
