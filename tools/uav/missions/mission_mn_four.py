"""MN 右排逐站打点。只由已确认的底座会话派发，不启动扫码客户端。"""
import math
import os
import time
from functools import partial

from map_manager.four_stations import FOUR as TASK, FOUR_20, load_four
from orange_gates import LIMITS
from base_inputs import PILOT_TAKEOVER_EXIT
from ugv_bridge.ros_client import RoofObstacle
from four_route import FourCorridor, StationCar, arrive_s29
from mission_mn_follow import execute, healthy_auto
from roof_route import climb, confirmed_endpoint, require_stationary
from skills import (PilotTakeover, RoofBinding, check_ground, follow_leg, land_on_roof, mission_guard, prewind,
                    transfer_point)
from test7_recording import wait_recording


def hover_point(ctx, index, total, target, yaw, seconds, *, photo=False):
    uav = ctx.uav
    xyz, name = target['xyz'], target['name']
    ctx.check_cancel()
    uav.goto(*xyz, yaw, frame='map')
    begin = time.monotonic()
    # 复用原有到位事件。即使底座稍后才读到，也不能把拍摄窗口向后平移。
    fields = dict(index=index, point=name, photo_start_ns=time.time_ns(),
                  photo_end_mono=begin+seconds) if photo else {}
    ctx.feedback('POINT', f'{index}/{total} · {name} 到位，悬停 {seconds:g} 秒',
                 target=xyz, yaw_deg=yaw, **fields)
    uav.hover(seconds)
    actual = uav.pose('map')
    distance = math.dist(actual[:3], xyz)
    angle = abs((actual[3]-yaw+180.) % 360.-180.)
    if not (distance <= uav.c.arrival_m and angle <= uav.c.arrival_deg):
        raise RuntimeError(f'{name} 悬停偏差 {distance:.3f} m / {angle:.2f}°，'
                           f'允许 {uav.c.arrival_m:g} m / {uav.c.arrival_deg:g}°')
    ctx.feedback('POINT_DONE', f'{index}/{total} · {name} 完成，偏差 {distance:.3f} m / {angle:.2f}°',
                 point=name, index=index, actual=list(map(float, actual)), target=xyz, yaw_deg=yaw,
                 hold_s=time.monotonic()-begin, error_m=distance, error_deg=angle)


def run(ctx, route, corridor, inputs, *, task=TASK, capture_photos=True):
    car, uav = ctx.ugv, ctx.uav
    track, cancelled = car.route, ctx.cancelled
    stations, yaw = track['stations'], track['yaw_deg']
    parked = None
    ground, auto, in_transit = True, False, False

    def monitor():
        if cancelled():
            return True
        uav.require_site()
        if ground:
            if not inputs.grounded(0.) or inputs.get('/mavros/state').mode != 'POSCTL':
                raise RuntimeError('载机或起飞检查期间须保持 POSCTL、着地、上锁')
        if auto and not healthy_auto(inputs):
            raise RuntimeError('车机定位或绞盘 AUTO 回执异常')
        if auto and not ground and inputs.airborne_takeover():
            raise RuntimeError('飞行中退出 OFFBOARD，切回 POSCTL')
        if in_transit and ground:
            if (inputs.get('/winch/state').data != 'OFF' or inputs.get('/winch/duty').data != 0
                    or not inputs.localized()):
                raise RuntimeError('载机进站时绞盘未关闭、未写零或定位失效')
        if parked is not None and parked == car.leg:
            confirmed_endpoint(car, car.goal)
        elif car.leg == 0:
            require_stationary(car)
        return False

    def authorize():
        ctx.check_cancel()
        if not in_transit or ground != (car.leg < 2):
            raise RuntimeError('发车阶段与当前任务不一致')
        if not ground:
            uav.guard('FOLLOWING')

    def keep_auto():
        if ground or not auto or cancelled() or not inputs.airborne_takeover():
            return False
        uav.require_site()
        inputs.get('/ugv/pose_map')
        inputs.get('/uav/odom')
        return healthy_auto(inputs)

    with mission_guard(ctx, keep_auto=keep_auto):
        # 刚建立订阅时等待本趟的新鲜飞控样本，再连续监护着地与上锁。
        uav.wait(lambda: inputs.grounded(0.), LIMITS['readiness']['connect_s'])
        ctx.cancelled = monitor
        car.before_dispatch = authorize
        corridor.check(require_stationary(car))
        prewind(ctx)
        wait_recording(car, feedback=ctx.feedback, check_cancel=ctx.check_cancel, task=task)
        in_transit = True
        arrive_s29(car, ctx.check_cancel, ctx.feedback)
        parked, in_transit = car.leg, False
        check_ground(ctx)
        uav.wait_follow_ready()
        check_ground(ctx)
        ctx.feedback('WINCH_AUTO', 'S29 已停稳，等待绞盘 AUTO 回执，请保持上锁')
        sent = time.monotonic()
        ctx.winch.mode('AUTO')

        def confirmed():
            keys = ('/winch/state', '/winch/duty', '/winch/distance')
            return all(inputs.latest.get(k, (0.,))[0] > sent for k in keys) and healthy_auto(inputs)

        uav.wait(confirmed, LIMITS['readiness']['connect_s'])
        auto = True
        check_ground(ctx)
        ctx.feedback('WINCH_READY', 'S29 绞盘 AUTO 已确认，正在复核车顶与航线')
        offset, angle = uav.measure_roof_offset()
        roof = RoofBinding(tuple(offset), angle)
        height = stations[0]['targets'][0]['xyz'][2]

        def odom():
            return uav.transform('uav_odom', 'map')

        corridor.check_all(roof.offset, odom())
        corridor.check_station(0, confirmed_endpoint(car, car.goal), roof.offset, odom())
        climb(uav, height)
        check_ground(ctx)
        ground = False  # 从 WAIT_ARM 起，解锁和倒计时由 UAVClient 监护。
        uav.wait_arm(prompt='S29 停稳，绞盘 AUTO 已确认。保持 CH6 高位，在 POSCTL 人工解锁')
        ctx.check_cancel()
        uav.takeoff(climb(uav, height))
        uav.hover(route['initial_hover_s'])
        if not abs(uav.pose('map')[2]-height) <= uav.c.arrival_m:
            raise RuntimeError('S29 起飞高度偏差超限，取消换列')

        total = sum(len(s['targets']) for s in stations)
        index = 0
        for i, station in enumerate(stations):
            actual = confirmed_endpoint(car, car.goal)
            corridor.check_station(i, actual, roof.offset, odom())
            for target in station['targets']:
                index += 1
                hover_point(ctx, index, total, target, yaw, route['point_hover_s'],
                            photo=task == FOUR_20 and capture_photos)
            if i == len(stations)-1:
                break
            path = corridor.check_leg(i, confirmed_endpoint(car, car.goal), roof.offset, odom())
            label = station['name']+' → '+stations[i+1]['name']
            last = station['targets'][-1]
            previous, peak = None, None
            samples = 0

            def receipt():
                nonlocal previous, peak, samples
                state = car.check_ride()
                if state is not None:
                    # 当前定位与动态车顶目标的差，离线按录包时间配对后再复核。
                    goal = transfer_point(uav, roof, last['uav_map'][2], height_frame='uav_map',
                                          yaw_mode='map_fixed', yaw_deg=yaw, yaw_frame='map')
                    error = math.dist(goal[:3], uav.pose('map')[:3])
                    if math.isfinite(error):
                        peak = error if peak is None else max(peak, error)
                        samples += 1
                if state and state != previous:
                    previous = state
                    text = '随车行进' if state == 'MOVING' else '核实连续停稳'
                    ctx.feedback('FOLLOWING', label+' · '+text, roof_token=car.roof_token, ugv_state=state)

            in_transit = True
            try:
                lease = follow_leg(ctx, roof, path, height=last['uav_map'][2], height_frame='uav_map',
                                   yaw_mode='map_fixed', yaw_deg=yaw, yaw_frame='map',
                                   pause_s=0., check_ride=receipt)
            except RoofObstacle:
                ctx.check_cancel()
                ctx.feedback('OBSTACLE', label+' 遇障取消，请核实停车与悬停，飞手接管，绞盘保持 AUTO')
                return False
            parked, in_transit = car.leg, False
            actual = confirmed_endpoint(car, path[-1])
            ctx.feedback('STATION', label+' 已停稳', actual=actual, goal=path[-1],
                         roof_token=car.roof_token, lease_id=lease, samples=samples,
                         follow_peak_m=peak)

        ctx.check_cancel()
        ctx.feedback('ROOF_ALIGN', f"{stations[-1]['name']} 已停稳，恢复起飞相对航向并精准返顶")
        land_on_roof(ctx, roof, stations[-1]['targets'][-1]['xyz'][2], height_frame='map',
                     precision=True, land_vel=LIMITS['landing']['default_velocity_mps'])
    return True


def main(task=TASK):
    try:
        execute(task, partial(load_four, task=task), FourCorridor, StationCar,
                partial(run, task=task, capture_photos=os.environ.get('ORANGE_CAPTURE_PHOTOS', '1') == '1'))
    except PilotTakeover as exc:
        print(str(exc), flush=True)
        raise SystemExit(PILOT_TAKEOVER_EXIT)
