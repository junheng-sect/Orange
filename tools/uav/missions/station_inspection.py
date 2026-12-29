"""MN 巡检的车位监护和悬停作业。复用公共起降、转场和站序循环。"""
import math
import time

from orange_gates import LIMITS
from four_route import CROSSING, TURN_STEPS, needs_turns, station_exit
from tools.uav.mn_pace import current
from tools.uav.math_util import short_line_duration
from mission_mn_follow import healthy_auto
from roof_route import require_stationary, climb
from skills import PilotTakeover, check_ground, follow_leg, transfer_point
from trip_progress import WarningLog


def preview_entry(inputs, measured, target, cfg):
    """只做换列阶段的候选计算。真正交接仍由车站确认、净空和无人机控制器决定。"""
    if not all(map(math.isfinite, measured)):
        return {}
    error = math.dist(target[:3], measured[:3])
    info = dict(next_point_error_m=error,
                next_point_yaw_deg=abs((target[3]-measured[3]+180.) % 360. - 180.))
    if error < cfg.short_leg_m:
        info['candidate_line_s'] = short_line_duration(error, abs(target[2]-measured[2]), cfg, trim=True)
    try:
        vel = inputs.get('/uav/odom').twist.twist.linear
        speed = math.hypot(vel.x, vel.y, vel.z)
    except (RuntimeError, AttributeError):
        return info  # 诊断不参与放行，定位有效性仍由原状态机检查。
    if math.isfinite(speed):
        info['entry_speed_mps'] = speed
    return info


def hover_point(ctx, index, total, target, yaw, seconds, *, photo=False, inspection=None, handoff=None):
    uav = ctx.uav
    xyz, name = target['xyz'], target['name']
    ctx.permit()
    action = {'inspection': inspection} if inspection else {}
    if handoff is not None:
        action['handoff'] = handoff
    uav.goto(*xyz, yaw, frame='map', waypoint=name, **action)
    ctx.permit()
    begin = time.monotonic()
    # 复用原有到位事件。即使底座稍后才读到，也不能把拍摄窗口向后平移。
    fields = dict(index=index, point=name, photo_start_ns=time.time_ns(),
                  photo_end_mono=begin+seconds) if photo else {}
    if inspection:
        fields['inspection'] = inspection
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


class StationMonitor:
    def __init__(self, ctx, inputs):
        self.ctx, self.inputs = ctx, inputs
        self.car, self.cancelled = ctx.ugv, ctx.cancelled
        self.parked = None
        self.ground, self.auto, self.in_transit = True, False, False
        self.warnings = WarningLog(lambda msg: print('WARN: ' + msg, flush=True))

    def __enter__(self):
        ctx = self.ctx
        ctx.uav.wait(lambda: self.inputs.grounded(0.), LIMITS['readiness']['connect_s'])
        ctx.cancelled, ctx.check_station = self.monitor, self.check_station
        self.car.before_dispatch = self.authorize
        self.car.monitor_stations(self.pending, self.warn)
        return self

    def __exit__(self, kind, value, traceback):
        for row in self.warnings.summary():
            print(f"站位告警汇总 {row['phase']} {row['metric']}，累计 {row['count']} 次，"
                  f"峰值 {row['peak']:.4f} {row['unit']}，门限 {row['limit']:g} {row['unit']}", flush=True)

    def warn(self, message, counts, xy, yaw):
        gate = self.car.gate
        for count, metric, value, limit, unit in zip(counts, ('XY', '航向'), (xy, yaw),
                                                     (gate.xy_m, gate.yaw_deg), ('m', '°')):
            if count:
                self.warnings.warn(message, gate.name, metric=f'{metric} 第 {count} 帧',
                                   actual=value, limit=limit, unit=unit)

    def monitor(self):
        if self.cancelled():
            return True
        self.ctx.uav.require_site()
        inputs = self.inputs
        if self.ground and (not inputs.grounded(0.) or inputs.get('/mavros/state').mode != 'POSCTL'):
            raise RuntimeError('载机或起飞检查期间须保持 POSCTL、着地、上锁')
        if self.auto and not healthy_auto(inputs):
            raise RuntimeError('车机定位或绞盘 AUTO 回执异常')
        if self.auto and not self.ground and inputs.airborne_takeover():
            inputs.get('/ugv/pose_map')
            raise PilotTakeover('空中切回 POSCTL，停止自动任务，底座继续监护绞盘')
        if self.in_transit and self.ground:
            if (inputs.get('/winch/state').data != 'OFF' or inputs.get('/winch/duty').data != 0
                    or not inputs.localized()):
                raise RuntimeError('载机进站时绞盘未关闭、未写零或定位失效')
        return False

    def check_station(self, *, wait):
        """监护只查看本帧，派发动作前再等合格站位。"""
        car = self.car
        if self.parked == car.leg:
            car.confirmed(wait=wait)
        elif car.gate and car.gate.fault:
            with car.cv:
                car.gate.check(self.warn)
        elif car.leg == 0:
            require_stationary(car)

    def pending(self, *, dispatching):
        # 已在 confirmed 的站位检查循环中，不再递归进入同一个车段。
        self.ctx.check_inputs()
        # 已激活随动、但尚未发出下一段车轨时，继续逐次核实租约。
        if dispatching and not self.ground:
            self.ctx.uav.require_state('FOLLOWING')

    def authorize(self):
        self.ctx.check_cancel()
        if not self.in_transit or self.ground != (self.car.leg < 2):
            raise RuntimeError('发车阶段与当前任务不一致')
        if not self.ground:
            self.ctx.uav.require_state('FOLLOWING')

    def arrived(self):
        self.parked, self.in_transit = self.car.leg, False
        return self.car.confirmed()

    def enable_auto(self):
        ctx, inputs = self.ctx, self.inputs
        first = self.car.route['labels'][1]
        ctx.feedback('WINCH_AUTO', f'{first} 已停稳，等待底座绞盘 AUTO 回执，请保持上锁')
        sent = time.monotonic()
        ctx.winch.enable_auto(self.car.roof_token, check_cancel=ctx.permit)

        def confirmed():
            keys = ('/winch/state', '/winch/duty', '/winch/distance')
            return all(inputs.latest.get(k, (0.,))[0] > sent for k in keys) and healthy_auto(inputs)

        ctx.uav.wait(confirmed, LIMITS['readiness']['connect_s'])
        self.auto = True
        check_ground(ctx)
        ctx.feedback('WINCH_READY', f'{first} 绞盘 AUTO 已确认，正在复核车顶与航线')


class HoverInspection:
    """与扫码作业共用 inspect_stations。换列保持架面航向，跨侧跟随车头转动。"""
    def __init__(self, route, corridor, monitor, photo):
        self.corridor, self.monitor, self.photo = corridor, monitor, photo
        self.track = monitor.car.route
        self.stations, self.yaw = self.track['stations'], self.track['yaw_deg']
        self.height = self.stations[0]['targets'][0]['xyz'][2]
        self.pace = current()
        if self.pace.mode != 'standard' and photo:
            raise ValueError('提速任务不能缩短拍摄窗口')
        self.dwell = self.pace.dwell(route['point_hover_s'])
        self.pending_entry = None
        self.total = sum(len(s['targets']) for s in self.stations)
        self.index = 0
        self.ctx = monitor.ctx

    def odom(self):
        return self.ctx.uav.transform('uav_odom', 'map')

    def climb(self):
        return climb(self.ctx.uav, self.height)

    def before_arm(self, roof):
        self.corridor.check_all(roof.offset, self.odom())
        self.corridor.check_station(0, self.ctx.ugv.confirmed(), roof.offset, self.odom())
        self.climb()
        check_ground(self.ctx)
        self.monitor.ground = False  # 解锁及倒计时由 UAVClient 监护

    def check_entry(self, index, roof, goal=None):
        """实测姿态可能偏离预检端点，动作前核对实际连接段。"""
        if not self.track.get('imported'):
            return
        car, odom = self.ctx.ugv.confirmed(), self.odom()
        height = station_exit(self.stations[index])['xyz'][2]
        anchor, top = self.corridor.project_roof(car, roof.offset, odom, height)
        target = top if goal is None else goal['xyz']
        label = '转场对正' if goal is None else '进入 '+goal['name']
        self.corridor.check_link(index, label, anchor, self.ctx.uav.pose('map')[:3], target, odom)

    def visit(self, ctx, i, station, roof):
        if i == 0 and not abs(ctx.uav.pose('map')[2]-self.height) <= ctx.uav.c.arrival_m:
            raise RuntimeError(f"{station['name']} 起飞高度偏差超限，取消换列")
        self.corridor.check_station(i, ctx.ugv.confirmed(), roof.offset, self.odom())
        for j, target in enumerate(station['targets']):
            self.check_entry(i, roof, target)
            inspection, handoff = None, None
            if self.pace.mode != 'standard' and j:
                inspection = 'row'
            elif self.pace.motion and not i:
                inspection = 'first'
            elif self.pace.motion and self.pending_entry:
                station_id, token, lease, goal = self.pending_entry
                self.pending_entry = None
                if token != ctx.ugv.roof_token or station_id != i:
                    raise RuntimeError('车段或站序变化，拒绝交接')
                if goal == (*target['xyz'], self.yaw):
                    inspection, handoff = 'entry', (lease, token)
            self.index += 1
            hover_point(ctx, self.index, self.total, target, target.get('yaw_deg', station.get('yaw_deg', self.yaw)),
                        target.get('hover_s', self.dwell), photo=self.photo, inspection=inspection, handoff=handoff)
        # 保持本站停稳监护。每行按最新机车位置复核连接段，不触发悬停、拍照或进度事件。
        for target in station.get('exit_via', ()):
            ctx.permit()
            self.corridor.check_station(i, ctx.ugv.confirmed(), roof.offset, self.odom())
            self.check_entry(i, roof, target)
            ctx.feedback('RETURN_ROW', f"{station['name']} 沿原列下降至 {target['name']}（不计点）",
                         target=target['xyz'], yaw_deg=target['yaw_deg'])
            ctx.permit()
            ctx.uav.goto(*target['xyz'], target['yaw_deg'], frame='map')
            ctx.permit()

    def transfer(self, ctx, i, roof):
        station = self.stations[i]
        label = station['name']+' → '+self.stations[i+1]['name']
        departure = station_exit(station)
        options = dict(height=departure['uav_map'][2], height_frame='uav_map', yaw_frame='map')
        if needs_turns(self.track, i):
            cross = station if station.get('turns') else self.track['crossover']
            options.update(yaw_mode='ugv_relative', yaw_deg=cross['relative_yaw_deg'])
            bearing = None
            for phase, action in enumerate(TURN_STEPS if station.get('turns') else CROSSING):
                path = self.corridor.check_crossing(i, phase, ctx.ugv.confirmed(),
                                                    roof.offset, self.odom(), bearing)
                bearing = path[-1][2]
                step = f'{label} · {phase+1}/{len(CROSSING)} {action}'
                ctx.feedback('CROSSOVER', step, start=path[0], goal=path[-1], **options)
                self._ride(ctx, i, roof, path, step, options, phase=phase)
            return
        path = self.corridor.check_leg(i, ctx.ugv.confirmed(), roof.offset, self.odom())
        if station.get('pivot'):
            options.update(yaw_mode='ugv_relative', yaw_deg=station['relative_yaw_deg'])
        else:
            options.update(yaw_mode='map_fixed', yaw_deg=departure.get('yaw_deg', station.get('yaw_deg', self.yaw)))
        self._ride(ctx, i, roof, path, label, options)

    def _ride(self, ctx, i, roof, path, label, options, *, phase=None):
        car = ctx.ugv
        self.check_entry(i, roof)
        next_entry = None
        if self.pace.mode != 'standard':
            target = self.stations[i+1]
            next_entry = (*target['targets'][0]['xyz'], target.get('yaw_deg', self.yaw))
        self.pending_entry = None
        previous, peak, samples = None, None, 0
        relative = []
        candidate = {}

        def receipt():
            nonlocal previous, peak, samples, candidate
            state = car.check_ride()
            if state is not None:
                goal = transfer_point(ctx.uav, roof, **options)
                pose = ctx.uav.pose('map')
                error = math.dist(goal[:3], pose[:3])
                if self.pace.mode != 'standard':
                    candidate = preview_entry(self.monitor.inputs, pose, next_entry, ctx.uav.c)
                if math.isfinite(error):
                    peak = max(peak or 0., error)
                    samples += 1
                if phase is not None and math.isfinite(pose[3]-goal[3]):
                    # 只记录车机相对航向趋势。跨 ±180° 展开，不据此推断实际绳扭矩。
                    angle = pose[3]-goal[3]+options['yaw_deg']
                    ref = relative[-1] if relative else options['yaw_deg']
                    relative.append(ref + (angle-ref+180.) % 360. - 180.)
            if state and state != previous:
                previous = state
                text = '随车行进' if state == 'MOVING' else '核实连续停稳'
                ctx.feedback('FOLLOWING', label+' · '+text, roof_token=car.roof_token, ugv_state=state)

        self.monitor.in_transit = True
        lease = follow_leg(ctx, roof, path, pause_s=0., check_ride=receipt,
                           align_first=phase == 0 or (phase is None and self.track.get('imported', False)),
                           next_entry=next_entry if self.pace.motion else None, **options)
        actual = self.monitor.arrived()
        details = {}
        if self.pace.mode != 'standard':
            details.update(car.pace_metrics)
            details.update(candidate)
        if self.pace.motion:
            self.pending_entry = (i+1, car.roof_token, lease, next_entry)
        if relative:
            details.update(relative_yaw_min_deg=min(relative), relative_yaw_max_deg=max(relative),
                           relative_yaw_end_deg=relative[-1])
        event = 'STATION' if phase is None or phase == len(CROSSING)-1 else 'CROSSOVER_DONE'
        ctx.feedback(event, label+' 已停稳', actual=actual, goal=path[-1],
                     roof_token=car.roof_token, lease_id=lease, samples=samples, follow_peak_m=peak, **details)
