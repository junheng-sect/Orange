"""MN 空车、载机共用的车端回执顺序和路线检查。"""
import math

import numpy as np

from map_manager.four_stations import CROSSING
from map_manager.roof import check_pose, check_start_heading, require_clear
from map_manager.site import BCLEAR
from map_manager.validator import finite
from orange_gates import LIMITS
from ugv_bridge.ros_client import UGVRosClient, xyyaw
from tools.uav.missions.roof_route import (Corridor, check_bounds, confirmed_endpoint,
                                           confirmed_rest, require_stationary)
from tools.uav.station_gate import StationGate, station_policy, station_limit, within, deviation
from tools.uav.skills import drive_leg
from tools.uav.math_util import odom_vertical
from tools.uav.mn_pace import current, D05S2C3, D05S2C3T, TASKS as PACE_TASKS


TURN_STEPS = ('原地对准下一站', '直行至下一站', '原地对准目标航向')


def needs_turns(track, index):
    return (index == track.get('crossover', {}).get('after')
            or bool(track['stations'][index].get('turns')))


def crossing_goal(start, end, phase, bearing=None, *, imported=False):
    """转向只改变航向，直行到对面固定站位。跨侧方向由第一次发车位锁定。"""
    dx, dy = end[0]-start[0], end[1]-start[1]
    if phase == 1 and finite(bearing):
        if dx*math.cos(bearing)+dy*math.sin(bearing) <= 0:
            raise ValueError('换面直行目标不在跨侧方向前方')
        return [*end[:2], bearing]
    if phase not in (0, 2):
        raise ValueError('换面动作或跨侧航向无效')
    angle = math.atan2(dy, dx) if phase == 0 else end[2]
    if not imported and not -math.pi < (angle-start[2]+math.pi) % (2*math.pi)-math.pi < 0:
        raise ValueError('换面车轨须沿最短弧右转')
    return [*start[:2], angle]


def station_steps(track):
    """每道车令对应的监护站号和换面动作。归位前的原地转向单独处理。"""
    for i in range(len(track['stations'])):
        if i and needs_turns(track, i-1):
            yield i-1, 0
            yield i, 1
            yield i, 2
        elif i and track['stations'][i-1].get('pivot'):
            yield i, 2
        else:
            yield i, None


def approach(track, start, pnc):
    """点 1 仅供预览。按实测起点复核通道，先原地转向，再驶入固定首站。"""
    if len(start) != 3 or not all(map(finite, start)):
        raise ValueError('起点车姿无效')
    goal = track['points'][1]
    require_clear(track, [start, goal], pnc)
    dx, dy = goal[0]-start[0], goal[1]-start[1]
    # 已在首站的到位范围内时直接转正，避免按定位噪声计算进站方向。
    bearing = goal[2] if math.hypot(dx, dy) <= pnc['goal_xy_tol'] else math.atan2(dy, dx)
    return [start[0], start[1], bearing]


def check_continuous_home(track, start, pnc):
    # 原地转向结束后实测位置仍须位于预检胶囊内，车端在前进前再次核实。
    padded = dict(pnc, obstacle_margin=pnc['obstacle_margin']+pnc['goal_xy_tol'])
    require_clear(track, [start, track['points'][1]], padded)


def check_ground_route(track, start, pnc):
    approach(track, start, pnc)
    for i, (first, end) in enumerate(zip(track['points'][1:], track['points'][2:]), 1):
        try:
            require_clear(track, [first,end], pnc)
        except ValueError as exc:
            raise ValueError(f"{track['labels'][i]} 至 {track['labels'][i+1]}：{exc}") from exc


def check_d05s2c3(track):
    """终端摘要已由导入器核验。发车前复核每站首点之后都是同列升降。"""
    stations = track['stations']
    if (not track.get('imported') or track.get('track_id') != BCLEAR+'_import'
            or track.get('station_profile') != 'pnc' or len(stations) != 8
            or 'crossover' in track or track.get('return_via')):
        raise ValueError('D05S2C3 须使用双廊八站导入车轨')
    for i, station in enumerate(stations):
        targets = station['targets']
        if (len(targets) != 7 or station.get('exit_via') or station.get('pivot')
                or bool(station.get('turns')) != (i == 3)):
            raise ValueError('D05S2C3 须逐站七层并在第四站后换排')
        if track.get('terminal_aisle') == D05S2C3T and any(
                point.get('hover_s') != (1. if j in (0, 6) else .5) for j, point in enumerate(targets)):
            raise ValueError('D05S2C3T 首末点须停留 1 秒，中间点 0.5 秒')
        direction = 1 if i % 2 == 0 else -1
        for a, b in zip(targets, targets[1:]):
            if (a['xyz'][:2] != b['xyz'][:2] or a['yaw_deg'] != b['yaw_deg']
                    or not direction*(b['xyz'][2]-a['xyz'][2]) > 0):
                raise ValueError(f"D05S2C3 {station['name']} 须同列同航向逐层升降")


class StationCar(UGVRosClient):
    """仅允许一次归位转向、进站和按站序换列。原短程客户端仍只发一次。"""
    def __init__(self, route, pnc, *, mn_obstacles=False):
        self.gate = self.policy = None
        self.pose_ns = 0
        pace = current()
        if route.get('home_profile') and not (
                route['home_profile'] == 'd06' and route.get('terminal_aisle') == 'D06'
                and route.get('imported') and mn_obstacles and pace.mode == 'standard'):
            raise ValueError('专用进站档只允许 D06 签名终端任务')
        code = route.get('terminal_aisle')
        if (pace.d05s2c3 != (code in (D05S2C3, D05S2C3T))
                or pace.d05s2c3t != (code == D05S2C3T) or (pace.d05s2c3 and not mn_obstacles)):
            raise ValueError('D05S2C3 仅允许绑定相同档位的签名载机巡检')
        if pace.d05s2c3:
            check_d05s2c3(route)
        elif pace.mode != 'standard':
            count = sum(len(s['targets']) for s in route['stations'])
            prefix, _, task = route.get('track_id', '').rpartition('_')
            if (not mn_obstacles or 'crossover' in route or f'uav_mn_four_{count}' not in PACE_TASKS
                    or not prefix.startswith('mn_four_level_') or task != str(count)):
                raise ValueError('启用提速需要指定调平右排巡检车轨')
        super().__init__(route, pnc, mn_obstacles=mn_obstacles, pace=pace)
        self.before_dispatch = None
        self.leg = 0
        self.goal = None
        self.steps = list(station_steps(route))

    def monitor_stations(self, check_pending, warn):
        # 只由载机巡检显式启用。独立空车仍用原来的单次确认。
        if not self.mn_obstacles:
            raise RuntimeError('MN 载机巡检缺少专用激光避障回执')
        self.policy = station_policy(self.route, self.pnc)
        self.check_pending, self.warn = check_pending, warn

    def receive(self, msg, key):
        with self.cv:
            gate = self.gate
            if key != 'pose' or gate is None:
                return super().receive(msg, key)
            import rospy
            stamp = msg.header.stamp.to_nsec()
            if stamp <= 0:
                gate.reject('车姿时间戳无效')
                self.cv.notify_all()
                return
            if stamp <= max(self.pose_ns, gate.token):
                return  # 重复、倒序和上一段的车姿也不能续期
            age = rospy.get_time() - stamp * 1e-9
            loc = LIMITS['localization']
            if not -loc['future_s'] <= age <= loc['odom_timeout_s']:
                gate.reject('车姿时间戳无效或过期')
                self.cv.notify_all()
                return
            self.pose_ns = stamp
            super().receive(msg, key)
            try:
                pose = xyyaw(msg)
                if self.arrival.car_token:
                    # 正式到站后第一帧立即计入站位监护。不能等板端放行才发现连续偏移。
                    start = self.arrival.arrived_ns
                    if start is not None and stamp >= start and self.roof_token == gate.token:
                        gate.observe(stamp, pose)
                        self.arrival.station_ok = gate.ready and not gate.fault
                        self._confirm_car_arrival(self.at['pose'])
                elif (self.arrival.done and self.state == 'ARRIVED'
                        and self.check_ride() == 'ARRIVED' and self.roof_token == gate.token):
                    gate.observe(stamp, pose)
            except (ValueError, RuntimeError) as exc:
                gate.reject(str(exc))

    def confirmed(self, *, wait=True, dispatch_start=None):
        with self.cv:
            gate = self.gate
            if gate is None:
                return confirmed_endpoint(self, self.goal)
            while True:
                if gate is not self.gate or gate.token != self.roof_token or gate.goal != self.goal:
                    raise RuntimeError('站位监护车段已变化')
                ready = gate.check(self.warn)
                pose = confirmed_rest(self)
                if dispatch_start is not None:
                    check_pose(pose, dispatch_start, self.pnc, '实际发车位')
                if ready or not wait:
                    return pose
                self.check_pending(dispatching=dispatch_start is not None)
                self.cv.wait(.02)  # 放开车姿回调锁，等待期间仍检查取消和其他保护

    def _check_roof_leg(self, points, stamp):
        if not self.roof or self.leg > len(self.steps):
            raise RuntimeError('MN 任务发车序列已结束')
        continuous = (self.route.get('home_profile') or self.pace and self.pace.motion) and self.leg == 0
        start, goal = points[0], points[-1]
        if continuous:
            if not self.policy or len(points) != 3 or tuple(points[1]) != tuple(approach(self.route, start, self.pnc)):
                raise ValueError('首站连续进站须按实测起点原地转向')
            index, phase = self.steps[0]
            actual = require_stationary(self)
            expected = self.route['points'][1]
            # 转向可能产生平移。按现有起点容差扩大整段胶囊，车端转完再核实起点。
            check_continuous_home(self.route, start, self.pnc)
        elif self.leg:
            if stamp <= self.roof_token:
                raise RuntimeError('车轨时间戳未递增')
            actual = self.confirmed(dispatch_start=start)
            index, phase = self.steps[self.leg-1]
            expected = self.route['points'][index+1]
            if phase is not None:
                end = self.route['points'][index+(2 if phase == 0 else 1)]
                expected = crossing_goal(start, end, phase, self.goal[2],
                                         imported=self.route.get('imported', False))
        else:
            actual = require_stationary(self)
            expected = approach(self.route, start, self.pnc)
        if self.gate is None:
            check_pose(actual, start, self.pnc, '实际发车位')
        if tuple(expected) != tuple(goal):
            raise ValueError('本段目标与预定站序不一致')
        require_clear(self.route, [actual, goal], self.pnc)
        if self.before_dispatch is None:
            raise RuntimeError('MN 任务缺少发车监护')
        self.before_dispatch()
        self.goal = tuple(goal)
        # leg 仍按逻辑步骤计数。地面两步合并后直接落在 S29，后续站序不变。
        self.leg += 2 if continuous else 1
        if self.policy and self.leg >= 2:
            self.gate = StationGate(self.route, self.policy, index, stamp,
                                    command=goal if phase is not None else None)
        # 两次地面进站保留原判据。T 版覆盖全部空中车段，含末次换列和端墙三步。
        return bool(self.policy and self.leg > 2 and (self.d05c3t or self.leg < len(self.steps)+1))


def arrive_s29(car, guard, feedback):
    start = require_stationary(car)
    turn = approach(car.route, start, car.pnc)
    first = car.route['labels'][1]
    steps = (('实测起点原地转向', turn), (f'驶向 {first} 并对正', car.route['points'][1]))
    continuous = car.route.get('home_profile') or car.pace and car.pace.motion
    if continuous:
        steps = ((f'原地转向接直行，停车后对正 {first}', car.route['points'][1]),)
    for label, goal in steps:
        guard()
        feedback('HOME', label + '，保持着地上锁', start=start, goal=goal)
        path = [start, turn, goal] if continuous else [start, goal]
        drive_leg(car, path, check_cancel=guard, check_ride=car.check_ride,
                  keep_following=lambda: None, pause_s=0.)
        start = car.confirmed()
        feedback('HOME', label+'完成，已停稳', roof_token=car.roof_token, actual=start)
    return start


class SegmentError(ValueError):
    """带站位和动作名称的通道检查错误，供全程汇总及单段复查共用。"""


class FourCorridor(Corridor):
    """在实测起点、首站实测车顶绑定后及每次发车前复查。"""
    def __init__(self, site, track, prior):
        super().__init__(site, track, prior)
        self.policy = station_policy(track, self.pnc)
        plan = track.get('planning', {})
        if 'press_policy' in plan:
            self.cfg['press_policy'] = plan['press_policy']

    def check_snapshot(self, index, actual):
        # 运行时只接受 StationCar.confirmed 返回的合格快照。离线预检也使用同一边界。
        xy, yaw = deviation(actual, self.track['points'][index+1])
        limit = station_limit(self.policy, index, len(self.track['stations']))
        if not within(xy, limit) or not within(yaw, self.policy['yaw_deg']):
            raise ValueError(f"{self.track['stations'][index]['name']}未对准，偏差 {xy:.4f} m / {yaw:.3f}°")

    def check_leg(self, index, start, offset, odom_from_map):
        if needs_turns(self.track, index):
            raise ValueError('换面须逐段核实转向、直行和转正')
        points = self.track['points']
        self.check_snapshot(index, start)
        end = points[index+2]
        if self.track['stations'][index].get('pivot'):
            # 同一站原地转向，保留实测 XY，站位门禁仍相对固定名义站位。
            end = [*start[:2], end[2]]
        elif end[2] != points[index+1][2]:
            check_start_heading(start, end[2], self.pnc)
        path = [start, end]
        require_clear(self.track, path, self.pnc)
        height = self.track['stations'][index]['targets'][-1]['xyz'][2]
        self._check_segment(index, '换列至 '+self.track['labels'][index+2],
                            path, height, offset, odom_from_map, turning=self.track.get('imported', False))
        return path

    def check_crossing(self, index, phase, start, offset, odom_from_map, bearing=None):
        if not needs_turns(self.track, index):
            raise ValueError('当前车段不允许换面')
        if phase == 0:
            self.check_snapshot(index, start)
        else:
            check_start_heading(start, bearing, self.pnc)
        end = self.track['points'][index+2]
        imported = self.track.get('imported', False)
        path = [start, crossing_goal(start, end, phase, bearing, imported=imported)]
        require_clear(self.track, path, self.pnc)
        stations = self.track['stations']
        z = stations[index]['targets'][-1]['xyz'][2]
        # 先保持右排末点高度完成转向。转正后还需覆盖转入左排首点的高度差。
        arrival = stations[index+1]['targets'][0]['xyz'][2] if phase == 2 and not imported else z
        self._check_segment(index, (TURN_STEPS if imported else CROSSING)[phase], path, min(z, arrival), offset,
                            odom_from_map, top=max(z, arrival), turning=True)
        return path

    def _check_segment(self, index, stage, *args, **kwargs):
        try:
            self.check_volume(*args, **kwargs)
        except ValueError as exc:
            if self.track.get('control_point_bounds'):
                raise SegmentError(f"{self.track['labels'][index+1]} {stage}：{exc}") from exc
            if kwargs.get('include_roof'):
                raise ValueError(f'{stage}：{exc}') from exc
            raise

    def check_station(self, index, actual, offset, odom_from_map):
        nominal = self.track['points'][index+1]
        station = self.track['stations'][index]
        self.check_snapshot(index, actual)
        if self.track.get('imported'):
            self._check_imported(index, actual, offset, odom_from_map)
            return
        z = [target['xyz'][2] for target in station['targets']]
        # 既核验固定航点，也核验从实际车顶偏置移至航点及返顶的范围。
        self._check_segment(index, '升降段', [actual, nominal], min(z), offset, odom_from_map, top=max(z))
        # 首末站另验车顶至本站最低行，不能将绳路的逐层检查当成机体检查。
        if (self.track.get('check_roof_volume') and odom_from_map is not None
                and index in (0, len(self.track['stations'])-1)):
            self._check_segment(index, '起飞段' if index == 0 else '返顶段',
                                [actual, nominal], min(z), offset, odom_from_map, include_roof=True)

    def _check_imported(self, index, actual, offset, odom):
        """转场保持上一站末点高度。站内逐段核实进点、任意 XYZ 连线和回顶。"""
        stations = self.track['stations']
        targets = stations[index]['targets']
        start_z = (stations[index-1]['targets'][-1] if index else targets[0])['xyz'][2]
        end_z = targets[-1]['xyz'][2]
        poses = [actual, self.track['points'][index+1]]
        if self.virtual and not index:
            vertical = odom[0][2,2] if odom is not None else 1.
            if not finite(vertical) or vertical <= 0:
                raise SegmentError('起飞坐标竖直方向无效')
            rise = (start_z-self.base_z-offset[2])/vertical
            limits = LIMITS['takeoff']
            if not limits['min_height_m'] <= rise <= limits['max_height_m']:
                raise SegmentError(f"{stations[index]['name']} 相对起飞高度 {rise:.3f} m 超出 "
                                   f"[{limits['min_height_m']}, {limits['max_height_m']}] m")
        if odom is not None or self.virtual:
            if not index:
                self._check_segment(index, '起飞段', poses, start_z, offset, odom, include_roof=True)
            if index == len(stations)-1:
                self._check_segment(index, '返顶段', poses, end_z, offset, odom, include_roof=True)
        anchor, start = self.project_roof(actual, offset, odom, start_z)
        _, end = self.project_roof(actual, offset, odom, end_z)
        path = [('进站车顶', start)] + [(p['name'], p['xyz']) for p in targets] + [('回到车顶', end)]
        for (a, p), (b, q) in zip(path, path[1:]):
            self.check_link(index, a+' 至 '+b, anchor, p, q, odom)

    def project_roof(self, actual, offset, odom, height):
        """与 roof_goal 一致，以车顶实测偏置沿 uav_odom 竖向投影到联合 map 高度。"""
        x, y, yaw = actual
        anchor = (self.map_from_car @ [x, y, 0., 1.])[:3]
        anchor[2] = self.anchor_z
        c, s = math.cos(yaw), math.sin(yaw)
        xy = self.map_from_car[:2,:2] @ (np.array([[c,-s],[s,c]]) @ offset[:2])
        roof = np.array([*(anchor[:2]+xy), self.base_z+offset[2]])
        up = odom_vertical(odom[0]) if odom is not None else np.array([0.,0.,1.])
        return anchor, roof+(height-roof[2])*up

    def check_link(self, index, stage, anchor, start, end, odom):
        """按先验分辨率分段，用端点包络覆盖整段机体和系留线，不只检查采样点。"""
        label = self.track['stations'][index]['name']+' '+stage
        cfg = self.cfg
        body = cfg['body_half_extent']
        pad = np.array([np.linalg.norm(body[:2])]*2+[body[2]])
        xyz = np.array([start, end], dtype=float)
        check_bounds(xyz, cfg['warehouse_min_m'], cfg['warehouse_max_m'], label+' 机体 map', pad)
        if odom is not None:
            r, t = odom
            check_bounds(xyz @ r.T + t, cfg['bounds_min'], cfg['bounds_max'], label+' 局部 uav_odom',
                         0. if self.track.get('control_point_bounds') else np.abs(r) @ pad)
        if self.virtual:
            if xyz[:,2].min()-pad[2] <= anchor[2]:
                raise SegmentError(label+' 机体通道低于锚点')
            try:
                self.virtual.sweep(xyz[:1],xyz[1:],anchor,anchor,label)
            except ValueError as exc:
                raise SegmentError(str(exc)) from exc
            return
        tf = self.air_from_map
        p, q = xyz @ tf[:3,:3].T + tf[:3,3]
        a = tf[:3,:3] @ anchor + tf[:3,3]
        samples = np.linspace(p, q, max(1, math.ceil(np.linalg.norm(q-p)/self.ds))+1)
        base = np.floor((a-self.origin)/self.ds).astype(int)
        for u, v in zip(samples, samples[1:]):
            lo = np.floor((np.minimum(u,v)-pad-self.origin)/self.ds).astype(int)
            hi = np.floor((np.maximum(u,v)+pad-self.origin)/self.ds).astype(int)+1
            if (np.any(lo < 0) or np.any(hi > self.cells.shape) or np.any(base < 0)
                    or np.any(base >= self.cells.shape) or base[2] >= lo[2]):
                raise SegmentError(label+' 机体或系留通道超出先验栅格或低于锚点')
            block = self.cells[lo[0]:hi[0], lo[1]:hi[1], lo[2]:hi[2]]
            if np.any(block == 2):
                raise SegmentError(label+' 机体通道存在占用栅格')
            if np.any(block != 1):
                raise SegmentError(label+' 机体范围存在未观测体素')
            # 按体素高度层包络锚点至机体小段扫出的扇面。左右端点不同高时，
            # 各层上下边界与最高/最低机点的交比给出保守的投影范围。
            layers = np.arange(base[2], hi[2])
            bottom = self.origin[2]+self.ds*layers-a[2]
            ratio = np.clip(np.stack((bottom/(max(u[2],v[2])-a[2]),
                                     (bottom+self.ds)/(min(u[2],v[2])-a[2]))), 0., 1.)
            delta = np.array([u[:2]-a[:2], v[:2]-a[:2]])
            edges = a[:2] + ratio[:,:,None,None]*delta
            left = np.floor((edges.min(axis=(0,2))-pad[:2]-self.origin[:2])/self.ds).astype(int)
            right = np.floor((edges.max(axis=(0,2))+pad[:2]-self.origin[:2])/self.ds).astype(int)+1
            x, y = left.min(axis=0)
            x1, y1 = right.max(axis=0)
            if x < 0 or y < 0 or x1 > self.cells.shape[0] or y1 > self.cells.shape[1]:
                raise SegmentError(label+' 系留通道超出先验栅格')
            xs, ys = np.arange(x,x1)[:,None,None], np.arange(y,y1)[None,:,None]
            mask = (xs >= left[:,0]) & (xs < right[:,0]) & (ys >= left[:,1]) & (ys < right[:,1])
            tube = self.cells[x:x1, y:y1, base[2]:hi[2]]
            if np.any(mask & (tube == 2)):
                raise SegmentError(label+' 系留通道存在占用栅格')
            if not np.all(np.any(mask & (tube == 1), axis=(0,1))):
                raise SegmentError(label+' 系留通道存在未观测高度层')

    def check_all(self, offset=(0.,0.,0.), odom_from_map=None):
        problems = []
        for i, pos in enumerate(self.track['points'][1:]):
            label = self.track['labels'][i+1]
            try:
                self.check_station(i, pos, offset, odom_from_map)
            except ValueError as exc:
                problems.append(str(exc) if isinstance(exc, SegmentError) else f'{label} 升降段：{exc}')
            if i < len(self.track['stations'])-1:
                try:
                    if needs_turns(self.track, i):
                        start, bearing = pos, None
                        for phase in range(len(CROSSING)):
                            _, start = self.check_crossing(i, phase, start, offset, odom_from_map, bearing)
                            bearing = start[2]
                    else:
                        self.check_leg(i, pos, offset, odom_from_map)
                except ValueError as exc:
                    problems.append(str(exc) if isinstance(exc, SegmentError) else
                                    f"{label} 至 {self.track['labels'][i+2]}：{exc}")
        if problems:
            raise ValueError('MN 巡检预检未通过，禁止发车和起飞。'+'。'.join(problems))

    def check(self, start, offset=(0.,0.,0.), odom_from_map=None):
        check_ground_route(self.track, start, self.pnc)
        self.check_all(offset, odom_from_map)


def matches_prior(site, plan, grid):
    if 'virtual_walls' not in plan:
        return grid.get('prior_grid_file') == str(site.mapping/plan['prior_grid'])
    from map_manager.site import ROOT
    from map_manager.validator import bounded
    binding = plan['virtual_walls']
    return (not grid.get('prior_grid_file')
            and grid.get('virtual_walls_file') == str(bounded(ROOT,binding['file']))
            and grid.get('virtual_walls_active_sha256') == binding['sha256'])


def check_grid_coverage(cfg, grid, label):
    """覆盖整个允许控制点窗口，按 GridMap 的体素取整规则另验膨胀余量。"""
    body = cfg.get('body_half_extent')
    radius, half = grid.get('nav_radius'), grid.get('nav_half_height')
    if (not isinstance(body, list) or len(body) != 3 or not all(finite(v) and v > 0 for v in body)
            or not finite(radius) or not finite(half) or radius < max(body[:2]) or half < body[2]):
        raise ValueError(f'{label} EGO 机体半尺寸 {body} m 与膨胀半径 {radius} m、半高 {half} m 不匹配')
    res = grid['resolution']
    padding = np.ceil(np.array([radius, radius, half])/res)*res
    x, y = grid['map_size_x']/2, grid['map_size_y']/2
    center = grid.get('map_center_x_active', 0.)
    if grid.get('rolling_active'):
        if (grid['ground_height'] + padding[2] > cfg['bounds_min'][2]
                or grid['virtual_ceil_height'] - padding[2] < cfg['bounds_max'][2]):
            raise ValueError(label+' 滚动窗口垂直范围不足')
        return
    check_bounds(np.array([cfg['bounds_min'], cfg['bounds_max']]),
                 [center-x, -y, grid['ground_height']], [center+x, y, grid['virtual_ceil_height']],
                 label+' EGO 膨胀范围 uav_odom', padding)


def check_long_flight(site, track, folder, get_param):
    """在准备、派发及任务进程核对双判据路线的控制器回读、先验和规划窗口。"""
    plan = track['planning']
    label = str(sum(len(s['targets']) for s in track['stations'])) + ' 点'
    ceiling = plan.get('ego_ceil_z_m', 5.)
    size_x = plan.get('ego_size_x_m', 20.)
    shifted = 'ego_center_x_m' in plan
    backend = plan.get('map_backend', 'column')
    if backend not in ('incremental','rolling','column') or (backend=='rolling' and 'virtual_walls' not in plan):
        raise ValueError(label+' EGO 地图策略与先验不符')
    incremental = backend in ('incremental', 'rolling')
    rolling = backend == 'rolling'
    columns = 'ego_size_x_m' in plan and not incremental
    loaded = get_param('/uav/loaded_config', {})
    cfg = get_param('/uav/_ego/config', {})
    grid = get_param('/uav_ego/grid_map', {})
    if (not isinstance(loaded, dict) or not isinstance(cfg, dict)
            or loaded.get('path') != str(folder/'uav.yaml')
            or any(obj.get('press_policy') != plan['press_policy']
                   or obj.get('bounds_min') != site.uav['local_min_m']
                   or obj.get('bounds_max') != site.uav['local_max_m'] for obj in (loaded, cfg))):
        raise ValueError(label + '本趟降落策略或控制边界不一致，禁止派发')
    geometry = dict(map_size_x=size_x, map_size_y=plan.get('ego_size_y_m', 20.), map_size_z=ceiling + 1.,
                    resolution=.1, ground_height=-1., virtual_ceil_height=ceiling)
    if 'nav_radius_m' in plan:
        geometry.update(nav_radius=plan['nav_radius_m'], nav_half_height=plan['nav_half_height_m'])
    if not isinstance(grid, dict):
        raise ValueError(label + ' EGO 栅格回读无效，禁止派发')
    if incremental:
        if (grid.get('incremental') is not True or grid.get('rolling') is not rolling
                or grid.get('incremental_active') is not True or grid.get('rolling_active') is not rolling
                or grid.get('incremental_layers') != math.ceil((ceiling+1.)/.1)
                or grid.get('column_inflation') is not False
                or grid.get('column_inflation_active', False)):
            raise ValueError(label + ' EGO 增量地图模式或层数不符，禁止派发')
    elif any(grid.get(k) for k in ('incremental','rolling','incremental_active','rolling_active')):
        raise ValueError(label + ' 未请求增量地图，禁止派发')
    if rolling:
        geometry.update(map_size_x=16., map_size_y=16., map_center_x=0.)
    if shifted:
        # map_center_x 是 launch 入参，active 由 GridMap 实际分配后回读。旧二进制缺少后者。
        if not rolling:
            geometry.update(map_center_x=plan['ego_center_x_m'], map_center_x_active=plan['ego_center_x_m'])
        if (cfg.get('warehouse_min_m') != site.uav['warehouse_min_m']
                or cfg.get('warehouse_max_m') != site.uav['warehouse_max_m']):
            raise ValueError(label + ' 本趟仓库边界不一致，禁止派发')
    elif grid.get('map_center_x', 0.) != 0. or grid.get('map_center_x_active', 0.) != 0.:
        raise ValueError(label + ' EGO 栅格中心偏离本趟原点，禁止派发')
    for key, expected in geometry.items():
        if grid.get(key) != expected:
            value = grid.get(key)
            actual = f'{value:g} m' if finite(value) else '缺失或无效'
            raise ValueError(f"{label} {track['labels'][1]} 至 {track['labels'][-1]} EGO 栅格 "
                             f"uav_odom {key} 回读 {actual}，要求 {expected:g} m，禁止派发")
    if (not matches_prior(site, plan, grid)
            or grid.get('prior_map_sha256') != site.uav['map_sha256']
            or not finite(grid.get('nav_radius'))
            or (columns and grid.get('column_inflation_active') is not True)
            or (not columns and not incremental and 'ego_ceil_z_m' in plan and (
                grid.get('column_inflation') is not False or grid.get('column_inflation_active', False)
                or not finite(grid.get('nav_half_height'))
                or site.uav['local_max_m'][2]+grid['nav_half_height'] > ceiling))
            or (not shifted and not track.get('control_point_bounds')
                and site.uav['local_max_m'][0]+grid['nav_radius'] > size_x/2)):
        raise ValueError(label + ' EGO 栅格、先验或规划范围不一致，禁止派发')
    if incremental:
        check_grid_coverage(cfg, grid, label)
        return
    if shifted or track.get('control_point_bounds'):
        if grid.get('column_inflation') is not True:
            raise ValueError(label + ' EGO 未启用柱状膨胀，禁止派发')
        if shifted:
            # 从分配后的 GridMap 回读层数，防止旧版规划器只处理低 64 层。
            layers = math.ceil(geometry['map_size_z']/geometry['resolution'])
            if grid.get('column_inflation_layers') != layers:
                raise ValueError(f"{label} EGO 柱状膨胀层数回读不符，要求 {layers} 层，禁止派发")
        check_grid_coverage(cfg, grid, f"{label} {track['labels'][1]} 至 {track['labels'][-1]}")


def main():
    """默认只读预检。显式指定原始包时可在隔离目录生成独立先验。"""
    import argparse
    from pathlib import Path
    from map_manager.four_stations import POINT_TASKS, ROUTE_TASKS, flight_site, load_four
    from map_manager.site import load_site
    from uav_mapping.prior_grid import build, sha256, verify

    parser = argparse.ArgumentParser(description='离线复核货架路段及飞行空间，不连接设备')
    parser.add_argument('--site', choices=('mn_four', 'mn_four_level'), default='mn_four')
    parser.add_argument('--map-dir', type=Path, help='包含 map_world.pcd 的地图目录')
    parser.add_argument('--prior', type=Path, help='该图对应的 prior_grid.bin')
    target = parser.add_mutually_exclusive_group()
    target.add_argument('--points', type=int, choices=sorted(POINT_TASKS), default=8, help='选择右排点数')
    target.add_argument('--route', choices=tuple(ROUTE_TASKS), help='调平场地的左排或换面巡检')
    build_from = parser.add_mutually_exclusive_group()
    for n in (20, 28, 203):
        build_from.add_argument(f'--build-{n}-from', type=Path, metavar='BAG',
                                help=f'从原始包生成 {n} 点独立先验，保留默认先验')
    args = parser.parse_args()
    site = load_site(args.site)
    _, track, _ = load_four(site, ROUTE_TASKS[args.route] if args.route else POINT_TASKS[args.points])
    site = flight_site(site, track)
    folder = args.map_dir or site.mapping
    bag = args.build_20_from or args.build_28_from or args.build_203_from
    if bag:
        if args.route or getattr(args, f'build_{args.points}_from', None) != bag or args.prior:
            parser.error('建图参数必须与 --points 点数一致，且不可同时指定 --prior')
        if folder.name != site.uav['map_id'] or sha256(folder/'map_world.pcd') != site.uav['map_sha256']:
            raise ValueError('独立先验需要与当前场地指纹一致的原图')
        if (folder/site.uav['prior_grid']).exists():
            raise ValueError('独立先验已存在，请使用新目录重建或直接校验')
        build(folder, bag, track['planning'].get('prior_bounds_m'), high_prior=site.uav['prior_grid'],
              dense_rays=args.points == 203)
    prior = site.verify_map(folder, prior_path=args.prior)
    verify(folder, prior)
    corridor = FourCorridor(site, track, prior)
    check_ground_route(track, track['points'][0], corridor.pnc)
    print(f"车图已核验，参考点 1 至 {track['labels'][1]} 约 {track['approach_m']:.2f} m，换列共 {track['length_m']:.2f} m")
    for station in track['stations']:
        print(station['name'], ' → '.join(
            f"{t['name']} 机图 Z {t['uav_map'][2]:.3f} m" if 'nominal_agl_m' in t
            else f"{t['name']} 离地 {t['agl']:.2f} m" for t in station['targets']))
    corridor.check_all()
    print('名义升降、换列及系留通道通过。车顶起降段和局部边界须按实测车姿、偏置、里程计变换及现场净空复核。')


if __name__ == '__main__':
    try:
        main()
    except (OSError, ValueError) as exc:
        raise SystemExit(str(exc))
