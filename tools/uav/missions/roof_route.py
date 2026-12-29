"""点 1 跟随任务的坐标换算和离线通道核验，不发送任何控制指令。"""
from pathlib import Path
import math

import numpy as np
import yaml

from map_manager import calib
from map_manager.roof import check_pose, check_start_heading, require_clear, segment
from orange_gates import LIMITS

if __package__:
    from ..math_util import odom_vertical
else:
    from math_util import odom_vertical

ROOT = Path(__file__).resolve().parents[3]


def config(path):
    return yaml.safe_load((ROOT/path).read_text())


def check_bounds(points, lower, upper, label, half=0.):
    """所有输入均须在 label 所示的同一坐标系，half 只用于包络检查。"""
    lo, hi = points.min(axis=0)-half, points.max(axis=0)+half
    for axis, a, b, low, high in zip('XYZ', lo, hi, lower, upper):
        if not all(map(math.isfinite, (a, b, low, high))):
            raise ValueError(f'{label} {axis} 坐标或边界非有限')
        if not low <= a <= b <= high:
            raise ValueError(f'{label} {axis} 范围 [{a:.4f}, {b:.4f}] m，'
                             f'超出边界 [{low:.4f}, {high:.4f}] m')


def controller_config(site):
    cfg = config('tools/uav/uav.yaml')
    for key in ('warehouse_min_m', 'warehouse_max_m'):
        cfg[key] = site.uav[key]
    cfg['bounds_min'] = site.uav['local_min_m']
    cfg['bounds_max'] = site.uav['local_max_m']
    cfg['max_map_z'] = cfg['warehouse_max_m'][2]-site.uav['map_from_uav_map']['z']
    return cfg


def climb(uav, height):
    # takeoff 接收沿 uav_odom +Z 的相对高度。以当前控制点为基准，计入坐标系倾角。
    r, _ = uav.transform('map', 'uav_odom')
    if not r[2,2] > 0:
        raise ValueError('地图与里程计竖直方向不一致')
    dz = (height-uav.pose('map')[2])/r[2,2]
    limits = LIMITS['takeoff']
    if not limits['min_height_m'] <= dz <= limits['max_height_m']:
        raise ValueError(f'相对起飞高度越界，目标离地 {height:.3f} m，爬升量 {dz:.3f} m')
    return float(dz)


def require_stationary(ugv, *, landing_goal=None):
    from ugv_bridge.ros_client import xyyaw
    ugv.check_ready()
    twist = ugv.odom.twist.twist
    if not (abs(twist.linear.x) <= LIMITS['ugv']['rest_speed_mps']
            and abs(twist.angular.z) <= LIMITS['ugv']['rest_yaw_rate_radps']):
        raise RuntimeError('小车未停稳')
    pose = xyyaw(ugv.pose)
    if landing_goal is not None:
        check_pose(pose, landing_goal, ugv.pnc, '降落点')
    elif 'stations' not in ugv.route:
        # 单段跟随沿车头直行；四站先从实测车姿转向 S29。
        check_start_heading(pose, ugv.route['points'][0][2], ugv.pnc)
    return pose


def confirmed_rest(ugv, *, landing_goal=None):
    """站位偏差待确认时仍须无条件检查回执、定位和轮速。"""
    if ugv.check_ride() != 'ARRIVED' or ugv.state != 'ARRIVED':
        raise RuntimeError('本趟到站回执失效，禁止返顶降落')
    if not ugv.wait_arrived(0):
        raise RuntimeError('小车连续停稳证据失效，禁止返顶降落')
    return require_stationary(ugv, landing_goal=landing_goal)


def confirmed_endpoint(ugv, goal):
    """空车验收与空地返顶共用本趟回执、连续停稳证据和实际终点。"""
    return confirmed_rest(ugv, landing_goal=goal)


class Corridor:
    """原图匹配和先验指纹由调用方核验。沿车身、系留线和机体扫过的空间采样。"""
    def __init__(self, site, track, prior):
        self.cfg = controller_config(site)
        self.track = track
        self.pnc = config('tools/ugv/pnc.yaml')
        self.map_from_car = calib.se2(**site.ugv['map_from_ugv_map'])
        self.air_from_map = np.linalg.inv(calib.se2(**site.uav['map_from_uav_map']))
        self.virtual = None
        if 'virtual_walls' in track.get('planning', {}):
            from map_manager.virtual_walls import load
            self.virtual = VirtualCorridor(load(track['planning']['virtual_walls'], site), self.cfg)
        else:
            with prior.open('rb') as stream:
                header = stream.readline().split()
                self.ds = float(header[2])
                self.origin = np.asarray(header[3:6], float)
                self.cells = np.fromfile(stream, np.uint8).reshape(tuple(map(int,header[6:9])))
        self.base_z = self.map_from_car[2,3] + site.ugv['ugv_base_height']
        self.anchor_z = self.base_z + config('tools/winch/winch.yaml')['ugv_anchor_offset'][2]

    def check(self, start, offset=(0.,0.,0.), odom_from_map=None):
        track = self.track
        check_start_heading(start, track['points'][0][2], self.pnc)
        points = segment(start, track['length_m'])
        require_clear(track, points, self.pnc)
        self.check_volume(points, track['height_map_m'], offset, odom_from_map)
        return points

    def volume_slices(self, points, goal, offset, odom_from_map, *, top=None, include_roof=False,
                      turning=False):
        """按实际预检几何逐个给出通道切片、机体底层相对下标和检查位置。"""
        cfg = self.cfg
        # 两个端点间取凸包，覆盖实测车顶偏置及锚点上方。栅格 0/1/2 为未知/空闲/占用。
        top = goal if top is None else top
        half = np.array(cfg['body_half_extent'])
        begin, end = (self.map_from_car @ [x,y,0,1] for x,y,_ in points)
        shift = self.map_from_car[:2,:2] @ (calib.se2(0,0,0,math.degrees(points[0][2]))[:2,:2] @ offset[:2])
        # 预览时尚无本趟变换；实测复核同时覆盖原车顶、起降投影和高低两个端点。
        up = odom_vertical(odom_from_map[0]) if odom_from_map is not None else np.array([0.,0.,1.])
        roof_z = self.base_z + offset[2]
        count = 2 if self.virtual else math.ceil(np.linalg.norm(end-begin)/self.ds)+1
        for pos in np.linspace(begin,end,count):
            pos[2] = goal
            roof = np.array([*(pos[:2]+shift), roof_z])
            targets = np.array([[*roof[:2], goal], [*roof[:2], top],
                                roof+(goal-roof_z)*up, roof+(top-roof_z)*up])
            if turning:
                # 换面时偏置随车头转动。用旋转圆盘的外接方形包住整段弧，含倾斜投影。
                radius = np.linalg.norm(offset[:2])
                corners = np.array([[x, y, 0.] for x in (-radius, radius) for y in (-radius, radius)])
                targets = (targets[:, None, :] - [*shift, 0.] + corners).reshape(-1, 3)
            if self.track.get('check_roof_volume'):
                # 同时覆盖固定货架点、车顶目标及倾斜里程计下的竖直投影。
                targets = np.vstack((targets, pos[:3], [pos[0],pos[1],top]))
            if include_roof:
                targets = np.vstack((targets, roof))
            if self.track.get('control_point_bounds'):
                # 仓库约束整机。局部窗口与 Control.inside 一致，约束已补偿杆臂的控制点。
                # EGO 对整个窗口的膨胀余量由 check_long_flight 按本趟回读独立核验。
                check_bounds(targets, cfg['warehouse_min_m'], cfg['warehouse_max_m'],
                             '仓库机体包络 map', half)
                if odom_from_map is not None:
                    r, t = odom_from_map
                    check_bounds(targets @ r.T + t, cfg['bounds_min'], cfg['bounds_max'],
                                 '局部规划控制点 uav_odom')
            elif not (np.all(targets-half >= cfg['warehouse_min_m'])
                    and np.all(targets+half <= cfg['warehouse_max_m'])):
                raise ValueError('跟随目标或机体越出仓库边界')
            elif odom_from_map is not None:
                r, t = odom_from_map
                local = targets @ r.T + t
                if not (np.all(local-half >= cfg['bounds_min']) and np.all(local+half <= cfg['bounds_max'])):
                    raise ValueError('跟随目标超出本次局部规划覆盖')
            if self.virtual:
                yield targets, np.array([*pos[:2], self.anchor_z])
                continue
            a = self.air_from_map @ pos
            volume = np.vstack((pos[:3], targets)) @ self.air_from_map[:3,:3].T + self.air_from_map[:3,3]
            pad = np.array([np.linalg.norm(half[:2])]*2+[half[2]])
            lo = np.floor((volume.min(axis=0)-pad-self.origin)/self.ds).astype(int)
            hi = np.floor((volume.max(axis=0)+pad-self.origin)/self.ds).astype(int)+1
            base = math.floor((a[2]-goal+self.anchor_z-self.origin[2])/self.ds)
            if np.any(lo<0) or np.any(hi>self.cells.shape) or not 0 <= base < lo[2]:
                if self.track.get('control_point_bounds'):
                    raise ValueError(f'机体及系留通道超出先验栅格 uav_map，体素范围 '
                                     f'{lo.tolist()} 至 {hi.tolist()}，锚点层 {base}，'
                                     f'有效下标从 0 至 {list(self.cells.shape)}（不含上界）')
                raise ValueError('跟随通道超出先验栅格')
            yield np.s_[lo[0]:hi[0],lo[1]:hi[1],base:hi[2]], lo[2]-base, a

    def check_volume(self, points, goal, offset, odom_from_map, *, top=None, include_roof=False,
                     turning=False):
        """在给定车图线段或单站上检查跟随高度，竖向航段同时检查到 top。"""
        if self.virtual:
            ends = self.volume_slices(points, goal, offset, odom_from_map, top=top,
                                      include_roof=include_roof, turning=turning)
            (a,anchor), (b,next_anchor) = ends
            self.virtual.sweep(a,b,anchor,next_anchor,'转场或起降')
            return

        def location(p):
            return f'（uav_map 平面位置 {p[0]:.2f}, {p[1]:.2f} m）'

        for region, body, a in self.volume_slices(
                points, goal, offset, odom_from_map, top=top, include_roof=include_roof, turning=turning):
            tube = self.cells[region]
            if np.any(tube == 2):
                detail = location(a) if self.track.get('control_point_bounds') else ''
                raise ValueError('飞行或系留通道存在占用栅格'+detail)
            unknown = np.count_nonzero(tube[:,:,body:] != 1)
            if unknown:
                raise ValueError(f'机体范围含 {unknown} 个未观测体素，空闲证据不足'+location(a))
            # 近车体处有雷达盲区。逐层检查占用与观测，不能以此替代现场净空确认。
            if not np.all(np.any(tube == 1, axis=(0,1))):
                detail = location(a) if self.track.get('control_point_bounds') else ''
                raise ValueError('起降或系留线通道存在未观测高度层'+detail)


class VirtualCorridor:
    """相邻姿态间使用凸包外接盒，连续覆盖机体、绳路及移动锚点。"""
    def __init__(self, walls, cfg):
        self.walls = walls
        half = cfg['body_half_extent']
        self.pad = np.array([np.linalg.norm(half[:2])]*2+[half[2]])
        self.rope = self.pad * [1.,1.,0.]
        self.cfg = cfg

    def sweep(self, start, end, anchor, next_anchor, label):
        check_bounds(np.vstack((start,end)), self.cfg['warehouse_min_m'],
                     self.cfg['warehouse_max_m'], label+' 机体 map', self.pad)
        # 仅为收紧斜向长航段的外包盒细分，每个子段均包含两端和中间所有位置。
        delta = max(np.linalg.norm((end-start)[:,:2],axis=1))
        n = max(1, math.ceil(delta/self.pad[0]))
        frames = np.linspace(start,end,n+1)
        anchors = np.linspace(anchor,next_anchor,n+1)
        for i in range(n):
            xyz = np.vstack(frames[i:i+2])
            self.walls.check(xyz,self.pad,label+' 机体')
            self.walls.check(np.vstack((anchors[i:i+2],xyz)), self.rope,label+' 系留线')
