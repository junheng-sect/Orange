"""任务与板端共用的已核验场地模型。输入航点为联合 map，车姿为 ugv_map。"""
import hashlib
import json
import math
from functools import lru_cache
from itertools import product

import numpy as np

from . import calib
from .validator import bounded, finite, read_bytes, unique


def geometry_signature(site):
    # B-clear 的厂商地图编号在签发后登记。运行中的车图身份仍由底座独立校验。
    from .site import BCLEAR
    if site.site_id != BCLEAR:
        return site.calibration_sha256
    return calib.signature(dict(uav_map=site.uav['map_id'], ugv_map_id=None,
        height=float(site.ugv['ugv_base_height']), map_uav=calib.se2(**site.uav['map_from_uav_map']),
        map_ugv=calib.se2(**site.ugv['map_from_ugv_map'])))


def load(binding, site=None):
    from .site import ROOT
    path = bounded(ROOT, binding['file'])
    model = _parse(read_bytes(path), binding['sha256'])
    if site:
        data = model.data
        if (data['site'] != site.site_id or data['map_id'] != site.uav['map_id']
                or data['map_sha256'] != site.uav['map_sha256']
                or data['calibration_sha256'] != geometry_signature(site)
                or data['map_from_uav_map'] != site.uav['map_from_uav_map']
                or data['map_from_ugv_map'] != site.ugv['map_from_ugv_map']):
            raise ValueError('虚拟墙与场地、地图或标定不一致')
    return model


@lru_cache(maxsize=4)
def _parse(raw, expected):
    if hashlib.sha256(raw).hexdigest() != expected:
        raise ValueError('虚拟墙文件指纹不一致')
    return VirtualWalls(json.loads(raw, object_pairs_hook=unique))


def _vector(values, n):
    if not isinstance(values, list) or len(values) != n or not all(map(finite, values)):
        raise ValueError('虚拟墙坐标无效')
    return np.asarray(values, float)


def _outside(rooms, dim):
    # 按净空端面分割并集的补集。跨两个相邻净空的包络不能只查首尾点。
    edges = [sorted({p[k] for box in rooms for p in box}) for k in range(dim)]
    for parts in product(*(zip(e, e[1:]) for e in edges)):
        lo, hi = np.array(parts).T
        if not any(np.all(lo >= a[:dim]) and np.all(hi <= b[:dim]) for a,b in rooms):
            yield lo, hi


class VirtualWalls:
    def __init__(self, data):
        self.data = data
        if (data['schema'] != 1 or data['frame'] != 'map' or data['audited'] is not True
                or not finite(data['front_margin_m']) or data['front_margin_m'] < 0):
            raise ValueError('虚拟墙版本、坐标系或场地核验无效')
        axis = data['axis']
        tf = data['map_from_uav_map']
        for t in (tf, data['map_from_ugv_map']):
            if not all(finite(t[k]) for k in ('x','y','z','yaw_deg')):
                raise ValueError('虚拟墙标定无效')
        if not finite(axis['uav_rotation_deg']):
            raise ValueError('虚拟墙沿架角无效')
        self.origin = np.array([tf['x'], tf['y']])
        self.offset = _vector(axis['offset_m'], 2)
        self.rot = calib.se2(0,0,0,tf['yaw_deg']-axis['uav_rotation_deg'])[:2,:2]
        self.car = calib.se2(**data['map_from_ugv_map'])
        ids = set()

        def boxes(key):
            if not data[key]:
                raise ValueError('场地缺少虚拟墙或净空')
            for item in data[key]:
                name = item['id']
                a,b = (_vector(item[k], 3) for k in ('lo','hi'))
                if not isinstance(name,str) or not name or name in ids or np.any(a >= b):
                    raise ValueError('虚拟墙编号或范围无效')
                ids.add(name)
                yield a,b

        walls = list(boxes('boxes'))
        rooms = list(boxes('rooms'))
        self.lo = np.min([a for a,b in rooms], axis=0)
        self.hi = np.max([b for a,b in rooms], axis=0)
        self.layers = {}
        for dim in (2,3):
            obstacles = [(o['id'],a[:dim],b[:dim]) for o,(a,b) in zip(data['boxes'], walls)
                         if dim == 3 or o.get('kind') != 'overhead']
            obstacles.extend(('净空外部',a,b) for a,b in _outside(rooms,dim))
            names, lower, upper = zip(*obstacles)
            self.layers[dim] = names, np.array(lower), np.array(upper)

    def uvz(self, xyz):
        p = np.array(xyz, float)
        if not np.isfinite(p).all():
            raise ValueError('虚拟墙检查坐标非有限')
        p[..., :2] = (p[..., :2]-self.origin) @ self.rot + self.offset
        return p

    def check(self, xyz, pad, label):
        """连续扫掠的保守包围盒。pad 已按本次检查选择机体或绳路包络。"""
        p = self.uvz(xyz)
        self._box(p.min(axis=0)-pad, p.max(axis=0)+pad, label)

    def _box(self, lo, hi, label):
        names, a,b = self.layers[3]
        gaps = np.maximum(a-hi, lo-b).max(axis=1)
        i = gaps.argmin()
        if gaps[i] <= 0:
            raise ValueError(f'{label} 与 {names[i]} 冲突，轴向净距 {gaps[i]:.3f} m，沿架范围 {lo.round(3)} 至 {hi.round(3)}')
        margin = min(np.min(lo-self.lo), np.min(self.hi-hi))
        if margin < 0:
            raise ValueError(f'{label} 越出场地净空，净距 {margin:.3f} m')

    def ground(self, points, radius):
        xy = np.array([p[:2] for p in points])
        p,q = self.uvz(xy @ self.car[:2,:2].T + self.car[:2,3])
        names,a,b = self.layers[2]
        # 线段与矩形的最小距离来自端点、四角投影或穿越。
        d = q-p
        corners = np.stack([a,b,np.column_stack((a[:,0],b[:,1])),np.column_stack((b[:,0],a[:,1]))], axis=1)
        t = np.clip(((corners-p) @ d)/(d@d),0.,1.) if d@d else np.zeros(corners.shape[:2])
        dist = np.linalg.norm(corners-p-t[...,None]*d,axis=2).min(axis=1)
        enter, leave = np.zeros(len(a)), np.ones(len(a))
        for k in range(2):
            if d[k]:
                left, right = (a[:,k]-p[k])/d[k], (b[:,k]-p[k])/d[k]
                enter = np.maximum(enter,np.minimum(left,right))
                leave = np.minimum(leave,np.maximum(left,right))
            else:
                leave[(p[k]<a[:,k]) | (p[k]>b[:,k])] = -1
        dist[enter<=leave] = 0
        for v in (p,q):
            dist = np.minimum(dist,np.linalg.norm(v-np.clip(v,a,b),axis=1))
        i = dist.argmin()
        if dist[i] <= radius:
            raise ValueError(f'车轨与 {names[i]} 冲突，净距 {dist[i]-radius:.3f} m，沿架 {p.round(3)} 至 {q.round(3)}')
        margin = min(np.min(np.minimum(p,q)-self.lo[:2]),np.min(self.hi[:2]-np.maximum(p,q)))-radius
        if margin < 0:
            raise ValueError(f'车轨越出净空，净距 {margin:.3f} m')
