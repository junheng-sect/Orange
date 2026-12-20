"""Defaults are the legacy quality gates; no relaxation for the new solver."""
import math
import os
import yaml

from orange_gates import LIMITS

DEFAULTS=dict(LIMITS['relocalization'], res=.05, sigma=.05, max_cands=6000, yaw_step_deg=2.,
              nn_reach=.15, min_range=1., n_candidates=8,
              max_grid_cells=50000000,max_expand_bytes=1073741824,
              # 室外大图（11-05 加）：0 = 不用，室内配置不受影响
              crop_radius=0.,crop_below=.5,crop_above=4.,map_voxel=0.,ground_voxel=0.,
              zone_radius=0.,zone_height=.5,max_range=0.,split_ground=0)
ZERO_OFF={'crop_radius','map_voxel','ground_voxel','zone_radius','max_range','split_ground'}


def load(path=None,overrides=None, *, zone_center_xy_m=None, zone_center_z_m=None):
    c=dict(DEFAULTS)
    if path:
        with open(os.path.expanduser(path)) as f:
            d=yaml.safe_load(f) or {}
        if not isinstance(d,dict) or set(d)-set(c):raise ValueError('unknown configuration keys')
        c.update(d)
    c.update({k:v for k,v in (overrides or {}).items() if v is not None})
    for k,v in c.items():
        if not isinstance(v,(float,int)) or isinstance(v,bool) or not math.isfinite(v) or v<0 or v==0 and k not in ZERO_OFF:
            raise ValueError('invalid positive parameter: '+k)
    for k in ['max_cands','n_candidates','confirmations','tries','max_grid_cells','max_expand_bytes','split_ground']:
        if int(c[k])!=c[k]:raise ValueError('integer required: '+k)
        c[k]=int(c[k])
    if c['confirmations']<2 or c['confirmations']>c['tries']:raise ValueError('require 2 <= confirmations <= tries')
    if c['n_candidates']>8 or c['max_tilt_deg']>10:raise ValueError('candidate/tilt budget exceeded')
    if c['crop_radius'] and c['zone_radius']>=c['crop_radius']:raise ValueError('require zone_radius < crop_radius')
    if zone_center_xy_m is not None:
        if (not isinstance(zone_center_xy_m, (tuple, list)) or len(zone_center_xy_m) != 2
                or not all(type(x) in (int, float) and math.isfinite(x) for x in zone_center_xy_m)):
            raise ValueError('重定位中心须为两个有限坐标（m）')
        if not c['zone_radius']:
            raise ValueError('重定位中心要求启用起飞区')
        # 指定中心纳入索引指纹。未指定时沿用已有场地的缓存。
        c['zone_center_xy_m'] = tuple(map(float, zone_center_xy_m))
    if zone_center_z_m is not None:
        if type(zone_center_z_m) not in (int, float) or not math.isfinite(zone_center_z_m):
            raise ValueError('起飞区高度中心须为有限坐标（m）')
        if not c['zone_radius']:
            raise ValueError('指定高度中心要求启用起飞区')
        c['zone_center_z_m'] = float(zone_center_z_m)
    return c
