"""地图 2 载机地面往返。配置和预览不依赖 ROS。"""
import math

import numpy as np

from . import calib
from .roof import check_start_heading, load_roof, require_clear
from .validator import digest, finite, read

ROUNDTRIP = 'uav_mn_roundtrip'


def waypoints(start, xy):
    """折返点是固定车图坐标，返回目标和最终车头跟随本趟起点。"""
    dx, dy = xy[0]-start[0], xy[1]-start[1]
    if not math.hypot(dx, dy) > 0:
        raise ValueError('实测起点与折返点重合')
    out, back = (round(math.atan2(y, x), 9) for x, y in ((dx, dy), (-dx, -dy)))
    return [list(start), [*xy, out], [*xy, back], [*start[:2], back], list(start)]


def load_roundtrip(site, *, level_ev=False):
    cfg = read(site.paths['roundtrip'])
    # 普通 XZ 路线和历史录包的指纹只绑定原有配置。
    distance = cfg.pop('level_ev_one_way_m', None)
    base, track, _ = load_roof(site, grid_key='ugv_grid_roundtrip', grid_digest=cfg['grid_digest'])
    xy, hold, start = cfg['turn_xy_m'], cfg['sample_s'], base['start']
    if (not isinstance(xy, list) or len(xy) != 2 or not all(map(finite, xy))
            or not finite(hold) or hold <= 0 or not math.dist(start[:2], xy) > 0):
        raise ValueError('地面往返的折返点或静止采样时间无效')
    turn = '第 1 列'
    if level_ev:
        length = math.dist(start[:2], xy)
        if site.site_id != 'mn_four_level' or not finite(distance) or not 0 < distance < length:
            raise ValueError('调平外部定位往返须在调平场地配置原线段内的折返点')
        # 只对地图上的名义起点做插值。实车偏离点 1 时也不能把折返点向前推。
        xy = [round(a+(b-a)*distance/length, 9) for a,b in zip(start[:2], xy)]
        cfg['level_ev_one_way_m'] = distance
        turn = f'{distance:g} m 折返点'
    points = waypoints(start, xy)
    del track['height_map_m']
    track.update(roundtrip=True, start_source='measured', track_id=track['track_id']+'_roundtrip',
                 points=points, length_m=round(2*math.dist(start[:2], xy), 9),
                 labels=['点 1 出发前', turn+'掉头前', turn+'掉头后', '返回点 1 转向前', '恢复出发朝向后'],
                 breaks=[0, 1, 3], sample_s=hold)
    return track, digest([site.signature, cfg, track])


def preview(site, track):
    """主地图显示车身基准高度的去程和回程，原地转向共用同一个标记。"""
    m = np.linalg.inv(calib.se2(**site.uav['map_from_uav_map'])) @ calib.se2(**site.ugv['map_from_ugv_map'])
    z = site.ugv['ugv_base_height']
    return [[round(float(v), 6) for v in (m @ [*track['points'][i][:2], z, 1.])[:3]]
            for i in track['breaks']]


def check_route(track, pose, pnc):
    """点 1 仅供预览和车头校验。按实际车位检查去回两段和原地转向。"""
    check_start_heading(pose, track['points'][0][2], pnc)
    points = waypoints(pose, track['points'][1][:2])
    check_start_heading(pose, points[1][2], pnc)
    for a, b in zip(points, points[1:]):
        require_clear(track, (a, b), pnc)
    return points
