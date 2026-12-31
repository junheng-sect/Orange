"""车顶短程任务。起点与里程使用车图坐标和弧度，高度使用联合地图。"""
import hashlib
import math

from .validator import digest, finite, read
from . import calib


def flight_preview(site, track):
    """任务预览在无人机原图绘制名义跟随段，实际按起飞时车机偏置执行。"""
    import numpy as np
    air = np.linalg.inv(calib.se2(**site.uav['map_from_uav_map']))
    car = calib.se2(**site.ugv['map_from_ugv_map'])
    result = []
    for x,y,_ in track['points']:
        p = car @ [x,y,0.,1.]
        p[2] = track['height_map_m']
        result.append([round(float(v), 6) for v in (air @ p)[:3]])
    return result


def segment(start, length):
    x, y, yaw = start
    if not all(map(finite, (x, y, yaw, length))) or length <= 0:
        raise ValueError('无效的车位或跟随距离')
    return [list(start), [x+length*math.cos(yaw), y+length*math.sin(yaw), yaw]]


def check_start_heading(pose, heading, pnc):
    """点 1 的 XY 仅用于预览。以实测停车位置起步，保留原车头方向检查。"""
    if not all(map(finite, pose)) or not finite(heading):
        raise ValueError('起点车姿无效')
    delta = pose[2] - heading
    angle = abs(math.degrees(math.atan2(math.sin(delta), math.cos(delta))))
    if not angle <= pnc['goal_yaw_tol_deg']:
        raise ValueError(f'车头方向偏差 {angle:.2f}°，允许 {pnc["goal_yaw_tol_deg"]}°')


def check_pose(pose, goal, pnc, label):
    x, y, a = pose
    u, v, b = goal
    error = math.hypot(x-u, y-v)
    angle = abs(math.degrees(math.atan2(math.sin(a-b), math.cos(a-b))))
    if not (error <= pnc['goal_xy_tol'] and angle <= pnc['goal_yaw_tol_deg']):
        raise ValueError(f'{label}未对准，偏差 {error:.3f} m / {angle:.2f}°，'
                         f'允许 {pnc["goal_xy_tol"]} m / {pnc["goal_yaw_tol_deg"]}°')


def require_clear(track, points, pnc):
    """车体扫过的胶囊与占据格或未知格不得相交，计入半个栅格对角线。"""
    plan = track.get('planning', {})
    if 'ground_grid_sha256' in plan:
        if 'virtual_walls' in plan:
            valid = bool(plan['virtual_walls']) and 'prior_grid' not in plan and 'prior_sha256' not in plan
        else:
            valid = bool(plan.get('prior_grid') and plan.get('prior_sha256'))
        if (not valid or not isinstance(track.get('grid'), dict)
                or not plan['ground_grid_sha256'] or track['grid'].get('sha256') != plan['ground_grid_sha256']):
            raise ValueError('车轨核验缺少唯一的空中先验或车图栅格指纹不符')
    if 'virtual_walls' in plan:
        from .virtual_walls import load
        load(plan['virtual_walls']).ground(points, pnc['body_radius']+pnc['obstacle_margin'])
        if 'grid' not in track:
            return
    g = track['grid']
    res, w, h = g['resolution'], g['width'], g['height']
    ox, oy = g['origin']
    r = pnc['body_radius'] + pnc['obstacle_margin'] + res/math.sqrt(2)
    (x, y, _), (u, v, _) = points
    dx, dy = u-x, v-y
    def span(a, b, origin):
        return range(math.floor((min(a,b)-r-origin)/res), math.ceil((max(a,b)+r-origin)/res))
    for j in span(y,v,oy):
        for i in span(x,u,ox):
            a, b = ox+(i+.5)*res-x, oy+(j+.5)*res-y
            f = min(1., max(0., (a*dx+b*dy)/(dx*dx+dy*dy))) if dx or dy else 0.
            if math.hypot(a-f*dx, b-f*dy) <= r and (
                    not (0 <= i < w and 0 <= j < h) or g['data'][j*w+i] != 0):
                raise ValueError('小车直线路径包含未知或占据栅格，取消本趟')


def load_roof(site, *, grid_key='ugv_grid', grid_digest=None):
    route = read(site.paths['roof_follow'])
    src = read(site.paths[grid_key])
    if grid_key != 'ugv_grid' and digest(src) != grid_digest:
        raise ValueError('专用车图版本或指纹不一致')
    g = src['grid']
    if (any(obj[k] != site.ugv[k] for obj in (route,src) for k in ('map_id','floor_id'))
            or route['calibration_sha256'] != site.calibration_sha256
            or route['uav_map_sha256'] != site.uav['map_sha256']):
        raise ValueError('随动路线与车图、楼层、机图或标定不一致')
    if (not all(type(g[k]) is int and g[k] > 0 for k in ('width','height'))
            or not finite(g['resolution']) or g['resolution'] <= 0
            or len(g['origin']) != 2 or not all(map(finite,g['origin']))
            or len(g['data']) != g['width']*g['height']
            or any(type(v) is not int or not -1 <= v <= 100 for v in g['data'])
            or hashlib.sha256(bytes(x&255 for x in g['data'])).hexdigest() != g['sha256']
            or (grid_key == 'ugv_grid' and route['grid_sha256'] != g['sha256'])):
        raise ValueError('点 1 车图栅格校验失败')
    lo, hi = site.uav['warehouse_min_m'], site.uav['warehouse_max_m']
    lower, upper = site.uav['local_min_m'], site.uav['local_max_m']
    if (len(lower) != 3 or len(upper) != 3 or
            not all(finite(a) and finite(b) and a < 0 < b for a,b in zip(lower,upper))):
        raise ValueError('局部窗口无效')
    if (len(lo) != 3 or len(hi) != 3 or not all(finite(a) and finite(b) and a < b for a,b in zip(lo,hi))
            or not all(finite(route[k]) and route[k] > 0 for k in ('height_map_m','hover_s'))
            or not lo[2] < route['height_map_m'] < hi[2]):
        raise ValueError('仓库边界或随动高度无效')
    track = dict(track_id=site.site_id+'_'+route['point_id'], grid=g,
                 map_id=route['map_id'], floor_id=route['floor_id'],
                 calibration_sha256=site.calibration_sha256,
                 points=segment(route['start'], route['distance_m']), breaks=[0,1],
                 length_m=route['distance_m'], height_map_m=route['height_map_m'])
    return route, track, digest([site.signature, route, track])
