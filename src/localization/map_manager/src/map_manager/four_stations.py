"""MN 右排的统一几何定义。Web、空车和载机任务共用，不依赖 ROS。"""
import math
import re
from dataclasses import replace
import numpy as np

from . import calib
from .roof import load_roof
from .validator import digest, finite, read

FOUR = 'uav_mn_four'
FOUR_15 = 'uav_mn_four_15'
FOUR_28 = 'uav_mn_four_28'
FOUR_20 = 'uav_mn_four_20'
FOUR_40 = 'uav_mn_four_40'
FOUR_42 = 'uav_mn_four_42'
FOUR_56 = 'uav_mn_four_56'
FOUR_70 = 'uav_mn_four_70'
POINT_TASKS = {8: FOUR, 15: FOUR_15, 20: FOUR_20, 28: FOUR_28, 40: FOUR_40,
               42: FOUR_42, 56: FOUR_56, 70: FOUR_70}
FOUR_TASKS = frozenset(POINT_TASKS.values())
SPARSE_TASKS = frozenset((FOUR_15, FOUR_42))
PNC_STATIONS = frozenset((FOUR, FOUR_20, FOUR_28))
OPTIONAL_ROUTES = {task: f'four_{n}' for n, task in POINT_TASKS.items() if task != FOUR}
DEDICATED_GRIDS = {FOUR_15: 'ugv_grid_20', FOUR_20: 'ugv_grid_20', FOUR_40: 'ugv_grid_roundtrip',
                   FOUR_42: 'ugv_grid_roundtrip',
                   FOUR_56: 'ugv_grid_roundtrip', FOUR_70: 'ugv_grid_20'}


def flight_site(site, track):
    """每趟单独选择先验和窗口，底座的地图、标定和场地签名保持不变。"""
    plan = track.get('planning')
    if plan is None:
        return site
    uav = dict(site.uav, prior_grid=plan['prior_grid'], prior_sha256=plan['prior_sha256'])
    x, y, z = site.uav['local_max_m']
    if 'local_half_y_m' in plan:
        y = plan['local_half_y_m']
        uav['local_min_m'] = [site.uav['local_min_m'][0], -y, site.uav['local_min_m'][2]]
    uav['local_max_m'] = [plan.get('local_max_x_m', x), y, plan.get('local_max_z_m', z)]
    return replace(site, uav=uav)


# 两端使用不同的 BLAS。派发前哈希比较完整任务，统一计算结果的小数位，保留原始配置签名。
def coordinates(values):
    return [round(float(x), 9) for x in values]


def load_four(site, task=FOUR, *, geometry_only=False):
    sparse = task in SPARSE_TASKS
    if (sparse or task == FOUR_56) and site.site_id != 'mn_four_level':
        raise ValueError(task.rsplit('_', 1)[1] + ' 点仅支持 mn_four_level 调平场地')
    if task not in FOUR_TASKS or (task in OPTIONAL_ROUTES and OPTIONAL_ROUTES[task] not in site.paths):
        raise ValueError('当前场地未配置此右排任务')
    if task in DEDICATED_GRIDS and not geometry_only:
        extra = read(site.paths[OPTIONAL_ROUTES[task]])
        base, reference, _ = load_roof(site, grid_key=DEDICATED_GRIDS[task], grid_digest=extra['grid_digest'])
    else:
        base, reference, _ = load_roof(site)
    if task in (FOUR_20, FOUR_40, FOUR_56) and not geometry_only:
        plan = extra['planning']
        expected = {'prior_grid','prior_sha256'}
        if task in (FOUR_40, FOUR_56):
            expected.update(('ego_size_x_m', 'local_max_x_m', 'press_policy'))
        if task == FOUR_56:
            expected.update(('ego_ceil_z_m', 'local_max_z_m'))
        if (not isinstance(plan, dict) or set(plan) != expected
                or plan['prior_grid'] != 'prior_grid_20.bin'
                or not isinstance(plan['prior_sha256'],str)
                or not re.fullmatch('[0-9a-f]{64}', plan['prior_sha256'])):
            raise ValueError('低空任务先验或规划配置无效')
        if task in (FOUR_40, FOUR_56) and (
                plan['press_policy'] != 'fast_depth'
                or not all(finite(plan[k]) for k in ('ego_size_x_m','local_max_x_m'))
                or not site.uav['local_max_m'][0] < plan['local_max_x_m'] < plan['ego_size_x_m']/2):
            raise ValueError(task.rsplit('_',1)[1] + ' 点降落策略或局部规划范围无效')
        if task == FOUR_56:
            low = read(site.paths['four_40'])
            if (extra['grid_digest'] != low['grid_digest']
                    or plan['prior_sha256'] != low['planning']['prior_sha256']
                    or not all(finite(plan[k]) for k in ('local_max_z_m','ego_ceil_z_m'))
                    or not 0 < plan['local_max_z_m'] < plan['ego_ceil_z_m']):
                raise ValueError('56 点长车图、低空先验或局部高度无效')
    if geometry_only:
        # 仅供专用车图损坏时显示点序，无可执行车轨或派发版本。
        reference['grid'] = None
    cfg = read(site.paths['four_stations'])
    heights = cfg['rows_agl_m']
    level = 'row02_uav_map_z_m' in cfg or 'row_spacing_m' in cfg
    if (sparse or task == FOUR_56) and not level:
        raise ValueError(task.rsplit('_', 1)[1] + ' 点须使用调平机图等高航点')
    if base.get('row_height_frame', 'agl') != ('uav_map' if level else 'agl'):
        raise ValueError('点 1 绑定的航点高度坐标系与右排配置不一致')
    if level:
        if ('floor_uv_plane' in cfg or not finite(cfg.get('row02_uav_map_z_m'))
                or not finite(cfg.get('row_spacing_m')) or cfg['row_spacing_m'] <= 0):
            raise ValueError('等高任务须指定机图第 02 行高度与正行距，不能同时指定地面斜率')
        floor = [0., 0., cfg['row02_uav_map_z_m']]
    else:
        floor = cfg['floor_uv_plane']
    step = cfg['spacing_m']
    if (not isinstance(heights, list) or len(heights) != 2 or
            not isinstance(floor, list) or len(floor) != 3 or
            not all(map(finite, [*heights, *floor, step, cfg['s29_u_m'], cfg['control_v_m'],
                                 cfg['aisle_yaw_deg'], cfg['initial_hover_s'], cfg['point_hover_s']])) or
            not 0 < heights[0] < heights[1] or min(step, cfg['initial_hover_s'], cfg['point_hover_s']) <= 0):
        raise ValueError('四站高度、站距、地面标定或悬停时间无效')

    if sparse or task in (FOUR_28, FOUR_70):
        high = read(site.paths['four_28'])
        more, plan = high['additional_rows_agl_m'], high['planning']
        if not isinstance(more, list) or len(more) != 5 or not all(map(finite, more)):
            raise ValueError('28 点任务须配置第 04–08 行离地高度')
        heights = cfg['rows_agl_m'] = heights + more
        if not all(x < y for x, y in zip(heights, heights[1:])):
            raise ValueError('28 点任务各行高度须严格递增')
        if (not isinstance(plan, dict) or set(plan) != {'prior_grid','prior_sha256','prior_bounds_m',
                                                       'ego_ceil_z_m','local_max_z_m'}
                or plan.get('prior_grid') == site.uav['prior_grid']
                or not isinstance(plan.get('prior_grid'), str) or not isinstance(plan.get('prior_sha256'), str)
                or not re.fullmatch(r'[A-Za-z0-9_-]+\.bin', plan['prior_grid'])
                or not re.fullmatch('[0-9a-f]{64}', plan['prior_sha256'])
                or not isinstance(plan.get('prior_bounds_m'), list) or len(plan['prior_bounds_m']) != 6
                or not all(map(finite,plan['prior_bounds_m']))
                or not all(finite(plan[k]) for k in ('local_max_z_m','ego_ceil_z_m'))
                or not site.uav['local_max_m'][2] < plan['local_max_z_m'] < plan['ego_ceil_z_m']):
            raise ValueError('28 点独立先验或局部规划范围无效')
        if (sparse or task == FOUR_70) and not geometry_only:
            # 高位先验共用，长走廊另选本趟规划窗口。
            overlay = extra['planning']
            window = {'ego_size_x_m', 'ego_size_y_m', 'ego_ceil_z_m', 'local_max_x_m',
                      'local_half_y_m', 'local_max_z_m'} if task == FOUR_42 else set()
            if (not isinstance(overlay, dict) or set(overlay) != {'prior_grid','prior_sha256','press_policy'} | window
                    or overlay['press_policy'] != 'fast_depth' or overlay['prior_grid'] != 'prior_grid_28.bin'
                    or any(overlay[k] != plan[k] for k in ('prior_grid', 'prior_sha256'))):
                raise ValueError(task.rsplit('_', 1)[1] + ' 点高位先验或降落策略无效')
            if window and (not all(finite(overlay[k]) for k in window)
                    or not site.uav['local_max_m'][0] < overlay['local_max_x_m'] < overlay['ego_size_x_m']/2
                    or not 0 < overlay['local_half_y_m'] < overlay['ego_size_y_m']/2
                    or not 0 < overlay['local_max_z_m'] < overlay['ego_ceil_z_m']):
                raise ValueError('42 点长走廊规划窗口无效')
            plan = dict(plan, **overlay)

    world = calib.se2(**site.uav['map_from_uav_map'])
    car = np.linalg.inv(calib.se2(**site.ugv['map_from_ugv_map']))
    aisle = calib.se2(0, 0, 0, cfg['aisle_yaw_deg'])
    # 车朝 -U，机头朝 -V。地图中两者的航向相差 90°。
    direction = (car @ world @ aisle)[:2, 0]
    heading = round(math.atan2(-direction[1], -direction[0]), 9)
    yaw = round(math.degrees(calib.yaw(world @ aisle)) - 90., 9)
    a, b, c = floor
    points = [base['start']]
    stations = []
    rows = list(enumerate(heights, start=2))
    last_col = {FOUR_15: 21, FOUR_20: 20, FOUR_40: 10, FOUR_42: 3, FOUR_56: 2, FOUR_70: 20}.get(task, 26)
    if sparse:
        # 先保留货架原行号，再按实际访问的站序交替升降。
        rows = [(row, h) for row, h in rows if row in (3, 5, 7)]
    for i, col in enumerate(range(29, last_col-1, -2 if sparse else -1)):
        u, v = cfg['s29_u_m'] - (29-col)*step, cfg['control_v_m']
        center = aisle @ [u, v, a*u+b*v+c, 1.]
        xy = coordinates((car @ world @ center)[:2])
        points.append([*xy, heading])
        targets = []
        for row, h in (rows if i % 2 == 0 else reversed(rows)):
            raw = center.copy()
            # 等高路线的 h 仅作历史名义行高标注，不参与地图目标计算。
            raw[2] += (row-2)*cfg['row_spacing_m'] if level else h*(1-a*a-b*b)
            xyz = (world @ raw)[:3]
            if not (np.all(xyz > site.uav['warehouse_min_m']) and np.all(xyz < site.uav['warehouse_max_m'])):
                raise ValueError(f'R{col:02}-{row:02} 超出仓库范围')
            target = dict(name=f'R{col:02}-{row:02}', xyz=coordinates(xyz), uav_map=coordinates(raw[:3]))
            target['nominal_agl_m' if level else 'agl'] = h
            targets.append(target)
        stations.append(dict(name=f'S{col:02}', targets=targets))
    track = {k:reference[k] for k in ('map_id','floor_id','grid','calibration_sha256')}
    track.update(station_profile='pnc' if task in PNC_STATIONS else 'scan',
                 track_id=site.site_id+'_'+base['point_id'], labels=['点 1']+[s['name'] for s in stations],
                 points=points, breaks=list(range(len(points))), length_m=(29-last_col)*step,
                 approach_m=round(math.dist(points[0][:2], points[1][:2]), 9), stations=stations, yaw_deg=yaw)
    if task in (FOUR_42, FOUR_56):
        track['control_point_bounds'] = True
    if geometry_only:
        return cfg, track, None
    if task in DEDICATED_GRIDS:
        track['check_roof_volume'] = True
    if task in OPTIONAL_ROUTES:
        track['track_id'] += '_' + task.rsplit('_',1)[1]
        track['planning'] = plan
    return cfg, track, digest([site.signature, base, cfg, track])
