"""MN 货架巡检几何。Web、空车和载机任务共用，不依赖 ROS。"""
import math
import re
from dataclasses import replace
import numpy as np

from . import calib
from .roof import load_roof
from .validator import digest, finite, read

CROSSING = ('右转对准跨侧方向', '跨侧直行', '右转对准返程方向')
FOUR = 'uav_mn_four'
FOUR_15 = 'uav_mn_four_15'
FOUR_28 = 'uav_mn_four_28'
FOUR_20 = 'uav_mn_four_20'
FOUR_40 = 'uav_mn_four_40'
FOUR_42 = 'uav_mn_four_42'
FOUR_56 = 'uav_mn_four_56'
FOUR_70 = 'uav_mn_four_70'
FOUR_203 = 'uav_mn_four_203'
POINT_TASKS = {8: FOUR, 15: FOUR_15, 20: FOUR_20, 28: FOUR_28, 40: FOUR_40,
               42: FOUR_42, 56: FOUR_56, 70: FOUR_70, 203: FOUR_203}
# 命名路线独立于旧右排点数。依次为规划配置来源、最小列号、是否右出左回。
_ROUTES = {
    'left8': (FOUR_56, 26, False), 'left20': (FOUR_56, 20, False),
    'left28': (FOUR_70, 26, False),
    'rl16': (FOUR_56, 26, True), 'rl56': (FOUR_70, 26, True),
}
ROUTE_TASKS = {name: FOUR+'_'+name for name in _ROUTES}
ROUTE_COUNTS = {name: (30-last) * (7 if source == FOUR_70 else 2) * (2 if both else 1)
                for name, (source, last, both) in _ROUTES.items()}
FOUR_TASKS = frozenset(POINT_TASKS.values()) | frozenset(ROUTE_TASKS.values())
SPARSE_TASKS = frozenset((FOUR_15, FOUR_42))
LEVEL_ONLY_TASKS = SPARSE_TASKS | frozenset(ROUTE_TASKS.values()) | {FOUR_203}
PNC_STATIONS = frozenset((FOUR, FOUR_20, FOUR_28))
OPTIONAL_ROUTES = {task: f'four_{n}' for n, task in POINT_TASKS.items() if task != FOUR}
OPTIONAL_ROUTES.update(dict.fromkeys(ROUTE_TASKS.values(), 'four_left'))
DEDICATED_GRIDS = {FOUR_15: 'ugv_grid_20', FOUR_20: 'ugv_grid_20', FOUR_40: 'ugv_grid_roundtrip',
                   FOUR_42: 'ugv_grid_roundtrip', FOUR_203: 'ugv_grid_roundtrip',
                   FOUR_56: 'ugv_grid_roundtrip', FOUR_70: 'ugv_grid_20'}
DEDICATED_GRIDS.update({ROUTE_TASKS[k]: DEDICATED_GRIDS[source] for k, (source, _, _) in _ROUTES.items()})


def station_columns(task):
    """按任务定义推算站序，展示场地容量时无需读取其他路线。"""
    if task in ROUTE_TASKS.values():
        task, last_col, _ = _ROUTES[task.rsplit('_', 1)[1]]
    else:
        last_col = {FOUR_15: 21, FOUR_20: 20, FOUR_40: 10, FOUR_42: 3, FOUR_56: 2,
                    FOUR_70: 20, FOUR_203: 1}.get(task, 26)
    return range(29, last_col-1, -2 if task in SPARSE_TASKS else -1)


def flight_site(site, track):
    """每趟单独选择先验和窗口，底座的地图、标定和场地签名保持不变。"""
    plan = track.get('planning')
    if plan is None:
        return site
    if 'virtual_walls' in plan:
        uav = dict(site.uav, virtual_walls=plan['virtual_walls'])
        uav.pop('prior_grid')
        uav.pop('prior_sha256', None)
    else:
        uav = dict(site.uav, prior_grid=plan['prior_grid'], prior_sha256=plan['prior_sha256'])
    if 'warehouse_max_z_m' in plan:
        uav['warehouse_max_m'] = [*site.uav['warehouse_max_m'][:2], plan['warehouse_max_z_m']]
    x, y, z = site.uav['local_max_m']
    if 'local_half_y_m' in plan:
        y = plan['local_half_y_m']
        uav['local_min_m'] = [plan.get('local_min_x_m', site.uav['local_min_m'][0]), -y, site.uav['local_min_m'][2]]
    if 'reloc_center_m' in plan:
        center = plan['reloc_center_m']
        uav.update(reloc_center_xy_m=center[:2], reloc_center_z_m=center[2], reloc_zone_cache=True)
    uav['local_max_m'] = [plan.get('local_max_x_m', x), y, plan.get('local_max_z_m', z)]
    return replace(site, uav=uav)


# 两端使用不同的 BLAS。派发前哈希比较完整任务，统一计算结果的小数位，保留原始配置签名。
def coordinates(values):
    return [round(float(x), 9) for x in values]


def _left_face(site, count):
    left = read(site.paths['four_left'])
    # 单独取出任务参数，避免它进入其他共用左排标定的航线指纹。
    inflation = left.pop('left20_inflation', None)
    keys = ('s29_u_m', 'control_v_m', 'row02_uav_map_z_m', 'row_spacing_m', 'row02_nominal_agl_m')
    if (set(left) != {'calibration_sha256', *keys}
            or left.get('calibration_sha256') != site.calibration_sha256
            or not all(finite(left.get(k)) for k in keys)
            or min(left['row02_nominal_agl_m'], left['row_spacing_m']) <= 0):
        raise ValueError('左排标定、基准高度或行距无效')
    left['rows_agl_m'] = [round(left['row02_nominal_agl_m'] + j*left['row_spacing_m'], 9)
                          for j in range(count)]
    return left, inflation


def load_four(site, task=FOUR, *, geometry_only=False):
    requested = task
    named = task in ROUTE_TASKS.values()
    both = False
    if named:
        if site.site_id != 'mn_four_level' or 'four_left' not in site.paths:
            raise ValueError('左排及双面巡检仅支持 mn_four_level 调平场地')
        # 直接复用已绑定的车图、先验、规划窗口及降落策略，不再复制一套配置。
        task, _, both = _ROUTES[requested.rsplit('_', 1)[1]]
    sparse = task in SPARSE_TASKS
    if (sparse or task in (FOUR_56, FOUR_203)) and site.site_id != 'mn_four_level':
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
    if (named or sparse or task in (FOUR_56, FOUR_203)) and not level:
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

    if sparse or task in (FOUR_28, FOUR_70, FOUR_203):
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
        if (sparse or task in (FOUR_70, FOUR_203)) and not geometry_only:
            # 203 点单独使用同包全量射线先验，其余路线沿用 28 点先验。
            overlay = extra['planning']
            window = {'ego_size_x_m', 'ego_size_y_m', 'ego_ceil_z_m', 'local_max_x_m',
                      'local_half_y_m', 'local_max_z_m'} if task in (FOUR_42, FOUR_203) else set()
            if task == FOUR_203:
                window.add('ego_center_x_m')
            if (not isinstance(overlay, dict) or set(overlay) != {'prior_grid','prior_sha256','press_policy'} | window
                    or overlay['press_policy'] != 'fast_depth'):
                raise ValueError(task.rsplit('_', 1)[1] + ' 点高位先验或降落策略无效')
            if task == FOUR_203:
                if (overlay['prior_grid'] != 'prior_grid_203.bin'
                        or not isinstance(overlay['prior_sha256'], str)
                        or not re.fullmatch('[0-9a-f]{64}', overlay['prior_sha256'])
                        or overlay['prior_sha256'] == plan['prior_sha256']):
                    raise ValueError('203 点须使用独立的调平高位先验')
            elif (overlay['prior_grid'] != 'prior_grid_28.bin'
                  or any(overlay[k] != plan[k] for k in ('prior_grid', 'prior_sha256'))):
                raise ValueError(task.rsplit('_', 1)[1] + ' 点高位先验或降落策略无效')
            if window:
                if not all(finite(overlay[k]) for k in window):
                    raise ValueError('长走廊规划窗口参数无效')
                center, half = overlay.get('ego_center_x_m', 0.), overlay['ego_size_x_m']/2
                if (not center-half < site.uav['local_min_m'][0]
                        or not site.uav['local_max_m'][0] < overlay['local_max_x_m'] < center+half
                        or not 0 < overlay['local_half_y_m'] < overlay['ego_size_y_m']/2
                        or not 0 < overlay['local_max_z_m'] < overlay['ego_ceil_z_m']):
                    raise ValueError(task.rsplit('_', 1)[1] + ' 点长走廊规划窗口无效')
            plan = dict(plan, **overlay)

    world = calib.se2(**site.uav['map_from_uav_map'])
    car = np.linalg.inv(calib.se2(**site.ugv['map_from_ugv_map']))
    aisle = calib.se2(0, 0, 0, cfg['aisle_yaw_deg'])
    # 车去程朝 -U、返程朝 +U。右架面在 -V，左架面在 +V。
    direction = (car @ world @ aisle)[:2, 0]
    heading = round(math.atan2(-direction[1], -direction[0]), 9)
    yaw = round(math.degrees(calib.yaw(world @ aisle)) - 90., 9)
    a, b, c = floor
    points = [base['start']]
    stations = []

    def append_face(side, face, columns, car_yaw, camera_yaw):
        rows = [(r, h) for r, h in enumerate(face['rows_agl_m'], 2) if not sparse or r in (3, 5, 7)]
        for i, col in enumerate(columns):
            u, v = face['s29_u_m'] - (29-col)*step, face['control_v_m']
            center = aisle @ [u, v, face['row02_uav_map_z_m'] if level else a*u+b*v+c, 1.]
            xy = coordinates((car @ world @ center)[:2])
            points.append([*xy, car_yaw])
            targets = []
            for row, h in (rows if i % 2 == 0 else reversed(rows)):
                raw = center.copy()
                # 等高路线的 h 仅作历史名义行高标注，不参与地图目标计算。
                raw[2] += (row-2)*face['row_spacing_m'] if level else h*(1-a*a-b*b)
                xyz = (world @ raw)[:3]
                name = f'{side}{col:02}-{row:02}'
                if not (np.all(xyz > site.uav['warehouse_min_m']) and np.all(xyz < site.uav['warehouse_max_m'])):
                    raise ValueError(f'{name} 超出仓库范围')
                target = dict(name=name, xyz=coordinates(xyz), uav_map=coordinates(raw[:3]))
                target['nominal_agl_m' if level else 'agl'] = h
                targets.append(target)
            station = dict(name=f'{side if named else "S"}{col:02}', targets=targets)
            if named:
                station['yaw_deg'] = camera_yaw
            stations.append(station)

    outbound = station_columns(requested)
    last_col = outbound[-1]
    if not named or both:
        append_face('R', cfg, outbound, heading, yaw)
    length = (29-last_col)*step
    if named:
        left, inflation = _left_face(site, len(heights))
        if requested == ROUTE_TASKS['left20'] and not geometry_only:
            if (not isinstance(inflation, dict) or set(inflation) != {'nav_radius_m', 'nav_half_height_m'}
                    or not all(finite(v) and v > 0 for v in inflation.values())):
                raise ValueError('left20 缺少有效的 EGO 膨胀半径或半高（m）')
            plan = dict(plan, **inflation)
        if left['control_v_m'] <= cfg['control_v_m']:
            raise ValueError('左排车站须位于右排车站的走廊 +V 侧')
        left_yaw = round((yaw % 360.) - 180., 9)
        inbound = round(math.atan2(direction[1], direction[0]), 9)
        append_face('L', left, reversed(outbound) if both else outbound, inbound if both else heading, left_yaw)
        cfg = dict(cfg, left=left) if both else dict(cfg, **left)
        yaw = stations[0]['yaw_deg']
        if both:
            length = round(2*length + math.dist(points[len(outbound)][:2], points[len(outbound)+1][:2]), 9)
    track = {k:reference[k] for k in ('map_id','floor_id','grid','calibration_sha256')}
    track.update(station_profile='pnc' if task in PNC_STATIONS else 'scan',
                 track_id=site.site_id+'_'+base['point_id'], labels=['点 1']+[s['name'] for s in stations],
                 points=points, breaks=list(range(len(points))), length_m=length,
                 approach_m=round(math.dist(points[0][:2], points[1][:2]), 9), stations=stations, yaw_deg=yaw)
    if task in (FOUR_42, FOUR_56, FOUR_203):
        track['control_point_bounds'] = True
    if task == FOUR_203:
        # S01 最后一个巡检点在 08 行。回收单独绑定在路线指纹中，不增加巡检点。
        track['return_via'] = stations[-1]['targets'][-2::-1]
    if both:
        track['crossover'] = dict(after=len(outbound)-1, relative_yaw_deg=90.)
    if geometry_only:
        return cfg, track, None
    if task in DEDICATED_GRIDS:
        track['check_roof_volume'] = True
    if task in OPTIONAL_ROUTES:
        track['track_id'] += '_' + requested.rsplit('_',1)[1]
        track['planning'] = plan
    return cfg, track, digest([site.signature, base, cfg, track])
