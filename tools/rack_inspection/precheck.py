"""库位候选点的离线分段预检。只使用已配置的场地、局部窗口和静态资源。"""
import csv
from itertools import groupby
import json
import math
from pathlib import Path

import numpy as np

from tools.orange_task import plan
from import_route import _custom, build
from map_manager import calib
from map_manager.four_stations import flight_site
from map_manager.roof import require_clear
from map_manager.site import BCLEAR, MN_LEVEL
from map_manager.validator import bounded
from orange_gates import LIMITS
from tools.uav.math_util import finite, rotation, rz, yaw
from tools.uav.missions.four_route import FourCorridor


def _samples(site, history, registration):
    """复用 MN 调平复盘的六架次。车体系偏置无需旋转，双图仅迁移 map←odom。"""
    if history is None:
        raise ValueError('缺少车顶偏置与里程计历史资料')
    single = plan.load_site(MN_LEVEL, validate_routes=False)
    car = calib.se2(**single.ugv['map_from_ugv_map'])
    to_site = np.eye(4)
    if site.site_id == BCLEAR:
        if registration is None:
            raise ValueError('缺少单走廊至双走廊的配准资料')
        reg = json.loads(Path(registration).read_text(encoding='utf-8'))
        to_site = calib.se2(*reg['transform'][:3], reg['yaw_deg'])
    with (Path(history) / 'runs.csv').open(encoding='utf-8-sig') as stream:
        ids = [row['id'] for row in csv.DictReader(stream)]
    if len(ids) != 6 or len(set(ids)) != 6:
        raise ValueError('需六组独立的 MN 调平历史记录')

    def stationary(data, at):
        # 与既有复盘相同，用首次解锁前 0.8 秒的静止样本中位数。
        rows = data[(data[:, 0] < at) & (data[:, 0] > at - .8), 1:]
        if not len(rows):
            raise ValueError('缺少起飞前的车机位姿样本')
        return finite(np.median(rows, axis=0))

    for name in ids:
        folder = bounded(Path(history) / 'tracks', name)
        check = json.loads((folder / 'check.json').read_text(encoding='utf-8'))
        if check['id'] != name or check['map_sha'] != single.uav['map_sha256']:
            raise ValueError('偏置记录与单走廊调平地图不匹配')
        with np.load(folder / 'data.npz') as data:
            m = finite(data['M'])
            mode = data['mode']
            at = mode[mode[:, 1] == 1, 0].min()
            u, v = stationary(data['L'], at), stationary(data['car'], at)
        heading = yaw(car) + yaw(rotation(v[3:7]))
        vehicle = car @ [*v[:2], single.ugv['ugv_base_height'], 1.]
        offset = rz(-heading) @ ((m @ [*u[:3], 1.]) - vehicle)[:3]
        inv = finite(np.linalg.inv(to_site @ m))
        if inv[2, 2] <= 0:
            raise ValueError('历史地图与里程计竖直方向不一致')
        yield offset, (inv[:3, :3], inv[:3, 3])


def _station(rows):
    first = rows[0]
    car = (first['car_x'], first['car_y'], first['car_yaw_deg'])
    if any((p['car_x'], p['car_y'], p['car_yaw_deg']) != car for p in rows):
        raise ValueError('同站航点的车姿不一致')
    # 规划器可能返回 NumPy 标量。与 V1 JSON 一样只传原生有限数值。
    return dict(id=first['station'], x=float(car[0]), y=float(car[1]), yaw_deg=float(car[2]),
                targets=[dict(id=p['id'], xyz=[float(p[k]) for k in ('x', 'y', 'z')],
                              yaw_deg=float(p['yaw_deg']), hover_s=1.) for p in rows])


def _mark(rows, status, reason, profile='', segment=''):
    for p in rows:
        p.update(status=status, reason=reason, profile=profile, segment=segment)


def _failure(message):
    if any(key in message for key in ('占用', '占据', '未观测', '未知')):
        return 'review'
    if any(key in message for key in ('超出', '越出', '越界', '低于锚点', '低于或等于车顶')):
        return 'preview'
    return 'review'


def _check_footprint(cc, pose):
    try:
        require_clear(cc.track, [pose, pose], cc.pnc)
    except ValueError:
        # require_clear 对车图外未覆盖和图内未知格共用一个异常，报告中分开标注。
        if 'virtual_walls' in cc.track.get('planning', {}):
            raise
        grid = cc.track['grid']
        ds = grid['resolution']
        x, y = np.subtract(pose[:2], grid['origin'])
        margin = cc.pnc['body_radius'] + cc.pnc['obstacle_margin'] + ds / math.sqrt(2)
        if min(x, y, grid['width'] * ds - x, grid['height'] * ds - y) < margin:
            raise ValueError('车站包络超出车图裁片') from None
        raise


def _candidate(cc, index, point, samples):
    pose = cc.track['points'][index + 1]
    xyz = [point[k] for k in ('x', 'y', 'z')]
    for offset, odom in samples:
        if xyz[2] <= cc.base_z + offset[2]:
            raise ValueError('目标高度低于或等于车顶起飞控制点')
        anchor, _ = cc.project_roof(pose, offset, odom, xyz[2])
        cc.check_link(index, point['id'], anchor, xyz, xyz, odom)


def _assign(site, folder, groups, samples, *, profile, optics, checks, history):
    """先筛站位、拍摄端点及进点连线，再复核完整分段。"""
    from .adjust import audit_bounds, refine, join_ego
    stations = [_station(rows) for rows in groups]
    _, original, _ = plan.resources(site, profile)
    track = _custom(site, original, stations)
    chosen = flight_site(site, track)
    cc = FourCorridor(chosen, track, chosen.verify_map(folder))
    for index, rows in enumerate(groups):
        try:
            _check_footprint(cc, track['points'][index + 1])
        except ValueError as exc:
            _mark(rows, _failure(str(exc)), str(exc))
            continue
        if optics:
            refine(cc, index, rows, *optics)
        for p in rows:
            p['profile'] = profile
            if p['status'] != 'eligible':
                continue
            try:
                _candidate(cc, index, p, samples)
            except ValueError as exc:
                _mark([p], _failure(str(exc)), str(exc))
            else:
                _mark([p], 'candidate', '', profile)
    if not optics:
        return None, cc
    pts = [p for g in groups for p in g]
    audit = audit_bounds(cc, pts, samples)
    from .adjust import options, pick_variant
    variants = options(pts, *optics)
    extra = [q for group in variants.values() for q in group]
    if checks:
        with (Path(history)/'runs.csv').open(encoding='utf-8-sig') as f:
            ids = [row['id'] for row in csv.DictReader(f)]
        join_ego(checks, pts[0]['id'][0], pts+extra, ids, samples, audit, chosen.uav)
        for index, rows in enumerate(groups):
            pick_variant(cc, index, rows, variants)
        audit.update(audit_bounds(cc, pts, samples))
    else:
        audit['alternates'] = [{k:q[k] for k in ('id','x','y','z','station','yaw_deg')} for q in extra]
    return audit, cc


def _takeoff_error(site, point, samples):
    limits = LIMITS['takeoff']
    minimum, maximum = limits['min_height_m'], limits['max_height_m']
    for offset, (r, _) in samples:
        roof = site.ugv['map_from_ugv_map']['z'] + site.ugv['ugv_base_height'] + offset[2]
        rise = (point['z'] - roof) / r[2, 2]
        if not minimum <= rise <= maximum:
            return f'段首相对车顶爬升 {rise:.3f} m，起飞范围 {minimum:g}–{maximum:g} m'
    return ''


def _segment(site, folder, samples, groups):
    """优先保留原顺序。若首站从高行开始，独立验算每站反向的蛇形序列。"""
    reverse = False
    while groups:
        error = _takeoff_error(site, groups[0][0], samples)
        if not error:
            break
        if not _takeoff_error(site, groups[0][-1], samples):
            reverse = True
            break
        _mark([groups[0][0]], 'preview', error)
        groups = [groups[0][1:]] + groups[1:] if len(groups[0]) > 1 else groups[1:]
    if not groups:
        return
    ordered = [rows[::-1] for rows in groups] if reverse else groups
    first = ordered[0][0]
    profile = first['profile']
    task = dict(id='rack-preview', version='1', name='库位分段离线预检', frame='map',
                site=site.site_id, profile=profile, stations=[_station(rows) for rows in ordered])
    try:
        prepared = plan.prepare(task)
        plan.compile_plan(prepared, folder)
        _, selected = build(prepared)
        track = selected['ugvTrack']
        chosen = flight_site(site, track)
        cc = FourCorridor(chosen, track, folder / chosen.uav['prior_grid'])
        for offset, odom in samples:
            cc.check_all(offset, odom)
    except ValueError as exc:
        # 两段仍须分别从配置起点进站并完成起降，不按单点结果推断转场可行。
        if len(groups) > 1:
            mid = len(groups) // 2
            _segment(site, folder, samples, groups[:mid])
            _segment(site, folder, samples, groups[mid:])
        else:
            _mark(groups[0], _failure(str(exc)), str(exc))
        return
    segment = first['id'] + '→' + ordered[-1][-1]['id'] + ('（站内反向）' if reverse else '')
    order = 0
    for rows in ordered:
        _mark(rows, 'pass', '本段名义预检及六组历史偏置复核通过', profile, segment)
        for p in rows:
            order += 1
            p['segment_order'] = order


def screen(site_id, folder, points, *, history=None, registration=None, profile="aisle-high", optics=None, checks=None):
    """原位标记同一架面。分段通过不表示可串联、可派发或现场净空。"""
    pending = [p for p in points if p['status'] == 'eligible']
    if not pending:
        return
    try:
        if site_id not in (MN_LEVEL, BCLEAR):
            raise ValueError('未配置该场地的走廊预检')
        site = plan.load_site(site_id, validate_routes=False, allow_unbound=True)
        samples = list(_samples(site, history, registration))
        groups = [list(rows) for _, rows in groupby(pending, key=lambda p: p['station'])]
        audit, cc = _assign(site, Path(folder), groups, samples, profile=profile,
                            optics=optics, checks=checks, history=history)
        if optics and not checks:
            _mark([p for p in pending if p['status']=='candidate'], 'preview', '待隔离 EGO 逐点复算')
            return audit
        run = [[p for p in g if p['status']=='candidate'] for g in groups]
        if optics:
            from .adjust import snake, endpoints
            run = [snake(g, cc, i) for i,g in enumerate(run)]
            run = endpoints(cc, run, samples, lambda p: not _takeoff_error(site, p, samples))
        _segment(site, Path(folder), samples, [g for g in run if g])
        if checks:
            for p in pending:
                if p['status']=='pass':
                    p['reason'] = '独立段及六组历史变换下的车机、系留与 EGO 点位复核均通过'
        return audit
    except (OSError, KeyError, ValueError, TypeError, IndexError, np.linalg.LinAlgError) as exc:
        _mark(pending, 'review', '离线预检资料异常，需复核。' + str(exc))
