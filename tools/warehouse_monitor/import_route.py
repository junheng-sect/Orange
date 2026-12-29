"""将网关验签后的单趟数据绑定到已部署的 MN 调平执行器。此处不接受路径或可执行代码。"""
import json
import math

import numpy as np

from console_protocol import ID, PROTOCOL, ROOT, catalog, expected_flight, map_version, site_info, station_policy
from map_manager import calib
from map_manager.four_stations import coordinates, flight_site
from map_manager.validator import check_versions, digest, validation_reads
from tools.orange_task.plan import SITE, _resolve, independent, resources, executor
from orange_gates import LIMITS


def angle(deg):
    return round((deg+180.) % 360.-180., 9)


def preset_stations(site, selected):
    """用签发工具的联合 map 坐标格式表示原任务。比较前不舍入用户输入。"""
    track = selected['ugvTrack']
    transform = site.ugv['map_from_ugv_map']
    car = calib.se2(**transform)
    result = []
    for station, (x, y, yaw) in zip(track['stations'], track['points'][1:]):
        u, v = coordinates((car @ [x, y, 0., 1.])[:2])
        heading = angle(station.get('yaw_deg', track['yaw_deg']))
        result.append(dict(id=station['name'], x=u, y=v, yaw_deg=angle(math.degrees(yaw)+transform['yaw_deg']),
                           targets=[dict(id=p['name'], xyz=p['xyz'], yaw_deg=heading,
                                         hover_s=selected['dwell']) for p in station['targets']]))
    return result


def _custom(site, original, stations):
    """从原 profile 仅继承本地车图、机图先验、规划范围和控制策略。"""
    track = {k: original[k] for k in ('map_id', 'floor_id', 'grid', 'calibration_sha256',
                                     'station_profile', 'control_point_bounds', 'planning') if k in original}
    transform = site.ugv['map_from_ugv_map']
    car = np.linalg.inv(calib.se2(**transform))
    air = np.linalg.inv(calib.se2(**site.uav['map_from_uav_map']))
    points = [original['points'][0]]
    rows = []
    for s in stations:
        x, y = coordinates((car @ [s['x'], s['y'], 0., 1.])[:2])
        car_yaw = angle(s['yaw_deg'])
        points.append([x, y, round(math.radians(angle(car_yaw-transform['yaw_deg'])), 9)])
        targets = []
        for p in s['targets']:
            xyz = p['xyz']
            targets.append(dict(name=p['id'], xyz=xyz, uav_map=coordinates((air @ [*xyz, 1.])[:3]),
                                yaw_deg=angle(p['yaw_deg']), hover_s=p['hover_s']))
        rows.append(dict(name=s['id'], targets=targets, yaw_deg=targets[0]['yaw_deg'],
                         car_yaw_deg=car_yaw))
        if 'exit_via' in s:
            by_name = {p['name']: p for p in targets}
            rows[-1]['exit_via'] = [by_name[key] for key in s['exit_via']]
    # 仅在原 PNC 航向容差内直行。入段或出段需要转向时分别等车端停稳回执。
    tolerance = station_policy(track)['yaw_deg']
    for row, start, end in zip(rows, points[1:], points[2:]):
        bearing = math.atan2(end[1]-start[1], end[0]-start[0])
        if start[:2] == end[:2]:
            row['pivot'] = True
        elif start[2] != end[2] or abs(angle(math.degrees(start[2]-bearing))) > tolerance:
            row['turns'] = True
        if row.get('pivot') or row.get('turns'):
            row['relative_yaw_deg'] = angle(row['targets'][-1]['yaw_deg']-row['car_yaw_deg'])
    # 与原路线一致，消除不同 Python 版本的距离计算在末位上的差异。
    track.update(imported=True, check_roof_volume=True, track_id=site.site_id+'_import',
                 points=points, breaks=list(range(len(points))), yaw_deg=rows[0]['yaw_deg'],
                 labels=['预检起点' if 'track_id' not in original else '点 1']+[r['name'] for r in rows], stations=rows,
                 length_m=round(sum(math.dist(a[:2], b[:2]) for a,b in zip(points[1:], points[2:])), 9),
                 approach_m=round(math.dist(points[0][:2], points[1][:2]), 9))
    return track


def _imported_track(site, original, task):
    from tools.orange_task.aisle import code_for
    track = _custom(site, original, task['stations'])
    code = code_for(task)
    if code:
        track['terminal_aisle'] = code
        if code == 'D06':
            track['home_profile'] = 'd06'
    return track


def _standalone(site, task):
    """只编译签名包中的一条路线。下层复用原车顶巡检动作和许可流程。"""
    route, track, revision = resources(site, task['profile'])
    version = map_version(ROOT, site)
    info = site_info(ROOT, None, flight_site(site, track), version)
    key = executor(task)
    info.update(fourStations=True, taskIds=[key], trackPoints=1+len(task['stations']))
    selected = dict(id=key, siteId=site.site_id, siteSignature=site.signature,
                    mapId=info['mapId'], mapKey=info['mapKey'], levelEv=True, capturePhotos=False,
                    automatic=True, manual=False, attachProfile='ugv', fixed=True, dllObserver=False,
                    prewind=True, recordBeforeHome=True, returnBeforeArm=True,
                    hover=route['initial_hover_s'], landVel=LIMITS['landing']['default_velocity_mps'],
                    delay=LIMITS['takeoff']['delay_s'], heightFrame='uav_map',
                    ugvTrack=track, stationPolicy=station_policy(track), routeRevision=revision)
    selected['revision'] = digest([info['revision'], revision, selected['stationPolicy']])
    data = dict(protocol=PROTOCOL, siteId=site.site_id, siteSignature=site.signature,
                levelTask=key, site=info, maps={info['mapId']:version})
    return data, selected


def template(site, task, pace):
    if independent(task):
        return _standalone(site, task)
    profile = task['profile']
    data = catalog(site_id=SITE, include_terminal=True, level_ev=True, level_task=profile,
                   only_task=profile, pace=pace)
    selected, = data['tasks']
    if data['siteSignature'] != site.signature:
        raise ValueError('导入任务与板端场地不一致')
    return data, selected


@validation_reads()
def build(task):
    """跨进程或跨阶段重新读取当前配置，验证后只保留本趟任务。"""
    task, site, data, selected = _resolve(task, signed=True, allow_unbound=True)
    return bind_route(site, task, data, selected)


def bind_route(site, task, data, selected):
    original_revision = selected['revision']
    # 带 pace 的任务已在 _resolve 内逐点核对过原版配置。
    exact = 'pace' in task or (not independent(task) and task['stations'] == preset_stations(site, selected))
    if not exact:
        track = _imported_track(site, selected['ugvTrack'], task)
        targets = [p for s in track['stations'] for p in s['targets']]
        selected.pop('rowsByFace', None)
        selected.update(ugvTrack=track, points=[p['uav_map'] for p in targets],
                        stops=[dict(index=i, name=p['name'], seconds=p['hover_s'])
                               for i,p in enumerate(targets, 1)],
                        rows=[p['uav_map'][2] for p in track['stations'][0]['targets']],
                        height=targets[0]['uav_map'][2], dwell=targets[0]['hover_s'],
                        routeRevision=digest([selected['routeRevision'], track]))
    selected.update(title=task['name'], label='已导入巡检',
                    route=' → '.join(s['id'] for s in task['stations']),
                    importDigest=digest(task), importPreset=exact)
    selected['revision'] = digest(['import-mn-v1', original_revision, selected['routeRevision'],
                                   selected['importDigest'], exact])
    # 保留原底座场地版本，仅此次 levelFlight 能够选中该任务。
    data['tasks'] = [selected]
    return data, selected


def _path(state, flight):
    key = flight['id']
    if not isinstance(key, str) or not ID.fullmatch(key):
        raise ValueError('导入趟次编号无效')
    return state/'imports'/(key+'.json')


def freeze(state, flight, task):
    """网关专用。抢占同一趟次或复用旧编号均不覆盖已有快照。"""
    data, selected = build(task)
    if expected_flight(selected, flight['id']) != flight:
        raise ValueError('导入任务与启动绑定不一致')
    path = _path(state, flight)
    path.parent.mkdir(mode=0o700, parents=True, exist_ok=True)
    with path.open('x', encoding='utf-8') as out:
        json.dump(task, out, allow_nan=False, ensure_ascii=False)
    return data


def frozen(state, flight):
    task = json.loads(_path(state, flight).read_text(encoding='utf-8'))
    data, selected = build(task)
    if expected_flight(selected, flight['id']) != flight:
        raise ValueError('本趟导入任务快照、场地或绑定已改变')
    return data, task


def loader(task, selected, versions=None):
    """只将已复核的内存快照传给任务进程。原始策略必须仍来自本场地。"""
    def load(site):
        if (site.site_id != task['site'] or site.asset_signature != task['siteSignature']
                or site.signature != selected['siteSignature']
                or selected['importDigest'] != digest(task)):
            raise ValueError('任务进程场地或导入内容不一致')
        if versions is not None:
            check_versions(versions)
        track = selected['ugvTrack']
        revision = task['profileRevision']
        if not selected['importPreset']:
            revision = digest([revision, track])
        if revision != selected['routeRevision']:
            raise ValueError('巡检策略已变更，请重新签发任务')
        # 子进程已在 check_flight 重新验过本趟模板及站序，只传动作消费的参数。
        cfg = dict(initial_hover_s=selected['hover'], point_hover_s=selected['dwell'])
        return cfg, track, revision
    return load
