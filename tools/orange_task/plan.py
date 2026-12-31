"""开发机离线编译与板端复核共用。无 ROS 初始化，不发送设备命令。"""
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[2]
for rel in ('', 'tools/warehouse_monitor', 'src/localization/uav_mapping/src',
            'src/localization/uav_relocalization/src', 'src/drivers/ugv_bridge/src'):
    if str(ROOT/rel) not in sys.path:
        sys.path.append(str(ROOT/rel))

from console_protocol import FOUR_TASKS, TASKS, catalog, load_site
from map_manager.four_stations import FOUR, FOUR_203, flight_site, load_four
from map_manager.site import MN_LEVEL as SITE, MONITOR_SITES
from map_manager.validator import digest, finite
from tools.uav.mn_pace import D05S2C3, D05S2C3T, EGO_DIGESTS, Pace
from .profiles import (D05V_PROFILE, D05_EGO_PROFILES, EGO_PROFILES, K_PROFILE, LONG_PROFILES,
                       POINT_PROFILES, RACK_PROFILES, resources)

META = {'schema', 'siteSignature', 'mapSha256', 'profileRevision'}
# 203 点专用末站回收绑定固定列序，不可作为任意坐标的导入模板。
PRESET_TASKS = FOUR_TASKS - {FOUR_203}


def independent(task):
    return isinstance(task.get('profile'), str) and task['profile'].startswith('aisle-')


def executor(task):
    # FOUR 是原有的车顶巡检执行器。站数、站序和航点只能来自签名文件。
    return FOUR if independent(task) else task['profile']


def task_site(task, *, allow_unbound=False):
    if task.get('site') not in MONITOR_SITES or (not independent(task) and task['site'] != SITE):
        raise ValueError('该场地不支持所选任务策略')
    return load_site(task['site'], validate_routes=not independent(task), allow_unbound=allow_unbound)


def preset(profile, pace=Pace()):
    """生成可编辑的联合 map 配置。车图坐标不直接交给开发者填写。"""
    if profile not in PRESET_TASKS:
        raise ValueError('未知 MN 模板')
    site = load_site(SITE)
    data = catalog(site_id=SITE, include_terminal=True, level_ev=True,
                   level_task=profile, pace=pace)
    task = next(t for t in data['tasks'] if t['id'] == profile)
    if task.get('blocked'):
        raise ValueError(task['blocked'])
    from import_route import preset_stations
    stations = preset_stations(site, task)
    result = dict(id=profile, version='1.0.0', name=TASKS[profile][1], frame='map',
                  site=SITE, profile=profile, stations=stations)
    if pace.mode != 'standard':
        result['pace'] = pace.as_dict()
    return result


def check_id(name, seen, label):
    if (not isinstance(name, str) or not name.strip() or not name.isprintable()
            or len(name.encode('utf-16-le')) > 384 or name != name.strip() or name in seen):
        raise ValueError(label+'名称为空、重复或含控制字符')
    seen.add(name)


def validate(task):
    if not isinstance(task, dict):
        raise ValueError('任务配置须为对象')
    fields = {'id', 'version', 'name', 'site', 'frame', 'profile', 'stations'}
    if 'pace' in task:
        fields.add('pace')
    if set(task) != fields:
        raise ValueError('任务配置字段不符，缺失或额外字段 '+str(set(task) ^ fields))
    for key in ('id','version','name'):
        check_id(task[key], set(), key)
    if task['frame'] != 'map':
        raise ValueError('只支持调平场地的联合 map 坐标')
    profile = task['profile']
    if not independent(task) and (not isinstance(profile, str) or profile not in PRESET_TASKS):
        raise ValueError('任务模板不受支持')
    if not isinstance(task['stations'], list) or not task['stations']:
        raise ValueError('至少需要一个车站')
    site = task_site(task, allow_unbound=True)
    # 只用本地绑定的策略决定本趟范围，返回的底座场地及签名仍保持原值。
    bounds = flight_site(site, resources(site, profile)[1]) if profile in RACK_PROFILES else site
    low, high = bounds.uav['warehouse_min_m'], bounds.uav['warehouse_max_m']
    station_names, point_names = set(), set()
    for station in task['stations']:
        fields = {'id','x','y','yaw_deg','targets'}
        if (isinstance(station, dict) and 'exit_via' in station
                and (profile == K_PROFILE or profile in LONG_PROFILES.values())):
            fields.add('exit_via')
        if not isinstance(station,dict) or set(station) != fields:
            raise ValueError('车站必须指定 id、x、y、yaw_deg、targets')
        check_id(station['id'], station_names, '车站')
        if (not all(finite(station[k]) for k in ('x','y','yaw_deg'))
                or not low[0] < station['x'] < high[0] or not low[1] < station['y'] < high[1]
                or not isinstance(station['targets'], list) or not station['targets']):
            raise ValueError(station['id']+' 车站坐标、朝向或航点无效')
        for point in station['targets']:
            if not isinstance(point,dict) or set(point) != {'id','xyz','yaw_deg','hover_s'}:
                raise ValueError('航点必须指定 id、xyz、yaw_deg、hover_s')
            check_id(point['id'], point_names, '航点')
            xyz = point['xyz']
            if (not isinstance(xyz,list) or len(xyz) != 3
                    or not all(finite(v) and a < v < b for v,a,b in zip(xyz,low,high))
                    or not finite(point['yaw_deg']) or not finite(point['hover_s']) or point['hover_s'] <= 0):
                raise ValueError(point['id']+' 航点越界、朝向无效或悬停时间错误')
        if 'exit_via' in station:
            # 只准按原列逆序逐层下降，不接受独立坐标、跳行或其他站的目标。
            column = station['targets']
            if (len(column) < 2 or station['exit_via'] != [p['id'] for p in column[-2::-1]]
                    or any(p['xyz'][:2] != [station['x'], station['y']]
                           or p['yaw_deg'] != column[0]['yaw_deg'] for p in column)
                    or any(a['xyz'][2] >= b['xyz'][2] for a, b in zip(column, column[1:]))):
                raise ValueError(station['id']+' 离站下降须沿本站原列逆序返回最低行')
    pace = Pace.parse(task['pace']) if 'pace' in task else Pace()
    code = task['id'].split('-')[-1]
    if code in EGO_PROFILES or profile in EGO_PROFILES.values():
        if EGO_PROFILES.get(code) != profile or not pace.d05s2c3t:
            raise ValueError('EGO 分阶段测试须绑定对应的计时签名任务')
    if pace.d05s2c3:
        if code not in EGO_PROFILES and (profile != 'aisle-rack' or code != pace.mode.upper()):
            raise ValueError('D05S2C3 仅支持双廊终端原版库位路线')
        bound = dict(task, schema=1, siteSignature=site.asset_signature, mapSha256=site.uav['map_sha256'],
                     profileRevision=resources(site, profile)[2])
        fingerprint = digest(bound)
        if code in EGO_PROFILES and EGO_DIGESTS[code] != fingerprint:
            raise ValueError(f'{code} 任务版本、航线或地图策略已变化，须核对发行件')
        pace.check_scope(executor(task), task['site'], True, False, import_digest=fingerprint)
    elif task['id'].split('-')[-1] in (D05S2C3, D05S2C3T):
        raise ValueError('D05S2C3 缺少固定实验档位')
    elif 'pace' in task:
        pace.check_scope(profile, task['site'], True, False)
        if pace.mode == 'standard' or task['stations'] != preset(profile, pace)['stations']:
            raise ValueError('提速仅支持原版 15、56、42 点，标准速度请省略 pace')
    return site


def prepare(source, *, signed=False):
    """封装时生成身份，导入时拒绝用当前板端配置替换作者绑定的身份。"""
    if not isinstance(source, dict):
        raise ValueError('任务格式错误')
    task = {k:v for k,v in source.items() if k not in META} if signed else source.copy()
    site = validate(task)
    profile = resources if independent(task) else load_four
    task.update(schema=1, siteSignature=site.asset_signature, mapSha256=site.uav['map_sha256'],
                profileRevision=profile(site, task['profile'])[2])
    if signed and (task != source or type(source.get('schema')) is not int):
        raise ValueError('任务格式、地图、标定或模板版本不一致，请重新发布')
    return task


def check_map(folder, site, selected):
    from tools.uav.missions.four_route import FourCorridor, check_continuous_home
    from uav_mapping.prior_grid import verify
    from uav_relocalization import cache, settings
    track = selected['ugvTrack']
    chosen = flight_site(site, track)
    if 'virtual_walls' not in chosen.uav and chosen.uav['prior_grid'] != site.uav['prior_grid']:
        # 底座地图管理先核验默认先验，执行器再使用本趟专用先验。
        site.verify_map(folder)
    prior = chosen.verify_map(folder)
    if 'virtual_walls' not in chosen.uav:
        verify(folder, prior)
    cfg = settings.load(chosen.reloc_config, zone_center_xy_m=chosen.uav['reloc_center_xy_m'],
                        zone_center_z_m=chosen.uav['reloc_center_z_m'])
    if not cache.cache_valid(folder, cfg, zone_cache=chosen.uav.get('reloc_zone_cache', False)):
        raise ValueError('重定位缓存缺失或与地图不符')
    corridor = FourCorridor(chosen, track, prior)
    corridor.check(track['points'][0])
    if track.get('home_profile') or ('pace' in selected and Pace.parse(selected['pace']).motion):
        check_continuous_home(track, track['points'][0], corridor.pnc)


def compile_plan(task, folder=None):
    """网关总是传入板端地图目录。离线无图时只做配置和路线校验。"""
    from import_route import build
    site = task_site(task, allow_unbound=True)
    data, selected = build(task)
    if site.signature != data['siteSignature']:
        raise ValueError('预检期间场地绑定已变化，请重新核对')
    if selected.get('blocked') or not selected.get('levelEv') or selected.get('capturePhotos') is not False:
        raise ValueError(selected.get('blocked') or '任务必须为调平且不拍照')
    if folder is not None:
        check_map(folder, site, selected)
    elif 'virtual_walls' in selected['ugvTrack'].get('planning', {}):
        from tools.uav.missions.four_route import FourCorridor
        track = selected['ugvTrack']
        FourCorridor(flight_site(site,track), track, None).check(track['points'][0])
    # 返回板端实际解析的顺序，预览中车顶 XY 为名义值，实测偏置在首站才可取得。
    transfers = []
    stations = task['stations']
    for index, (first, second) in enumerate(zip(stations, stations[1:])):
        start = first['targets'][-1]['xyz']
        via = [p['xyz'] for p in selected['ugvTrack']['stations'][index].get('exit_via', ())]
        height = via[-1][2] if via else start[2]
        end = second['targets'][0]['xyz']
        transfers.append({'from':first['id'], 'to':second['id'], 'points':[
            start, *via, [first['x'], first['y'], height], [second['x'], second['y'], height], end]})
    plan_id = digest([task, data['site']['revision'], selected['revision'], selected['routeRevision']])
    return dict(task=task, planId=plan_id, routeRevision=selected['routeRevision'],
                mapId=site.uav['map_id'], mapPath=str((folder or site.mapping)/'map_world.pcd'),
                mapFromUavMap=site.uav['map_from_uav_map'], transfers=transfers)
