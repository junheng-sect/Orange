"""独立巡检只从部署侧读取本趟所需的地图资源和策略，不展开历史任务目录。"""
import hashlib
import math
import re

from map_manager.site import ROOT, BCLEAR, MONITOR_SITES
from map_manager.validator import bounded, digest, finite, read
from tools.uav.mn_pace import (D05_EGO_BACKENDS, D05_EGO_STAGES, D05_WALL_STAGES,
                               D05S2C3TV, D07E19, D07P19, EGO_BACKENDS, EGO_SITES,
                               POINT_PRIORS, POINT_RELEASES, S203E18, S203P18)

VIRTUAL_PROFILES = ('aisle-virtual', 'aisle-virtual-second')
K_PROFILE = 'aisle-rack-k'
D05V_PROFILE = 'aisle-rack-virtual'
D05_EGO_PROFILES = {code: D05V_PROFILE if code == D05S2C3TV else 'aisle-d05-ego-'+stage
                    for stage, code in D05_WALL_STAGES.items()}
D05_EGO_PROFILES.update({code: 'aisle-d05-point-'+stage for stage, code in D05_EGO_STAGES.items()
                         if code in POINT_RELEASES})
LONG_PROFILES = {S203E18: 'aisle-s203-ego-18', D07E19: 'aisle-d07-ego-19',
                 S203P18: 'aisle-s203-point-18', D07P19: 'aisle-d07-point-19'}
EGO_PROFILES = {**D05_EGO_PROFILES, **LONG_PROFILES}
POINT_PROFILES = frozenset(EGO_PROFILES[code] for code in POINT_RELEASES)
RACK_PROFILES = ('aisle-rack', 'aisle-rack-second', K_PROFILE, *EGO_PROFILES.values()) + VIRTUAL_PROFILES


def _rolling_window(site, window):
    if (math.ceil((window['ego_ceil_z_m']+1.)/.1)*160*160 > 6000000
            or window['local_max_z_m'] > window['ego_ceil_z_m']-.3
            or window.get('warehouse_max_z_m', site.uav['warehouse_max_m'][2]) <= site.uav['warehouse_min_m'][2]):
        raise ValueError("滚动窗口垂直范围或内存超限")


def _rack_window(site, window, rolling=False, *, shifted=False):
    """库位策略与原场地隔离。校验平移后的实际栅格及原始体素预算。"""
    keys = {'ego_size_x_m', 'ego_center_x_m', 'ego_size_y_m', 'ego_ceil_z_m',
            'local_max_x_m', 'local_half_y_m', 'local_max_z_m', 'warehouse_max_z_m'}
    fields = keys | {'press_policy'}
    if shifted:
        fields.add('local_min_x_m')
    if (not isinstance(window, dict) or set(window) != fields
            or window['press_policy'] != 'standard'
            or any(not finite(window[k]) or window[k] <= 0 for k in keys)):
        raise ValueError('库位巡检规划参数不完整')
    x, y, z = window['ego_size_x_m'], window['ego_size_y_m'], window['ego_ceil_z_m']
    center = window['ego_center_x_m']
    lower = window.get('local_min_x_m', site.uav['local_min_m'][0])
    if not finite(lower) or lower >= 0:
        raise ValueError('库位巡检窗口须覆盖启动原点')
    # uav.launch 的固定 0.1 m 网格、地面 -1 m 和默认 0.4 / 0.3 m 膨胀。
    if rolling:
        _rolling_window(site, window)
        return
    if (center*10 != round(center*10) or math.prod(math.ceil(n/.1) for n in (x, y, z+1.)) > 6000000
            or not center-x/2+.4 <= lower < window['local_max_x_m'] <= center+x/2-.4
            or window['local_half_y_m'] > y/2-.4 or window['local_max_z_m'] > z-.3
            or window['warehouse_max_z_m'] <= site.uav['warehouse_min_m'][2]):
        raise ValueError('库位巡检窗口超出 EGO 栅格、膨胀余量或内存范围')


def _bind_point_prior(site, track, code):
    """专用发行件保留原始先验和控制器边界，只切换 EGO 模式。"""
    window = track['planning']
    if (site.site_id != EGO_SITES[code] or 'virtual_walls' in window
            or (window['prior_grid'], window['prior_sha256']) != POINT_PRIORS[site.site_id]):
        raise ValueError(f'{code} 须绑定原任务所在场地的点云先验')
    backend = EGO_BACKENDS[code]
    if backend in ('rolling', 'concurrent'):
        _rolling_window(site, window)
    track['planning'] = dict(window, map_backend=backend, ground_grid_sha256=track['grid']['sha256'])


def _long_resources(site, name):
    """保留各自起飞区、地面栅格、站位与降落策略，仅替换空中先验和地图模式。"""
    from map_manager.four_stations import FOUR_203, load_four
    code = next(k for k, v in LONG_PROFILES.items() if v == name)
    if site.site_id != EGO_SITES[code]:
        raise ValueError('整面巡检策略与场地不符')
    if code == S203E18:
        # 从原配置取得点 1、往返专用车图和 70 层窗口。原车轨的 return_via 已在签发时
        # 转成末站 exit_via，不再传给执行器，避免同一回收段执行两次。
        cfg, source, _ = load_four(site, FOUR_203)
        route = dict(initial_hover_s=cfg['initial_hover_s'])
        track = {key: source[key] for key in ('map_id', 'floor_id', 'calibration_sha256', 'grid',
                                              'station_profile', 'control_point_bounds', 'planning')}
        track['points'] = source['points'][:1]
        if track['station_profile'] != 'scan' or track['planning']['press_policy'] != 'fast_depth':
            raise ValueError('单廊整面须保留原 203 点的站位和降落策略')
    elif code == S203P18:
        # 右排从第一廊端墙一侧起扫，沿用 15、16 号起点与重定位区。
        route, track, _ = resources(site, 'aisle-rack')
        if track['station_profile'] != 'pnc' or 'reloc_center_m' in track['planning']:
            raise ValueError('18 号须使用双廊第一廊原起点和 PNC 站位')
    else:
        route, track, _ = resources(site, K_PROFILE)
        if track['station_profile'] != 'pnc' or 'reloc_center_m' not in track['planning']:
            raise ValueError('双面巡检须保留入口 K 重定位和原站位策略')
    if code in POINT_RELEASES:
        _bind_point_prior(site, track, code)
    else:
        from map_manager.virtual_walls import load
        window = {k: v for k, v in track['planning'].items()
                  if k not in ('prior_grid', 'prior_sha256', 'prior_bounds_m')}
        _rolling_window(site, window)
        binding = read(ROOT/'config/monitor'/(site.site_id+'.yaml'))['virtual_walls']
        load(binding, site)
        track['planning'] = dict(window, virtual_walls=binding, map_backend=EGO_BACKENDS[code],
                                 ground_grid_sha256=track['grid']['sha256'])
    revision = digest(['long-ego-v1', site.asset_signature, name, route, track['points'],
                       track['station_profile'], track['control_point_bounds'], track['planning']])
    return route, track, revision


def resources(site, name):
    if site.site_id not in MONITOR_SITES or not isinstance(name, str):
        raise ValueError('未配置签名巡检场地')
    if name in LONG_PROFILES.values():
        return _long_resources(site, name)
    if name != D05V_PROFILE and name in D05_EGO_PROFILES.values():
        # 按发行件选择原实飞点云或旧虚拟墙。模式进入独立策略摘要，禁止从命令行覆盖。
        code = next(k for k, v in D05_EGO_PROFILES.items() if v == name)
        if code in POINT_RELEASES:
            route, track, base = resources(site, 'aisle-rack')
            _bind_point_prior(site, track, code)
            return route, track, digest(['d05-point-v1', base, name, track['planning']])
        route, track, base = resources(site, D05V_PROFILE)
        backend = D05_EGO_BACKENDS[code]
        track['planning']['map_backend'] = backend
        if backend in ('rolling', 'concurrent'):
            bounds = {k: v for k, v in track['planning'].items()
                      if k not in ('virtual_walls', 'ground_grid_sha256', 'map_backend')}
            _rack_window(site, bounds, rolling=True)
        return route, track, digest(['d05-ego-v1', base, name, track['planning']])
    cfg = read(ROOT/'config/monitor'/(site.site_id+'.yaml'))
    p = cfg['profiles'].get(name)
    second = name in ('aisle-rack-second', 'aisle-virtual-second')
    fields = {'grid', 'station_profile', 'prior', 'planning', 'control_point_bounds', 'start'}
    if name in RACK_PROFILES:
        fields.add('map_backend')
    if name == K_PROFILE:
        fields.add('reloc_center_m')
    if (not isinstance(p, dict) or set(p) - fields
            or (second and ('start' not in p or site.site_id != BCLEAR))
            or ('start' in p and not second and name not in ('aisle-virtual', K_PROFILE))
            or p.get('station_profile') not in ('pnc', 'scan')
            or type(p.get('control_point_bounds', False)) is not bool):
        raise ValueError('当前场地未配置该巡检策略')
    start, hover = p.get('start', cfg['start']), cfg['initial_hover_s']
    if (not isinstance(start, list) or len(start) != 3 or not all(map(finite, start))
            or not finite(hover) or hover <= 0):
        raise ValueError('预检起点或初始悬停配置无效')
    virtual = name in VIRTUAL_PROFILES
    if virtual:
        if 'grid' in p or 'prior' in p or not p.get('control_point_bounds'):
            raise ValueError('虚拟墙策略须使用场地库位车图，不可另选栅格或空中先验')
        backend = p.get('map_backend', 'column')
        if backend not in ('column', 'incremental', 'rolling'):
            raise ValueError('未知地图模式')
    if name == D05V_PROFILE and (
            site.site_id != BCLEAR or p.get('grid') != 'rack' or p['station_profile'] != 'pnc'
            or not p.get('control_point_bounds') or p.get('map_backend') != 'incremental'
            or 'prior' in p):
        raise ValueError('D05V 须使用双廊库位车图、PNC、虚拟墙和固定窗口增量膨胀')
    # 结构墙不再投影车图像素。使用虚拟墙的通用策略也须保留真实栅格的占用及未知格检查。
    path, expected = cfg['grids']['rack' if virtual else p['grid']]
    source = read(bounded(ROOT, path))
    ugv = site.ugv
    if (digest(source) != expected or source['floor_id'] != ugv['floor_id']
            or (site.site_id == BCLEAR and source['source_sha256'] != ugv['pgm_sha256'])
            or (site.site_id != BCLEAR and source['map_id'] != ugv['map_id'])):
        raise ValueError('车图栅格与场地、楼层或源图指纹不符')
    g = source['grid']
    if (not all(type(g[k]) is int and g[k] > 0 for k in ('width', 'height'))
            or not finite(g['resolution']) or g['resolution'] <= 0
            or len(g['origin']) != 2 or not all(map(finite, g['origin']))
            or len(g['data']) != g['width'] * g['height']
            or any(type(v) is not int or not -1 <= v <= 100 for v in g['data'])
            or hashlib.sha256(bytes(x & 255 for x in g['data'])).hexdigest() != g['sha256']):
        raise ValueError('巡检车图栅格校验失败')
    track = dict(map_id=ugv['map_id'], floor_id=ugv['floor_id'], calibration_sha256=site.calibration_sha256,
                 points=[start], grid=g, station_profile=p['station_profile'])
    if p.get('control_point_bounds'):
        track['control_point_bounds'] = True
    window = p.get('planning', {})
    if virtual or name == D05V_PROFILE:
        from map_manager.virtual_walls import load
        backend = p.get('map_backend', 'column')
        _rack_window(site, window, rolling=backend == 'rolling')
        binding = cfg['virtual_walls']
        load(binding, site)
        # 车图摘要也随本趟传入地面检查，避免丢失裁片时退化为只看墙体。
        track['planning'] = dict(window, virtual_walls=binding, ground_grid_sha256=g['sha256'])
        if backend != 'column':
            track['planning']['map_backend'] = backend
    elif name in RACK_PROFILES:
        if not p.get('control_point_bounds') or 'prior' not in p:
            raise ValueError('库位巡检缺少控制点窗口或先验')
        if p.get('map_backend', 'column') not in ('column', 'incremental'):
            raise ValueError('滚动窗口必须使用虚拟墙')
        _rack_window(site, window, shifted=name == K_PROFILE)
    elif (not isinstance(window, dict)
            or set(window) - {'ego_size_x_m', 'local_max_x_m', 'ego_ceil_z_m', 'local_max_z_m', 'press_policy'}
            or any(not finite(v) or v <= 0 for k, v in window.items() if k != 'press_policy')
            or window.get('press_policy', 'standard') not in ('standard', 'fast_depth')
            or ('ego_size_x_m' in window) != ('local_max_x_m' in window)
            or ('ego_ceil_z_m' in window) != ('local_max_z_m' in window)
            or ('ego_size_x_m' in window and ('press_policy' not in window
                or window['local_max_x_m'] >= window['ego_size_x_m']/2))
            or ('ego_ceil_z_m' in window and window['local_max_z_m'] >= window['ego_ceil_z_m'])
            or (p.get('control_point_bounds') and 'ego_size_x_m' not in window)
            or (window and 'prior' not in p)):
        raise ValueError('巡检规划窗口或降落策略无效')
    if 'prior' in p:
        filename, sha = cfg['priors'][p['prior']]
        if not re.fullmatch(r'[a-zA-Z0-9_-]+\.bin', filename) or not re.fullmatch('[a-f0-9]{64}', sha):
            raise ValueError('巡检先验文件名或指纹无效')
        track['planning'] = dict(window, prior_grid=filename, prior_sha256=sha)
        if name == K_PROFILE:
            center = p.get('reloc_center_m')
            if (site.site_id != BCLEAR or 'start' not in p or not isinstance(center, list)
                    or len(center) != 3 or not all(map(finite, center))):
                raise ValueError('K 点须绑定双走廊车位和机图重定位中心')
            track['planning']['reloc_center_m'] = center
        if p.get('map_backend') == 'incremental':
            track['planning']['map_backend'] = 'incremental'
    # 不包含其他策略、其他航线或厂商后分配的车图 ID。执行计划另绑定完整设备身份。
    revision = digest(['aisle-v1', site.asset_signature, name, start, hover, expected,
                       track['station_profile'], track.get('control_point_bounds'), track.get('planning')])
    return dict(initial_hover_s=hover), track, revision
