"""独立巡检只从部署侧读取本趟所需的地图资源和策略，不展开历史任务目录。"""
import hashlib
import math
import re

from map_manager.site import ROOT, BCLEAR, MONITOR_SITES
from map_manager.validator import bounded, digest, finite, read

VIRTUAL_PROFILES = ('aisle-virtual', 'aisle-virtual-second')
K_PROFILE = 'aisle-rack-k'
RACK_PROFILES = ('aisle-rack', 'aisle-rack-second', K_PROFILE) + VIRTUAL_PROFILES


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
        if (math.ceil((z+1.)/.1)*160*160 > 6000000
                or window['local_max_z_m'] > z-.3
                or window['warehouse_max_z_m'] <= site.uav['warehouse_min_m'][2]):
            raise ValueError("滚动窗口垂直范围或内存超限")
        return
    if (center*10 != round(center*10) or math.prod(math.ceil(n/.1) for n in (x, y, z+1.)) > 6000000
            or not center-x/2+.4 <= lower < window['local_max_x_m'] <= center+x/2-.4
            or window['local_half_y_m'] > y/2-.4 or window['local_max_z_m'] > z-.3
            or window['warehouse_max_z_m'] <= site.uav['warehouse_min_m'][2]):
        raise ValueError('库位巡检窗口超出 EGO 栅格、膨胀余量或内存范围')


def resources(site, name):
    if site.site_id not in MONITOR_SITES or not isinstance(name, str):
        raise ValueError('未配置签名巡检场地')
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
    if name in VIRTUAL_PROFILES:
        from map_manager.virtual_walls import load
        if 'grid' in p or 'prior' in p or not p.get('control_point_bounds'):
            raise ValueError('虚拟墙与栅格策略不可混用')
        backend = p.get('map_backend', 'column')
        if backend not in ('column', 'incremental', 'rolling'):
            raise ValueError('未知地图模式')
        _rack_window(site, p['planning'], backend == 'rolling')
        binding = cfg['virtual_walls']
        load(binding, site)
        track = dict(map_id=site.ugv['map_id'], floor_id=site.ugv['floor_id'],
                     calibration_sha256=site.calibration_sha256, points=[start],
                     station_profile=p['station_profile'], control_point_bounds=True,
                     planning=dict(p['planning'], virtual_walls=binding))
        if backend != 'column':
            track['planning']['map_backend'] = backend
        revision = digest(['aisle-virtual-v1', site.asset_signature, name, start, hover,
                           track['station_profile'], track['planning']])
        return dict(initial_hover_s=hover), track, revision
    path, expected = cfg['grids'][p['grid']]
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
    if name in RACK_PROFILES:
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
