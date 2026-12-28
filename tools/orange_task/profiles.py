"""独立巡检只从部署侧读取本趟所需的地图资源和策略，不展开历史任务目录。"""
import hashlib
import math
import re

from map_manager.site import ROOT, BCLEAR, MONITOR_SITES
from map_manager.validator import bounded, digest, finite, read

RACK_PROFILES = ('aisle-rack', 'aisle-rack-second')


def _rack_window(site, window):
    """库位策略与原场地隔离。校验平移后的实际栅格及原始体素预算。"""
    keys = {'ego_size_x_m', 'ego_center_x_m', 'ego_size_y_m', 'ego_ceil_z_m',
            'local_max_x_m', 'local_half_y_m', 'local_max_z_m', 'warehouse_max_z_m'}
    if (not isinstance(window, dict) or set(window) != keys | {'press_policy'}
            or window['press_policy'] != 'standard'
            or any(not finite(window[k]) or window[k] <= 0 for k in keys)):
        raise ValueError('库位巡检规划参数不完整')
    x, y, z = window['ego_size_x_m'], window['ego_size_y_m'], window['ego_ceil_z_m']
    center = window['ego_center_x_m']
    # uav.launch 的固定 0.1 m 网格、地面 -1 m 和默认 0.4 / 0.3 m 膨胀。
    if (center*10 != round(center*10) or math.prod(math.ceil(n/.1) for n in (x, y, z+1.)) > 6000000
            or not center-x/2+.4 <= site.uav['local_min_m'][0] < window['local_max_x_m'] <= center+x/2-.4
            or window['local_half_y_m'] > y/2-.4 or window['local_max_z_m'] > z-.3
            or window['warehouse_max_z_m'] <= site.uav['warehouse_min_m'][2]):
        raise ValueError('库位巡检窗口超出 EGO 栅格、膨胀余量或内存范围')


def resources(site, name):
    if site.site_id not in MONITOR_SITES or not isinstance(name, str):
        raise ValueError('未配置签名巡检场地')
    cfg = read(ROOT/'config/monitor'/(site.site_id+'.yaml'))
    p = cfg['profiles'].get(name)
    second = name == 'aisle-rack-second'
    if (not isinstance(p, dict) or set(p) - {'grid', 'station_profile', 'prior', 'planning', 'control_point_bounds', 'start'}
            or second != ('start' in p) or (second and site.site_id != BCLEAR)
            or p.get('station_profile') not in ('pnc', 'scan')
            or type(p.get('control_point_bounds', False)) is not bool):
        raise ValueError('当前场地未配置该巡检策略')
    start, hover = p.get('start', cfg['start']), cfg['initial_hover_s']
    if (not isinstance(start, list) or len(start) != 3 or not all(map(finite, start))
            or not finite(hover) or hover <= 0):
        raise ValueError('预检起点或初始悬停配置无效')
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
        _rack_window(site, window)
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
    # 不包含其他策略、其他航线或厂商后分配的车图 ID。执行计划另绑定完整设备身份。
    revision = digest(['aisle-v1', site.asset_signature, name, start, hover, expected,
                       track['station_profile'], track.get('control_point_bounds'), track.get('planning')])
    return dict(initial_hover_s=hover), track, revision
