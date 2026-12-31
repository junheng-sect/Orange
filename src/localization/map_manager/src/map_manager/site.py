"""共享场地定义。桌面工具、CLI 预览与板端使用同一解析逻辑。"""
from dataclasses import dataclass, replace
import hashlib
import os
from pathlib import Path
import re

from . import calib
from .validator import bounded, digest, extrinsic, finite, read, validate_route

ROOT = Path(__file__).resolve().parents[5]
MN_LEVEL = 'mn_four_level'
BCLEAR = 'mnpq_bclear_level'
MONITOR_SITES = (MN_LEVEL, BCLEAR)
MN_FLOOR = '1797649731878'
SINGLE_MAP = '1797652541960'
MNPQ_MAP = '1797759159851'
# 原 ID 仅绑定 B-clear 深端封口版。只改 39 格，沿用原车端 YAML 和定位文件。
REPLACEMENT_SHA = {
    'pgm': 'e5d646951250bb9a2afaa7da25025e69053223ff00f4b1b546470dd3c10ec490',
    'pbstream': '1d9fe94f75000eab5c9b71562bfbddf5de2000ed4f8c64bf463bdc3c7486cc57',
    'yaml': 'a6123e7c4d5a04c9661851a7c01487b2cb5183119799d9bba473b29c0ead3d6d',
}


def replacement_binding():
    return dict(site=BCLEAR, map_id=MNPQ_MAP, floor_id=MN_FLOOR,
                mode='replace-mnpq', preview_only=True,
                **{ext + '_sha256': sha for ext, sha in REPLACEMENT_SHA.items()})


def require_executable(name):
    """原 ID 换图尚未验收，预览和模拟不授予设备执行权。"""
    if name == BCLEAR:
        site = load_site(name, validate_routes=False)
        if site.ugv['map_id'] == MNPQ_MAP:
            raise ValueError('双走廊仅可预览，实车定位与车机外参尚未验收，禁止启动')


def registration_path():
    return Path.home() / '.config/orange-task' / (BCLEAR + '.json')


def registered_map(ugv, *, allow_unbound):
    """任务绑定地图内容。厂商后分配的车图 ID 只在设备端绑定，不能由任务指定。"""
    if (ugv.get('map_id') is not None or ugv.get('roof_only') is not True
            or any(not re.fullmatch('[0-9a-f]{64}', ugv.get(k, ''))
                   for k in ('pgm_sha256', 'pbstream_sha256'))):
        raise ValueError('B-clear 须保留空车图 ID 并指定车图文件指纹')
    path = registration_path()
    if not path.exists():
        if allow_unbound:
            return None
        raise ValueError('双走廊 B-clear 尚未绑定 M65 新地图 ID，仅可离线预览')
    binding = read(path)
    mid = binding.get('map_id')
    if mid == MNPQ_MAP:
        if (binding != replacement_binding() or binding.get('preview_only') is not True
                or ugv['floor_id'] != MN_FLOOR
                or any(ugv[k+'_sha256'] != REPLACEMENT_SHA[k] for k in ('pgm', 'pbstream'))):
            raise ValueError('B-clear 原 ID 替换凭据、文件指纹或楼层不符')
        return mid
    if (not isinstance(mid, str) or not re.fullmatch('[1-9][0-9]*', mid)
            or mid in (SINGLE_MAP, ugv['floor_id'])
            or binding != dict(site=BCLEAR, map_id=mid, floor_id=ugv['floor_id'],
                               pgm_sha256=ugv['pgm_sha256'], pbstream_sha256=ugv['pbstream_sha256'])):
        raise ValueError('B-clear 车图绑定与地图文件、楼层不符或冒用旧 ID')
    return mid


@dataclass(frozen=True)
class Site:
    site_id: str
    uav: dict
    ugv: dict
    paths: dict
    reloc_config: Path
    signature: str
    calibration_sha256: str
    asset_signature: str = ''

    @property
    def mapping(self):
        return Path.home() / 'test_data/mapping' / self.uav['map_id']

    def reloc_args(self):
        args = ['--map', str(self.mapping), '--config', str(self.reloc_config)]
        if 'reloc_center_xy_m' in self.uav:
            args.extend(['--zone-center-xy-m', *map(str, self.uav['reloc_center_xy_m'])])
        if 'reloc_center_z_m' in self.uav:
            args.extend(['--zone-center-z-m', str(self.uav['reloc_center_z_m'])])
        if self.uav.get('reloc_zone_cache'):
            args.append('--zone-cache')
        if 'reloc_pipeline_workers' in self.uav:
            args.extend(['--pipeline', '--search-workers', str(self.uav['reloc_pipeline_workers'])])
        return args

    def route(self, scan=None, track=None):
        if not self.ugv or 'scan' not in self.paths:
            raise ValueError('当前场地未配置 test7')
        scan = read(scan or self.paths['scan'])
        track = read(track or self.paths['test7_track'])
        grid = read(self.paths['ugv_grid'])
        return scan, validate_route(self, scan, track, grid)

    def verify_localization(self, folder, *, check_cache=False):
        if folder.name != self.uav['map_id']:
            raise ValueError('UAV 地图目录不符')
        actual = hashlib.sha256()
        pcd = folder / 'map_world.pcd'
        if check_cache:
            from uav_relocalization import cache, settings
            cfg = settings.load(self.reloc_config, zone_center_xy_m=self.uav['reloc_center_xy_m'],
                                zone_center_z_m=self.uav['reloc_center_z_m'])
            if not cache.cache_valid(folder, cfg, pcd_hash=actual,
                                     zone_cache=self.uav.get('reloc_zone_cache', False)):
                raise ValueError('重定位缓存缺失或与地图、配置不符')
        else:
            with pcd.open('rb') as f:
                for chunk in iter(lambda: f.read(1024*1024), b''):
                    actual.update(chunk)
        if actual.hexdigest() != self.uav['map_sha256']:
            raise ValueError('UAV 地图文件指纹不一致')

    def verify_map(self, folder, *, prior_path=None):
        self.verify_localization(folder)
        if 'virtual_walls' in self.uav:
            from .virtual_walls import load
            binding = self.uav['virtual_walls']
            load(binding, self)
            return bounded(ROOT, binding['file'])
        prior = prior_path or bounded(folder, self.uav['prior_grid'])
        if not prior.is_file():
            raise ValueError(f'缺少任务先验 {prior.name}，请核对地图目录')
        # 单包与双包先验可能共用一份点云。场地签名同时绑定选定的先验文件。
        if 'prior_sha256' in self.uav:
            if hashlib.sha256(prior.read_bytes()).hexdigest() != self.uav['prior_sha256']:
                raise ValueError('场地先验栅格指纹不一致，禁止使用其他版本')
        return prior


def inspection_prior(site, expected):
    """仅接收摘要。按场地读取本机已登记的巡检先验，不接受任务传入的路径。"""
    if site.site_id == MN_LEVEL:
        plan = read(site.paths['four_203'])['planning']
        filename, sha = plan['prior_grid'], plan['prior_sha256']
    elif site.site_id == BCLEAR:
        filename, sha = read(ROOT/'config/monitor'/(BCLEAR+'.yaml'))['priors']['rack']
    else:
        raise ValueError('该场地不支持巡检点云先验')
    if not expected or sha != expected or 'virtual_walls' in site.uav:
        raise ValueError('场地巡检点云先验与底座不一致')
    return replace(site, uav=dict(site.uav, prior_grid=filename, prior_sha256=sha))


def site_file(root, name):
    """终端专用场地放在单独子目录，只有显式选择才加载。"""
    if not re.fullmatch('[A-Za-z0-9_-]+', name):
        raise ValueError('场地 ID 无效')
    base = root / 'config/sites'
    public = bounded(base, name+'.yaml')
    terminal = bounded(base, 'terminal/'+name+'.yaml')
    if public.exists() and terminal.exists():
        raise ValueError('场地 ID 重复')
    return terminal if terminal.is_file() else public


def load_site(site_id=None, root=ROOT, *, validate_routes=True, allow_unbound=False):
    name = site_id if site_id is not None else os.environ.get('ORANGE_SITE','indoor_fly')
    if name == 'mnpq_level':
        raise ValueError('旧 mnpq_level 标定已经停用，请使用双走廊 B-clear')
    src = read(site_file(root, name))
    uav, ugv = src['uav'], src['ugv']
    if (src['site_id'] != name or src.get('uav_overrides', {}) != {}
            or src['mode'] != ('uav_only' if ugv is None else 'ugv_and_uav')
            or not re.fullmatch('[A-Za-z0-9_-]+', uav['map_id'])
            or not re.fullmatch('[0-9a-f]{64}', uav['map_sha256'])):
        raise ValueError('场地模式、地图或飞行包络不符合约定')
    reloc = bounded(root, uav['reloc_config'])
    if 'reloc_center_xy_m' in uav:
        xy = uav['reloc_center_xy_m']
        if not isinstance(xy, list) or len(xy) != 2 or not all(map(finite, xy)):
            raise ValueError('重定位中心须为 uav_map 中的两个有限坐标（m）')
    if 'reloc_center_z_m' in uav and not finite(uav['reloc_center_z_m']):
        raise ValueError('重定位高度中心须为 uav_map 中的有限坐标（m）')
    if 'reloc_center_xy_m' in uav or 'reloc_center_z_m' in uav:
        radius = read(reloc).get('zone_radius')
        if not finite(radius) or radius <= 0:
            raise ValueError('指定重定位中心时须使用启用起飞区的重定位配置')
    if 'reloc_pipeline_workers' in uav:
        workers = uav['reloc_pipeline_workers']
        if type(workers) is not int or workers not in (1, 2, 4):
            raise ValueError('重定位并行线程数应为 1、2 或 4')
    routes = src['routes']
    bounded(root, uav['prior_grid'])
    if ('prior_sha256' in uav or 'four_stations' in routes) and (
            not isinstance(uav.get('prior_sha256'), str) or not re.fullmatch('[a-f0-9]{64}', uav['prior_sha256'])):
        raise ValueError('场地先验栅格指纹无效')
    uav['map_from_uav_map'] = extrinsic(uav['map_from_uav_map'])
    if name == BCLEAR:
        if not ugv or routes or ugv.get('parked_only'):
            raise ValueError('双走廊 B-clear 只支持独立签名任务')
        ugv['map_id'] = registered_map(ugv, allow_unbound=allow_unbound)
    if ugv is not None:
        if name != BCLEAR and str(ugv.get('map_id')) == MNPQ_MAP:
            raise ValueError('原 mnpq 车图 ID 已专用于 B-clear，旧标定停用')
        unbound = name == BCLEAR and allow_unbound and ugv['map_id'] is None
        if (not re.fullmatch('[1-9][0-9]*', str(ugv['floor_id']))
                or (not unbound and not re.fullmatch('[1-9][0-9]*', str(ugv['map_id'])))
                or not finite(ugv['ugv_base_height'])):
            raise ValueError('UGV 地图身份或高度无效')
        ugv.update(map_id=None if unbound else str(ugv['map_id']),floor_id=str(ugv['floor_id']))
        ugv['map_from_ugv_map'] = extrinsic(ugv['map_from_ugv_map'])
    if ugv and 'parked_only' in ugv:
        if type(ugv['parked_only']) is not bool or (ugv['parked_only'] and routes):
            raise ValueError('parked_only 须为布尔值，驻车场地不能绑定行车路线')
    if ugv and ugv.get('roof_only') and name != BCLEAR:
        keys = set(routes)
        if 'four_left' in keys:
            if name != 'mn_four_level' or not {'four_56', 'four_70', 'four_28'} <= keys:
                raise ValueError('左排及双面巡检须绑定调平场地、低空和高位路线')
            keys.remove('four_left')
        for route, grid in (('four_15', 'ugv_grid_20'), ('four_42', 'ugv_grid_roundtrip'),
                            ('four_203', 'ugv_grid_roundtrip')):
            if route in keys:
                if name != 'mn_four_level' or not {'four_28', grid} <= keys:
                    raise ValueError(f'{route} 须绑定调平场地、高位先验和对应车图')
                keys.remove(route)
        if 'four_56' in keys:
            if name != 'mn_four_level' or 'four_40' not in keys:
                raise ValueError('56 点仅支持绑定长车图的调平场地')
            keys.remove('four_56')
        if ugv['roof_only'] is not True or keys not in (
                {'roof_follow','ugv_grid'}, {'roof_follow','ugv_grid','four_stations'},
                {'roof_follow','ugv_grid','four_stations','four_28'},
                {'roof_follow','ugv_grid','four_stations','four_28','four_20','ugv_grid_20'},
                {'roof_follow','ugv_grid','four_stations','four_28','four_20','ugv_grid_20',
                 'roundtrip','ugv_grid_roundtrip'},
                {'roof_follow','ugv_grid','four_stations','four_28','four_20','ugv_grid_20',
                 'roundtrip','ugv_grid_roundtrip','four_40'},
                {'roof_follow','ugv_grid','four_stations','four_28','four_20','ugv_grid_20',
                 'roundtrip','ugv_grid_roundtrip','four_40','four_70'}):
            raise ValueError('车顶随动场地须绑定独立的短程路线和车图')
    elif routes and (not ugv or set(routes) != {'scan','test7_track','ugv_grid'}):
        raise ValueError('路线必须同时绑定 UGV 地图、车轨、栅格与观察点')
    paths = {k:bounded(root, v) for k,v in routes.items()}
    reloc_sha = hashlib.sha256(reloc.read_bytes()).hexdigest()
    signature = digest([name,src['mode'],uav,ugv,reloc_sha])
    # 预览、底座与 ROS 桥仍核对含真实车图 ID 的完整 signature。
    asset = digest([name,src['mode'],uav,dict(ugv,map_id=None),reloc_sha]) if name == BCLEAR else signature
    calibration = calib.signature(dict(uav_map=uav['map_id'],map_uav=calib.se2(**uav['map_from_uav_map']),
        ugv_map_id=int(ugv['map_id']) if ugv and ugv['map_id'] else None, height=float(ugv['ugv_base_height']) if ugv else None,
        map_ugv=calib.se2(**ugv['map_from_ugv_map']) if ugv else None))
    site = Site(name,uav,ugv,paths,reloc,signature,calibration,asset)
    if validate_routes and 'roof_follow' in paths:
        from .roof import load_roof
        if 'four_stations' in paths:
            from .four_stations import load_four
            load_four(site)
        else:
            load_roof(site)
    elif paths and validate_routes:
        site.route()
    return site
