"""共享场地定义。桌面工具、CLI 预览与板端使用同一解析逻辑。"""
from dataclasses import dataclass
import hashlib
import os
from pathlib import Path
import re

from . import calib
from .validator import bounded, digest, extrinsic, finite, read, validate_route

ROOT = Path(__file__).resolve().parents[5]


@dataclass(frozen=True)
class Site:
    site_id: str
    uav: dict
    ugv: dict
    paths: dict
    reloc_config: Path
    signature: str
    calibration_sha256: str

    @property
    def mapping(self):
        return Path.home() / 'test_data/mapping' / self.uav['map_id']

    def reloc_args(self):
        args = ['--map', str(self.mapping), '--config', str(self.reloc_config)]
        if 'reloc_center_xy_m' in self.uav:
            args.extend(['--zone-center-xy-m', *map(str, self.uav['reloc_center_xy_m'])])
        if 'reloc_center_z_m' in self.uav:
            args.extend(['--zone-center-z-m', str(self.uav['reloc_center_z_m'])])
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

    def verify_map(self, folder, *, prior_path=None):
        if folder.name != self.uav['map_id']:
            raise ValueError('UAV 地图目录不符')
        actual = hashlib.sha256()
        with (folder / 'map_world.pcd').open('rb') as f:
            for chunk in iter(lambda: f.read(1024*1024), b''):
                actual.update(chunk)
        if actual.hexdigest() != self.uav['map_sha256']:
            raise ValueError('UAV 地图文件指纹不一致')
        prior = prior_path or bounded(folder, self.uav['prior_grid'])
        if not prior.is_file():
            raise ValueError(f'缺少任务先验 {prior.name}，请核对地图目录')
        # 单包与双包先验可能共用一份点云。场地签名同时绑定选定的先验文件。
        if 'prior_sha256' in self.uav:
            if hashlib.sha256(prior.read_bytes()).hexdigest() != self.uav['prior_sha256']:
                raise ValueError('场地先验栅格指纹不一致，禁止使用其他版本')
        return prior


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


def load_site(site_id=None, root=ROOT, *, validate_routes=True):
    name = site_id if site_id is not None else os.environ.get('ORANGE_SITE','indoor_fly')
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
    if ugv is not None:
        if (not all(re.fullmatch('[1-9][0-9]*', str(ugv[k])) for k in ('map_id','floor_id'))
                or not finite(ugv['ugv_base_height'])):
            raise ValueError('UGV 地图身份或高度无效')
        ugv.update(map_id=str(ugv['map_id']),floor_id=str(ugv['floor_id']))
        ugv['map_from_ugv_map'] = extrinsic(ugv['map_from_ugv_map'])
    if ugv and 'parked_only' in ugv:
        if type(ugv['parked_only']) is not bool or (ugv['parked_only'] and routes):
            raise ValueError('parked_only 须为布尔值，驻车场地不能绑定行车路线')
    if ugv and ugv.get('roof_only'):
        keys = set(routes)
        if 'four_left' in keys:
            if name != 'mn_four_level' or not {'four_56', 'four_70', 'four_28'} <= keys:
                raise ValueError('左排及双面巡检须绑定调平场地、低空和高位路线')
            keys.remove('four_left')
        for route, grid in (('four_15', 'ugv_grid_20'), ('four_42', 'ugv_grid_roundtrip')):
            if route in keys:
                if name != 'mn_four_level' or not {'four_28', grid} <= keys:
                    raise ValueError('隔行隔列任务须绑定调平场地、高位先验和对应车图')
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
    signature = digest([name,src['mode'],uav,ugv,hashlib.sha256(reloc.read_bytes()).hexdigest()])
    calibration = calib.signature(dict(uav_map=uav['map_id'],map_uav=calib.se2(**uav['map_from_uav_map']),
        ugv_map_id=int(ugv['map_id']) if ugv else None, height=float(ugv['ugv_base_height']) if ugv else None,
        map_ugv=calib.se2(**ugv['map_from_ugv_map']) if ugv else None))
    site = Site(name,uav,ugv,paths,reloc,signature,calibration)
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
