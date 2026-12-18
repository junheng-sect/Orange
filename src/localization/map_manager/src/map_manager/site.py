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

    def route(self, scan=None, track=None):
        if not self.ugv or not self.paths:
            raise ValueError('当前场地未配置 test7')
        scan = read(scan or self.paths['scan'])
        track = read(track or self.paths['test7_track'])
        grid = read(self.paths['ugv_grid'])
        return scan, validate_route(self, scan, track, grid)

    def verify_map(self, folder):
        if folder.name != self.uav['map_id']:
            raise ValueError('UAV 地图目录不符')
        actual = hashlib.sha256()
        with (folder / 'map_world.pcd').open('rb') as f:
            for chunk in iter(lambda: f.read(1024*1024), b''):
                actual.update(chunk)
        if actual.hexdigest() != self.uav['map_sha256']:
            raise ValueError('UAV 地图文件指纹不一致')
        return bounded(folder, self.uav['prior_grid'])


def load_site(site_id=None, root=ROOT, *, validate_routes=True):
    name = site_id if site_id is not None else os.environ.get('ORANGE_SITE','indoor_fly')
    if not re.fullmatch('[A-Za-z0-9_-]+', name):
        raise ValueError('场地 ID 无效')
    src = read(bounded(root / 'config/sites', name+'.yaml'))
    uav, ugv = src['uav'], src['ugv']
    if (src['site_id'] != name or src.get('uav_overrides', {}) != {}
            or src['mode'] != ('uav_only' if ugv is None else 'ugv_and_uav')
            or not re.fullmatch('[A-Za-z0-9_-]+', uav['map_id'])
            or not re.fullmatch('[0-9a-f]{64}', uav['map_sha256'])):
        raise ValueError('场地模式、地图或飞行包络不符合约定')
    reloc = bounded(root, uav['reloc_config'])
    bounded(root, uav['prior_grid'])
    uav['map_from_uav_map'] = extrinsic(uav['map_from_uav_map'])
    if ugv is not None:
        if (not all(re.fullmatch('[1-9][0-9]*', str(ugv[k])) for k in ('map_id','floor_id'))
                or not finite(ugv['ugv_base_height'])):
            raise ValueError('UGV 地图身份或高度无效')
        ugv.update(map_id=str(ugv['map_id']),floor_id=str(ugv['floor_id']))
        ugv['map_from_ugv_map'] = extrinsic(ugv['map_from_ugv_map'])
    routes = src['routes']
    if routes and (not ugv or set(routes) != {'scan','test7_track','ugv_grid'}):
        raise ValueError('路线必须同时绑定 UGV 地图、车轨、栅格与观察点')
    paths = {k:bounded(root, v) for k,v in routes.items()}
    signature = digest([name,src['mode'],uav,ugv,hashlib.sha256(reloc.read_bytes()).hexdigest()])
    calibration = calib.signature(dict(uav_map=uav['map_id'],map_uav=calib.se2(**uav['map_from_uav_map']),
        ugv_map_id=int(ugv['map_id']) if ugv else None, height=float(ugv['ugv_base_height']) if ugv else None,
        map_ugv=calib.se2(**ugv['map_from_ugv_map']) if ugv else None))
    site = Site(name,uav,ugv,paths,reloc,signature,calibration)
    if paths and validate_routes:
        site.route()
    return site
