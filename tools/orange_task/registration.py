"""从厂商注册前后导出的地图副本制作绑定。只读本地快照，不连接或写入 M65。"""
import hashlib
from pathlib import PurePosixPath
import re

from map_manager.site import (BCLEAR, MN_FLOOR, MNPQ_MAP, REPLACEMENT_SHA, ROOT, SINGLE_MAP,
                              replacement_binding, site_file)
from map_manager.validator import read


def registry(folder):
    result = {}
    for floor in read(folder/'spiritMaps.json')['floors']:
        fid = str(floor['floorId'])
        for item in floor['maps']:
            mid = str(item['mapId'])
            if mid in result or not re.fullmatch('[1-9][0-9]*', mid):
                raise ValueError('厂商登记表存在重复或无效地图 ID')
            result[mid] = (fid, item['mapFile'])
    return result


OLD_SHA = {
    'pgm': '2c16f5e59bb4f24d52b10ae2cd52c5737b19c52649a899c1c0d6fa9dc705edff',
    'pbstream': '222e557280d5aa7cd49cea156ddf13bde4ec8cfabc3641689866a9661e75e71c',
    'yaml': 'dc9110584b8e24acbf402ea98e194808242702e5c7cc36da904c89da72661694',
}
PREFIX = f'/home/spirit/.ros/maps/{MN_FLOOR}/{MNPQ_MAP}'


def _hashes(root):
    # 读取完整快照中的普通文件，包括其他楼层、原始 bag 和附属配置。
    result = {}
    for path in root.rglob('*'):
        if path.is_symlink() or not (path.is_dir() or path.is_file()):
            raise ValueError('地图快照包含链接或特殊文件')
        if path.is_file() and path != root/'spiritMaps.json':
            sha = hashlib.sha256()
            with path.open('rb') as stream:
                for chunk in iter(lambda: stream.read(1024*1024), b''):
                    sha.update(chunk)
            result[path.relative_to(root).as_posix()] = sha.hexdigest()
    return result


def _replace(before, after, mid, ugv, old, new):
    if (mid != MNPQ_MAP or ugv['floor_id'] != MN_FLOOR or old != new
            or old.get(mid) != (MN_FLOOR, PREFIX+'.pbstream')
            or old.get(SINGLE_MAP, (None,))[0] != MN_FLOOR or len(old) != 8
            or any(ugv[k+'_sha256'] != REPLACEMENT_SHA[k] for k in ('pgm','pbstream'))):
        raise ValueError('替换仅限原楼层 mnpq，须保留单走廊和全部八张地图')
    expected = read(before/'spiritMaps.json')
    floors = expected['floors']
    targets = [f for f in floors if str(f['floorId']) == MN_FLOOR]
    if (len(floors) != 2 or len(targets) != 1 or str(expected['defaultFloor']) != MN_FLOOR
            or str(targets[0]['defaultmap']) != SINGLE_MAP
            or {str(m['mapId']) for m in targets[0]['maps']} != {mid, SINGLE_MAP, MN_FLOOR}):
        raise ValueError('楼层、默认单走廊或仓库登记不符')
    item = next(m for m in targets[0]['maps'] if str(m['mapId']) == mid)
    if (item['mapName'] != 'mnpq' or [x['pointId'] for x in item['points']] != [1797759103816]
            or item['initialId'] != 1797759140721 or item['chargeId'] != 1797759128860
            or sorted(p['pointId'] for p in item['systemPoints']) != [item['chargeId'],item['initialId']]):
        raise ValueError('原 mnpq 点位与已核实的备份不符')
    item.update(mapName='双走廊', points=[], systemPoints=[], initialId=None, chargeId=None)
    if expected != read(after/'spiritMaps.json'):
        raise ValueError('换图后登记表有额外变化或遗留旧点位')
    files = _hashes(before)
    for key, (floor, _) in old.items():
        if any(f'{floor}/{key}.{ext}' not in files for ext in OLD_SHA):
            raise ValueError('全车三件套快照不完整')
    for ext, sha in OLD_SHA.items():
        key = f'{MN_FLOOR}/{mid}.{ext}'
        if files[key] != sha:
            raise ValueError('原 mnpq '+ext+' 指纹不符')
        files[key] = REPLACEMENT_SHA[ext]
    if files != _hashes(after):
        raise ValueError('B-clear 三件套指纹不符或其他文件发生变化')
    return replacement_binding()


def binding(before, after, mid, *, replace_mnpq=False):
    """部署包的全量快照检查通过后再用本工具生成板端本地配置。"""
    ugv = read(site_file(ROOT, BCLEAR))['ugv']
    floor = ugv['floor_id']
    old, new = registry(before), registry(after)
    if replace_mnpq:
        return _replace(before, after, mid, ugv, old, new)
    if (not {SINGLE_MAP, MNPQ_MAP} <= set(old)
            or set(new)-set(old) != {mid} or mid in old or mid == floor
            or any(new.get(k) != v for k, v in old.items()) or new[mid][0] != floor):
        raise ValueError('须在原楼层新增唯一的 B-clear 车图，并保留原有地图')
    folder = after/floor
    config = read(folder/(mid+'.yaml'))
    for link, ext in [(config.pop('image'), 'pgm'), (new[mid][1], 'pbstream')]:
        name = PurePosixPath(link)
        if name.name != mid+'.'+ext or ('..' in name.parts or
                (len(name.parts) > 1 and name.parent.name != floor)):
            raise ValueError('厂商导出文件名或楼层不符')
        if hashlib.sha256((folder/name.name).read_bytes()).hexdigest() != ugv[ext+'_sha256']:
            raise ValueError('B-clear '+ext+' 指纹不符，请核对导出副本')
    if config != dict(resolution=0.05, origin=[-17.9715606689, -5.5163482666, 0.0],
                      negate=0, occupied_thresh=0.65, free_thresh=0.196):
        raise ValueError('B-clear 地图几何或栅格分类配置不符')
    return dict(site=BCLEAR, map_id=mid, floor_id=floor,
                pgm_sha256=ugv['pgm_sha256'], pbstream_sha256=ugv['pbstream_sha256'])
