"""无 ROS 依赖的场地、路线与栅格校验。"""
import hashlib
import json
import math
from contextlib import contextmanager
from contextvars import ContextVar
from pathlib import Path

import yaml


_reads = ContextVar('map_manager_reads', default=None)


class ResourceChanged(ValueError):
    """本趟静态检查所依据的文件已失效。"""


def version(path):
    stat = path.stat()
    return stat.st_dev, stat.st_ino, stat.st_size, stat.st_mtime_ns, stat.st_ctime_ns


def check_versions(versions):
    for path, expected in versions.items():
        try:
            if version(path) == expected:
                continue
        except OSError:
            pass
        raise ResourceChanged(f'本趟资源已变化或不可读，请重新准备 {path.name}')


@contextmanager
def validation_reads():
    """一次同步校验共享配置原文，退出只保留文件版本，不跨进程或派发复用。"""
    current = _reads.get()
    if current is not None:
        yield current[1]
        return
    versions = {}
    token = _reads.set(({}, versions))
    try:
        yield versions
        check_versions(versions)
    finally:
        _reads.reset(token)


def read_bytes(path):
    current = _reads.get()
    if current is None:
        return path.read_bytes()
    contents, versions = current
    if path not in contents:
        before = version(path)
        contents[path] = path.read_bytes()
        versions.setdefault(path, before)
    return contents[path]


def track_file(path):
    """大文件由调用方流式读取，只记录读前的版本。"""
    current = _reads.get()
    if current is not None:
        current[1].setdefault(path, version(path))


def unique(pairs):
    result = {}
    for key, value in pairs:
        if key in result:
            raise ValueError('配置项重复 ' + str(key))
        result[key] = value
    return result


class Loader(yaml.SafeLoader):
    def construct_mapping(self, node, deep=False):
        result = super().construct_mapping(node, deep)
        if len(result) != len(node.value):
            raise ValueError('配置项重复，行 %d' % (node.start_mark.line + 1))
        return result


def read(path):
    path = Path(path)
    data = read_bytes(path).decode('utf-8')
    result = (json.loads(data, object_pairs_hook=unique) if path.suffix == '.json'
              else yaml.load(data, Loader=Loader))
    if not isinstance(result, dict):
        raise ValueError('缺少配置 ' + path.name)
    return result


def digest(obj):
    return hashlib.sha256(json.dumps(obj, sort_keys=True, separators=(',', ':'),
                                     allow_nan=False).encode()).hexdigest()


def bounded(root, rel):
    if not isinstance(rel, str) or not rel or Path(rel).is_absolute():
        raise ValueError('需指定有效相对路径')
    path = (root / rel).resolve()
    if root.resolve() not in path.parents:
        raise ValueError('路径越界')
    return path


def finite(value):
    return type(value) in (int, float) and math.isfinite(value)


def extrinsic(data):
    if not isinstance(data, dict) or set(data) != {'x','y','z','yaw_deg'} or not all(map(finite, data.values())):
        raise ValueError('无效的场地标定外参')
    return {key: float(v) for key, v in data.items()}


def validate_route(site, scan, track, source):
    if not site.ugv:
        raise ValueError('当前场地无 UGV 地图')
    if (scan.get('map_id') != site.uav['map_id'] or scan.get('map_sha256') != site.uav['map_sha256']
            or track.get('uav_map_sha256') != site.uav['map_sha256']):
        raise ValueError('路线与 UAV 地图不一致')
    if track.get('calibration_sha256') != site.calibration_sha256:
        raise ValueError('车轨绑定的联合标定已变化，需重新核验车轨')
    if any(str(obj.get(k)) != site.ugv[k] for obj in (source, track) for k in ('map_id', 'floor_id')):
        raise ValueError('UGV 地图或楼层与路线不符')
    grid = source['grid']
    data = grid['data']
    if (track.get('grid_source') != site.paths['ugv_grid'].name
            or track.get('grid') != {k:v for k,v in grid.items() if k != 'data'}
            or not all(type(grid[k]) is int and grid[k] > 0 for k in ('width','height'))
            or len(data) != grid['width'] * grid['height']
            or any(type(x) is not int or not -1 <= x <= 100 for x in data)
            or hashlib.sha256(bytes(x & 255 for x in data)).hexdigest() != grid['sha256']):
        raise ValueError('UGV 栅格身份或内容校验失败')
    points = track['points']
    stops = scan.get('stations')
    if stops is None:
        if len(scan['points']) != 4:
            raise ValueError('非四点路线需按站填写')
        stops = [scan['points'][:2], scan['points'][2:]]
    ends = track.get('breaks', [0] if len(points) == 1 else [0, len(points)-1])
    if (not points or not stops or any(not st for st in stops) or len(ends) != len(stops)
            or not all(type(i) is int for i in ends) or ends != sorted(set(ends))
            or ends[0] != 0 or ends[-1] != len(points)-1
            or any(len(p) != 3 or not all(map(finite, p)) for p in points)
            or any(not p.get('name') or len(p['xyz']) != 3 or not all(map(finite,p['xyz']))
                   or not finite(p.get('yaw_deg',scan.get('yaw_deg'))) for st in stops for p in st)):
        raise ValueError('无效站点或车轨分段')
    return dict(track, grid=grid)
