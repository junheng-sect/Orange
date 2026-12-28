"""从 rack_inspection 的 data.json 提取桌面渲染所需的架面和梁柱。"""
import json
import math
from pathlib import Path

import numpy as np

from tools.rack_inspection.optics import Frame

# 桌面 V2 文件格式的绘制容量，与运行控制无关。
MAX_BAYS = 1024
MAX_BEAMS = 8192
FLOAT32_MAX = float(np.finfo(np.float32).max)


def _object(pairs):
    result = dict(pairs)
    if len(result) != len(pairs):
        raise ValueError('货架测量 JSON 存在重复字段')
    return result


def _number(n):
    if type(n) not in (int, float) or not math.isfinite(n) or abs(n) > FLOAT32_MAX:
        raise ValueError('货架坐标须为可显示的有限数值')
    return n


def _array(value, size=None):
    if not isinstance(value, list) or not value or (size is not None and len(value) != size):
        raise ValueError('货架测量缺少构件或数组长度不符')
    return value


def _box(values):
    u0, u1, z0, z1 = [_number(n) for n in _array(values, 4)]
    if u0 >= u1 or z0 >= z1:
        raise ValueError('货架构件的宽度和高度必须为正')
    return [u0, u1, z0, z1]


def _bay(data, previous):
    v = _number(data['v'])
    lo, hi = [_box(p) for p in _array(data['posts'], 2)]
    # 每跨内部按 u 从小到大排列，跨序从入口向端墙，u 递减。
    if lo[1] >= hi[0] or (previous is not None and hi != previous):
        raise ValueError('同跨立柱重叠、跨序错误或相邻跨共柱不一致')
    beams = [_box(b) for b in _array(data['beams'])]
    bottom = max(lo[2], hi[2])
    for u0, u1, z0, z1 in beams:
        if u0 != lo[1] or u1 != hi[0] or z0 < bottom or z1 > min(lo[3], hi[3]):
            raise ValueError('横梁与两柱内缘或柱高不匹配，或梁层顺序异常')
        bottom = z1
    return dict(v=v, posts=[lo, hi], beams=beams)


def _faces(faces):
    result, seen = [], set()
    count = beams = 0
    for face in _array(faces):
        name = face['id']
        if (not isinstance(name, str) or not 1 <= len(name) <= 192 or
                name[-1] not in 'LR' or name in seen):
            raise ValueError('货架面 ID 须唯一并以 L 或 R 标明方向')
        seen.add(name)
        bays = []
        for data in _array(face['bays']):
            count += 1
            beams += len(_array(data['beams']))
            if count > MAX_BAYS or beams > MAX_BEAMS:
                raise ValueError('货架构件数超过桌面 V2 地图格式容量')
            bays.append(_bay(data, bays[-1]['posts'][0] if bays else None))
        result.append(dict(id=name, side=name[-1], bays=bays))
    return result


def extract(path, manifest, folder):
    """按已验证的地图绑定模型。沿架 u/v 需转平面坐标，梁柱 Z 已是 map 高度。"""
    try:
        data = json.loads(Path(path).read_text(encoding='utf-8'), object_pairs_hook=_object)
        tf = manifest['mapFromUavMap']
        if (data['frame'] != 'map' or data['map_id'] != manifest['mapId'] or
                data['sha256'] != manifest['mapSha256'] or data['map_from_uav_map'] != tf):
            raise ValueError('货架测量坐标系、机图、点云指纹或坐标变换与当前地图不符')
        for n in data['map_from_uav_map'].values():
            _number(n)
        axis = data['axis']
        # 制作端使用标准 maps/<场地>/uav/<ID> 布局时，独立核对测量轴。
        metrics = folder.parent.parent/'metrics.json'
        if folder.parent.name == 'uav' and metrics.is_file():
            reference = json.loads(metrics.read_text(encoding='utf-8'), object_pairs_hook=_object)
            if reference['pcd_sha256'] != data['sha256'] or reference['axis'] != axis:
                raise ValueError('货架测量轴与原图 metrics.json 不符')
        offset = [_number(n) for n in _array(axis['offset_m'], 2)]
        frame = Frame(np.array(offset), _number(axis['uav_rotation_deg']), tf)
        origin = [_number(float(n)) for n in frame.xy(0, 0)]
        faces = _faces(data['faces'])
    except (KeyError, TypeError, AttributeError, OverflowError, RecursionError) as exc:
        raise ValueError('货架测量数据字段缺失或结构无效') from exc
    return dict(schema=1, frame='map', site=manifest['site'], siteSignature=manifest['siteSignature'],
                mapId=manifest['mapId'], mapSha256=manifest['mapSha256'], mapFromUavMap=tf,
                origin=origin, yawDeg=_number(frame.yaw), faces=faces)
