"""从已生成的 V3 图表中选点。保留原序号、坐标和光轴，不修改源数据。"""
import argparse
import json
from pathlib import Path

import numpy as np

from .coverage import evaluate
from .layout import transfers
from .optics import Camera
from .report import generate


def select(face):
    """按实测顶格逐列选低点。缺梁跨沿用实际层号，不对最下方剩余层重复删点。"""
    top = {}
    for p in face['points']:
        if p['is_top']:
            top.setdefault(p['station'], []).append(p)
    if set(top) != {p['station'] for p in face['points']}:
        raise ValueError('原图有车站缺少顶层')
    remove = set()
    for station, pair in top.items():
        if len(pair) != 2 or len({p['h'] for p in pair}) != 2:
            raise ValueError(f'{station} 顶层须有两个不同高度的点')
        remove.add(max(pair, key=lambda p: p['h'])['id'])
    face['points'] = [p for p in face['points'] if not p['is_bottom'] and p['id'] not in remove]
    face['transfers'] = transfers(face['points'])
    face['omitted'] = [dict(id=s['id'], box=s['box'], reason='简化版不选底层')
                       for s in face['slots'] if s['level'] == 1]
    face['slots'] = [s for s in face['slots'] if s['level'] != 1]
    partial = {p['slot'] for p in face['points'] if p['is_top']}
    for s in face['slots']:
        if s['id'] in partial:
            s['rows'] = 1
    return partial


def simplify(source, out):
    existing = out/'data.json'
    if (source.resolve() == out.resolve()
            or (existing.exists() and not json.loads(existing.read_bytes()).get('simplified'))
            or ((out/'航点坐标.csv').exists() and not existing.exists())):
        raise ValueError('请为简化版指定独立目录，以免覆盖完整数据')
    data = json.loads((source/'data.json').read_bytes())
    if data.get('version') != 3 or data.get('simplified'):
        raise ValueError('输入须为完整 V3 结果')
    camera = Camera()
    checks = dict(gaps=[], misses=[])
    data.update(simplified=True, title=data['title']+' 简化版')
    for face in data['faces']:
        partial = select(face)
        sign = 1 if face['id'].endswith('R') else -1
        with np.load(source/(face['id']+'.npz')) as cloud:
            gaps, misses = evaluate(face, tuple(cloud[k] for k in 'uvz'), sign, camera,
                                    partial_slots=partial)
        checks['gaps'].extend(gaps)
        checks['misses'].extend(misses)
        print(face['id'], len(face['points']), '点，顶格', len(partial), '格')
    out.mkdir(parents=True, exist_ok=True)
    for name, obj in [('data',data), ('checks',checks)]:
        (out/(name+'.json')).write_text(json.dumps(obj, ensure_ascii=False,
            allow_nan=False, separators=(',',':')), encoding='utf8')
    generate(out, data, checks, cloud_dir=source)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--source', type=Path, required=True)
    parser.add_argument('--out', type=Path, required=True)
    args = parser.parse_args()
    for aisle in ('single_aisle','double_aisle'):
        simplify(args.source/aisle, args.out/aisle)
