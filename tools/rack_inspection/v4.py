"""双走廊 V4 点位库。用 V3 的实测架面和沿架列位重新计算车机坐标。"""
import argparse
from collections import defaultdict
import hashlib
import json
from pathlib import Path

import numpy as np

from .__main__ import json_text, load, read
from .coverage import area, gridcheck, returns, union
from .layout import clearances, inspection_area, transfers
from .optics import Camera, ROOT, deg180


# 仅为双廊点位设计参数。地图坐标单位 m，02–08 行来自调平、配准后的固定间距表。
LENS_DISTANCE = 1.
CROSS_U = 25.
CROSS_Z = 1.20
COUNTS = {'D1L': (32, 215), 'D1R': (33, 231), 'D2L': (33, 231), 'D2R': (33, 231)}
DEFAULT_SOURCE = ROOT / 'dist/rack-v3/output/double_aisle'
DEFAULT_OUT = ROOT / 'dist/rack-v4/double_aisle'


def heights(face):
    """从同一机图的对照表读原始精度，不把旧版位姿的 XY 带入 V4。"""
    z = {}
    for p in face['old']:
        row = int(p['id'].split('-')[-1])
        if 2 <= row <= 8:
            h = round(p['z'], 9)
            if z.setdefault(row, h) != h:
                raise ValueError(f"{face['id']} 固定间距对照的同一行高度不一致")
    if sorted(z) != list(range(2, 9)):
        raise ValueError('缺少 02–08 行高度')
    return z


def columns(face, frame):
    # V3 的端墙车位已沿 u 向入口移动 0.17 m。只读取车站 u，避免再次移动。
    positions = {}
    for p in face['points']:
        u, _ = frame.uv(p['car_x'], p['car_y'])
        if positions.setdefault(p['station'], u) != u:
            raise ValueError(p['station']+' 同列车站不唯一')
    # u 向入口增加。左排向里，右排向外，每个架面从低行独立起算。
    return sorted(positions.items(), key=lambda s: s[1], reverse=face['id'].endswith('L'))


def design_face(src, frame, camera):
    face_id = src['id']
    sign = 1 if face_id.endswith('R') else -1
    face = {k: src[k] for k in ('id', 'title', 'extent', 'bays', 'posts', 'beams')}
    slots, face['excluded'] = inspection_area(face['bays'], face_id)
    face['omitted'] = [s for s in slots if s['level'] == 1]
    face['slots'] = [s for s in slots if s['level'] > 1]
    for s in face['slots']:
        s['is_top'] = s['level'] == len(face['bays'][s['bay']-1]['beams']) + 1

    z = heights(src)
    stations = columns(src, frame)
    points = []
    for index, (station, car_u) in enumerate(stations):
        bay_id = int(station.split('-')[1][1:])
        bay = face['bays'][bay_id-1]
        distance = LENS_DISTANCE + camera.lever[0]
        car_v = bay['v'] - sign*distance
        aim = car_u - sign*camera.lever[1]
        if not bay['posts'][0][1] < aim < bay['posts'][1][0]:
            raise ValueError(station+' 的光轴超出本跨立柱内缘')
        first = 5 if face_id == 'D1L' and bay_id == 10 else 2
        order = range(8, first-1, -1) if index % 2 else range(first, 9)
        for row in order:
            h = z[row] + camera.lever[2]
            pose = camera.pose(frame, sign, aim, h, bay['v'], LENS_DISTANCE, car_v)
            pose.update(z=z[row], car_yaw_deg=deg180(pose['yaw_deg']-90))
            hit = next((s for s in face['slots'] if s['bay'] == bay_id
                        and s['box'][2] < h < s['box'][3]), None)
            # 光轴可能落梁或指向统计范围外。固定行不改高，画幅仍参与整跨覆盖计算。
            points.append(dict(**pose, id=f'{station}-{row:02}', order=len(points)+1,
                               station=station, bay=bay_id, row=row, slot=hit['id'] if hit else '',
                               car_u=car_u, car_v=car_v, car_distance=distance, front_v=bay['v'],
                               ground=bay['floor'], agl=z[row]-bay['floor'], status='design',
                               is_bottom=False, is_top=bool(hit and hit['is_top'])))
    if (len(stations), len(points)) != COUNTS[face_id]:
        raise ValueError(face_id+' 实测列数或选点与设计不符')
    clearances(points, face['posts'], face['beams'])
    for p in points:
        p['axis_hit'] = ('横梁' if p['beam_gap'] == 0 else '立柱' if p['post_gap'] == 0
                         else '净开口' if p['slot'] else '底层范围')
    face.update(points=points, transfers=transfers(points))
    return face


def transition(faces, frame):
    """出口的两处参考点。保持原 K 横通道的深度，v 跟随两侧车道。"""
    result = []
    for name, face_id in [('K-A', 'D1R'), ('K-B', 'D2L')]:
        face = next(f for f in faces if f['id'] == face_id)
        p = max(face['points'], key=lambda item: item['car_u'])
        x, y = frame.xy(CROSS_U, p['car_v'])
        result.append(dict(id=name, u=CROSS_U, v=p['car_v'], x=x, y=y, z=CROSS_Z,
                           car_x=x, car_y=y, station=p['station'], car_yaw_deg=p['car_yaw_deg'],
                           yaw_deg=p['yaw_deg']))
    return result


def coverage(face, cloud, camera):
    """同跨各固定行画幅可共同覆盖一格。未覆盖区域保留明细，不触发退距补拍。"""
    sign = 1 if face['id'].endswith('R') else -1
    by_bay = defaultdict(list)
    for p in face['points']:
        by_bay[p['bay']].append(p)
    u, v, z = (cloud[k] for k in 'uvz')
    face['gaps'] = {'all': []}
    gaps, misses = [], []
    for s in face['slots']:
        points = by_bay[s['bay']]
        box = s['box']
        covered, overlap, holes = union(box, [p['box'] for p in points])
        n, missed = gridcheck(s, camera, sign, points, holes)
        if bool(holes) != bool(missed):
            raise ValueError(s['id']+' 的面积和网格覆盖检查不一致')
        face['gaps']['all'].extend(holes)
        gaps.extend(dict(slot=s['id'], u_min=a, u_max=b, z_min=c, z_max=d, area=(b-a)*(d-c))
                    for a, b, c, d in holes)
        # 与 V3 的前排回波深度区间相同，独立统计真实深度和梁柱遮挡。
        a, b, c, d = box
        off = sign*(v-s['v'])
        use = (u>a) & (u<b) & (z>c) & (z<d) & (off>=-.285) & (off<=.34)
        sample = u[use], v[use], z[use]
        hit, projected = returns(sample, s, camera, sign, points)
        su, sv, sz = sample
        for i in np.flatnonzero(~hit):
            misses.append(dict(slot=s['id'], u=su[i], v=sv[i], z=sz[i],
                               reason='梁柱遮挡候选' if projected[i] else '实际深度超画幅'))
        s.update(area=area(box), coverage=100.*covered/area(box) if holes else 100.,
                 coverage_missing_m2=sum(map(area, holes)), overlap_m2=overlap, grid_n=n,
                 grid_missing=missed, samples=len(hit), seen=int(hit.sum()),
                 blocked=int((projected & ~hit).sum()), outside=int((~projected).sum()))
    face['misses'] = [[m['u'], m['z']] for m in misses]
    return gaps, misses


def totals(faces):
    points = [p for f in faces for p in f['points']]
    slots = [s for f in faces for s in f['slots']]

    def stats(group):
        total = sum(s['area'] for s in group)
        missing = sum(s['coverage_missing_m2'] for s in group)
        return dict(slots=len(group), area_m2=total, missing_m2=missing,
                    full=sum(s['coverage_missing_m2'] == 0 for s in group),
                    empty=sum(s['coverage'] == 0 for s in group),
                    percent=100*(1-missing/total))

    return dict(points=len(points), stations=len({p['station'] for p in points}),
                axis_hits=sum(p['axis_hit'] in ('立柱', '横梁') for p in points),
                all=stats(slots), middle=stats([s for s in slots if not s['is_top']]),
                top=stats([s for s in slots if s['is_top']]),
                **{k: sum(s[k] for s in slots) for k in
                   ('samples', 'seen', 'blocked', 'outside', 'grid_n', 'grid_missing')})


def design(source, maps):
    raw = (source/'data.json').read_bytes()
    src = json.loads(raw)
    frame, folder, _, axis, sha = load(maps/'double_aisle')
    if (src.get('version') != 3 or src.get('simplified') or src['map_id'] != folder.name
            or src['sha256'] != sha or src['axis'] != axis or src['map_from_uav_map'] != frame.tf
            or [f['id'] for f in src['faces']] != list(COUNTS)):
        raise ValueError('需要与当前双廊机图、标定和实测轴匹配的完整 V3 数据及点云切片')
    camera = Camera()
    data = dict(version=4, title='双走廊 · 车顶固定七层 V4', frame='map', map_id=folder.name,
                sha256=sha, axis=axis, map_from_uav_map=frame.tf, lever=camera.lever,
                source_sha256=hashlib.sha256(raw).hexdigest(), faces=[])
    checks = dict(gaps=[], misses=[])
    for original in src['faces']:
        face = design_face(original, frame, camera)
        with np.load(source/(face['id']+'.npz')) as cloud:
            holes, misses = coverage(face, cloud, camera)
        checks['gaps'].extend(holes)
        checks['misses'].extend(misses)
        face['summary'] = totals([face])
        data['faces'].append(face)
        print(face['id'], face['summary']['points'], '点，光轴落梁柱', face['summary']['axis_hits'])
    data.update(transit=transition(data['faces'], frame), summary=totals(data['faces']))
    return data, checks


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--source', type=Path, default=DEFAULT_SOURCE, help='完整 V3 的 double_aisle 目录')
    parser.add_argument('--maps', type=Path, default=ROOT/'maps')
    parser.add_argument('--out', type=Path, default=DEFAULT_OUT)
    parser.add_argument('--step', choices=['all', 'design', 'render'], default='all')
    args = parser.parse_args()
    out = args.out.resolve()
    if any(p.resolve() in (out, *out.parents) for p in [args.maps, args.source]):
        parser.error('V4 成果须独立于输入目录和地图')
    if out.exists() and any(out.iterdir()) and (
            not (out/'data.json').is_file() or read(out/'data.json').get('version') != 4):
        parser.error('请使用空目录或已有的 V4 成果目录')
    if args.step != 'render':
        data, checks = design(args.source, args.maps)
        out.mkdir(parents=True, exist_ok=True)
        for key, obj in [('data', data), ('checks', checks), ('summary', data['summary'])]:
            (out/(key+'.json')).write_text(json_text(obj, pretty=key=='summary'), encoding='utf8')
    if args.step != 'design':
        from .report_v4 import render
        render(out, args.source)


if __name__ == '__main__':
    main()
