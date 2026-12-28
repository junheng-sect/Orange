"""生成本地成果，禁止覆盖地图。python3 -B -m tools.rack_inspection --help"""
import argparse
import hashlib
import json
from pathlib import Path

import numpy as np

from .coverage import evaluate
from .layout import baseline, centres, clearances, inspection_area, fit_depth, transfers
from .optics import ROOT, Camera, Frame, config
from src.localization.uav_mapping.src.uav_mapping.mapio import read_pcd


def json_text(obj, pretty=False):
    def convert(v):
        if isinstance(v, np.ndarray):
            return v.tolist()
        if isinstance(v, np.generic):
            return v.item()
        raise TypeError(type(v))
    return json.dumps(obj, allow_nan=False, ensure_ascii=False, default=convert,
                      indent=2 if pretty else None, separators=(',', ':'))


def read(path):
    return json.loads(path.read_text(encoding='utf8'))


def load(base):
    cfg = config(base/'calibration.yaml')
    folder = base/'uav'/cfg['uav_map_id']
    site_id = 'mnpq_bclear_level' if base.name == 'double_aisle' else 'mn_four_level'
    site = config(ROOT/'config/sites/terminal'/(site_id+'.yaml'))
    metrics = read(base/'metrics.json')
    pcd = folder/'map_world.pcd'
    actual = hashlib.sha256(pcd.read_bytes()).hexdigest()
    if not (actual == cfg['uav_sha256'] == metrics['pcd_sha256'] == site['uav']['map_sha256']
            and cfg['map_from_uav_map'] == site['uav']['map_from_uav_map']
            and cfg['map_from_ugv_map'] == site['ugv']['map_from_ugv_map']):
        raise ValueError('地图和场地指纹或标定不匹配')
    axis = metrics['axis']
    frame = Frame(np.array(axis['offset_m']), axis['uav_rotation_deg'], cfg['map_from_uav_map'])
    return frame, folder, site_id, axis, actual


def faces(args, name, camera, single_frame):
    from .geometry import measure, confirm_beams
    frame, folder, _, axis, sha = load(args.maps/name)
    is_double = name == 'double_aisle'
    reg = read(args.registration) if is_double else None
    u, v, z = frame.unfold(read_pcd(folder/'map_world.pcd')[0])
    fronts = [b for _, b in axis['lines']] if is_double else axis['v_peaks_m']
    limits = (-7.10, 24.30) if is_double else (-2., 29.30)
    result = dict(version=3, title=('双走廊' if is_double else '单走廊')+' · 库位巡检航点 V3',
                  map_id=folder.name, sha256=sha, frame='map', axis=axis,
                  map_from_uav_map=frame.tf, faces=[])
    out = args.out/name
    out.mkdir(parents=True, exist_ok=True)
    all_gaps, all_misses = [], []
    for i, front in enumerate(fronts):
        sign = 1 if i%2 else -1
        face = ('D' if is_double else 'S')+str(1+i//2)+('R' if sign>0 else 'L')
        title = ('第二走廊' if i>=2 else '第一走廊')+' · '+('右排' if sign>0 else '左排')
        print(face, '测量中', flush=True)
        bays = measure(u, v, z, front, sign, *limits)
        if face == 'D1R':
            ref, sf, _, sa, _ = load(args.maps/'single_aisle')
            source = measure(*ref.unfold(read_pcd(sf/'map_world.pcd')[0]),
                             sa['v_peaks_m'][1], 1, -2., 29.30)
            confirm_beams(bays, frame, source, ref, reg)
        slots, excluded = inspection_area(bays, face)
        posts = [b['posts'][1] for b in bays] + [bays[-1]['posts'][0]]
        beams = [p for b in bays for p in b['beams']]
        points = centres(camera, frame, face, sign, bays, slots)
        keep = (u>=limits[0]) & (u<=limits[1]) & (z>=-.1) & (z<=8.2) & (abs(v-front)<.65)
        sample = u[keep], v[keep], z[keep]
        fit_depth(camera, frame, sign, slots, points, sample)
        old = baseline(camera, frame, face, sign, bays, slots, single_frame, reg)
        clearances(points+old, posts, beams)
        if any(min(p['post_gap'], p['beam_gap']) <= 0 for p in points):
            raise ValueError(f'{face} 光轴与梁柱相交')
        print(face, len(bays), '跨', len(slots), '格', len(points), '设计点', flush=True)
        # 允许看清两端、顶层和近地画幅在库位外的边缘，不改变面积分母或坐标。
        boxes = posts + [p['box'] for p in points+old]
        extent = [min(box[0] for box in boxes)-.12, max(box[1] for box in boxes)+.12,
                  min(box[2] for box in boxes)-.10, max(8.2, max(box[3] for box in boxes)+.10)]
        one = dict(id=face, title=title, extent=extent, posts=posts, beams=beams,
                   bays=bays, slots=slots, points=points, old=old, excluded=excluded, transfers=transfers(points))
        gaps, misses = evaluate(one, sample, sign, camera)
        all_gaps += gaps
        all_misses += misses
        print(face, '未入镜回波',len(misses),'/',sum(s['samples'] for s in slots), flush=True)
        np.savez_compressed(out/(face+'.npz'), u=sample[0],v=sample[1],z=sample[2],front=front)
        result['faces'].append(one)
    (out/'data.json').write_text(json_text(result),encoding='utf8')
    (out/'checks.json').write_text(json_text(dict(gaps=all_gaps,misses=all_misses)),encoding='utf8')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--maps', type=Path, default=ROOT/'maps')
    parser.add_argument('--out', type=Path, required=True)
    parser.add_argument('--registration', type=Path, help='单图到双图的离线配准 JSON')
    parser.add_argument('--map', choices=['both','single_aisle','double_aisle'], default='both')
    parser.add_argument('--step', choices=['all','measure','render'],default='all')
    args = parser.parse_args()
    if args.maps.resolve() in (args.out.resolve(), *args.out.resolve().parents):
        parser.error('输出目录不能位于地图目录中')
    names = ('single_aisle','double_aisle') if args.map=='both' else (args.map,)
    for name in names:
        folder = args.out/name
        data_file = folder/'data.json'
        if (data_file.exists() and read(data_file).get('version') != 3
                or (folder/'预检分段.csv').exists()):
            parser.error('此目录包含旧版库位成果，请另选 V3 输出目录')
    if args.step != 'render':
        if 'double_aisle' in names and not args.registration:
            parser.error('请指定单图到双图的配准 JSON')
        camera = Camera()
        single_frame = load(args.maps/'single_aisle')[0]
        for name in names:
            faces(args, name, camera, single_frame)
    if args.step in ('all','render'):
        from .report import generate
        for name in names:
            out = args.out/name
            generate(out, read(out/'data.json'), read(out/'checks.json'))


if __name__ == '__main__':
    main()
