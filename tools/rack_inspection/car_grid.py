"""从配对车图重建巡检裁片，检查旧裁片以及第二走廊入口的静态车体净空。"""
import argparse
import hashlib
from io import BytesIO
from itertools import product
import json
import math
from pathlib import Path

import numpy as np
from PIL import Image

from tools.orange_task import plan
from map_manager import calib
from map_manager.roof import require_clear
from map_manager.site import BCLEAR, MN_LEVEL
from map_manager.validator import read, digest


# maps/double_aisle 保存测量时的 B-clear 原件。车端发布图另由场地和任务绑定。
SURVEY_PGM_SHA = 'bf1187b64351fa9726db3680fd3eb9de2763fb32b3901a9dd75cc453dbc345b5'
SURVEY_YAML_SHA = 'a1424c8e9856c7f014637dd99f3c6456ba0548ae2cf7a4955d94cefd804de103'


def _cells(pixels, cfg):
    """按配对 map.yaml 的三态占据规则转换，PGM 上方对应车图较大的 Y。"""
    if (cfg['image'] != 'map.pgm' or cfg['origin'][2] != 0 or cfg['negate'] != 0
            or not 0 <= cfg['free_thresh'] < cfg['occupied_thresh'] <= 1
            or pixels.dtype != np.uint8 or pixels.ndim != 2):
        raise ValueError('只支持当前未旋转的灰度车图')
    p = pixels[::-1]
    return np.where(p > (1-cfg['free_thresh'])*255, 0,
                    np.where(p < (1-cfg['occupied_thresh'])*255, 100, -1)).astype('i1')


def gap_pgm(survey):
    """沿中排货架末端封住横穿两廊的缺口，保留测量图 P5 头及其他像素的原始灰度。"""
    if hashlib.sha256(survey).hexdigest() != SURVEY_PGM_SHA:
        raise ValueError('双廊封口仅适用于原始 B-clear 测量车图')
    # 测量图固定为 966 × 762，ROS 从左下角起算，PGM 从左上角起算。
    result = bytearray(survey)
    pixels = np.frombuffer(result, dtype=np.uint8, offset=len(result)-966*762).reshape(762, 966)
    gap = pixels[::-1][731:744, 383:386]
    if not np.all(gap > 205):
        raise ValueError('双廊深端封口范围须为 39 个原始空闲格')
    gap[:] = 0
    return bytes(result)


def _entrance(regions):
    """沿 K 通道中线从第一廊到第二廊。三个区域只用于选点与裁边，不能决定栅格值。"""
    uv = regions['clearance_uv_m']
    angle = regions['display_rotation_deg']
    origin = regions['display_origin_xy_m']
    rot = calib.se2(0, 0, 0, angle)[:2, :2]
    corners = [rot.T @ [u, v] + origin for box in uv.values()
               for u, v in product(box[:2], box[2:])]
    cross = sum(uv['K'][:2]) / 2
    poses = []
    for lane in ('lower', 'upper'):
        center = sum(uv[lane][2:]) / 2
        xy = (rot.T @ [cross, center] + origin).tolist()
        poses.append([*xy, -math.radians(angle)])
    return corners, poses


def _crop(cells, origin, old, corners, pad):
    """扩展到原裁片和指定区域的并集，外加原车体检查包络。域外不补空。"""
    ds = old['resolution']
    start = (np.array(old['origin']) - origin) / ds
    if not np.allclose(start, np.rint(start), rtol=0, atol=1e-8):
        raise ValueError('原裁片与完整车图网格未对齐')
    x, y = np.rint(start).astype(int)
    x1, y1 = x + old['width'], y + old['height']
    if (x < 0 or y < 0 or x1 > cells.shape[1] or y1 > cells.shape[0]
            or not np.array_equal(cells[y:y1, x:x1].ravel(), old['data'])):
        raise ValueError('原裁片与完整车图的占据数据不符')
    bounds = np.array([origin + ds*np.array(pair) for pair in ((x, y), (x1, y1))] + corners)
    lo = np.floor((bounds.min(axis=0) - origin - pad) / ds).astype(int).clip(min=0)
    hi = np.ceil((bounds.max(axis=0) - origin + pad) / ds).astype(int)
    part = cells[lo[1]:hi[1], lo[0]:hi[0]]
    return dict(width=part.shape[1], height=part.shape[0], resolution=ds,
                origin=(origin + lo*ds).tolist(), sha256=hashlib.sha256(part.tobytes()).hexdigest(),
                data=part.ravel().tolist())


def generate(base, site_id):
    site = plan.load_site(site_id, validate_routes=False, allow_unbound=True)
    _, track, _ = plan.resources(site, 'aisle-scan')
    old = track['grid']
    info = read(base/'manifest.json')
    metrics = read(base/'metrics.json')
    if (metrics['map_from_ugv_map'] != site.ugv['map_from_ugv_map']
            or metrics['pcd_sha256'] != site.uav['map_sha256']
            or (site_id == MN_LEVEL and (info['ugv_map_id'] != site.ugv['map_id']
                                         or info['floor_id'] != site.ugv['floor_id']))
            or (site_id == BCLEAR and (metrics['pgm_sha256'] != SURVEY_PGM_SHA
                                       or metrics['yaml_sha256'] != SURVEY_YAML_SHA
                                       or metrics['pbstream_sha256'] != site.ugv['pbstream_sha256']))):
        raise ValueError('车图、机图及场地配对不符')
    refs = {entry['path']: entry['sha256'] for entry in info['files']}
    if (metrics['pgm_sha256'] != refs['ugv/map.pgm']
            or (site_id == BCLEAR and (refs['ugv/map.yaml'] != SURVEY_YAML_SHA
                                       or refs['ugv/map.pbstream'] != site.ugv['pbstream_sha256']))):
        raise ValueError('车图清单与测量原件指纹不符')
    for name in ['map.pgm', 'map.yaml'] + (['regions.json', 'map.pbstream'] if site_id == BCLEAR else []):
        sha = hashlib.sha256((base/'ugv'/name).read_bytes()).hexdigest()
        if sha != refs['ugv/'+name]:
            raise ValueError(name + ' 与车图清单不符')
    cfg = read(base/'ugv/map.yaml')
    ds = old['resolution']  # MN 原图按 ROS float32 保存分辨率，B-clear 按原 YAML 保存。
    if np.float32(ds) != np.float32(cfg['resolution']):
        raise ValueError('车图分辨率不符')
    pgm = base/'ugv/map.pgm'
    pgm_sha = refs['ugv/map.pgm']
    corners, extra = [], []
    if site_id == BCLEAR:
        patched = gap_pgm(pgm.read_bytes())
        pgm_sha = hashlib.sha256(patched).hexdigest()
        if pgm_sha != site.ugv['pgm_sha256']:
            raise ValueError('双廊深端封口版与场地 PGM 指纹不符')
        pgm = BytesIO(patched)
        corners, extra = _entrance(read(base/'ugv/regions.json'))
    with Image.open(pgm) as image:
        cells = _cells(np.asarray(image), cfg)
    original = read(plan.ROOT/'config/monitor'/(site_id+'.yaml'))
    origin = np.array(cfg['origin'][:2])
    cells_sha = hashlib.sha256(cells.tobytes()).hexdigest()
    source = dict(floor_id=site.ugv['floor_id'])
    if site_id == BCLEAR:
        source['source_sha256'] = pgm_sha
    else:
        source.update(map_id=site.ugv['map_id'], source_sha256=cells_sha)
    ref = original['grids'][original['profiles']['aisle-scan']['grid']][0]
    if read(plan.ROOT/ref)['source_sha256'] != source['source_sha256']:
        raise ValueError('完整车图与原巡检策略的源图指纹不符')
    pnc = read(plan.ROOT/'tools/ugv/pnc.yaml')
    radius = pnc['body_radius'] + pnc['obstacle_margin'] + ds/math.sqrt(2)
    grid = _crop(cells, origin, old, corners, radius)
    source['grid'] = grid
    route = [track['points'][0], *extra]
    require_clear(source, [route[0], route[0]], pnc)
    for a, b in zip(route, route[1:]):
        require_clear(source, [a, b], pnc)
    tf = calib.se2(**site.ugv['map_from_ugv_map'])
    audit = dict(profile_grid_digest=digest(source), source_pgm_sha256=pgm_sha,
                 full_cells_sha256=cells_sha, crop={k: v for k, v in grid.items() if k != 'data'},
                 unchanged_overlap_cells=len(old['data']), checked_radius_m=radius,
                 ugv_xy_yaw_rad=route, map_xy_m=[(tf @ [*p[:2], 0, 1])[:2].tolist() for p in route],
                 clear_m=[math.dist(a[:2], b[:2]) for a, b in zip(route, route[1:])],
                 note=('起点及相邻线段已按原车体包络检查。第二走廊从 K 通道对侧独立预检，未编排跨廊任务。'
                       if extra else '起点已按原车体包络检查。'))
    return source, audit


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--maps', type=Path, default=plan.ROOT/'maps')
    parser.add_argument('--out', type=Path, required=True)
    args = parser.parse_args()
    if args.maps.resolve() in (args.out.resolve(), *args.out.resolve().parents):
        parser.error('输出目录不能位于地图目录中')
    args.out.mkdir(parents=True, exist_ok=True)
    audit = {}
    for site_id, name in ((MN_LEVEL, 'single_aisle'), (BCLEAR, 'double_aisle')):
        source, audit[site_id] = generate(args.maps/name, site_id)
        output = args.out/(site_id+'_rack.json')
        output.write_text(json.dumps(source, allow_nan=False, separators=(',', ':'))+'\n',
                          encoding='utf-8')
        print(output.name, audit[site_id]['profile_grid_digest'])
    (args.out/'car_check.json').write_text(json.dumps(audit, ensure_ascii=False, allow_nan=False,
                                                    indent=2)+'\n', encoding='utf-8')


if __name__ == '__main__':
    main()
