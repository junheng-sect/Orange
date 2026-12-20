"""从两次独立建图原包生成 MN 四站通道先验。离线调用，不连接 ROS 主站。"""
import argparse
import hashlib
import json
from pathlib import Path
import shutil
import tempfile
from xml.etree import ElementTree

import numpy as np
import yaml

from map_manager.four_stations import load_four
from map_manager.site import load_site
from orange_gates import LIMITS
from uav_mapping import assemble, mapio, prior_grid
from .missions.four_route import FourCorridor


def nominal_mask(corridor):
    """范围和预检共用同一组切片，固定名义车位、零偏置，不向外扩。"""
    mask = np.zeros(corridor.cells.shape, dtype=bool)
    points = corridor.track['points'][1:]
    for i, station in enumerate(corridor.track['stations']):
        heights = [t['xyz'][2] for t in station['targets']]
        legs = [([points[i], points[i]], min(heights), max(heights))]
        if i+1 < len(points):
            legs.append((points[i:i+2], heights[-1], None))
        for path, goal, top in legs:
            for region, _, _ in corridor.volume_slices(path, goal, (0., 0., 0.), None, top=top):
                mask[region] = True
    return mask


def replay(folder, carve):
    """逐点去畸变，按原始采集顺序关联建图去人结果；不使用人工删点标签。"""
    meta = json.loads((folder/'meta.json').read_text())
    traj, gravity = assemble.read_state(folder/'voxelslam_state.txt')
    rot = mapio.R_from_gravity(gravity)
    params = assemble.load_params(folder/'voxelslam.yaml')
    rays = np.empty((meta['points_raw'], 7), dtype=float)
    frames = total = 0
    for p, _, t in assemble.iter_scan_points(str(folder/'raw.bag'), traj, params):
        block = rays[total:total+len(t)]
        block[:, :3] = assemble.to_world(np.broadcast_to(params['T'], p.shape), t, traj, rot)
        block[:, 3:6] = assemble.to_world(p @ params['R'].T+params['T'], t, traj, rot)
        block[:, 6] = t-traj[0, 0]
        total += len(t)
        frames += 1
    if frames != meta['lidar_msgs_used'] or total != len(rays) or not np.isfinite(rays).all():
        raise ValueError('原包重放与建图记录不一致：'+folder.name)
    print(f'{folder.name}：重放 {frames} 帧，{total} 条射线', flush=True)
    removed = np.zeros(total, dtype=bool)
    if carve:
        p, t = rays[:, 3:6].astype('f4'), rays[:, 6].astype('f4')
        tw = traj[:, 1:4] @ rot.T
        keep, path_stats = assemble.carve(p, t, tw)
        other, still_stats = assemble.carve_still(p[keep], t[keep], traj[:, 0]-traj[0, 0], tw)
        removed = ~keep
        removed[keep] = ~other
        native, _ = mapio.voxel_down(p[~removed], t[~removed], meta['voxel_m'])
        if (path_stats != meta['carve'] or still_stats != meta['carve_still']
                or not np.array_equal(native, mapio.read_pcd(folder/'map_world.pcd')[0])):
            raise ValueError('无法逐点复现原包去人结果，停止融合')
    return rays, removed, params['blind']


def hit_counts(grid, rays, removed):
    hits = np.zeros(grid.cells.shape, np.int32)
    retained = np.zeros_like(hits, dtype=bool)
    for start in range(0, len(rays), 100000):
        ends = rays[start:start+100000, 3:6]
        k = np.floor((ends-grid.origin)/grid.ds).astype(int)
        valid = ((k >= 0) & (k < grid.cells.shape)).all(axis=1)
        np.add.at(hits, tuple(k[valid].T), 1)
        retained[tuple(k[valid & ~removed[start:start+len(k)]].T)] = True
    return hits, retained


def ray_range():
    launch = ElementTree.parse(Path(__file__).with_name('uav.launch'))
    params = launch.find("./node[@name='uav_ego']/rosparam")
    return yaml.safe_load(params.text)['grid_map']['max_ray_length']


def pass_counts(rays, lower, size, blind, window_s):
    """射线与体素逐轴求交。去重按相对首帧的采集时间；掠过边界不计。"""
    margin = LIMITS['prior_fusion']['return_margin_m']
    reach = ray_range()
    groups = [set() for _ in lower]
    if not groups:
        return np.zeros(0, dtype=int)
    for start in range(0, len(rays), 100000):
        block = rays[start:start+100000]
        origin = block[:, :3].T
        vec = (block[:, 3:6]-block[:, :3]).T
        distance = np.linalg.norm(vec, axis=0)
        # 与 prior_grid_raycast 的有效测距范围一致；额外要求回波在出格后仍有余量。
        inverse = np.divide(distance, vec, out=np.zeros_like(vec), where=vec != 0)

        def intersections(o, inv, lo, hi):
            a = (lo[:, None]-o)*inv
            b = (hi[:, None]-o)*inv
            parallel = inv == 0
            near, far = np.minimum(a, b), np.maximum(a, b)
            near[parallel] = -np.inf
            far[parallel] = np.where(((o > lo[:, None]) & (o < hi[:, None]))[parallel], np.inf, -np.inf)
            return np.maximum(near.max(0), blind), far.min(0)

        entry, exit_ = intersections(origin, inverse, lower.min(0), lower.max(0)+size)
        use = (entry < exit_) & (entry < np.minimum(reach, distance-margin))
        if not use.any():
            continue
        o, inv, end = origin[:, use], inverse[:, use], distance[use]
        bucket = np.floor(block[use, 6]/window_s).astype(int)
        for lo, seen in zip(lower, groups):
            enter, leave = intersections(o, inv, lo, lo+size)
            ok = (leave > enter) & (leave <= reach) & (leave+margin <= end)
            seen.update(bucket[ok].tolist())
    return np.array([len(g) for g in groups])


def combine(base, reference, scope, indices, ref_hits, hits, kept, seconds, windows):
    limits = LIMITS['prior_fusion']
    k = tuple(indices.T)
    ok = (scope[k] & (base[k] == 0) & (reference[k] == 1) & (ref_hits == 0)
          & (hits > 0) & ~kept & (seconds >= limits['min_reference_seconds'])
          & (windows >= limits['min_pass_windows']))
    result = base.copy()
    selected = tuple(indices[ok].T)
    result[selected] = reference[selected]
    return result, np.column_stack((indices, hits, seconds, windows))[ok]


def fuse(current, reference, transform, afternoon, morning):
    if (current.ds != reference.ds or not np.array_equal(current.origin, reference.origin)
            or current.cells.shape != reference.cells.shape):
        raise ValueError('两份先验的坐标网格不一致')
    scope = nominal_mask(current)
    rays, removed, blind = afternoon
    for part in (rays[:, :3], rays[:, 3:6]):
        part[:] = part @ transform[:3, :3].T + transform[:3, 3]
    hits, kept = hit_counts(current, rays, removed)
    old_hits, _ = hit_counts(reference, *morning[:2])
    ids = np.argwhere(scope & (current.cells == 0) & (reference.cells == 1)
                      & (old_hits == 0) & (hits > 0) & ~kept)
    lower = current.origin+ids*current.ds
    windows = pass_counts(rays, lower, current.ds, blind, LIMITS['prior_fusion']['window_s'])
    seconds = pass_counts(morning[0], lower, current.ds, morning[2], 1.)
    k = tuple(ids.T)
    result, audit = combine(current.cells, reference.cells, scope, ids, old_hits[k], hits[k],
                            kept[k], seconds, windows)
    if not len(audit) or np.any(result[~scope] != current.cells[~scope]):
        raise ValueError('无有效补测证据或变化超出名义通道')
    return result, audit


def source(folder, native):
    prior = folder/'prior_grid.bin'
    prior_grid.verify(folder, prior)
    with prior.open('rb') as stream:
        fields = stream.readline().decode('ascii').split()
    paths = [native/'raw.bag', native/'voxelslam_state.txt', native/'voxelslam.yaml', folder/'meta.json']
    if fields[11:] != [prior_grid.sha256(p) for p in paths]:
        raise ValueError('单包先验源指纹不符：'+folder.name)
    return fields, prior_grid.sha256(prior)


def build(clean, destination):
    site = load_site('mn_four')
    _, track, _ = load_four(site)
    meta = json.loads((clean/'meta.json').read_text())
    old, new = [clean.parent/name for name in meta['sources']]
    old_fields, old_hash = source(old, old)
    fields, clean_hash = source(clean, new)
    matrix = np.asarray(meta['old_from_new'], float)
    world = meta['world_from_voxelslam']
    native = json.loads((new/'meta.json').read_text())['world_from_voxelslam']
    if (old.resolve() == new.resolve() or meta['frame'] != old.name or fields[11] == old_fields[11]
            or fields[9] != site.uav['map_sha256'] or meta['source_sha256'] != [old_fields[9], prior_grid.sha256(new/'map_world.pcd')]
            or meta['bag_sha256'] != [old_fields[11], fields[11]]
            or not np.allclose(matrix[:3, :3] @ mapio.quat_R(*native['q_xyzw']), mapio.quat_R(*world['q_xyzw']), atol=1e-12, rtol=0)
            or not np.array_equal(matrix[:3, 3], world['t'])):
        raise ValueError('两次采集身份、配准或场地点云不一致')
    if destination.exists():
        raise FileExistsError('请指定不存在的独立输出目录')
    current = FourCorridor(site, track, clean/'prior_grid.bin')
    reference = FourCorridor(site, track, old/'prior_grid.bin')
    grid, audit = fuse(current, reference, matrix, replay(new, True), replay(old, False))
    record = dict(algo='four_station_fusion', frame=meta['frame'], floor=meta['floor'],
                  points_world=meta['points_world'], voxel_m=current.ds, map_sha256=fields[9],
                  sources=meta['sources'], old_from_new=meta['old_from_new'],
                  source_priors={old.name:old_hash, clean.name:clean_hash}, reference_header=old_fields,
                  fusion=dict(LIMITS['prior_fusion']), ray_range_m=ray_range(), stations=track['stations'],
                  columns=['ix','iy','iz','removed_returns','reference_seconds','pass_windows'],
                  evidence=audit.tolist())
    with tempfile.TemporaryDirectory(dir=str(destination.parent)) as work:
        target = Path(work)/'map'
        target.mkdir()
        shutil.copyfile(clean/'map_world.pcd', target/'map_world.pcd')
        (target/'meta.json').write_text(json.dumps(record, sort_keys=True, ensure_ascii=False)+'\n')
        # 保留当前包、位姿和参数的真实指纹；元数据绑定另一包及每格证据。
        fields[10] = hashlib.sha256(grid).hexdigest()
        fields[-1] = prior_grid.sha256(target/'meta.json')
        prior = target/'prior_grid.bin'
        prior.write_bytes((' '.join(fields)+'\n').encode('ascii') + grid.tobytes())
        prior_grid.verify(target)
        FourCorridor(site, track, prior).check(track['points'][0])
        print(f'双包穿透观测核实 {len(audit)} 格，四站名义预检通过，先验 {prior_grid.sha256(prior)}')
        target.rename(destination)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('clean', type=Path, help='已配准到参考系的清理图及单包先验目录')
    parser.add_argument('destination', type=Path, help='新地图目录，禁止覆盖现役图')
    args = parser.parse_args()
    build(args.clean.resolve(), args.destination.resolve())
