"""Generate and validate the versioned EGO occupancy prior for a Voxel-SLAM map."""

import argparse
import hashlib
import json
import math
import os
from pathlib import Path
import re
import subprocess
import sys
import tempfile
from typing import NamedTuple

import numpy as np

from uav_mapping import assemble, mapio


MAGIC = 'EGO_PRIOR_1'
FRAME = 'uav_map'
RESOLUTION = 0.05
DEFAULT_BOUNDS = (-8, -8, -2, 8, 8, 5)
AUTO_PAD = (3.0, 3.0, 1.2, 3.8)  # auto_bounds: xy 外扩、下方余量、上方余量（m）
MAX_CELLS = 25_000_000
MAX_HEADER = 1024
EXTRA_CARVE = 'carve_extra.npy'


def auto_bounds(traj, rotation, translation, pad_xy=AUTO_PAD[0], pad_z_below=AUTO_PAD[2], pad_z_above=AUTO_PAD[3]):
    """按世界系轨迹包围盒外扩安全余量并对齐到 5 cm 网格，供长走廊与大场地使用。"""
    tw = traj[:, 1:4] @ rotation.T + translation
    t_min, t_max = tw.min(axis=0), tw.max(axis=0)
    last_shape = None
    for scale in (1.0, 0.8, 0.65):
        px = max(2.0, pad_xy * scale)
        zb = max(1.0, pad_z_below * scale)
        za = max(3.0, pad_z_above * scale)
        lo = np.floor((t_min - [px, px, zb]) / RESOLUTION) * RESOLUTION
        hi = np.ceil((t_max + [px, px, za]) / RESOLUTION) * RESOLUTION
        shape = tuple(int(round(v)) for v in (hi - lo) / RESOLUTION)
        last_shape = shape
        try:
            geometry(lo, shape)
            return tuple(round(float(v), 6) for v in (*lo, *hi))
        except ValueError:
            continue
    raise ValueError(f'自动边界超出先验上限（shape={last_shape}），请用 --bounds 指定子区域')


def _raycast_command(origin, shape, blind, raycast_bin=None):
    exe = raycast_bin or os.environ.get('ORANGE_PRIOR_RAYCAST_BIN')
    args = [str(x) for x in (*origin, *shape, blind)]
    return [str(exe), *args] if exe else ['rosrun', 'uav_mapping', 'prior_grid_raycast', *args]


def sha256(path):
    digest = hashlib.sha256()
    with path.open('rb') as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b''):
            digest.update(block)
    return digest.hexdigest()


def extra_carve_indices(folder, meta):
    """补充去人的行号对应 iter_scan_points 的原始顺序，早于动态过滤、降采样和调平。"""
    info = meta['carve_extra']
    path = folder / EXTRA_CARVE
    if not isinstance(info, dict) or sha256(path) != info.get('indices_sha256'):
        raise ValueError('补充去人射线索引指纹不符')
    rows = np.load(path, allow_pickle=False)
    if (not isinstance(rows, np.ndarray) or rows.ndim != 1 or rows.dtype != np.dtype('<i8') or not rows.size
            or rows.size != info.get('points_dropped') or rows[0] < 0
            or rows[-1] >= meta['points_raw'] or np.any(rows[1:] <= rows[:-1])):
        raise ValueError('补充去人射线索引须递增、唯一且在原始点范围内')
    return rows


def _apply_extra_carve(folder, meta, bag_path, keep):
    """仅在复现同包、同顺序的基础过滤后，合并人工复核的动态射线。"""
    rows = extra_carve_indices(folder, meta)
    info = meta['carve_extra']
    if (keep is None or len(keep) != meta['points_raw']
            or sha256(bag_path) != info.get('bag_sha256')
            or hashlib.sha256(keep.tobytes()).hexdigest() != info.get('base_keep_sha256')
            or not keep[rows].all()):
        raise ValueError('补充去人记录与原始包或基础过滤结果不一致')
    keep[rows] = False


def geometry(origin, shape):
    if (not all(math.isfinite(x) and abs(x) <= 10000 for x in origin)
            or not all(1 <= n <= 1000 for n in shape) or math.prod(shape) > MAX_CELLS):
        raise ValueError('先验栅格尺寸或原点非法')


def file_stamp(folder):
    stats = [(folder / name).stat() for name in ('map_world.pcd', 'prior_grid.bin')]
    return ':'.join(str(value) for st in stats for value in (st.st_mtime_ns, st.st_size))


class VerifiedGrid(NamedTuple):
    path: Path
    resolution: float
    origin: np.ndarray
    cells: np.ndarray


def read_verified(path, expected_map, expected_file=None):
    """同一份字节同时核对整文件指纹、头部和负载，直接返回只读体素视图。"""
    with path.open('rb') as stream:
        header = stream.readline(MAX_HEADER + 1)
        if len(header) > MAX_HEADER or not header.endswith(b'\n'):
            raise ValueError('先验栅格文件头损坏')
        fields = header.decode('ascii').split()
        if len(fields) != 15 or fields[:2] != [MAGIC, FRAME] or float(fields[2]) != RESOLUTION:
            raise ValueError('先验栅格版本、坐标系或分辨率不符')
        origin, shape = list(map(float, fields[3:6])), list(map(int, fields[6:9]))
        geometry(origin, shape)
        if not all(re.fullmatch('[0-9a-f]{64}', field) for field in fields[9:]):
            raise ValueError('先验栅格缺少源文件校验值')
        map_sha, payload_sha = fields[9:11]
        payload = stream.read(math.prod(shape) + 1)
        if (len(payload) != math.prod(shape) or hashlib.sha256(payload).hexdigest() != payload_sha
                or np.frombuffer(payload, dtype=np.uint8).max() > 2):
            raise ValueError('先验栅格内容校验失败')
    if expected_file is not None:
        file_hash = hashlib.sha256(header)
        file_hash.update(payload)
        if file_hash.hexdigest() != expected_file:
            raise ValueError('场地先验栅格指纹不一致，禁止使用其他版本')
    if expected_map != map_sha:
        raise ValueError('先验栅格与当前 map_world.pcd 的 SHA-256 不符')
    return VerifiedGrid(path, RESOLUTION, np.asarray(origin), np.frombuffer(payload, np.uint8).reshape(shape))


def verify(folder, path=None):
    path = folder / 'prior_grid.bin' if path is None else path
    map_sha = sha256(folder / 'map_world.pcd')
    read_verified(path, map_sha)
    return map_sha


def _ray_frame(meta, rotation, translation):
    """调平图沿用原图的动态点筛选坐标，筛选完成后才把整条射线转到新图。"""
    if 'leveling' not in meta:
        return rotation, translation, None
    level = meta['leveling']
    source = level['source_world']
    r = mapio.quat_R(*source['q_xyzw'])
    t = np.asarray(source['t'], dtype=float)
    q = np.asarray(level['rotation'], dtype=float)
    if (q.shape != (3, 3) or t.shape != (3,) or not np.allclose(q.T @ q, np.eye(3))
            or not np.isclose(np.linalg.det(q), 1.) or not np.allclose(q @ r, rotation)
            or not np.allclose(q @ t, translation)):
        raise ValueError('调平变换与原图轨迹不一致')
    return r, t, q


def _voxel_keys(points, width):
    # 与 assemble.carve 和 mapio.voxel_down 一样，按原世界系 float32 的坐标取 floor。
    indices = np.ascontiguousarray(np.floor(points / width), dtype=np.int64)
    return indices.view(np.dtype((np.void, indices.shape[1] * indices.itemsize))).ravel()


def _ray_batches(folder, meta, bag_path, traj, params, rotation, translation,
                 level, carve_r, phase, dense, excluded):
    rot = not np.array_equal(params['R'], np.eye(3))
    origins_list, ends_list, times_list = [], [], []
    count = 0
    for xyz, _, times in assemble.iter_scan_points(str(bag_path), traj, params, phase=phase):
        offsets = np.broadcast_to(params['T'], xyz.shape)
        imu_points = (xyz @ params['R'].T if rot else xyz) + offsets
        origins_list.append(assemble.to_world(offsets, times, traj, rotation) + translation)
        ends_list.append(assemble.to_world(imu_points, times, traj, rotation) + translation)
        times_list.append(times - traj[0, 0])
        count += 1
    if phase == 0 and count != meta['lidar_msgs_used']:
        raise ValueError('重放帧数与建图记录不符 (%s 帧)' % count)

    tw = traj[:, 1:4] @ rotation.T + translation
    tt = traj[:, 0] - traj[0, 0]
    if carve_r > 0 and ends_list:
        all_ends = np.concatenate(ends_list).astype(np.float32)
        all_times = np.concatenate(times_list).astype(np.float32)
        keep_all, *stats = assemble.filter_dynamic(all_ends, all_times, tt, tw,
                                                   carve_r=carve_r, blind=params['blind'])
        names = ('carve', 'carve_still', 'carve_transient')
        if phase == 0 and level is not None and any(info != meta.get(key) for info, key in zip(stats, names)):
            raise ValueError('调平图重放未复现原始动态点剔除记录')
    else:
        keep_all = None

    if phase == 0:
        if dense and keep_all is not None:
            width = assemble.CARVE_CELL
            excluded.append((width, np.unique(_voxel_keys(all_ends[~keep_all], width))))
        if 'carve_extra' in meta:
            _apply_extra_carve(folder, meta, bag_path, keep_all)
            if dense:
                # 补充去人的原始行号只属于相位 0。复原调平前的整格，其他相位不能复用行号。
                voxel = meta['voxel_m']
                removed = all_ends[extra_carve_indices(folder, meta)]
                keys = np.unique(_voxel_keys(removed, voxel))
                if len(keys) != meta['carve_extra']['pcd_count']:
                    raise ValueError('补充去人体素与建图记录不符')
                excluded.append((voxel, keys))
    elif keep_all is not None:
        # 额外相位也独立执行原动态过滤，并排除原建图已剔除的回波格。
        for width, keys in excluded:
            keep_all[np.isin(_voxel_keys(all_ends, width), keys)] = False
    if dense:
        total = sum(map(len, ends_list))
        used = total if keep_all is None else np.count_nonzero(keep_all)
        print(f'抽样相位 {phase}：{count} 帧，{total} 条射线，剔除后保留 {used} 条', flush=True)
    cursor = 0
    for orig, end, rel_t in zip(origins_list, ends_list, times_list):
        n = len(end)
        if level is not None:
            orig, end = orig @ level.T, end @ level.T
        rays = np.empty((n, 8), dtype=np.float64)
        rays[:, :3] = orig
        rays[:, 3:6] = end
        # 保留同一条时间轴。不同相位同一秒的穿越不能算作多秒证据。
        rays[:, 6] = np.floor(rel_t)
        rays[:, 7] = 0.0 if keep_all is None else ~keep_all[cursor:cursor + n]
        cursor += n
        yield rays


def build(folder, bag_override, bounds, *, raycast_bin=None, high_prior=None, dense_rays=False):
    if dense_rays and high_prior is None:
        raise ValueError('全量射线仅用于独立离线先验')
    meta_path = folder / 'meta.json'
    pcd_path = folder / 'map_world.pcd'
    config_path = folder / 'voxelslam.yaml'
    meta = json.loads(meta_path.read_text())
    if meta.get('algo') != 'voxelslam':
        raise ValueError('需要 Voxel-SLAM 原始建图包和位姿')
    if (folder / EXTRA_CARVE).exists() != ('carve_extra' in meta):
        raise ValueError('补充去人索引与地图元数据未配套')
    state_path = folder / meta['voxelslam']['state']
    bag_path = bag_override or Path(meta['source_bag'])
    world = meta['world_from_voxelslam']
    rotation = mapio.quat_R(*world['q_xyzw'])
    translation = np.asarray(world['t'], dtype=float)
    traj, _ = assemble.read_state(state_path)
    if (not np.isfinite(rotation).all() or translation.shape != (3,)
            or not np.isfinite(translation).all() or len(traj) < 2
            or not np.isfinite(traj).all() or not np.all(np.diff(traj[:, 0]) > 0)):
        raise ValueError('建图位姿或地图变换非法')
    params = assemble.load_params(config_path)
    out = folder / 'prior_grid.bin'
    if high_prior is not None:
        from orange_gates import LIMITS
        reach = LIMITS['prior_fusion']['high_ray_range_m']
        if not math.isfinite(reach) or reach <= params['blind']:
            raise ValueError('高处先验射线范围必须大于雷达盲区')
        if not re.fullmatch(r'[a-zA-Z0-9_-]+\.bin', high_prior) or high_prior == out.name:
            raise ValueError('高处先验须写入独立文件')
        out = folder / high_prior
    if params['every'] < 1 or not np.isfinite(params['R']).all() or not np.isfinite(params['T']).all():
        raise ValueError('建图雷达参数非法')

    if bounds is None:
        bounds = auto_bounds(traj, rotation, translation)
    limits = np.asarray(bounds).reshape(2, 3) / RESOLUTION
    if not np.isfinite(limits).all() or not np.allclose(limits, np.rint(limits), atol=1e-7, rtol=0):
        raise ValueError('先验边界必须对齐到 5 cm 网格')
    origin = np.rint(limits[0]) * RESOLUTION
    shape = tuple(int(n) for n in np.rint(limits[1] - limits[0]))
    geometry(origin, shape)

    rotation, translation, level = _ray_frame(meta, rotation, translation)
    if level is not None:
        sources = meta['leveling']['source_sha256']
        if (sha256(pcd_path) != meta['map_sha256'] or sha256(state_path) != sources[state_path.name]
                or sha256(config_path) != sources[config_path.name]):
            raise ValueError('调平图、源位姿或建图配置指纹不一致')
    carve_r = float((meta.get('carve') or {}).get('radius_m', 0.0))
    if not math.isfinite(carve_r) or carve_r < 0:
        raise ValueError('建图去人半径无效')
    # 全量模式会多次读取同一录包，检查来源在重放期间未发生变化。
    source_digest = sha256(bag_path) if dense_rays else None
    with tempfile.TemporaryFile() as ray_result:
        cmd = _raycast_command(origin, shape, params['blind'], raycast_bin=raycast_bin)
        if high_prior is not None:
            cmd.append(str(reach))
        with subprocess.Popen(cmd, stdin=subprocess.PIPE, stdout=ray_result) as worker:
            try:
                excluded = []
                for phase in range(params['every'] if dense_rays else 1):
                    batches = _ray_batches(folder, meta, bag_path, traj, params, rotation, translation,
                                           level, carve_r, phase, dense_rays, excluded)
                    for rays in batches:
                        worker.stdin.write(rays.tobytes())
            except BaseException:
                worker.kill()
                raise
            finally:
                worker.stdin.close()
            if worker.wait() != 0:
                raise ValueError('离线射线遍历失败')
        ray_result.seek(0)
        cells = np.frombuffer(ray_result.read(), dtype=np.uint8).copy()
    if cells.size != math.prod(shape):
        raise ValueError('栅格大小与期望不符 (%s)' % cells.size)

    points, _ = mapio.read_pcd(pcd_path)
    points = points[np.isfinite(points).all(axis=1)]
    indices = np.floor((points - origin) / RESOLUTION).astype(np.int64)
    indices = indices[((indices >= 0) & (indices < shape)).all(axis=1)]
    cells.reshape(shape)[tuple(indices.T)] = 2
    if not (cells == 1).any() or not (cells == 2).any():
        raise ValueError('地图范围内缺少有效空闲或占用证据')

    hashes = [sha256(path) for path in (pcd_path, bag_path, state_path, config_path, meta_path)]
    if dense_rays and hashes[1] != source_digest:
        raise ValueError('全量重放期间建图包发生变化，拒绝写入先验')
    hashes.insert(1, hashlib.sha256(cells).hexdigest())
    header = ' '.join(map(str, (MAGIC, FRAME, RESOLUTION, *origin, *shape, *hashes))) + '\n'
    fd, tmp = tempfile.mkstemp(prefix='.prior_grid-', dir=str(folder))
    try:
        with os.fdopen(fd, 'wb') as stream:
            stream.write(header.encode('ascii'))
            stream.write(cells)
            stream.flush()
            os.fsync(stream.fileno())
        os.replace(tmp, out)
    finally:
        if os.path.exists(tmp):
            os.unlink(tmp)
    totals = np.bincount(cells, minlength=3)
    print('%s 帧，未知 %s，空闲 %s，占用 %s。%s' % (meta['lidar_msgs_used'], *totals, out), flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('map_dir', type=Path)
    parser.add_argument('--bag', type=Path, help='原始包移到别处时指定路径')
    parser.add_argument('--bounds', nargs=6, type=float, default=None,
                        metavar=('XMIN', 'YMIN', 'ZMIN', 'XMAX', 'YMAX', 'ZMAX'))
    parser.add_argument('--auto-bounds', action='store_true', help='按轨迹包围盒自动外扩并对齐 5 cm 网格')
    parser.add_argument('--verify', action='store_true', help='检查先验文件和当前地图，输出地图 SHA-256')
    args = parser.parse_args()
    if args.bounds is not None and args.auto_bounds:
        parser.error('--bounds 与 --auto-bounds 不能同时指定')
    bounds = None if args.auto_bounds else (DEFAULT_BOUNDS if args.bounds is None else args.bounds)
    try:
        if args.verify:
            print(verify(args.map_dir.resolve()))
        else:
            build(args.map_dir.resolve(), args.bag, bounds)
    except (OSError, ValueError, KeyError, RuntimeError) as error:
        sys.exit('先验栅格 %s: %s' % (args.map_dir, error))
