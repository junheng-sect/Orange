"""离线调平 Voxel-SLAM 原图。向上方向必须用原图坐标表达，旋转中心为机图原点。"""
import argparse
import json
import math
from pathlib import Path
import shutil
import tempfile

import numpy as np

from . import assemble, mapio
from .prior_grid import EXTRA_CARVE, extra_carve_indices, sha256


def unit_up(up):
    v = np.asarray(up, dtype=float)
    if v.shape != (3,) or not np.isfinite(v).all() or v[2] <= 0:
        raise ValueError('向上方向必须是原图坐标下 Z 为正的有限三维向量')
    v = v / np.max(np.abs(v))
    return v / np.linalg.norm(v)


def aisle_fit(points, up, start_xy, forward_xy, spacing, count, half_length, half_width, z_band):
    """以 IMU 为初值。站内中位数，站间 Theil-Sen 坡度，仅修正纵向的一半残差。"""
    imu = unit_up(up)
    first = mapio.R_from_gravity(-imu)
    axis = np.array([*forward_xy, 0.], float)
    if (not np.isfinite([*start_xy, *axis, spacing, half_length, half_width, *z_band]).all()
            or len(start_xy) != 2 or axis.shape != (3,) or not np.any(axis)
            or count < 2 or min(half_length, half_width, spacing) <= 0
            or 2*half_length > spacing or z_band[0] >= z_band[1]):
        raise ValueError('走廊方向、采样区或站距无效')
    axis /= np.linalg.norm(axis)
    forward = first @ axis
    forward[2] = 0.
    forward /= np.linalg.norm(forward)
    xy = points[:, :2] - start_xy
    s = xy @ axis[:2]
    side = xy @ [axis[1], -axis[0]]
    h = points @ imu
    keep = (np.abs(side) < half_width) & (h > z_band[0]) & (h < z_band[1])
    s, h = s[keep], h[keep]
    stations = np.arange(count)*spacing
    samples = [h[np.abs(s-x) < half_length] for x in stations]
    if not all(len(a) for a in samples):
        raise ValueError('存在无地面候选点的站位，不能拟合')
    z = np.array([np.median(a) for a in samples])
    slopes = [(z[i+1:]-z[i])/(stations[i+1:]-x) for i, x in enumerate(stations[:-1])]
    angle = math.atan(float(np.median(np.concatenate(slopes))))
    # 等权融合两个方向的纵向夹角。保持 IMU 坐标横向分量不变。
    final = first.T @ (np.array([0., 0., math.cos(angle/2)]) - math.sin(angle/2)*forward)
    return unit_up(final), dict(imu_up=imu.tolist(), residual_deg=math.degrees(angle),
                                correction_deg=-math.degrees(angle)/2, counts=[len(a) for a in samples],
                                imu_floor_m=z.tolist())


def level_map(source, destination, up, *, basis, aisle=None):
    """生成独立地图目录，不复制源图缓存和先验。状态文件仍在 Voxel-SLAM 原生坐标系。"""
    src, dst = Path(source).resolve(), Path(destination).resolve()
    if dst.exists() or src in dst.parents:
        raise ValueError('请指定原图之外、尚不存在的目标目录')
    meta = json.loads((src/'meta.json').read_text())
    if meta.get('algo') != 'voxelslam' or 'leveling' in meta:
        raise ValueError('仅接受未调平的 Voxel-SLAM 原图')
    state = meta['voxelslam']['state']
    if Path(state).name != state or state != 'voxelslam_state.txt':
        raise ValueError('需要原生的 voxelslam_state.txt')
    old = meta['world_from_voxelslam']
    r0 = mapio.quat_R(*old['q_xyzw'])
    t0 = np.asarray(old['t'], float)
    traj, _ = assemble.read_state(src/state)
    if (t0.shape != (3,) or not np.isfinite(t0).all() or not np.isfinite(traj).all()
            or len(traj) < 2 or not np.all(np.diff(traj[:, 0]) > 0)
            or not np.allclose(r0.T @ r0, np.eye(3)) or not np.isclose(np.linalg.norm(old['q_xyzw']), 1.)):
        raise ValueError('原图变换或轨迹无效')
    hashes = {f: sha256(src/f) for f in ('map_world.pcd', 'meta.json', 'voxelslam.yaml', state)}
    if (src / EXTRA_CARVE).exists() != ('carve_extra' in meta):
        raise ValueError('补充去人索引与地图元数据未配套')
    if 'carve_extra' in meta:
        extra_carve_indices(src, meta)
        hashes[EXTRA_CARVE] = meta['carve_extra']['indices_sha256']
    source_hash = hashes['map_world.pcd']
    pts, intensity = mapio.read_pcd(src/'map_world.pcd')
    if (len(pts) != meta['points_world'] or len(traj) != meta['trajectory']['n']
            or meta.get('map_sha256', source_hash) != source_hash):
        raise ValueError('原图点数、轨迹数或指纹与元数据不一致')
    u = unit_up(up)
    info = dict(source_id=src.name, source_sha256=hashes, source_world=old, basis=basis)
    if aisle is not None:
        u, fit = aisle_fit(pts, u, **aisle)
        info.update(aisle=aisle, fit=fit)
    Q = mapio.R_from_gravity(-u)
    info.update(up=u.tolist(), rotation=Q.tolist(), q_xyzw=mapio.R_quat(Q))
    rotation, t = Q @ r0, Q @ t0
    p = (pts @ Q.T).astype(np.float32)
    path = traj[:, 1:4] @ rotation.T + t
    floor = mapio.floor_fit(p)
    if not floor or not floor['trusted']:
        raise ValueError('调平后未获得可信地面')
    delta = path[-1]-path[0]

    def heading(row):
        a = rotation @ mapio.quat_R(*row[4:8])[:, 0]
        return math.atan2(a[1], a[0])

    dyaw = heading(traj[-1])-heading(traj[0])
    meta['trajectory'].update(start_world=path[0].tolist(), end_world=path[-1].tolist(),
                              end_minus_start_m=delta.tolist(), end_minus_start_dist_m=float(np.linalg.norm(delta)),
                              yaw_change_deg=math.degrees(math.atan2(math.sin(dyaw), math.cos(dyaw))))
    meta.update(leveling=info, floor=floor, map_id=dst.name, map_frame='uav_map',
                extent_world=dict(min=p.min(axis=0).tolist(), max=p.max(axis=0).tolist()),
                world_from_voxelslam=dict(q_xyzw=mapio.R_quat(rotation), t=t.tolist(),
                                          source='先按原图重力对齐，再按 leveling.rotation 旋转一次'))
    dst.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=str(dst.parent)) as stage:
        target = Path(stage)/'map'
        target.mkdir()
        for name in (state, 'voxelslam.yaml'):
            shutil.copyfile(src/name, target/name)
        if 'carve_extra' in meta:
            shutil.copyfile(src/EXTRA_CARVE, target/EXTRA_CARVE)
        mapio.write_pcd(target/'map_world.pcd', p, intensity)
        meta['map_sha256'] = sha256(target/'map_world.pcd')
        mapio.preview(target/'preview.png', dst.name, p, path, floor,
                      'source %s   points %d   floor tilt %.3f deg' % (src.name, len(p), floor['tilt_deg']))
        (target/'meta.json').write_text(json.dumps(meta, ensure_ascii=False, indent=2, allow_nan=False)+'\n')
        target.rename(dst)
    return meta


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('source', type=Path)
    parser.add_argument('destination', type=Path)
    parser.add_argument('--up', nargs=3, type=float, required=True, help='原生机图中的向上方向分量')
    parser.add_argument('--basis', required=True, help='向上方向来源或实验 ID')
    parser.add_argument('--aisle', type=Path, help='可选的走廊采样 JSON，用于纵坡等权融合')
    args = parser.parse_args()
    try:
        aisle = json.loads(args.aisle.read_text()) if args.aisle else None
        meta = level_map(args.source, args.destination, args.up, basis=args.basis, aisle=aisle)
    except (ValueError, OSError, KeyError, TypeError) as exc:
        parser.error(str(exc))
    print(args.destination, meta['map_sha256'], '向上方向', meta['leveling']['up'])


if __name__ == '__main__':
    main()
