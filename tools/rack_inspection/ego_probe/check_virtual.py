"""用历史变换独立复算静态墙的膨胀命中，逐点对照断网 EGO 查询。"""
import csv
import hashlib
import json
from pathlib import Path
import sys

import numpy as np
from scipy.spatial.transform import Rotation


def compare(folder, code, name):
    base = folder / code
    raw = (Path('config/monitor') / (name + '_walls.json')).read_bytes()
    model = json.loads(raw)
    axis = model['axis']
    axes = Rotation.from_euler('z', axis['uav_rotation_deg'], degrees=True).as_matrix()
    offset = np.array([*axis['offset_m'], model['map_from_uav_map']['z']])
    data = json.loads((folder / (code + '.json')).read_bytes())
    transforms = data['transforms']
    ids = [p['id'] for p in data['points']]
    if (not ids or not transforms or data['sha'] != model['map_sha256']
            or data['source_sha256'] != model['design_sha256']):
        raise ValueError('航点或变换缺失，或与模型版本不符')
    total = rejected = mismatch = 0
    with (base / 'projection.csv').open('w', newline='') as f:
        writer = csv.writer(f)
        writer.writerow(['history', 'id', 'ego', 'wall'])
        for key, tf in transforms.items():
            sub = base / key
            grid = json.loads((sub / 'summary.json').read_bytes())['grid']
            if grid['virtual_walls_active_sha256'] != hashlib.sha256(raw).hexdigest():
                raise ValueError('EGO 与当前虚拟墙指纹不一致')
            with (sub / 'centers.csv').open() as stream:
                rows = list(csv.DictReader(stream))
            if [r['id'] for r in rows] != ids:
                raise ValueError('航点缺失或顺序不一致')
            xyz = np.array([[float(r['odom_'+k]) for k in 'xyz'] for r in rows])
            if not np.isfinite(xyz).all():
                raise ValueError('无效控制点')
            # 滚动只移动整数格。使用初始格点坐标即可复算所有窗口的体素中心。
            center_x = grid['map_center_x'] if grid.get('rolling_active') else grid['map_center_x_active']
            origin = [center_x-grid['map_size_x']/2,
                      -grid['map_size_y']/2, grid['ground_height']]
            ds = grid['resolution']
            center = origin + (np.floor((xyz-origin)/ds)+.5)*ds
            rot = axes @ Rotation.from_quat(tf['q_xyzw']).as_matrix()
            # 逐列枚举膨胀邻域。相邻 z 层仅在无俯仰和横滚时能精确合并。
            if not np.allclose(rot[2], [0,0,1]):
                raise ValueError('此离线对照仅用于水平历史变换')
            n = int(np.ceil(grid['nav_radius']/ds))
            h = int(np.ceil(grid['nav_half_height']/ds))
            delta = np.array([[i,j,0] for i in range(-n,n+1) for j in range(-n,n+1)])
            uvz = (center[:,None,:]+ds*delta) @ rot.T + axes @ tf['translation'] + offset
            pad = np.abs(rot) @ np.array([.5,.5,h+.5])*ds
            hits = np.full(len(rows), '', dtype=object)
            for box in model['boxes']:
                lo, hi = box['lo']-pad, box['hi']+pad
                mask = ((uvz[:,:,2] >= lo[2]) & (uvz[:,:,2] <= hi[2]))
                for k in (0,1):
                    mask &= (uvz[:,:,k] >= lo[k]) & (uvz[:,:,k] <= hi[k])
                hits[mask.any(axis=1)] = box['id']
            for r, wall in zip(rows, hits):
                total += 1
                rejected += bool(wall)
                expected = ('False', 'occupied inflated footprint') if wall else ('True', 'clear')
                mismatch += (r['valid'], r['reason'].split(' at ')[0]) != expected
                writer.writerow([key, r['id'], r['reason'], wall])
    print(code, total, rejected, mismatch)
    return mismatch


if __name__ == '__main__':
    root = Path(sys.argv[1])
    errors = compare(root, 'S', 'mn_four_level') + compare(root, 'D', 'mnpq_bclear_level')
    sys.exit(int(errors != 0))
