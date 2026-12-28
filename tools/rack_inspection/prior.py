"""复用原始调平轨迹和高位射线策略，生成独立的库位规划地图副本。"""
import argparse
from pathlib import Path
import shutil
import subprocess
import tempfile

from .__main__ import load
from tools.orange_task.plan import ROOT
from uav_mapping import prior_grid

# uav_map 米。紧贴各自通道裁剪，保持 5 cm 分辨率及已有体素预算。
BOUNDS = {'single_aisle': (-3.85, -3.95, -1.25, 29.55, 5.65, 8.25),
          'double_aisle': (-7.5, -1.5, -1., 26., 8.5, 8.25)}
FILENAME = 'prior_grid_rack.bin'


def rebuild(maps, name, bag, dest, exe):
    _, original, _, _, map_sha = load(maps/name)
    folder = dest/original.name
    if maps.resolve() in (folder.resolve(), *folder.resolve().parents):
        raise ValueError('请在原图目录之外重建')
    with (original/'prior_grid.bin').open('rb') as f:
        header = f.readline(1024).decode('ascii').split()
    if prior_grid.sha256(bag) != header[11]:
        raise ValueError('建图包与原先验指纹不一致')
    # 完整副本保留默认先验和重定位缓存，确保可直接用原编译器复核。
    if not folder.exists():
        shutil.copytree(original, folder)
    for key in ('map_world.pcd', 'voxelslam_state.txt', 'voxelslam.yaml', 'meta.json',
                'prior_grid.bin', 'reloc_cache_v2.npz', 'carve_extra.npy'):
        if (original/key).exists() and prior_grid.sha256(original/key) != prior_grid.sha256(folder/key):
            raise ValueError(f'规划副本与原图不一致 {key}')
    prior_grid.build(folder, bag, BOUNDS[name], raycast_bin=exe, high_prior=FILENAME,
                     dense_rays=name == 'double_aisle')
    path = folder/FILENAME
    if prior_grid.verify(folder, path) != map_sha:
        raise ValueError('扩展先验与地图不匹配')
    print(name, BOUNDS[name], prior_grid.sha256(path), flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--maps', type=Path, default=ROOT/'maps')
    parser.add_argument('--out', type=Path, required=True)
    parser.add_argument('--single-bag', type=Path)
    parser.add_argument('--double-bag', type=Path)
    args = parser.parse_args()
    if not (args.single_bag or args.double_bag):
        parser.error('至少指定一个场地的建图包')
    with tempfile.TemporaryDirectory() as tmp:
        exe = Path(tmp)/'raycast'
        subprocess.run(['g++', '-O3', '-std=c++14',
                        ROOT/'src/localization/uav_mapping/src/prior_grid_raycast.cpp',
                        '-o', exe], check=True)
        for name, bag in [('single_aisle', args.single_bag), ('double_aisle', args.double_bag)]:
            if bag is not None:
                rebuild(args.maps, name, bag, args.out, exe)


if __name__ == '__main__':
    main()
