"""仅离线检验调平与原始射线的坐标约定。"""
import json
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'src'))
from uav_mapping import level, mapio, prior_grid


class LevelTest(unittest.TestCase):
    def test_one_vote_per_station_and_half_angle(self):
        # 故意放大其中一个站位的点密度、局部凸起和横坡。
        p = np.array([[x, y, -.2-.01*x+.02*y+(.05 if x == 2 else 0.)]
                      for x in range(7) for _ in range(100 if x == 2 else 1)
                      for y in [-.2, 0., .2]])
        args = ([0., 0., 1.], [0., 0.], [1., 0.], 1., 7, .4, .3, [-.4, -.05])
        up, fit = level.aisle_fit(p, *args)
        self.assertAlmostEqual(fit['correction_deg'], np.degrees(np.arctan(.01))/2)
        self.assertAlmostEqual(np.arctan2(up[0], up[2]), np.arctan(.01)/2)
        self.assertEqual(up[1], 0.)
        with self.assertRaises(ValueError):
            level.aisle_fit(p[p[:, 0] < 6], *args)

    def test_invalid_direction(self):
        for bad in ([0, 0, 0], [0, 0, -1], [1, 1], [np.inf, 0, 1], [0, np.nan, 1]):
            with self.subTest(bad=bad), self.assertRaises(ValueError):
                level.unit_up(bad)

    def test_rigid_copy_and_ray_frame(self):
        with tempfile.TemporaryDirectory() as path:
            src, dst = Path(path)/'source', Path(path)/'level'
            src.mkdir()
            x, y = np.mgrid[-1:1:.04, -1:1:.04]
            p = np.c_[x.ravel(), y.ravel(), -.3-.01*x.ravel()]
            i = np.arange(len(p), dtype='f4')
            mapio.write_pcd(src/'map_world.pcd', p, i)
            state = 'voxelslam_state.txt'
            traj = np.zeros((2, 20))
            traj[:, 7] = 1.
            traj[1, :4] = [1., 2., 3., .5]
            np.savetxt(src/state, traj)
            (src/'voxelslam.yaml').write_text('General: {}')
            (src/'prior_grid.bin').write_bytes(b'old')
            (src/'reloc_cache_v2.npz').write_bytes(b'old')
            original = dict(algo='voxelslam', voxelslam=dict(state=state), points_world=len(p),
                            trajectory=dict(n=2), world_from_voxelslam=dict(q_xyzw=[0, 0, .6, .8], t=[1, 2, 3]))
            (src/'meta.json').write_text(json.dumps(original))
            with patch.object(mapio, 'preview'):
                meta = level.level_map(src, dst, [.01, 0, 1], basis='unit')
            q = np.array(meta['leveling']['rotation'])
            np.testing.assert_allclose(q @ level.unit_up([.01, 0, 1]), [0, 0, 1], atol=1e-12)
            np.testing.assert_allclose(q.T @ q, np.eye(3), atol=1e-12)
            self.assertAlmostEqual(np.linalg.det(q), 1.)
            data, intensity = mapio.read_pcd(dst/'map_world.pcd')
            np.testing.assert_array_equal(intensity, i)
            np.testing.assert_allclose(data @ q, p, atol=1e-6)
            self.assertLess(np.ptp(data[:, 2]), 1e-6)
            self.assertEqual(meta['map_sha256'], prior_grid.sha256(dst/'map_world.pcd'))
            self.assertEqual(json.loads((src/'meta.json').read_text()), original)
            for name in ('prior_grid.bin', 'reloc_cache_v2.npz'):
                self.assertFalse((dst/name).exists())
            w = meta['world_from_voxelslam']
            r, t = mapio.quat_R(*w['q_xyzw']), np.array(w['t'])
            native, offset, correction = prior_grid._ray_frame(meta, r, t)
            np.testing.assert_allclose(correction @ (native @ traj[1, 1:4]+offset),
                                       meta['trajectory']['end_world'], atol=1e-8)
            with self.assertRaises(ValueError):
                prior_grid._ray_frame(meta, r, t+1)
            for a, b in [(src, dst), (src, src/'nested'), (dst, Path(path)/'twice')]:
                with self.assertRaises(ValueError):
                    level.level_map(a, b, [0, 0, 1], basis='unit')
