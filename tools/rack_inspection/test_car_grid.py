"""车图裁切、空闲状态保持与跨廊入口的离线复核。"""
import os
from pathlib import Path
import unittest

import numpy as np

from tools.rack_inspection import car_grid as cg


class CarGridTest(unittest.TestCase):
    def test_trinary_and_row_direction(self):
        cfg = dict(image='map.pgm', origin=[1., 2., 0.], negate=0,
                   free_thresh=.196, occupied_thresh=.65)
        pixels = np.array([[89, 90, 205], [206, 128, 0]], dtype=np.uint8)
        np.testing.assert_equal(cg._cells(pixels, cfg), [[0, -1, 100], [100, -1, -1]])
        with self.assertRaises(ValueError):
            cg._cells(pixels, dict(cfg, origin=[1., 2., .1]))

    def test_crop_requires_exact_overlap_and_does_not_pad(self):
        cells = np.array([[0, 100, 0], [0, -1, 0]], dtype=np.int8)
        old = dict(resolution=.5, width=1, height=1, origin=[.5, 0], data=[100])
        crop = cg._crop(cells, np.zeros(2), old, [], .6)
        self.assertEqual(crop['origin'], [0., 0.])
        self.assertEqual(crop['data'], [0, 100, 0, 0, -1, 0])
        for broken in (dict(old, data=[0]), dict(old, origin=[.4, 0])):
            with self.assertRaises(ValueError):
                cg._crop(cells, np.zeros(2), broken, [], .6)

    def test_rebuild_and_cross_aisle(self):
        root = cg.plan.ROOT
        pnc = cg.read(root/'tools/ugv/pnc.yaml')
        for site, name in ((cg.MN_LEVEL, 'single_aisle'), (cg.BCLEAR, 'double_aisle')):
            if not (root/'maps'/name/'ugv/map.pgm').is_file():
                self.skipTest('未提供配对车图')
            source, info = cg.generate(root/'maps'/name, site)
            self.assertGreater(len(source['grid']['data']), info['unchanged_overlap_cells'])
            self.assertEqual(set(source['grid']['data']), {-1, 0, 100})
            starts = info['ugv_xy_yaw_rad']
            loaded = cg.plan.load_site(site, validate_routes=False, allow_unbound=True)
            expected = {'aisle-rack': starts[0]}
            if site == cg.BCLEAR:
                self.assertEqual(len(starts), 3)
                expected['aisle-rack-second'] = starts[-1]
                for a, b in zip(starts, starts[1:]):
                    cg.require_clear(source, [a, b], pnc)
                # 直接横穿中间货架必须拒绝，不能用第二走廊独立起点跳过此处。
                with self.assertRaisesRegex(ValueError, '未知或占据'):
                    cg.require_clear(source, [starts[0], starts[-1]], pnc)
            else:
                self.assertEqual(len(starts), 1)
            for key, start in expected.items():
                track = cg.plan.resources(loaded, key)[1]
                self.assertEqual(cg.digest(track['grid']), cg.digest(source['grid']))
                np.testing.assert_allclose(track['points'][0], start, rtol=0, atol=1e-9)

    @unittest.skipUnless(os.environ.get('RACK_RESULTS'), '指定 RACK_RESULTS 后验证车站坐标')
    def test_passed_stations_from_crop_and_independent_entry(self):
        root = cg.plan.ROOT
        pnc = cg.read(root/'tools/ugv/pnc.yaml')
        for sid, name in ((cg.MN_LEVEL, 'single_aisle'), (cg.BCLEAR, 'double_aisle')):
            source, info = cg.generate(root/'maps'/name, sid)
            site = cg.plan.load_site(sid, validate_routes=False, allow_unbound=True)
            inv = np.linalg.inv(cg.calib.se2(**site.ugv['map_from_ugv_map']))
            data = cg.read(Path(os.environ['RACK_RESULTS'])/name/'data.json')
            for face in data['faces']:
                starts = info['ugv_xy_yaw_rad']
                second = face['id'].startswith('D2')
                start = starts[-1] if second else starts[0]
                poses = {}
                for p in face['points']:
                    if p['status'] != 'pass':
                        continue
                    self.assertEqual(p['profile'], 'aisle-rack-second' if second else 'aisle-rack')
                    xy = (inv @ [p['car_x'], p['car_y'], 0., 1.])[:2].round(9)
                    poses[p['station']] = [*xy.tolist(), 0.]
                for pose in poses.values():
                    cg.require_clear(source, [start, pose], pnc)
