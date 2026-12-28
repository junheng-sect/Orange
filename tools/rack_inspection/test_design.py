"""从 V3 交付表、标定和点云切片独立复查拍摄几何，不调用航点生成器。"""
from collections import defaultdict
import csv
import json
import math
import os
from pathlib import Path
import unittest

import numpy as np

from tools.rack_inspection.optics import Camera, Frame, rot


@unittest.skipUnless(os.environ.get('RACK_V3_RESULTS'), '指定 RACK_V3_RESULTS 后验证 V3 两图')
class DesignResults(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.cam = Camera()
        cls.maps = {}
        for name in ('single_aisle', 'double_aisle'):
            directory = Path(os.environ['RACK_V3_RESULTS']) / name
            cls.maps[directory] = json.loads((directory / 'data.json').read_text(encoding='utf8'))

    def test_exported_coordinates_and_axes(self):
        fields = dict(x='map_X_m', y='map_Y_m', z='map_Z_m', yaw_deg='yaw_deg',
                      u='光轴u_m', h='光轴Z_m', distance='光心架距_m',
                      beam_gap='梁边距_m', post_gap='柱边距_m')
        for directory, data in self.maps.items():
            self.assertEqual(data['version'], 3)
            axis = data['axis']
            frame = Frame(np.array(axis['offset_m']), axis['uav_rotation_deg'], data['map_from_uav_map'])
            with (directory / '航点坐标.csv').open(encoding='utf-8-sig') as stream:
                rows = list(csv.DictReader(stream))
            points = {p['id']: p for f in data['faces'] for p in f['points']}
            self.assertEqual(len(points), 585 if directory.name == 'single_aisle' else 1170)
            self.assertCountEqual((r['航点'] for r in rows), points.keys())
            for r in rows:
                p = points[r['航点']]
                self.assertEqual((r['车站'], r['库位']), (p['station'], p['slot']))
                for key, col in fields.items():
                    self.assertAlmostEqual(float(r[col]), p[key], places=8, msg=p['id'])
                lens = [p['x'], p['y']] + rot(p['yaw_deg']) @ self.cam.lever[:2]
                u, v = frame.uv(*lens)
                self.assertAlmostEqual(u, p['u'])
                self.assertAlmostEqual(v, p['lens_v'])
                self.assertAlmostEqual(p['h'], p['z'] + self.cam.lever[2])
                side = 1 if r['架面'].endswith('R') else -1
                self.assertAlmostEqual(math.remainder(p['yaw_deg'] - frame.yaw - side*90, 360), 0.)
                self.assertEqual(p['status'], 'design')
                self.assertFalse({'ego_clear', 'ego_id', 'segment_order', 'adjustment'} & p.keys())

    def test_clearances(self):
        for kind, field, minimum_cm in [('posts', 'post_gap', 39.1), ('beams', 'beam_gap', 19.6)]:
            shortest = math.inf
            for data in self.maps.values():
                for face in data['faces']:
                    # 每条光轴到所有实测构件矩形的最近距离，同时检查柱顶以上的斜距。
                    axes = np.array([[p['u'], p['h']] for p in face['points']])[:, None, :]
                    boxes = np.array(face[kind])
                    nearest = np.clip(axes, boxes[:, ::2], boxes[:, 1::2])
                    gaps = np.linalg.norm(axes-nearest, axis=2).min(axis=1)
                    np.testing.assert_allclose(gaps, [p[field] for p in face['points']], atol=1e-9, rtol=0)
                    shortest = min(shortest, gaps.min())
            self.assertEqual(round(shortest*100, 1), minimum_cm)

    def test_transfers_and_excluded_openings(self):
        for directory, data in self.maps.items():
            with (directory/'换站明细.csv').open(encoding='utf-8-sig') as stream:
                rows = list(csv.DictReader(stream))
            self.assertEqual(len(rows), 64 if directory.name == 'single_aisle' else 127)
            for face in data['faces']:
                pts = face['points']
                self.assertEqual([p['order'] for p in pts], list(range(1,len(pts)+1)))
                for s in face['excluded']:
                    a,b,c,d = s['box']
                    self.assertFalse(any(a <= p['u'] <= b and c <= p['h'] <= d for p in pts))
                transitions = [(p,q) for p,q in zip(pts,pts[1:]) if p['station'] != q['station']]
                self.assertEqual(len(transitions), len({p['station'] for p in pts})-1)
                by_face = [r for r in rows if r['架面']==face['id']]
                self.assertEqual(len(transitions), len(by_face))
                for (p,q),r in zip(transitions,by_face):
                    self.assertFalse(any(x['is_top'] or x['is_bottom'] for x in [p,q]))
                    self.assertEqual((r['离站前中层点'],r['进站后中层点']), (p['id'],q['id']))
                    self.assertEqual((r['出发车站'],r['到达车站']), (p['station'],q['station']))
                    self.assertAlmostEqual(float(r['离站控制点map_Z_m']), p['z'])
                    self.assertAlmostEqual(float(r['进站控制点map_Z_m']), q['z'])

    def test_columns_and_layers(self):
        counts = {}
        for data in self.maps.values():
            for face in data['faces']:
                name = face['id']
                slots = {s['id']: s for s in face['slots']}
                expected = [name + '-B10-L01'] if name in ('S1L', 'D1L') else []
                self.assertEqual([s['id'] for s in face['excluded']], expected)
                self.assertFalse(set(expected) & slots.keys())
                stations = defaultdict(list)
                for p in face['points']:
                    s = slots[p['slot']]
                    bay = face['bays'][s['bay'] - 1]
                    self.assertEqual(p['is_top'], s['level'] == len(bay['beams']) + 1)
                    self.assertEqual(p['is_bottom'], s['level'] == 1)
                    self.assertAlmostEqual(p['ground'], bay['floor'])
                    self.assertAlmostEqual(p['agl'], p['z'] - bay['floor'])
                    if p['is_bottom']:
                        self.assertAlmostEqual(p['agl'], .75)
                        self.assertAlmostEqual(p['h'] - bay['floor'], .803)
                        self.assertTrue(1.82 <= p['distance'] <= 1.92)
                    stations[p['station']].append(p)
                for station, group in stations.items():
                    with self.subTest(station=station):
                        for key in ('u', 'car_x', 'car_y', 'car_yaw_deg'):
                            self.assertLess(np.ptp([p[key] for p in group]), 1e-9, key)
                        top = [p for p in group if p['is_top']]
                        heights = [6.35, 7.13] if name in ('S1L', 'D1L') else [6.75, 7.53]
                        np.testing.assert_allclose(sorted(p['h'] for p in top), heights, atol=1e-9, rtol=0)
                        self.assertAlmostEqual(top[0]['distance'], top[1]['distance'])
                        self.assertTrue(any(not p['is_top'] for p in group))
                counts[name] = len(slots), len(stations), sum(p['is_bottom'] for p in face['points'])
        self.assertEqual(counts, dict(S1L=(58, 33, 30), S1R=(55, 33, 33),
                                      D1L=(58, 32, 29), D1R=(55, 33, 33),
                                      D2L=(55, 33, 33), D2R=(55, 33, 33)))

    def test_front_coverage(self):
        total_grid = total_echo = 0
        for directory, data in self.maps.items():
            for face in data['faces']:
                sign = 1 if face['id'].endswith('R') else -1
                with np.load(directory / (face['id'] + '.npz')) as cloud:
                    u, v, z = (cloud[k] for k in ('u', 'v', 'z'))
                for slot in face['slots']:
                    with self.subTest(slot=slot['id']):
                        group = [p for p in face['points'] if p['slot'] == slot['id']]
                        self.assertEqual(len(group), slot['cols'] * slot['rows'])
                        a, b, c, d = slot['box']
                        x = np.linspace(a, b, math.ceil((b-a)*100) + 1)
                        y = np.linspace(c, d, math.ceil((d-c)*100) + 1)
                        grid = np.zeros((len(y), len(x)), bool)
                        off = sign * (v-slot['v'])
                        mask = (a<u) & (u<b) & (c<z) & (z<d) & (off>=-.285) & (off<=.34)
                        du, dz, dv = u[mask], z[mask], off[mask]
                        seen = np.zeros(len(du), bool)
                        for p in group:
                            self.assertTrue(a < p['u'] < b and c < p['h'] < d)
                            dist = sign * (slot['v']-p['lens_v'])
                            self.assertAlmostEqual(dist, p['distance'])
                            l, r, lo, hi = self.cam.footprint(p['u'], p['h'], sign, dist)
                            np.testing.assert_allclose(p['box'], [l, r, lo, hi], atol=1e-9, rtol=0)
                            grid |= np.outer((lo <= y) & (y <= hi), (l <= x) & (x <= r))
                            # 由真实回波反推射线在参考架面上的交点，架内回波须穿过本格。
                            dx = (du-p['u']) / (dist+dv)
                            dy = (dz-p['h']) / (dist+dv)
                            ix, iy = p['u'] + dist*dx, p['h'] + dist*dy
                            opening = (a < ix) & (ix < b) & (c < iy) & (iy < d)
                            seen |= self.cam.valid(sign*dx, -dy) & ((dv <= 0) | opening)
                        self.assertTrue(grid.all() and seen.all())
                        self.assertEqual((grid.size, seen.size), (slot['grid_n'], slot['coverage_seen']))
                        self.assertEqual((slot['coverage'], slot['coverage_missing_m2']), (100., 0.))
                        total_grid += grid.size
                        total_echo += seen.size
        self.assertEqual((total_grid, total_echo), (12643919, 710727))
