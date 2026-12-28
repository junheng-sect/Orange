"""从发布的 CSV、标定和旧版列位反算 V4 架距、画幅、编号和换站。"""
import csv
from collections import Counter, defaultdict
import hashlib
from itertools import groupby
import json
import os
from pathlib import Path
import unittest

import numpy as np

from .optics import Camera, Frame, rot
from .v4 import DEFAULT_SOURCE, heights


class HeightSourceTest(unittest.TestCase):
    def test_inconsistent_or_missing_reference_rows(self):
        rows = [dict(id=f'R10-{i:02}', z=i*.76) for i in range(2, 9)]
        with self.assertRaisesRegex(ValueError, '缺少'):
            heights(dict(id='D1R', old=rows[:-1]))
        with self.assertRaisesRegex(ValueError, '不一致'):
            heights(dict(id='D1R', old=rows+[dict(id='R11-03', z=1.)]))


@unittest.skipUnless(os.getenv('RACK_V4_RESULTS'), '传入双廊 V4 成果目录后复核')
class V4Results(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.out = Path(os.environ['RACK_V4_RESULTS'])
        cls.data = json.loads((cls.out/'data.json').read_bytes())
        old = Path(os.environ.get('RACK_V4_SOURCE', DEFAULT_SOURCE))/'data.json'
        cls.original = json.loads(old.read_bytes())
        cls.cam = Camera()
        axis = cls.data['axis']
        cls.frame = Frame(np.array(axis['offset_m']), axis['uav_rotation_deg'], cls.data['map_from_uav_map'])

    def rows(self, filename):
        with (self.out/filename).open(encoding='utf-8-sig') as stream:
            return list(csv.DictReader(stream))

    def test_csv_poses_and_frames(self):
        self.assertEqual(self.data['version'], 4)
        self.assertEqual(self.data['sha256'], self.original['sha256'])
        records = self.rows('航点坐标.csv')
        self.assertEqual(len(records), 908)
        self.assertEqual(len({p['航点'] for p in records}), 908)
        self.assertEqual(Counter(p['架面'] for p in records), dict(D1L=215,D1R=231,D2L=231,D2R=231))
        by_id = {p['id']:p for f in self.data['faces'] for p in f['points']}
        old = {p['station']:p for f in self.original['faces'] for p in f['points']}
        faces = {f['id']:f for f in self.original['faces']}
        for r in records:
            p = by_id[r['航点']]
            name = r['车站']
            self.assertEqual(name+'-'+r['固定行'], p['id'])
            self.assertEqual(int(r['架面顺序']), p['order'])
            self.assertEqual(r['光轴落点'], p['axis_hit'])
            self.assertEqual(r['库位'], p['slot'])
            side = 1 if r['架面'].endswith('R') else -1
            z0, dz = (1.110447184, .76) if side == 1 else (1.087134296, .73)
            self.assertEqual(float(r['map_Z_m']), round(z0+(int(r['固定行'])-2)*dz, 9))
            self.assertEqual([r['车map_X_m'], r['车map_Y_m']], [r['map_X_m'], r['map_Y_m']])
            for key, label in [('x','map_X_m'),('y','map_Y_m'),('z','map_Z_m'),('car_yaw_deg','车yaw_deg'),
                               ('yaw_deg','yaw_deg'),('post_gap','柱边距_m'),('beam_gap','梁边距_m')]:
                self.assertAlmostEqual(float(r[label]), p[key], places=8)
            x, y, yaw = (float(r[k]) for k in ['map_X_m', 'map_Y_m', 'yaw_deg'])
            u, v = self.frame.uv(x, y)
            saved_u = self.frame.uv(old[name]['car_x'], old[name]['car_y'])[0]
            self.assertAlmostEqual(saved_u, u, places=8)
            front = faces[r['架面']]['bays'][int(r['跨号'])-1]['v']
            lens = [x,y]+rot(yaw)@self.cam.lever[:2]
            aim, cv = self.frame.uv(*lens)
            self.assertAlmostEqual(side*(front-v), 1.196, places=8)
            self.assertAlmostEqual(side*(front-cv), 1., places=8)
            self.assertAlmostEqual((yaw-float(r['车yaw_deg'])) % 360, 90., places=8)
            h = float(r['map_Z_m']) + self.cam.lever[2]
            self.assertAlmostEqual(float(r['光轴u_m']), aim, places=8)
            self.assertAlmostEqual(float(r['光轴Z_m']), h, places=8)
            bounds = [float(r['画幅'+k+'_m']) for k in ('u_min','u_max','Z_min','Z_max')]
            np.testing.assert_allclose(bounds, self.cam.footprint(aim, h, side, 1.), rtol=0, atol=2e-9)

    def test_snake_and_excluded_opening(self):
        for f in self.data['faces']:
            stations = []
            for station, group in groupby(f['points'], key=lambda p:p['station']):
                pts = list(group)
                stations.append(pts[0]['car_u'])
                self.assertEqual(len({(p['car_x'], p['car_y']) for p in pts}), 1)
                first = 5 if station.startswith('D1L-B10-') else 2
                rows = list(range(first, 9))
                self.assertEqual([p['row'] for p in pts], rows if len(stations)%2 else rows[::-1])
            self.assertEqual(len(stations), 32 if f['id']=='D1L' else 33)
            self.assertEqual(stations, sorted(stations, reverse=f['id'].endswith('L')))
        self.assertEqual(len(self.rows('换站明细.csv')), 127)
        refs = self.rows('跨廊参考点.csv')
        self.assertEqual([p['过渡点'] for p in refs], ['K-A', 'K-B'])
        for p, station in zip(refs, ['D1R-B01-C03','D2L-B01-C03']):
            self.assertEqual(p['对齐车站'], station)
            u, v = self.frame.uv(float(p['map_X_m']), float(p['map_Y_m']))
            src = next(q for f in self.data['faces'] for q in f['points'] if q['station']==station)
            self.assertAlmostEqual(u, 25., places=8)
            self.assertAlmostEqual(v, src['car_v'], places=8)
            self.assertEqual(float(p['map_Z_m']), 1.20)

    def test_gaps_and_beams(self):
        blocked = set()
        for face in self.data['faces']:
            for p in face['points']:
                if any(a <= p['u'] <= b and c <= p['h'] <= d for a,b,c,d in face['beams']+face['posts']):
                    blocked.add(p['id'])
        self.assertEqual(len(blocked), 95)
        self.assertEqual(blocked, {p['航点'] for p in self.rows('光轴落梁柱.csv')})
        gaps = defaultdict(float)
        for row in self.rows('盲区明细.csv'):
            gaps[row['库位']] += float(row['缺口面积_m2'])
        slots = self.rows('库位明细.csv')
        self.assertEqual(len(slots), 179)
        self.assertEqual(sum(p['正面覆盖']=='未覆盖' and p['所在层']=='顶层' for p in slots), 33)
        for s in slots:
            self.assertAlmostEqual(gaps[s['库位']], float(s['盲区_m2']), places=7)
        for group, expected in [(slots,72.16), ([s for s in slots if s['所在层']=='中层'],98.84)]:
            missing = sum(gaps[s['库位']] for s in group)
            total = sum(float(s['开口面积_m2']) for s in group)
            self.assertEqual(round(100*(1-missing/total), 2), expected)

    def test_map_checks_bound_to_dataset(self):
        from .verify_routes_v4 import routes
        report = json.loads((self.out/'通道核验.json').read_bytes())
        self.assertEqual(hashlib.sha256((self.out/'data.json').read_bytes()).hexdigest(), report['data_sha256'])
        self.assertEqual(len(report['history']), 6)
        for section in ('faces','references'):
            self.assertTrue(all(r['passed'] for r in report[section].values()))
        for kind,expected in [('车站',131),('车轨',127),('航点',908*7),('站内连接',1039*7),('随车转场',127*7)]:
            self.assertEqual(sum(r['checks'][kind]['checks'] for r in report['faces'].values()), expected)
        with self.assertRaises(ValueError):
            routes(dict(self.data, transit=self.data['transit'][::-1]))
        with self.assertRaises(ValueError):
            routes(dict(self.data, faces=self.data['faces'][:-1]))

    def test_embedded_viewer_data(self):
        html = (self.out/'巡检覆盖.html').read_text(encoding='utf8')
        source = html.split('const DATA=', 1)[1]
        obj, _ = json.JSONDecoder().raw_decode(source)
        for face in obj['faces']:
            self.assertTrue(face.pop('cloud').startswith('data:image/png;base64,'))
        self.assertEqual(obj, self.data)
