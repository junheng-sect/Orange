"""光学几何、逐格覆盖和实图复算产物的独立回归。"""
import csv
import json
import os
from collections import defaultdict
from pathlib import Path
import unittest

import numpy as np

from tools.rack_inspection.coverage import union, area, returns, gridcheck
from tools.rack_inspection.layout import divide, fit_depth, station_order, transfers
from tools.rack_inspection.optics import Camera, Frame, rot


class OpticsTest(unittest.TestCase):
    def setUp(self):
        self.cam = Camera()
        self.frame = Frame(np.array([.8, -.36]), -3.2,
                           dict(x=2., y=4., z=.15, yaw_deg=-92.))

    def test_round_trip_both_faces(self):
        for sign in (1, -1):
            p = self.cam.pose(self.frame, sign, 2.14, 2.40, sign*1.25, 1., 0.)
            lens = np.array([p['x'],p['y']])+rot(p['yaw_deg'])@self.cam.lever[:2]
            u,v = self.frame.uv(*lens)
            self.assertAlmostEqual(u, 2.14)
            self.assertAlmostEqual(v, sign*.25)
            self.assertAlmostEqual(p['z']+self.cam.lever[2],2.40)
            delta = self.frame.xy(u,sign*1.25)-lens
            np.testing.assert_allclose(delta,rot(p['yaw_deg'])[:,0])

    def test_projection_against_opencv(self):
        import cv2
        cam = self.cam
        x, y = np.meshgrid(np.linspace(-.78,.78,255),np.linspace(-.6,.6,251))
        xyz = np.column_stack([x.ravel(),y.ravel(),np.ones(x.size)])
        px, _ = cv2.projectPoints(xyz,np.zeros(3),np.zeros(3),cam.K,np.array(cam.D))
        expected = ((px>=0)&(px<=cam.size-1)).all(axis=2)
        np.testing.assert_array_equal(cam.raw_valid(x,y),expected.reshape(x.shape))
        for u in (-cam.left,cam.right):
            for v in (-cam.up,cam.down):
                self.assertTrue(cam.raw_valid(u,v))

    def test_spacing_and_overlap(self):
        cam = self.cam
        self.assertEqual(len(divide(0,3.,cam.left,cam.right)),3)
        self.assertEqual(len(divide(0,1.7,cam.down,cam.up)),2)
        for w in np.linspace(.10,3.2,160):
            x = divide(-w,0,cam.left,cam.right)
            self.assertTrue(np.all((-w<x)&(x<0)))
            self.assertLessEqual(x[0]-cam.left, -w+1e-10)
            self.assertGreaterEqual(x[-1]+cam.right, -1e-10)
            self.assertTrue(np.all(np.diff(x)<=(cam.left+cam.right)*.8+1e-10))

    def test_gap_union_and_seams(self):
        box = [0,4,0,2]
        base,over,holes = union(box,[[0,2,0,2],[1,3,0,2],[3.001,4,0,2]])
        self.assertAlmostEqual(base,7.998)
        self.assertAlmostEqual(over,2)
        self.assertAlmostEqual(sum(area(r) for r in holes),.002)
        self.assertEqual(union(box,[])[2],[box])
        self.assertFalse(union(box,[[0,2,0,2],[2,4,0,2]])[2])

    def test_partial_grid_and_depth_correction(self):
        slot = dict(id='test',level=2,v=1.,box=[-.6,.6,1.6,2.4])
        p = dict(slot='test',**self.cam.pose(self.frame,1,0.,2.,1.,1.,0.))
        q = tuple(np.array([v]) for v in (.598,.80,2.38))
        self.assertFalse(returns(q,slot,self.cam,1,[p])[0][0])
        self.assertEqual(gridcheck(slot,self.cam,1,[p],[])[1],0)
        fit_depth(self.cam,self.frame,1,[slot],[p],q)
        self.assertGreater(p['distance'],1.)
        self.assertTrue(returns(q,slot,self.cam,1,[p])[0][0])
        # 相邻格拍摄的架后回波，视线在柱外穿过名义平面。
        behind = tuple(np.array([v]) for v in (.58,1.30,2.))
        other = self.cam.pose(self.frame,1,.90,2.,1.,1.,0.)
        seen,unmasked = returns(behind,slot,self.cam,1,[other])
        self.assertTrue(unmasked[0])
        self.assertFalse(seen[0])

    def test_top_pair_only_shares_depth_with_own_column(self):
        slot = dict(id='top', box=[0., 2., 6.3, 8.], v=1.)
        pts = [dict(slot='top', station=j, is_top=True,
                    **self.cam.pose(self.frame, 1, u, h, 1., 1., -.9))
               for j,u in enumerate((.5, 1.5)) for h in (6.75, 7.53)]
        # 最高行外伸回波使第一列退距，邻列没有回波也保留两点。
        pose = [(p['u'], p['h'], p['car_x'], p['car_y']) for p in pts]
        sample = tuple(np.array([v]) for v in (.5, .75, 7.99))
        fit_depth(self.cam, self.frame, 1, [slot], pts, sample)
        self.assertEqual(pose, [(p['u'], p['h'], p['car_x'], p['car_y']) for p in pts])
        self.assertEqual([p['distance'] for p in pts], [1.2, 1.2, 1., 1.])
        self.assertTrue(returns(sample,slot,self.cam,1,pts)[0].all())

    def test_station_entry_exit_and_reversed_column(self):
        rows = [dict(station='a',id=i,h=i,z=i-.053,is_bottom=i==0,is_top=i>=3)
                for i in range(5)]
        up = station_order(rows, descending=False)
        down = station_order([dict(p,station='b') for p in rows], descending=True)
        self.assertEqual([p['id'] for p in up], [1,0,3,4,2])
        self.assertEqual([p['id'] for p in down], [2,4,3,0,1])
        self.assertEqual(len(transfers(up+down)),1)
        with self.assertRaisesRegex(ValueError, '中层'):
            transfers([rows[0],down[0]])
        with self.assertRaisesRegex(ValueError, '中层'):
            station_order(rows[:2], descending=False)


@unittest.skipUnless(os.environ.get('RACK_RESULTS'),'指定 RACK_RESULTS 后验证两图产物')
class GeneratedResults(unittest.TestCase):
    def test_all_openings_and_segments(self):
        cam = Camera()
        for name,count in [('single_aisle',113),('double_aisle',223)]:
            base = Path(os.environ['RACK_RESULTS'])/name
            data = json.loads((base/'data.json').read_text(encoding='utf8'))
            with (base/'航点坐标.csv').open(encoding='utf-8-sig') as f:
                table = list(csv.DictReader(f))
            self.assertEqual(len(table),len(set(p['航点'] for p in table)))
            self.assertEqual(len(table),sum(len(f['points']) for f in data['faces']))
            self.assertEqual(count,sum(len(f['slots']) for f in data['faces']))
            frame=Frame(np.array(data['axis']['offset_m']),data['axis']['uav_rotation_deg'],
                        data['map_from_uav_map'])
            for f in data['faces']:
                sign = 1 if f['id'].endswith('R') else -1
                points = f['points']
                self.assertEqual([p['order'] for p in points],list(range(1,len(points)+1)))
                self.assertFalse(f['gaps']['all'])
                expected = [f['id']+'-B10-L01'] if f['id'] in ('S1L','D1L') else []
                self.assertEqual([s['id'] for s in f['excluded']],expected)
                for ex in f['excluded']:
                    a,b,c,d=ex['box']
                    self.assertFalse(any(a<p['u']<b and c<p['h']<d for p in points))
                    self.assertTrue(any(p['slot']==f['id']+'-B10-L02' for p in points))
                self.assertTrue(any(p['status']=='pass' for p in points))
                audit=f['audit']
                self.assertEqual(audit['points'],len(points))
                self.assertEqual(audit['samples'],6)
                self.assertEqual(len(audit['validation_sha256']),64)
                self.assertTrue(np.all(np.greater_equal(audit['local_min'],audit['bounds_min'])))
                self.assertTrue(np.all(np.less_equal(audit['local_max'],audit['bounds_max'])))
                for number,bay in enumerate(f['bays'],1):
                    top=max((s for s in f['slots'] if s['bay']==number),key=lambda s:s['level'])
                    self.assertEqual(top['rows'],2)
                    self.assertEqual(top['box'][3],bay['top'])
                    self.assertTrue(all(sum(p['slot']==top['id'] and f'-C{n:02}-' in p['id']
                                            for p in points)==2 for n in range(1,top['cols']+1)))
                groups = defaultdict(list)
                for p in points:
                    groups[p['slot']].append(p)
                    self.assertGreater(min(p['beam_gap'],p['post_gap']),0.)
                    self.assertIn(p['status'],['pass','review'])
                    if p['status']=='pass':
                        self.assertEqual(p['ego_clear'],6)
                        self.assertFalse(p['ego_failed_runs'])
                        self.assertTrue(p['profile'] and p['segment'] and p['segment_order'])
                    xy = np.array([p['x'],p['y']])+rot(p['yaw_deg'])@cam.lever[:2]
                    np.testing.assert_allclose(frame.uv(*xy),[p['u'],p['lens_v']],atol=1e-8)
                for s in f['slots']:
                    group=groups[s['id']]
                    self.assertEqual(s['cols']*s['rows'],len(group))
                    self.assertEqual(s['coverage'],100.)
                    self.assertEqual(s['coverage_grid_missing'],0)
                    self.assertEqual(s['samples'],s['coverage_seen']+s['coverage_out']+s['coverage_blocked'])
                    self.assertEqual(s['samples'],s['coverage_seen'])
                    if s['reason']:
                        self.assertTrue(all(p['status']=='review' for p in group))
                    a,b,c,d=s['box']
                    for p in group:
                        self.assertTrue(a<p['u']<b and c<p['h']<d)
                        self.assertAlmostEqual(sign*(s['v']-p['lens_v']),p['distance'])
                    for x in [a,b]:
                        for y in [c,d]:
                            self.assertTrue(any(cam.valid(sign*(x-p['u'])/p['distance'],
                                                          (p['h']-y)/p['distance']) for p in group))
                for seg in {p['segment'] for p in points if p['segment']}:
                    run=sorted([p for p in points if p['segment']==seg],key=lambda p:p['segment_order'])
                    self.assertEqual([p['segment_order'] for p in run],list(range(1,len(run)+1)))
                    self.assertTrue(seg.startswith(run[0]['id']+'→'+run[-1]['id']))
