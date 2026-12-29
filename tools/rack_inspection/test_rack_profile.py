"""新旧签名范围隔离、体素余量和实际候选视角验证。"""
import csv
import json
import os
from pathlib import Path
import unittest
from collections import defaultdict

import numpy as np

from tools.rack_inspection import precheck as pc
from import_route import build
from tools.orange_task import profiles
from tools.rack_inspection.adjust import alternatives
from tools.rack_inspection.optics import Camera, Frame


class RackProfiles(unittest.TestCase):
    def test_task_identity_and_new_height(self):
        for key in (pc.MN_LEVEL,pc.BCLEAR):
            site = pc.plan.load_site(key, validate_routes=False, allow_unbound=True)
            old = pc.plan.resources(site, 'aisle-high')[1]
            new = pc.plan.resources(site, 'aisle-rack')[1]
            self.assertEqual(pc.flight_site(site, old).uav['warehouse_max_m'][2],7.)
            self.assertEqual(pc.flight_site(site, new).uav['warehouse_max_m'][2],8.)
            self.assertEqual(site.uav['warehouse_max_m'][2],7.)
            self.assertEqual(site.uav['prior_grid'],'prior_grid.bin')
            task = pc.plan.preset('uav_mn_four')
            task.update(site=key,profile='aisle-rack')
            task['stations'][0]['targets'][0]['xyz'][2]=7.5
            prepared = pc.plan.prepare(task)
            self.assertEqual(site.asset_signature,prepared['siteSignature'])
            info, selected = build(prepared)
            self.assertEqual(info['site']['warehouseBounds'][1][2],8.)
            self.assertFalse(selected['capturePhotos'])
            with self.assertRaisesRegex(ValueError,'航点越界'):
                pc.plan.prepare(dict(task,profile='aisle-high'))
            task['stations'][0]['targets'][0]['xyz'][2]=8.
            with self.assertRaisesRegex(ValueError,'航点越界'):
                pc.plan.prepare(task)

    def test_grid_budget(self):
        s = pc.plan.load_site(pc.MN_LEVEL,validate_routes=False)
        with self.assertRaises(ValueError):
            pc.plan.resources(s,'aisle-rack-second')
        window = pc.plan.resources(s,'aisle-rack')[1]['planning'].copy()
        for key in ('prior_grid','prior_sha256'):
            window.pop(key)
        profiles._rack_window(s,window)
        for k,v in [('ego_center_x_m',10.02),('ego_size_x_m',60.),('ego_size_y_m',16.8),
                    ('local_max_x_m',29.7),('local_max_z_m',7.3),('ego_center_x_m',0.)]:
            with self.subTest(k=k,v=v),self.assertRaises(ValueError):
                profiles._rack_window(s,dict(window,**{k:v}))

    def test_alternate_retains_original_projection(self):
        c=Camera()
        frame = Frame(np.array([0.,0.]),0.,dict(x=0.,y=0.,z=0.,yaw_deg=0.))
        for sign in (-1,1):
            point=c.pose(frame,sign,1.5,7.55,sign,1.,0.)
            slot=dict(v=sign,box=[0.,3.,6.35,8.],level=5)
            for alt in alternatives(point,slot,c,frame,sign):
                for i in range(4):
                    self.assertGreaterEqual((-1 if i%2==0 else 1)*(alt['box'][i]-point['box'][i]),-1e-10)
                self.assertGreater(alt['h'],slot['box'][2])
                self.assertEqual(alt['car_x'],point['car_x'])

    @unittest.skipUnless(os.environ.get('RACK_EGO') and os.environ.get('RACK_RESULTS'),'未提供隔离 EGO 输出')
    def test_final_points_against_actual_verdicts(self):
        for name,code in [('single_aisle','S'),('double_aisle','D')]:
            data=json.loads((Path(os.environ['RACK_RESULTS'])/name/'data.json').read_text())
            with (Path(os.environ['RACK_EGO'])/code/'validation.csv').open() as f:
                rows=defaultdict(list)
                for row in csv.DictReader(f):
                    rows[row['id']].append(row)
            for face in data['faces']:
                for p in face['points']:
                    entries=rows[p.get('ego_id',p['id'])]
                    self.assertEqual(6,len(set(q['history'] for q in entries)))
                    self.assertEqual(6,len(entries))
                    for row in entries:
                        for axis in 'xyz':
                            self.assertAlmostEqual(p[axis],float(row['map_'+axis]),places=8)
                    self.assertEqual(sum(q['valid']=='True' for q in entries),p['ego_clear'])
                    if p['status']=='pass':
                        self.assertTrue(all(q['reason']=='clear' for q in entries))

    @unittest.skipUnless(os.environ.get('RACK_RESULTS') and os.environ.get('RACK_MAPS'),'需要扩展先验')
    def test_reload_segments_from_public_csv(self):
        for name,site_id in [('single_aisle',pc.MN_LEVEL),('double_aisle',pc.BCLEAR)]:
            site = pc.plan.load_site(site_id,validate_routes=False,allow_unbound=True)
            base = Path(os.environ['RACK_RESULTS'])/name
            folder = Path(os.environ['RACK_MAPS'])/site.uav['map_id']
            with (base/'预检分段.csv').open(encoding='utf-8-sig') as f:
                segments = defaultdict(list)
                for row in csv.DictReader(f):
                    segments[row['预检分段']].append(row)
            self.assertGreaterEqual(len(segments), 2 if site_id==pc.MN_LEVEL else 4)
            for segment, rows in segments.items():
                stations = {}
                for i,row in enumerate(rows,1):
                    self.assertEqual(i,int(row['预检段内顺序']))
                    station = stations.setdefault(row['车站'],dict(id=row['车站'],x=float(row['车map_X_m']),
                        y=float(row['车map_Y_m']),yaw_deg=float(row['车yaw_deg']),targets=[]))
                    station['targets'].append(dict(id=row['航点'],xyz=[float(row['map_'+k+'_m']) for k in 'XYZ'],
                                                   yaw_deg=float(row['yaw_deg']),hover_s=1.))
                task = dict(id='recheck', name='复核', version='1', frame='map', site=site_id,
                            profile=rows[0]['预检策略'], stations=list(stations.values()))
                with self.subTest(segment=segment):
                    pc.plan.compile_plan(pc.plan.prepare(task),folder)
