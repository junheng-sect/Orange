"""场地签名、车图一致性及断线保护。"""
from pathlib import Path
import json
from types import SimpleNamespace as NS
import tempfile
import unittest

from map_manager.site import load_site
from map_manager.manager import decide


class SiteTest(unittest.TestCase):
    def test_indoor(self):
        s = load_site('indoor_fly')
        self.assertEqual(s.calibration_sha256, '7a44dfd2a0b7c293eb8066975af1e7dd325cf4ab5312a5e2a74e7995ebc8cd4a')
        scan, track = s.route()
        self.assertEqual(len(track['points']),31)
        self.assertEqual(s.ugv['floor_id'],'1780824994131')
        self.assertEqual(scan['map_sha256'],track['uav_map_sha256'])
        with tempfile.TemporaryDirectory() as temp:
            target = Path(temp)/'route.json'
            data = json.loads(s.paths['test7_track'].read_text())
            for bad in (dict(floor_id='wrong'),dict(map_id='wrong'),dict(calibration_sha256='x'),
                        dict(uav_map_sha256='bad'),dict(grid_source='bad'),dict(breaks=[0])):
                target.write_text(json.dumps(dict(data,**bad)))
                with self.assertRaises(ValueError):
                    s.route(track=target)

    def test_ready(self):
        s = load_site('indoor_fly')
        uav = dict(map=s.uav['map_id'],state='LOCALIZED',valid=True)
        ugv = NS(map_id=s.ugv['map_id'],floor_id=s.ugv['floor_id'],connection_gen=1,
                 ws_connected=True,location_ok=True,pose_fresh=True)
        f = NS(configured=True,connection_gen=1,ugv_pose_valid=True,uav_pose_valid=True)
        self.assertEqual(decide(s,f,ugv,uav,True,True)[:3], (True,True,True))
        self.assertEqual(decide(s,f,ugv,{},True,False)[:3], (True,False,False))
        ugv.connection_gen += 1
        self.assertEqual(decide(s,f,ugv,uav,True,True)[:3], (False,True,False))
        self.assertFalse(decide(s,None,ugv,uav,True,True)[2])
        self.assertFalse(decide(s,f,ugv,uav,False,False)[2])

    def test_outdoor(self):
        s = load_site('outdoor')
        self.assertIsNone(s.ugv)
        with self.assertRaises(ValueError):
            s.route()
        f = NS(configured=True,uav_pose_valid=True)
        self.assertEqual(decide(s,f,None,dict(map=s.uav['map_id'],valid=True,state='LOCALIZED'),
                                False,True)[:3],(False,True,True))
        with self.assertRaises(ValueError):
            load_site('../indoor_fly')
