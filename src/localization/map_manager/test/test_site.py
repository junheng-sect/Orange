"""场地签名、车图一致性及断线保护。"""
from pathlib import Path
import hashlib
from dataclasses import replace
import json
import shutil
import yaml
from types import SimpleNamespace as NS
import tempfile
import unittest

from map_manager.site import ROOT, load_site
from map_manager.manager import decide


class SiteTest(unittest.TestCase):
    def test_inspection_prior_is_specific_to_site(self):
        from map_manager.site import BCLEAR, MN_LEVEL, inspection_prior
        from map_manager.validator import read
        single = load_site(MN_LEVEL, validate_routes=False)
        double = load_site(BCLEAR, validate_routes=False, allow_unbound=True)
        sha = read(single.paths['four_203'])['planning']['prior_sha256']
        rack = read(ROOT/'config/monitor'/(BCLEAR+'.yaml'))['priors']['rack'][1]
        for base, digest, other, filename in (
                (single, sha, rack, 'prior_grid_203.bin'), (double, rack, sha, 'prior_grid_rack.bin')):
            bound = inspection_prior(base, digest)
            self.assertEqual(bound.uav['prior_grid'], filename)
            self.assertEqual(bound.uav['prior_sha256'], digest)
            self.assertNotIn('virtual_walls', bound.uav)
            self.assertEqual(bound.signature, base.signature)
            for invalid in (other, base.uav['prior_sha256'], '', '0'*64):
                with self.assertRaises(ValueError):
                    inspection_prior(base, invalid)

    def test_point_prior_still_requires_ground_clearance(self):
        from map_manager.roof import require_clear
        cfg = dict(body_radius=.4, obstacle_margin=.1)
        grid = dict(sha256='a'*64, resolution=1., width=3, height=3, origin=[0., 0.], data=[0]*9)
        plan = dict(prior_grid='prior_grid_203.bin', prior_sha256='b'*64, ground_grid_sha256='a'*64)
        segment = [(1.5, 1.5, 0.)]*2
        require_clear(dict(grid=grid, planning=plan), segment, cfg)
        for failure in (dict(ground_grid_sha256='c'*64), dict(virtual_walls={}), dict(prior_sha256='')):
            with self.assertRaises(ValueError):
                require_clear(dict(grid=grid, planning=dict(plan, **failure)), segment, cfg)
        for state in (-1, 100):
            grid['data'][4] = state
            with self.assertRaisesRegex(ValueError, '未知或占据'):
                require_clear(dict(grid=grid, planning=plan), segment, cfg)

    def test_four_station_prior_bound_even_with_identical_cloud(self):
        site = load_site('mn_four')
        self.assertNotEqual(site.mapping, load_site('mn_follow').mapping)
        self.assertNotEqual(site.paths['roof_follow'], load_site('mn_follow').paths['roof_follow'])
        with tempfile.TemporaryDirectory() as tmp:
            folder = Path(tmp)/site.mapping.name
            folder.mkdir()
            (folder/'map_world.pcd').write_bytes(b'cloud')
            prior = folder/site.uav['prior_grid']
            prior.write_bytes(b'paired')
            obj = replace(site, uav=dict(site.uav, map_sha256=hashlib.sha256(b'cloud').hexdigest(),
                                         prior_sha256=hashlib.sha256(b'paired').hexdigest()))
            self.assertEqual(obj.verify_map(folder), prior.resolve())
            wrong = folder/'prior_grid.bin' if prior.name != 'prior_grid.bin' else folder/'single.bin'
            wrong.write_bytes(b'single')
            with self.assertRaisesRegex(ValueError, '先验栅格指纹'):
                obj.verify_map(folder, prior_path=wrong)
            wrong.replace(prior)
            with self.assertRaisesRegex(ValueError, '先验栅格指纹'):
                obj.verify_map(folder)

    def test_four_roof_height_is_site_specific(self):
        site = load_site('mn_four')
        self.assertEqual(site.reloc_args()[4:], [
            '--zone-center-xy-m', '0.052', '0.003', '--zone-center-z-m', '0.54',
            '--pipeline', '--search-workers', '4'])
        for name in ('mn_point1', 'mn_follow', 'outdoor', 'indoor_fly'):
            self.assertNotIn('--zone-center-z-m', load_site(name).reloc_args())
        with tempfile.TemporaryDirectory() as temp:
            root = Path(temp)
            path = root/'config/sites/mn_four.yaml'
            path.parent.mkdir(parents=True)
            data = yaml.safe_load((ROOT/'config/sites/mn_four.yaml').read_text())
            config = root/data['uav']['reloc_config']
            config.parent.mkdir(parents=True)
            shutil.copy(site.reloc_config, config)
            del data['uav']['reloc_center_z_m']
            path.write_text(yaml.safe_dump(data))
            original = load_site('mn_four', root, validate_routes=False)
            self.assertNotEqual(site.signature, original.signature)
            self.assertEqual(site.calibration_sha256, original.calibration_sha256)
            for z in (True, None, '0.54', float('nan'), float('inf')):
                data['uav']['reloc_center_z_m'] = z
                path.write_text(yaml.safe_dump(data))
                with self.subTest(z=z), self.assertRaisesRegex(ValueError, '高度中心'):
                    load_site('mn_four', root, validate_routes=False)

    def test_point1_config_and_signature(self):
        site = load_site('mn_point1')
        self.assertEqual(site.reloc_args(), [
            '--map', str(site.mapping), '--config', str(site.reloc_config),
            '--zone-center-xy-m', '5.515', '-0.697', '--pipeline', '--search-workers', '4'])
        self.assertEqual(site.reloc_config, load_site('outdoor').reloc_config)
        self.assertNotIn('--zone-center-xy-m', load_site('outdoor').reloc_args())
        self.assertNotIn('--pipeline', load_site('indoor_fly').reloc_args())
        with self.assertRaises(ValueError):
            site.route()
        with tempfile.TemporaryDirectory() as temp:
            root = Path(temp)
            path = root/'config/sites/mn_point1.yaml'
            path.parent.mkdir(parents=True)
            data = yaml.safe_load((ROOT/'config/sites/mn_point1.yaml').read_text())
            config = root/data['uav']['reloc_config']
            config.parent.mkdir(parents=True)
            shutil.copy(site.reloc_config, config)
            data['uav']['reloc_center_xy_m'] = [0., 0.]
            path.write_text(yaml.safe_dump(data))
            self.assertNotEqual(load_site('mn_point1', root).signature, site.signature)
            for key, value in [('reloc_center_xy_m', [1]), ('reloc_center_xy_m', [True, 0]),
                               ('reloc_center_xy_m', [1, float('nan')]), ('reloc_pipeline_workers', 3)]:
                with self.subTest(key=key, value=value), self.assertRaises(ValueError):
                    path.write_text(yaml.safe_dump(dict(data, uav={**data['uav'], key:value})))
                    load_site('mn_point1', root)
            path.write_text(yaml.safe_dump(dict(data, routes={'scan':'unused'})))
            with self.assertRaisesRegex(ValueError, '驻车'):
                load_site('mn_point1', root)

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
