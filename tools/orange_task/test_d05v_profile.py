"""D05 点云与虚拟墙分阶段校验。只读取离线资源。"""
from copy import deepcopy
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

from . import aisle, archive, plan, profiles
from tools.uav import mn_pace
from import_route import _custom
from map_manager import calib
from map_manager import site as sites
from map_manager.roof import require_clear
from map_manager.validator import read
from tools.uav.missions.four_route import FourCorridor
import numpy as np


class D05VProfile(unittest.TestCase):
    def setUp(self):
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        with patch.object(sites, 'registration_path', return_value=Path(tmp.name)/'binding.json'):
            self.site = plan.load_site(sites.BCLEAR, validate_routes=False, allow_unbound=True)
        self.path = plan.ROOT/'config/monitor'/(sites.BCLEAR+'.yaml')
        self.cfg = read(self.path)
        self.pnc = read(plan.ROOT/'tools/ugv/pnc.yaml')

    def resources(self, name=profiles.D05V_PROFILE):
        return profiles.resources(self.site, name)

    def test_stage_profiles_share_route_and_both_maps_only_backend_changes(self):
        route, base, _ = self.resources()
        revisions = set()
        for code in mn_pace.D05_WALL_STAGES.values():
            backend = mn_pace.D05_EGO_BACKENDS[code]
            with self.subTest(code=code):
                actual, track, revision = self.resources(profiles.D05_EGO_PROFILES[code])
                self.assertEqual(actual, route)
                self.assertEqual(track, dict(base, planning=dict(base['planning'], map_backend=backend)))
                revisions.add(revision)
        self.assertEqual(len(revisions), 4)

    def test_suite_rejects_swapped_missing_or_changed_items(self):
        items = {code: {'id': code} for code in aisle.EGO_TITLES}
        doc = dict(format='d05-ego-v1', tasks=items)
        with patch.dict(aisle.RELEASES, {k: sites.digest(v) for k, v in items.items()}):
            self.assertEqual(aisle.suite_release(doc, 'D05E14'), items['D05E14'])
            for bad in (dict(doc, format='other'), dict(doc, tasks={}),
                        dict(doc, tasks=dict(items, D05E17=items['D05E14'])),
                        dict(doc, tasks=dict(items, D05E16={'id': 'other'}))):
                with self.assertRaises(ValueError):
                    aisle.suite_release(bad, 'D05E14')
            with self.assertRaises(ValueError):
                aisle.suite_release(doc, mn_pace.D05S2C3TV)
        with self.assertRaises(ValueError):
            aisle.ego_suite(items['D05E14'])

    @unittest.skipUnless((Path.home()/'.config/orange-task/terminal'/aisle.EGO_FILE).is_file(),
                         '仅在已准备 D05 签名件的隔离 HOME 核验真实任务')
    def test_real_suite_matches_original_signed_route_and_each_start(self):
        from import_route import build, loader
        from . import live_map
        source = aisle.read_release(mn_pace.D05S2C3TV)
        suite = aisle.ego_suite(source)
        file = Path.home()/'.config/orange-task/terminal'/aisle.EGO_FILE
        self.assertEqual(archive.verify(file.read_bytes()), suite)
        plans = set()
        for stage, code in mn_pace.D05_WALL_STAGES.items():
            job = aisle.read_release(code)
            self.assertEqual(plan.prepare(job, signed=True), job)
            self.assertEqual(job['stations'], source['stations'])
            _, selected = build(job, photos=True)
            track = selected['ugvTrack']
            self.assertEqual(mn_pace.for_task(selected), mn_pace.TIMED)
            self.assertEqual(track['terminal_release'], code)
            self.assertEqual(track['planning']['map_backend'], mn_pace.D05_EGO_BACKENDS[code])
            self.assertEqual(loader(job, selected)(plan.task_site(job))[1:], (track, selected['routeRevision']))
            plans.add(selected['revision'])
            body = dict(profile='ugv', levelEv=True, switchMap=False, siteId=sites.BCLEAR,
                        levelFlight=dict(importDigest=selected['importDigest'], pace=selected['pace'],
                                         capturePhotos=True))
            with patch.object(live_map, 'verify_active') as active:
                if stage == '17':
                    with self.assertRaisesRegex(ValueError, '取消现场测试'):
                        aisle.check_start(code, body, job)
                    active.assert_not_called()
                    continue
                aisle.check_start(code, body, job)
                with self.assertRaises(ValueError):
                    aisle.check_start('D05S2C3T', body, job)
                if stage != '15':
                    body['levelFlight'].pop('capturePhotos')
                    with self.assertRaises(ValueError):
                        aisle.check_start(code, body, job)
                active.assert_called_once()
        self.assertEqual(len(plans), 4)

    def test_virtual_release_rejects_mismatched_timing_and_digest(self):
        _, track, _ = self.resources()
        track.update(terminal_aisle=mn_pace.D05S2C3T, terminal_release=mn_pace.D05S2C3TV)
        task = dict(id='uav_mn_four', siteId=sites.BCLEAR, levelEv=True, capturePhotos=True,
                    ugvTrack=track, importDigest=mn_pace.D05S2C3TV_DIGEST, pace=mn_pace.TIMED.as_dict())
        self.assertEqual(mn_pace.for_task(task), mn_pace.TIMED)
        for fields in (dict(importDigest=mn_pace.D05S2C3T_DIGEST),
                       dict(pace=mn_pace.EXPERIMENT.as_dict()), dict(levelEv=False),
                       dict(ugvTrack=dict(track, terminal_release=mn_pace.D05S2C3T)),
                       dict(ugvTrack=dict(track, terminal_aisle=mn_pace.D05S2C3)),
                       dict(ugvTrack=dict(track, grid=None))):
            with self.assertRaises(ValueError):
                mn_pace.for_task(dict(task, **fields))
        for fields in (dict(map_backend='rolling'), dict(map_backend='column'),
                       dict(prior_grid='prior_grid_rack.bin'), dict(ground_grid_sha256='x')):
            with patch.dict(track['planning'], fields), self.assertRaises(ValueError):
                mn_pace.for_task(task)

    def test_fixed_incremental_wall_preserves_rack_ground_and_window(self):
        old_route, old, old_rev = self.resources('aisle-rack')
        route, track, rev = self.resources()
        self.assertNotEqual(rev, old_rev)
        self.assertEqual(route, old_route)
        self.assertEqual({**track, 'planning': old['planning']}, old)
        self.assertEqual(track['planning'], dict(self.cfg['profiles']['aisle-rack']['planning'],
                                                map_backend='incremental',
                                                virtual_walls=self.cfg['virtual_walls'],
                                                ground_grid_sha256=old['grid']['sha256']))
        uav = plan.flight_site(self.site, track).uav
        self.assertNotIn('prior_grid', uav)
        self.assertNotIn('prior_sha256', uav)
        self.assertEqual(uav['virtual_walls'], self.cfg['virtual_walls'])
        self.assertEqual(old['planning']['prior_grid'], 'prior_grid_rack.bin')
        self.assertNotIn('map_backend', old['planning'])
        self.assertEqual(track['grid'], self.resources('aisle-virtual')[1]['grid'])

    def test_mismatched_resources_and_backend_fail_closed(self):
        for fields in (dict(map_backend='rolling'), dict(map_backend='column'),
                       dict(grid='first'), dict(station_profile='scan'), dict(prior='rack'),
                       dict(start=[0, 0, 0]), dict(control_point_bounds=False)):
            cfg = deepcopy(self.cfg)
            cfg['profiles'][profiles.D05V_PROFILE].update(fields)
            with self.subTest(fields=fields), patch.object(profiles, 'read', return_value=cfg):
                with self.assertRaises(ValueError):
                    self.resources()
        for field in ('grid', 'walls'):
            cfg = deepcopy(self.cfg)
            if field == 'grid':
                cfg['grids']['rack'][1] = '0'*64
            else:
                cfg['virtual_walls']['sha256'] = '0'*64
            with self.subTest(field=field), patch.object(
                    profiles, 'read', side_effect=lambda path: cfg if path == self.path else read(path)):
                with self.assertRaisesRegex(ValueError, '指纹'):
                    self.resources()

    def test_ground_requires_both_sources(self):
        _, track, _ = self.resources()
        x, y, yaw = start = track['points'][0]
        path = [start, [x, y-.2, yaw]]
        require_clear(track, path, self.pnc)
        for key in ('grid', 'virtual_walls'):
            incomplete = deepcopy(track)
            (incomplete if key == 'grid' else incomplete['planning']).pop(key)
            with self.subTest(key=key), self.assertRaisesRegex(ValueError, '车轨核验'):
                require_clear(incomplete, path, self.pnc)
        grid = track['grid']
        grid['sha256'] = '0'*64
        with self.assertRaisesRegex(ValueError, '车轨核验'):
            require_clear(track, path, self.pnc)

    def test_point_profiles_inherit_only_rack_and_ground_grid(self):
        base, old, old_rev = self.resources('aisle-rack')
        revisions = {old_rev}
        self.assertEqual(mn_pace.EGO_STAGES['14'], mn_pace.WALL_STAGES['14'])
        for stage, backend in [('15','incremental'), ('16','rolling'), ('17','concurrent')]:
            code = mn_pace.EGO_STAGES[stage]
            name = profiles.D05_EGO_PROFILES[code]
            self.assertIn(code, aisle.POINT_D05)
            with patch('map_manager.virtual_walls.load', side_effect=AssertionError('点云任务读取了虚拟墙')):
                route, track, revision = self.resources(name)
                require_clear(track, [track['points'][0]]*2, self.pnc)
            self.assertEqual(route, base)
            self.assertEqual(track, dict(old, planning=dict(old['planning'], map_backend=backend,
                                                           ground_grid_sha256=old['grid']['sha256'])))
            revisions.add(revision)
            track.update(terminal_aisle=mn_pace.D05S2C3T, terminal_release=code)
            task = dict(id='uav_mn_four', siteId=sites.BCLEAR, levelEv=True, capturePhotos=True,
                        ugvTrack=track, importDigest=mn_pace.EGO_DIGESTS[code], pace=mn_pace.TIMED.as_dict())
            self.assertEqual(mn_pace.for_task(task), mn_pace.TIMED)
            for bad in (dict(virtual_walls=self.cfg['virtual_walls']), dict(prior_grid='prior_grid_mn.bin'),
                        dict(prior_sha256='0'*64), dict(map_backend='column'), dict(ground_grid_sha256='')):
                with patch.dict(track['planning'], bad), self.assertRaises(ValueError):
                    mn_pace.for_task(task)
            with self.assertRaises(ValueError):
                mn_pace.for_task(dict(task, importDigest=mn_pace.EGO_DIGESTS[mn_pace.WALL_STAGES[stage]]))
        self.assertEqual(len(revisions), 4)

    def test_point_does_not_fall_back_to_mn_or_virtual(self):
        cfg = deepcopy(self.cfg)
        cfg['profiles']['aisle-rack']['prior'] = 'mn'
        with patch.object(profiles, 'read', side_effect=lambda path: cfg if path == self.path else read(path)):
            with self.assertRaisesRegex(ValueError, '点云先验'):
                self.resources(profiles.D05_EGO_PROFILES[mn_pace.D05P15])

    @unittest.skipUnless((Path.home()/'.config/orange-task/terminal/D05P15.orangetask').is_file(),
                         '须在安装点云发行件的隔离 HOME 验证')
    def test_real_point_d05_signatures_bind_original_and_photos(self):
        from import_route import build, loader
        from . import live_map
        original = aisle.read_release(mn_pace.D05S2C3T)
        for code in aisle.POINT_D05:
            with self.subTest(code=code):
                task = aisle.read_release(code)
                self.assertEqual(task, plan.prepare(aisle.point_source(code, original)))
                self.assertEqual(task['stations'], original['stations'])
                self.assertEqual(task['pace'], original['pace'])
                with self.assertRaises(ValueError):
                    aisle.point_source(code, task)
                _, selected = build(task, photos=True)
                self.assertEqual(loader(task, selected)(plan.task_site(task))[1:],
                                 (selected['ugvTrack'], selected['routeRevision']))
                body = dict(profile='ugv', levelEv=True, switchMap=False, siteId=sites.BCLEAR,
                            levelFlight=dict(importDigest=selected['importDigest'], pace=selected['pace']))
                with patch.object(live_map, 'verify_active') as active:
                    with self.assertRaises(ValueError):
                        aisle.check_start(code, body, task)
                    active.assert_not_called()
                    body['levelFlight']['capturePhotos'] = True
                    if code == mn_pace.D05P17:
                        with self.assertRaisesRegex(ValueError, '取消现场测试'):
                            aisle.check_start(code, body, task)
                        active.assert_not_called()
                        continue
                    aisle.check_start(code, body, task)
                    active.assert_called_once_with()

    def test_measured_transform_checks_vertical_axis(self):
        # 名义预检没有 odom，发车前传入的姿态是 NumPy 旋转矩阵。
        _, original, _ = self.resources()
        x, y, _ = original['points'][0]
        u, v = (calib.se2(**self.site.ugv['map_from_ugv_map']) @ [x, y-.5, 0., 1.])[:2]
        point = dict(id='A1', xyz=[u, v, 1.1], yaw_deg=0., hover_s=1.)
        station = dict(id='A', x=u, y=v, yaw_deg=0., targets=[point])
        track = _custom(self.site, original, [station])
        corridor = FourCorridor(plan.flight_site(self.site, track), track, None)
        rotation, translation = np.eye(3), np.array([-u, -v, 0.])
        start = track['points'][0]
        corridor.check(start, odom_from_map=(rotation, translation))
        for vertical in (0., -1., np.nan, np.inf):
            rotation[2, 2] = vertical
            with self.subTest(vertical=vertical), self.assertRaisesRegex(ValueError, '竖直方向无效'):
                corridor.check(start, odom_from_map=(rotation, translation))

    def test_wall_and_raster_each_block_independently(self):
        _, track, _ = self.resources()
        x, y, yaw = start = track['points'][0]
        grid = track['grid']
        # 在墙体允许的起点分别注入未知和占据格。
        i, j = [int((v-o)/grid['resolution']) for v, o in zip([x, y], grid['origin'])]
        for value in (-1, 100):
            grid['data'][j*grid['width']+i] = value
            with self.subTest(value=value), self.assertRaisesRegex(ValueError, '未知或占据'):
                require_clear(track, [start, [x, y-.2, yaw]], self.pnc)
        # 即使车图假设全通，向中排货架横穿仍被虚拟墙拒绝。
        grid['data'] = [0]*len(grid['data'])
        with self.assertRaisesRegex(ValueError, '车轨与 .*冲突'):
            require_clear(track, [start, [x+2., y, yaw]], self.pnc)
