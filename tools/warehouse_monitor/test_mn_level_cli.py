"""1224MN 纯命令行回归。隔离模拟，不接板端或 ROS。"""
from contextlib import redirect_stdout
from io import StringIO
import json
from threading import Event
import unittest
from unittest.mock import patch

import numpy as np

import mn_four as cli
from mn_four_sim import simulation
from console_protocol import site_index
from map_manager.four_stations import load_four, POINT_TASKS
from map_manager.site import load_site
from map_manager.validator import read


class LevelCLI(unittest.TestCase):
    def test_grid_and_original_stations(self):
        old, new = load_site('mn_four'), load_site('mn_four_level')
        self.assertNotEqual(old.calibration_sha256, new.calibration_sha256)
        self.assertNotIn(new.site_id, [s['siteId'] for s in site_index()['sites']])
        self.assertEqual(new.uav['map_id'], '1224_MN_single_aisle_leveled')
        seen = {}
        for n, task in POINT_TASKS.items():
            cfg, route, revision = load_four(new, task)
            if n in (15, 42, 56):
                with self.assertRaisesRegex(ValueError, 'mn_four_level'):
                    load_four(old, task)
                continue
            _, original, before = load_four(old, task)
            self.assertNotEqual(revision, before)
            self.assertEqual(route['points'], original['points'])
            self.assertEqual(route['yaw_deg'], original['yaw_deg'])
            stations = route['stations']
            self.assertEqual(sum(len(s['targets']) for s in stations), n)
            for i, (a, b) in enumerate(zip(stations, original['stations'])):
                self.assertEqual([t['name'] for t in a['targets']], [t['name'] for t in b['targets']])
                xy = a['targets'][0]['uav_map'][:2]
                if i:
                    prev = stations[i-1]['targets'][0]['uav_map'][:2]
                    self.assertAlmostEqual(np.linalg.norm(np.subtract(xy, prev)), 1.02, places=8)
                for t in a['targets']:
                    self.assertEqual(t['uav_map'][:2], xy)
                    row = int(t['name'][-2:])
                    z = t['uav_map'][2]
                    self.assertEqual(z, seen.setdefault(row, z))
                    self.assertAlmostEqual(z, cfg['row02_uav_map_z_m']+(row-2)*.76, places=8)
            self.assertEqual(cli.selection(n)[1]['heightFrame'], 'agl')
            self.assertEqual(cli.selection(n, new.site_id)[1]['heightFrame'], 'uav_map')

    def test_sparse_uses_only_bound_level_session(self):
        site = 'mn_four_level'
        public = cli.catalog(site_id=site)
        normal = cli.catalog(site_id=site, include_terminal=True)
        sparse = {POINT_TASKS[n] for n in (15, 42)}
        for data in (public, normal, cli.selection(70, site, level_ev=True)[0]):
            self.assertTrue(sparse.isdisjoint(t['id'] for t in data['tasks']))
        for n, last in [(15,'R21-07'), (42,'R03-03')]:
            with self.assertRaisesRegex(ValueError, 'level-ev'):
                cli.selection(n, site)
            with self.assertRaisesRegex(ValueError, 'mn_four_level'):
                cli.selection(n, 'mn_four', level_ev=True)
            data, task = cli.selection(n, site, level_ev=True)
            self.assertEqual(data['site'], public['site'])
            self.assertEqual(sparse.intersection(t['id'] for t in data['tasks']), {POINT_TASKS[n]})
            self.assertEqual(task['stops'][-1]['name'], last)
            self.assertEqual(task['heightFrame'], 'uav_map')
            self.assertFalse(task['dllObserver'])
            self.assertFalse(task['capturePhotos'])
            np.testing.assert_allclose(task['rows'], [1.697457975,3.217457975,4.737457975])
            stations = task['ugvTrack']['stations']
            for a,b in zip(stations, stations[1:]):
                start, end = a['targets'][-1]['uav_map'], b['targets'][0]['uav_map']
                self.assertEqual(start[2], end[2])
                self.assertAlmostEqual(np.linalg.norm(np.subtract(end,start)), 2.04, places=8)

    def test_invalid_sparse_window_blocks_only_selected_task(self):
        for key, value in [('local_half_y_m',8.),('ego_size_y_m',None),('press_policy','standard'),
                           ('prior_sha256','0'*64),('local_max_x_m',30.),('local_max_z_m',5.)]:
            def broken(path):
                obj = read(path)
                if path.name == 'four_42.yaml':
                    obj['planning'][key] = value
                return obj
            with self.subTest(key=key), patch('map_manager.four_stations.read',side_effect=broken):
                with self.assertRaisesRegex(ValueError, '禁止启动'):
                    cli.selection(42, 'mn_four_level', level_ev=True)
                cli.selection(15, 'mn_four_level', level_ev=True)

    def test_56_level_terminal_only(self):
        with self.assertRaisesRegex(ValueError, 'mn_four_level'):
            cli.selection(56)
        terminal, task = cli.selection(56, 'mn_four_level')
        self.assertEqual(task['heightFrame'], 'uav_map')
        self.assertEqual(task['stops'][-1]['name'], 'R02-02')
        self.assertFalse(task['dllObserver'])
        public = cli.catalog(site_id='mn_four_level')
        self.assertEqual(public['site'], terminal['site'])
        request = dict(protocol=cli.PROTOCOL, session='a'*32, id='b'*32, taskId=task['id'],
                       revision=task['revision'], mapKey=task['mapKey'], confirmed=True)
        for verb in ('prepare','submit'):
            self.assertEqual(cli.validate(terminal, verb, request), task)
            with self.assertRaisesRegex(ValueError, '请选择新版任务'):
                cli.validate(public, verb, request)
        for k,v in [('prior_sha256','0'*64), ('press_policy','standard'), ('local_max_x_m',30.),
                    ('local_max_z_m',3.), ('ego_ceil_z_m',None)]:
            def broken(path):
                obj = read(path)
                if path.name == 'four_56.yaml':
                    obj['planning'][k] = v
                return obj
            with self.subTest(key=k), patch('map_manager.four_stations.read',side_effect=broken):
                with self.assertRaisesRegex(ValueError, '禁止启动'):
                    cli.selection(56, 'mn_four_level')
                self.assertEqual(public, cli.catalog(site_id='mn_four_level'))

    def test_invalid_height_modes(self):
        from map_manager import four_stations
        site = load_site('mn_four_level')
        normal = four_stations.read
        for extra in (dict(floor_uv_plane=[0, 0, 0]), dict(row_spacing_m=0), dict(row02_uav_map_z_m=None)):
            def invalid(path):
                obj = normal(path)
                if path == site.paths['four_stations']:
                    obj.update(extra)
                return obj
            with patch.object(four_stations, 'read', invalid), self.assertRaises(ValueError):
                load_four(site)

    def test_old_and_level_routes_are_not_interchangeable(self):
        from dataclasses import replace
        old, level = load_site('mn_four'), load_site('mn_four_level')
        for site, other in [(old, level), (level, old)]:
            paths = dict(site.paths, four_stations=other.paths['four_stations'])
            with self.assertRaisesRegex(ValueError, '高度坐标系'):
                load_four(replace(site, paths=paths))

    def test_preview_has_no_board_io(self):
        text = StringIO()
        with patch.object(cli.board, 'rpc', side_effect=AssertionError), \
                patch.object(cli.board, 'start', side_effect=AssertionError), \
                patch.object(cli.sys, 'argv', ['mn_four.py', '--preview', '--points', '70',
                                              '--site', 'mn_four_level']), redirect_stdout(text):
            self.assertEqual(cli.main(), 0)
        self.assertIn('1224MN 单走廊调平', text.getvalue())
        self.assertIn('R20-02', text.getvalue())

    def test_switch_and_simulation(self):
        with patch.object(cli.board, 'rpc', side_effect=AssertionError), \
                patch.object(cli.board, 'start', side_effect=AssertionError), patch.object(cli.time, 'sleep'):
            for count in POINT_TASKS:
                with self.subTest(count=count), simulation('mn_four_level') as api, redirect_stdout(StringIO()):
                    stop, rpc = Event(), api.rpc
                    calls = []
                    def observe(verb, body):
                        calls.append(verb)
                        self.assertLess(len(calls), 120)
                        view = rpc(verb, body)
                        if view.get('recent') and view['state'] == 'ready':
                            stop.set()
                        return view
                    with patch.object(api, 'rpc', observe):
                        self.assertEqual(cli.run(count, stop, api, cli.Display(True), 'mn_four_level',
                                                 level_ev=count in (15,42)), 0)
                    self.assertEqual([v for v in calls if v != 'status'], ['prepare', 'submit', 'down'])
                    record = json.loads(next(api.app.folder.glob('flight_*.json')).read_text())
                    self.assertEqual(record['map_id'], '1224_MN_single_aisle_leveled')
                    self.assertEqual(record['parameters']['heightFrame'], 'uav_map')
                    self.assertFalse(record['parameters']['capturePhotos'])
                    if count == 56:
                        self.assertEqual(record['track']['labels'][-1], 'S02')
                        self.assertEqual(api.hw.executions, ['uav_mn_four_56'])
                    owner = api.STATE/'mn_four.json'
                    view = dict(state='ready', siteId='mn_four_level', session=api.session)
                    with self.assertRaisesRegex(ValueError, '场地'):
                        cli.bind_trip(count, stop, api, cli.Display(True), view, owner, 'mn_four')
