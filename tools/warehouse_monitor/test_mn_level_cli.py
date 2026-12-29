"""1224MN 纯命令行回归。隔离模拟，不接板端或 ROS。"""
from contextlib import redirect_stderr, redirect_stdout
from io import StringIO
import json
from pathlib import Path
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
    def test_unrelated_route_is_never_loaded_or_bound(self):
        site = 'mn_four_level'
        public = cli.catalog(site_id=site)
        original = Path.read_bytes
        for failure in (FileNotFoundError('模拟缺少 28 点路线'), b'planning: ['):
            reads = []
            def broken(path):
                reads.append(path.name)
                if path.name == 'four_28.yaml':
                    if isinstance(failure, Exception):
                        raise failure
                    return failure
                return original(path)

            with patch.object(Path, 'read_bytes', broken):
                for key in (8, cli.ROUNDTRIP):
                    data, selected = cli.selection(key, site, level_ev=True)
                    self.assertEqual(data['tasks'], [selected])
                    self.assertEqual(data['site']['revision'], public['site']['revision'])
                self.assertNotIn('four_28.yaml', reads)
                self.assertNotIn('four_56.yaml', reads)
                degraded = cli.catalog(site_id=site)
                self.assertEqual(degraded['site'], public['site'])
                self.assertEqual(degraded['tasks'][0], public['tasks'][0])
                self.assertTrue(next(t for t in degraded['tasks'] if t['id'] == POINT_TASKS[28])['blocked'])
                for key in (28, 70, 203):
                    with self.assertRaisesRegex(ValueError, '禁止启动'):
                        cli.selection(key, site, level_ev=True)

    def test_grid_and_original_stations(self):
        old, new = load_site('mn_four'), load_site('mn_four_level')
        self.assertNotEqual(old.calibration_sha256, new.calibration_sha256)
        self.assertNotIn(new.site_id, [s['siteId'] for s in site_index()['sites']])
        self.assertEqual(new.uav['map_id'], '1224_MN_single_aisle_leveled')
        seen = {}
        for n, task in POINT_TASKS.items():
            cfg, route, revision = load_four(new, task)
            if n in (15, 42, 56, 203):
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

    def test_full_face_only_with_level_ev_and_standard_pace(self):
        site = 'mn_four_level'
        for name, ev in [('mn_four', True), (site, False)]:
            with self.assertRaisesRegex(ValueError, 'level-ev'):
                cli.selection(203, name, level_ev=ev)
        for mode in ('shadow', 'timing', 'motion', 'fast'):
            with self.assertRaises(ValueError):
                cli.selection(203, site, level_ev=True, pace=cli.Pace(mode))
        for data in (cli.catalog(site_id=site), cli.catalog(site_id=site, include_terminal=True),
                     cli.selection(70, site, level_ev=True)[0]):
            self.assertNotIn(POINT_TASKS[203], [t['id'] for t in data['tasks']])
        _, task = cli.selection(203, site, level_ev=True)
        self.assertFalse(task['capturePhotos'] or task['dllObserver'])
        self.assertNotIn('pace', task)
        self.assertEqual((task['hover'], task['dwell'], task['landVel']), (3., 1., .1))
        self.assertEqual(len(task['stops']), 203)
        self.assertEqual(task['stops'][-1]['name'], 'R01-08')

    def test_full_face_bad_prior_or_window_isolated(self):
        for key, value in [('prior_grid', 'prior_grid_28.bin'), ('prior_sha256', 'bad'),
                           ('ego_center_x_m', 0.), ('ego_center_x_m', 11.), ('local_max_z_m', 6.)]:
            def broken(path):
                obj = read(path)
                if path.name == 'four_203.yaml':
                    obj['planning'][key] = value
                return obj
            with self.subTest(key=key), patch('map_manager.four_stations.read', side_effect=broken):
                with self.assertRaisesRegex(ValueError, '禁止启动'):
                    cli.selection(203, 'mn_four_level', level_ev=True)
                cli.selection(70, 'mn_four_level', level_ev=True)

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

    def test_named_routes_preview_and_mode(self):
        site = 'mn_four_level'
        public = cli.catalog(site_id=site)
        named = set(cli.ROUTE_TASKS.values())
        for data in (public, cli.catalog(site_id=site, include_terminal=True),
                     cli.selection(56, site, level_ev=True)[0]):
            self.assertTrue(named.isdisjoint(t['id'] for t in data['tasks']))
        self.assertEqual(cli.ROUTE_COUNTS, dict(left8=8, left20=20, left28=28, rl16=16, rl56=56))
        with patch.object(cli.board, 'rpc', side_effect=AssertionError), \
                patch.object(cli.board, 'start', side_effect=AssertionError):
            for name, task_id in cli.ROUTE_TASKS.items():
                with self.subTest(name=name):
                    with self.assertRaisesRegex(ValueError, 'mn_four_level'):
                        cli.selection(name, 'mn_four', level_ev=True)
                    data, task = cli.selection(name, site, level_ev=True)
                    self.assertEqual(data['site'], public['site'])
                    self.assertEqual(named.intersection(t['id'] for t in data['tasks']), {task_id})
                    self.assertEqual(task['id'], task_id)
                    self.assertFalse(task['capturePhotos'] or task['dllObserver'])
                    self.assertEqual(len(task['points']), cli.ROUTE_COUNTS[name])
                    args = ['mn_four.py','--site',site,'--level-ev','--route',name,'--preview']
                    with patch('sys.argv', args), redirect_stdout(StringIO()) as out:
                        self.assertEqual(cli.main(), 0)
                    text = out.getvalue()
                    self.assertIn(task['title'], text)
                    self.assertEqual('EGO 膨胀半径 0.30 m，半高 0.20 m' in text, name == 'left20')
                    self.assertNotIn('S29', text)
                    self.assertIn(task['stops'][-1]['name'], text)
                    if name.startswith('rl'):
                        self.assertLess(text.index('第 4 站后同列换面'), text.index('L26-02'))
                    else:
                        self.assertNotIn('同列换面', text)
            for extra in (['--points','8'], ['--roundtrip'], ['--route','right8']):
                argv = ['mn_four.py','--site',site,'--level-ev','--route','left8','--preview',*extra]
                with patch('sys.argv', argv), redirect_stderr(StringIO()), self.assertRaises(SystemExit):
                    cli.main()

    def test_left20_requires_valid_inflation_without_affecting_other_routes(self):
        for value in (None, {}, dict(nav_radius_m=.3,nav_half_height_m=0),
                      dict(nav_radius_m=float('nan'),nav_half_height_m=.2)):
            def broken(path):
                data = read(path)
                if path.name == 'four_left.yaml':
                    data['left20_inflation'] = value
                return data
            with self.subTest(value=value), patch('map_manager.four_stations.read',side_effect=broken):
                with self.assertRaisesRegex(ValueError, '膨胀半径'):
                    cli.selection('left20', 'mn_four_level', level_ev=True)
                cli.selection('left8', 'mn_four_level', level_ev=True)

    def test_left_calibration_cannot_disable_old_routes(self):
        def broken(path):
            data = read(path)
            if path.name == 'four_left.yaml':
                data['calibration_sha256'] = '0'*64
            return data
        with patch('map_manager.four_stations.read', side_effect=broken):
            for name in ('left8','rl56'):
                with self.assertRaisesRegex(ValueError, '左排标定'):
                    cli.selection(name, 'mn_four_level', level_ev=True)
            cli.selection(56, 'mn_four_level', level_ev=True)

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
            for target, task_id in cli.PATROL_TASKS.items():
                with self.subTest(target=target), simulation('mn_four_level') as api, redirect_stdout(StringIO()):
                    stop, rpc = Event(), api.rpc
                    calls = []
                    def observe(verb, body):
                        calls.append(verb)
                        self.assertLess(len(calls), 320 if target == 203 else 120)
                        view = rpc(verb, body)
                        if view.get('recent') and view['state'] == 'ready':
                            stop.set()
                        return view
                    with patch.object(api, 'rpc', observe):
                        self.assertEqual(cli.run(target, stop, api, cli.Display(True), 'mn_four_level',
                                                 level_ev=task_id in cli.LEVEL_ONLY_TASKS), 0)
                    self.assertEqual([v for v in calls if v != 'status'], ['prepare', 'submit', 'down'])
                    record = json.loads(next(api.app.folder.glob('flight_*.json')).read_text())
                    self.assertEqual(record['map_id'], '1224_MN_single_aisle_leveled')
                    self.assertEqual(record['parameters']['heightFrame'], 'uav_map')
                    self.assertFalse(record['parameters']['capturePhotos'])
                    self.assertEqual(api.hw.executions, [task_id])
                    if target == 56:
                        self.assertEqual(record['track']['labels'][-1], 'S02')
                    if target == 203:
                        phases = [p['phase'] for p in record['phases']]
                        self.assertEqual(phases.count('POINT_DONE'), 203)
                        self.assertEqual(phases.count('STATION'), 28)
                        i = phases.index('ROOF_ALIGN')
                        self.assertEqual(phases[i-7:i], ['POINT_DONE']+['RETURN_ROW']*6)
                        self.assertEqual([p['name'] for p in record['track']['return_via']],
                                         [f'R01-{n:02}' for n in range(7,1,-1)])
                    if target in cli.ROUTE_TASKS:
                        track, params = record['track'], record['parameters']
                        self.assertEqual(record['test'], task_id)
                        self.assertTrue(record['level_ev'])
                        self.assertEqual(track['planning']['press_policy'], 'fast_depth')
                        phases = [p['phase'] for p in record['phases']]
                        self.assertEqual(phases.count('POINT_DONE'), cli.ROUTE_COUNTS[target])
                        self.assertEqual(phases.count('TAKEOFF'), 1)
                        self.assertEqual(phases.count('ROOF_ALIGN'), 1)
                        both = target.startswith('rl')
                        self.assertEqual(phases.count('CROSSOVER'), 3 if both else 0)
                        self.assertEqual(set(params['rowsByFace']), {'R','L'} if both else {'L'})
                        self.assertEqual(params['rows'], params['rowsByFace']['R' if both else 'L'])
                        for face, rows in params['rowsByFace'].items():
                            station = next(s for s in track['stations'] if s['name'].startswith(face))
                            self.assertEqual(rows, [p['uav_map'][2] for p in station['targets']])
                        if both:
                            self.assertEqual(track['crossover'], dict(after=3, relative_yaw_deg=90.))
                            self.assertEqual(track['labels'][4:6], ['R26','L26'])
                            self.assertNotEqual(params['rowsByFace']['R'], params['rowsByFace']['L'])
                            start = phases.index('CROSSOVER')
                            self.assertEqual(phases[:start].count('POINT_DONE'), cli.ROUTE_COUNTS[target]//2)
                            self.assertEqual(phases[start:start+7],
                                             ['CROSSOVER','CROSSOVER_DONE','CROSSOVER','CROSSOVER_DONE',
                                              'CROSSOVER','STATION','POINT_DONE'])
                            for n, action in enumerate(cli.CROSSING):
                                step = record['phases'][start+2*n]['message']
                                self.assertEqual(step, f'R26 → L26 · {n+1}/3 {action}')
                        else:
                            self.assertNotIn('crossover', track)
                    owner = api.STATE/'mn_four.json'
                    view = dict(state='ready', siteId='mn_four_level', session=api.session)
                    with self.assertRaisesRegex(ValueError, '场地'):
                        cli.bind_trip(target, stop, api, cli.Display(True), view, owner, 'mn_four')
