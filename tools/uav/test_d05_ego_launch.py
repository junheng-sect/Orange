"""14 至 19 号启动参数、地图回读和 Noetic launch 静态解析。不会创建 ROS 节点。"""
from contextlib import contextmanager
import json
import os
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[1]))
from tools.orange_task import aisle, plan
from tools.uav import mn_pace as pace
from tools.uav.missions.four_route import (check_d05s2c3, check_long_flight, ego_launch_args,
                                          verify_map_launch)
from tools.uav.missions.roof_route import controller_config


def fixture(stage, code=None):
    code = code or pace.EGO_STAGES[stage]
    site = plan.load_site(pace.EGO_SITES[code], validate_routes=False, allow_unbound=True)
    _, track, _ = plan.resources(site, plan.EGO_PROFILES[code])
    track.update(terminal_aisle=pace.D05S2C3T, terminal_release=code,
                 stations=[dict(targets=[{}]*7)]*8, labels=['', '首站', '末站'])
    if code in pace.LONG_RELEASES:
        # 不依赖私有签名件的地图读回测试。站序与签名原件的逐点比对另测。
        last = 29 if stage == '18' else 58
        track.update(imported=True, track_id=site.site_id+'_import', stations=[])
        for n in range(1, last+1):
            up = n % 2 == (1 if stage == '18' or n <= 25 else 0)
            targets = [dict(xyz=[0., 0., z], yaw_deg=0., hover_s=1. if z in (2,8) else .5)
                       for z in (range(2,9) if up else range(8,1,-1))]
            station = dict(targets=targets)
            if n == last or (stage == '19' and n == 25):
                station['exit_via'] = targets[-2::-1]
            if stage == '19' and n == 29:
                station['turns'] = True
            track['points'].append([float(n), 0., 0.])
            track['stations'].append(station)
    task = dict(id='uav_mn_four', siteId=site.site_id, levelEv=True, capturePhotos=stage not in ('18','19'),
                pace=pace.TIMED.as_dict(), importDigest=aisle.RELEASES[code], ugvTrack=track)
    return plan.flight_site(site, track), task


class StageModes(unittest.TestCase):
    def test_stage_readbacks(self):
        stages = set(pace.EGO_STAGES.items()) | set(pace.WALL_STAGES.items())
        for stage, code in sorted(stages):
            with self.subTest(stage=stage, release=code):
                site, task = fixture(stage, code)
                track = task['ugvTrack']
                planning = track['planning']
                args = ego_launch_args(task)
                rolling = stage in ('16', '17', '18', '19')
                ceiling = 6. if code == pace.S203E18 else 7.5
                modes = dict(incremental=stage != '14', rolling=rolling,
                             concurrent=stage == '17' or code in (pace.S203E18, pace.D07E19),
                             column_inflation=stage == '14')
                grid = dict(map_size_x=16. if rolling else 40., map_size_y=16. if rolling else 17.,
                            map_center_x=0. if rolling else 10., map_size_z=ceiling+1., resolution=.1,
                            ground_height=-1., virtual_ceil_height=ceiling, nav_radius=.4, nav_half_height=.3,
                            prior_grid_file='', prior_map_sha256=site.uav['map_sha256'])
                if code in pace.POINT_RELEASES:
                    file, sha = pace.POINT_PRIORS[site.site_id]
                    self.assertNotIn('virtual_walls', planning)
                    self.assertIn('prior_grid_sha256:='+sha, args)
                    grid.update(prior_grid_file=str(site.mapping/file), prior_grid_active_sha256=sha,
                                prior_grid_sha256=sha, virtual_walls_file='', virtual_walls_sha256='',
                                virtual_walls_active_sha256='')
                    active = '/map_manager/prior_grid_active_sha256'
                else:
                    walls = planning['virtual_walls']
                    sha = walls['sha256']
                    grid.update(virtual_walls_file=str(plan.ROOT/walls['file']),
                                virtual_walls_active_sha256=sha, virtual_walls_sha256=sha)
                    active = '/map_manager/virtual_walls_active_sha256'
                if not rolling:
                    grid['map_center_x_active'] = 10.
                layers = 'column_inflation_layers' if stage == '14' else 'incremental_layers'
                grid[layers] = 70 if code == pace.S203E18 else 85
                for key, value in modes.items():
                    self.assertEqual(key+':=true' in args, value)
                    grid[key] = grid[key+'_active'] = value
                self.assertEqual([a for a in args if a.startswith('d05_concurrent_release:=')],
                                 ['d05_concurrent_release:='+code] if modes['concurrent'] else [])
                self.assertEqual([a for a in args if a.startswith('rolling_release:=')],
                                 ['rolling_release:='+code] if code in (pace.S203P18, pace.D07P19) else [])
                folder = Path('/test')
                cfg = dict(controller_config(site), press_policy=track['planning']['press_policy'])
                params = {'/uav/loaded_config': dict(cfg, path=str(folder/'uav.yaml')),
                          '/uav/_ego/config': cfg, '/uav_ego/grid_map': grid,
                          '/map_manager/virtual_walls_active_sha256': '', active: sha}
                check_long_flight(site, track, folder, params.get)
                changes = {k+s: not v for k, v in modes.items() for s in ('', '_active')}
                changes.update({layers: 64, 'map_size_x': 20., 'map_center_x_active': 7.,
                                'prior_grid_file': 'prior_grid.bin', 'virtual_walls_active_sha256': 'wrong'})
                if code in pace.POINT_RELEASES:
                    changes.update(prior_grid_sha256='wrong', prior_grid_active_sha256='',
                                   virtual_walls_file='wrong', virtual_walls_sha256='wrong')
                    with patch.dict(params, {'/map_manager/virtual_walls_active_sha256': sha}), self.assertRaises(ValueError):
                        check_long_flight(site, track, folder, params.get)
                    with patch.dict(planning, virtual_walls={'sha256': sha}), self.assertRaises(ValueError):
                        ego_launch_args(task)
                    grid.pop('prior_grid_active_sha256')
                    with self.assertRaises(ValueError):
                        check_long_flight(site, track, folder, params.get)
                    grid['prior_grid_active_sha256'] = sha
                else:
                    changes.update(prior_grid_active_sha256='wrong', prior_grid_sha256='wrong')
                with patch.dict(params, {active: ''}), self.assertRaises(ValueError):
                    check_long_flight(site, track, folder, params.get)
                for key, value in changes.items():
                    with self.subTest(key=key), patch.dict(grid, {key: value}), self.assertRaises(ValueError):
                        check_long_flight(site, track, folder, params.get)
                with patch.dict(track['grid'], sha256='wrong'), self.assertRaises(ValueError):
                    check_long_flight(site, track, folder, params.get)
                with patch.dict(task, importDigest=pace.D05S2C3T_DIGEST), self.assertRaises(ValueError):
                    ego_launch_args(task)

    def test_concurrent_requires_dedicated_release(self):
        for stage in ('14', '15', '16', '17', '18', '19'):
            _, task = fixture(stage)
            task['ugvTrack']['planning']['map_backend'] = 'concurrent'
            task['capturePhotos'] = stage in ('18', '19')
            with self.assertRaises(ValueError):
                ego_launch_args(task)
        with self.assertRaises(ValueError):
            ego_launch_args(dict(ugvTrack=dict(planning=dict(map_backend='concurrent'))))

    def test_long_route_requires_recovery_and_correct_turn(self):
        for stage in ('18', '19'):
            _, task = fixture(stage)
            track = task['ugvTrack']
            with patch.dict(track['planning'], map_backend='concurrent'), self.assertRaises(ValueError):
                ego_launch_args(task)
            for station in track['stations']:
                if 'exit_via' in station:
                    with patch.dict(station, exit_via=station['exit_via'][:-1]), self.assertRaises(ValueError):
                        ego_launch_args(task)
            with patch.dict(track['stations'][28], turns=stage == '18'), self.assertRaises(ValueError):
                ego_launch_args(task)
            with patch.dict(track['stations'][0]['targets'][1], hover_s=1.), self.assertRaises(ValueError):
                ego_launch_args(task)
            with patch.dict(track, return_via=track['stations'][-1]['exit_via']), self.assertRaises(ValueError):
                ego_launch_args(task)

    def test_signed_full_scan_route_and_prepare(self):
        from import_route import build
        for code in (pace.D05P17, pace.S203P18, pace.D07P19, pace.S203E18, pace.D07E19):
            with self.subTest(code=code):
                if not (Path.home()/'.config/orange-task/terminal'/(code+'.orangetask')).is_file():
                    self.skipTest('隔离 HOME 内未安装整面任务')
                signed = aisle.read_release(code)
                _, task = build(signed, photos=code == pace.D05P17)
                track = task['ugvTrack']
                check_d05s2c3(track)
                if code in pace.LONG_RELEASES:
                    with patch.dict(track, stations=[*track['stations'][2:4], *track['stations'][:2],
                                                    *track['stations'][4:]]), self.assertRaises(ValueError):
                        check_d05s2c3(track)
                with prepared(signed, task) as (folder, record):
                    planning = track['planning']
                    if code in pace.POINT_RELEASES:
                        site = plan.task_site(signed)
                        args = [code, str(folder/'uav.yaml'), '', '', '', planning['ego_ceil_z_m'],
                                str(site.mapping/planning['prior_grid']), planning['prior_sha256'], str(site.mapping)]
                    else:
                        walls = planning['virtual_walls']
                        args = [code, str(folder/'uav.yaml'), walls['sha256'], signed['mapSha256'],
                                str(plan.ROOT/walls['file']), planning['ego_ceil_z_m']]
                    serial = code in (pace.S203P18, pace.D07P19)
                    mode = 'rolling' if serial else 'concurrent'
                    self.assertEqual(verify_map_launch(mode, *args), 'false' if serial else 'true')
                    with self.assertRaises(ValueError):
                        verify_map_launch('concurrent' if serial else 'rolling', *args)
                    for i in range(len(args)):
                        bad = 5. if i == 5 else 'wrong'
                        with self.assertRaises(ValueError):
                            verify_map_launch(mode, *args[:i],bad,*args[i+1:])
                    for section, change in [('parameters', dict(capturePhotos=not task['capturePhotos'])),
                                            ('track', dict(grid_sha256='incorrect')),
                                            ('track', dict(stations=track['stations'][:-1])),
                                            ('track', dict(terminal_release='D05E17'))]:
                        with patch.dict(record[section], change):
                            (folder/'flight_uav_mn_four.json').write_text(json.dumps(record))
                            with self.assertRaises(ValueError):
                                verify_map_launch(mode, *args)


@contextmanager
def prepared(signed, task):
    track = task['ugvTrack']
    with tempfile.TemporaryDirectory() as tmp, patch.dict(os.environ,
            ORANGE_TRIP_FOLDER=tmp, ORANGE_BASE_SESSION='test', ORANGE_MN_TASK=task['id'],
            ORANGE_MN_PACE=json.dumps(task['pace']), ORANGE_SITE=task['siteId'],
            ORANGE_LEVEL_EV='1', ORANGE_IMPORT_DIGEST=task['importDigest']):
        folder = Path(tmp)
        (folder/'uav.yaml').write_bytes((HERE/'uav.yaml').read_bytes())
        (folder/'import_task.json').write_text(json.dumps(signed))
        snap = {k: track[k] for k in ('points','labels','stations','terminal_aisle','terminal_release','planning')}
        snap.update(grid_sha256=track['grid']['sha256'])
        if 'virtual_walls' in track['planning']:
            snap['virtual_walls_sha256'] = track['planning']['virtual_walls']['sha256']
        record = dict(test=task['id'], level_ev=True, site_id=task['siteId'], session_id='test',
                      phases=[dict(phase='PREPARE')], end='RUNNING', parameters=dict(capturePhotos=task['capturePhotos']),
                      map_sha256=signed['mapSha256'], import_digest=task['importDigest'], track=snap)
        (folder/'flight_uav_mn_four.json').write_text(json.dumps(record))
        yield folder, record


class StaticLaunch(unittest.TestCase):
    def setUp(self):
        try:
            import roslaunch
        except ImportError:
            self.skipTest('只在断网 Noetic 环境中静态解析 launch')
        self.launch = roslaunch

    def parse(self, *args):
        cfg = self.launch.config.ROSLaunchConfig()
        self.launch.xmlloader.XmlLoader().load(str(HERE/'uav.launch'), cfg, argv=list(args), verbose=False)
        self.assertFalse(cfg.config_errors)
        return cfg.params['/uav_ego/grid_map/concurrent'].value

    def test_output_default_offline_and_unauthorized(self):
        self.assertIs(self.parse('enable_output:=true'), False)
        self.assertIs(self.parse('concurrent:=true', 'enable_output:=false',
                                 'incremental:=true', 'rolling:=true'), True)
        with patch.dict(os.environ, ORANGE_IMPORT_DIGEST=''), self.assertRaises(self.launch.RLException):
            self.parse('enable_output:=true', 'concurrent:=true')

    def test_signed_output_parse_only(self):
        for release in sorted(pace.GUARDED_RELEASES):
            with self.subTest(release=release):
                path = aisle.EGO_FILE if release == 'D05E17' else release+'.orangetask'
                if not (Path.home()/'.config/orange-task/terminal'/path).is_file():
                    self.skipTest('隔离 HOME 内未安装本地验签件')
                self._check_signed_output(release)

    def _check_signed_output(self, release):
        from import_route import build
        signed = aisle.read_release(release)
        _, task = build(signed, photos=release not in pace.LONG_RELEASES)
        planning = task['ugvTrack']['planning']
        with prepared(signed, task) as (folder, _):
            path = folder/'uav.yaml'
            args = ['enable_output:=true', 'relative_follow:=true', 'mn_pace:=d05s2c3t',
                    'uav_speed_level:=2', 'config:='+str(path), *ego_launch_args(task)]
            if release in pace.POINT_RELEASES:
                site = plan.task_site(signed)
                args.extend(['map_dir:='+str(site.mapping), 'prior_grid_file:='+str(site.mapping/planning['prior_grid'])])
                with self.assertRaises(self.launch.RLException):
                    self.parse(*(a for a in args if not a.startswith('prior_grid_sha256:=')))
                with self.assertRaises(self.launch.RLException):
                    self.parse(*args, 'virtual_walls_sha256:='+'a'*64)
            else:
                walls = planning['virtual_walls']
                args.extend(['virtual_map_sha256:='+signed['mapSha256'], 'virtual_walls_file:='+str(plan.ROOT/walls['file']),
                             'virtual_walls_sha256:='+walls['sha256']])
            serial = release in (pace.S203P18, pace.D07P19)
            self.assertIs(self.parse(*args), not serial)
            if serial:
                for extra in ('concurrent:=true', 'd05_concurrent_release:='+release):
                    with self.assertRaises(self.launch.RLException):
                        self.parse(*args, extra)
                with patch.dict(os.environ, ORANGE_BASE_SESSION=''), self.assertRaises(self.launch.RLException):
                    self.parse(*args)
            option = 'rolling_release:=' if serial else 'd05_concurrent_release:='
            for bad in ('rolling:=true', 'incremental:=true', option+release):
                with self.subTest(bad=bad), self.assertRaises(self.launch.RLException):
                    self.parse(*(a for a in args if a != bad))
            with patch.dict(os.environ, ORANGE_BASE_SESSION='another'), self.assertRaises(self.launch.RLException):
                self.parse(*args)
            (folder/'import_task.json').write_text('{}')
            with self.assertRaises(self.launch.RLException):
                self.parse(*args)
