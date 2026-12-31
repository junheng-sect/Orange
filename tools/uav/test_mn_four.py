"""MN 四站闭环测试。ROS 只替换传输，保留车端回执匹配、停稳计时和任务动作。"""
from contextlib import contextmanager
import itertools
import json
import os
import math
from pathlib import Path
import sys
import tempfile
import time
from types import SimpleNamespace as NS
import unittest
from unittest.mock import Mock, patch

import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
sys.path[:0] = [str(HERE), str(HERE/'missions'), str(ROOT)]
for pkg in ('drivers/ugv_bridge', 'localization/map_manager', 'localization/uav_mapping', 'navigation/orange_gates'):
    sys.path.append(str(ROOT/'src'/pkg/'src'))
from map_manager.site import load_site
from map_manager.four_stations import (FOUR, FOUR_15, FOUR_20, FOUR_28, FOUR_40, FOUR_42, FOUR_56,
                                       FOUR_70, FOUR_203, SPARSE_TASKS, ROUTE_TASKS, load_four, flight_site)
from ugv_bridge import ros_client
from four_route import FourCorridor, StationCar, approach, check_long_flight, crossing_goal
from skills import MissionContext, PilotTakeover
from base_inputs import Inputs
from tools.uav.four_prior import combine, nominal_mask, pass_counts
from orange_gates import DIGEST, LIMITS
import mission_mn_four as task


def receipt(token, state, *, count=0):
    frames = LIMITS['ugv']['mn_obstacle_frames']
    if state == 'OBSTACLE':
        count = frames
    first, last = (100, 99+count) if count else (0, 123 if token else 0)
    return f'mn1 {token} {state} {frames} {DIGEST} {count} {first} {last}'


class FourStations(unittest.TestCase):
    def setUp(self):
        self.site = load_site('mn_four')
        self.cfg, self.track, _ = load_four(self.site)
        self.folder = folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        path = Path(folder.name)/'prior'
        path.write_bytes(b'EGO_PRIOR_1 uav_map 0.05 -3 -2 -1 140 90 90\n' + bytes([1])*(140*90*90))
        self.c = FourCorridor(self.site, self.track, path)
        self.start = self.track['points'][0]
        self.task = FOUR

    def use_high_route(self):
        self.task = FOUR_28
        self.cfg, self.track, _ = load_four(self.site, self.task)
        path = Path(self.folder.name)/'high'
        path.write_bytes(b'EGO_PRIOR_1 uav_map 0.05 -3 -2 -1 140 90 150\n' + bytes([1])*(140*90*150))
        self.c = FourCorridor(flight_site(self.site,self.track), self.track, path)

    def use_ten_stations(self):
        self.task = FOUR_20
        self.cfg, self.track, _ = load_four(self.site, self.task)
        path = Path(self.folder.name)/'ten'
        path.write_bytes(b'EGO_PRIOR_1 uav_map 0.05 -3 -2 -1 250 90 90\n' + bytes([1])*(250*90*90))
        self.c = FourCorridor(self.site, self.track, path)

    def use_long_route(self):
        self.task = FOUR_40
        self.cfg, self.track, _ = load_four(self.site, self.task)
        path = Path(self.folder.name)/'long'
        path.write_bytes(b'EGO_PRIOR_1 uav_map 0.05 -3 -2 -1 460 100 90\n'+bytes([1])*(460*100*90))
        site = flight_site(self.site, self.track)
        self.c = FourCorridor(site, self.track, path)
        return site

    def use_seventy(self):
        self.task = FOUR_70
        self.cfg, self.track, _ = load_four(self.site, self.task)
        path = Path(self.folder.name)/'ten-high'
        path.write_bytes(b'EGO_PRIOR_1 uav_map 0.05 -3 -2 -1 250 90 150\n'+bytes([1])*(250*90*150))
        site = flight_site(self.site, self.track)
        self.c = FourCorridor(site, self.track, path)
        return site

    def use_fifty_six(self):
        self.site, self.task = load_site('mn_four_level'), FOUR_56
        self.cfg, self.track, _ = load_four(self.site, self.task)
        self.start = self.track['points'][0]
        path = Path(self.folder.name)/'long-low'
        path.write_bytes(b'EGO_PRIOR_1 uav_map 0.05 -3 -2 -1 620 110 90\n'+bytes([1])*(620*110*90))
        site = flight_site(self.site, self.track)
        self.c = FourCorridor(site, self.track, path)
        return site

    def use_level_route(self, task_id):
        self.site, self.task = load_site('mn_four_level'), task_id
        self.cfg, self.track, _ = load_four(self.site, self.task)
        self.start = self.track['points'][0]
        path = Path(self.folder.name)/'level-prior'
        path.write_bytes(b'EGO_PRIOR_1 uav_map 0.05 -3 -2 -1 640 110 150\n'+bytes([1])*(640*110*150))
        site = flight_site(self.site, self.track)
        self.c = FourCorridor(site, self.track, path)
        return site

    def test_left_and_two_face_routes(self):
        for key, last, high, both in [('left8',26,False,False), ('left20',20,False,False),
                                      ('left28',26,True,False), ('rl16',26,False,True), ('rl56',26,True,True)]:
            with self.subTest(key=key):
                site = self.use_level_route(ROUTE_TASKS[key])
                t = self.track
                baseline = load_four(self.site, FOUR_70 if high else FOUR_56)[1]
                expected_plan = dict(baseline['planning'])
                if key == 'left20':
                    expected_plan.update(nav_radius_m=.30, nav_half_height_m=.20)
                self.assertEqual(t['planning'], expected_plan)
                self.assertEqual(site.uav['prior_grid'], 'prior_grid_28.bin' if high else 'prior_grid_20.bin')
                self.assertTrue(t['check_roof_volume'])
                self.assertEqual(t['station_profile'], 'scan')
                self.assertEqual(self.c.cfg['press_policy'], 'fast_depth')
                cols = list(range(29, last-1, -1))
                names = ([f'R{k}' for k in cols]+[f'L{k}' for k in reversed(cols)] if both
                         else [f'L{k}' for k in cols])
                self.assertEqual(t['labels'], ['点 1']+names)
                self.assertAlmostEqual(t['length_m'], 6.844390749 if both else (29-last)*1.02)
                self.assertTrue(self.simulate())
                expected = []
                for i, (name, station) in enumerate(zip(names, t['stations'])):
                    left = name.startswith('L')
                    rows = range(2,9 if high else 4)
                    expected.extend(f'{name}-{r:02}' for r in (rows if i%2 == 0 else reversed(rows)))
                    self.assertAlmostEqual(station['yaw_deg'], -179.462203715 if left else .537796285)
                    if not left:
                        self.assertEqual(station['targets'], baseline['stations'][i]['targets'])
                        self.assertEqual(t['points'][i+1], baseline['points'][i+1])
                    for p in station['targets']:
                        if left:
                            row = int(p['name'][-2:])
                            self.assertAlmostEqual(p['uav_map'][2], .914145088+(row-2)*.73)
                        self.assertIn((*p['xyz'], station['yaw_deg']), [c.args for c in self.uav.goto.call_args_list])
                self.assertEqual(self.points, expected)
                self.assertEqual(self.events.count('arm'), 1)
                self.assertEqual(self.events.count('AUTO'), 1)
                self.assertEqual(self.events.count('record'), 1)
                self.assertEqual([c.args[0] for c in self.uav.hover.call_args_list], [3.]+[1.]*len(expected))
                self.assertEqual(self.car.goal, tuple(t['points'][-1]))
                self.assertEqual(self.car.gate.xy_m,.05)
                self.assertFalse(self.photos)
                self.uav.return_to_roof.assert_called_once_with(
                    (0.,0.,.45), 0., 1.068580007, height_frame='map', precision=True)
                self.uav.land.assert_called_once_with(.10,precision=True)
                leases = self.uav.follow_ugv.call_args_list
                self.assertEqual(len(leases), len(names)-1+(2 if both else 0))
                self.assertEqual(len(self.crossings),3 if both else 0)
                for i, call in enumerate(leases):
                    if both and 3 <= i <= 5:
                        self.assertEqual(call.kwargs['yaw_mode'], 'ugv_relative')
                        self.assertEqual(call.kwargs['yaw_deg'],90.)
                        self.assertEqual(call.args[1], t['stations'][3]['targets'][-1]['uav_map'][2])
                    else:
                        self.assertEqual(call.kwargs['yaw_mode'], 'map_fixed')
                        self.assertEqual(call.kwargs['yaw_deg'],t['stations'][i-2 if both and i>5 else i]['yaw_deg'])
                if both:
                    self.assertEqual([a['roof_token'] for a in self.crossings], [105,106,107])
                    self.assertTrue(all('relative_yaw_end_deg' in a for a in self.crossings))
                    self.assertAlmostEqual(t['points'][5][2]-t['points'][4][2], math.pi)

    def test_crossing_uses_actual_turn_centres_and_three_stops(self):
        self.use_level_route(ROUTE_TASKS['rl16'])
        self.assertTrue(self.simulate('shift_turns'))
        a,b,c = self.crossings
        self.assertAlmostEqual(a['goal'][0],self.track['points'][4][0]+.04)
        self.assertEqual(b['goal'][:2],self.track['points'][5][:2])
        self.assertEqual(a['goal'][2], b['goal'][2])
        self.assertAlmostEqual(c['goal'][0],self.track['points'][5][0]+.04)
        self.assertEqual(c['goal'][2],self.track['points'][5][2])
        for first, second in [(self.track['points'][4],a['goal']), (b['goal'],c['goal'])]:
            delta = (second[2]-first[2]+math.pi)%(2*math.pi)-math.pi
            self.assertTrue(-math.pi < delta < 0)

    def test_crossing_rejects_mirrored_or_collapsed_route(self):
        from map_manager import four_stations
        site = load_site('mn_four_level')
        read = four_stations.read
        def invalid(path):
            cfg = read(path)
            if path == site.paths['four_left']:
                cfg['control_v_m'] = read(site.paths['four_stations'])['control_v_m']
            return cfg
        with patch.object(four_stations, 'read', invalid), self.assertRaisesRegex(ValueError, '左排车站'):
            load_four(site, ROUTE_TASKS['rl16'])
        for phase in (0,1,2):
            with self.subTest(phase=phase), self.assertRaisesRegex(ValueError,'换面'):
                crossing_goal([0.,0.,0.], [0.,1.,math.pi/2], phase, -math.pi/2)

    def test_crossing_guards(self):
        self.use_level_route(ROUTE_TASKS['rl16'])
        for leg in (6,7,8):
            with self.subTest(leg=leg):
                self.assertFalse(self.simulate(('obstacle',leg)))
                self.assertEqual(self.car.leg,leg)
                self.assertEqual(len(self.points),8)
                self.uav.land.assert_not_called()
                self.assertNotIn('OFF',self.events)
        for fault, error, text in [('cross_old', RuntimeError, '回执'), ('cross_drift', RuntimeError, '3/3'),
                                   ('cross_winch', RuntimeError, '绞盘'), ('cross_pilot', task.PilotTakeover, 'POSCTL'),
                                   ('cross_skip', ValueError, '站序')]:
            with self.subTest(fault=fault), self.assertRaisesRegex(error,text):
                self.simulate(fault)
            self.assertEqual(len(self.points),8)
            self.car.pub['stop'].publish.assert_called()
            self.uav.land.assert_not_called()
            self.assertNotIn('OFF',self.events)

    def test_crossing_sweep_includes_rotated_roof(self):
        self.use_level_route(ROUTE_TASKS['rl56'])
        start = self.track['points'][4]
        off = (.11,0.,.45)
        with self.assertRaisesRegex(ValueError,'逐段'):
            self.c.check_leg(3,start,off,None)
        path = self.c.check_crossing(3,0,start,off,None)
        z = self.track['stations'][3]['targets'][-1]['xyz'][2]
        before = next(self.c.volume_slices(path,z,off,None))[0]
        sweep = next(self.c.volume_slices(path,z,off,None,turning=True))[0]
        bad = (sweep[0].start, sweep[1].start, sweep[2].stop-1)
        self.assertFalse(all(s.start <= j < s.stop for s,j in zip(before,bad)))
        self.c.cells[bad] = 2
        self.c.check_volume(path,z,off,None)
        with self.assertRaisesRegex(ValueError,'占用'):
            self.c.check_all(off)

    def test_sparse_geometry_and_full_trips(self):
        for task_id, last, length, end in [(FOUR_15, 21, 8.16, 'R21-07'), (FOUR_42, 3, 26.52, 'R03-03')]:
            with self.subTest(task=task_id):
                site = self.use_level_route(task_id)
                t = self.track
                cols = range(29, last-1, -2)
                self.assertEqual(t['labels'], ['点 1']+[f'S{i:02}' for i in cols])
                full = load_four(self.site, FOUR_56)[1]
                car_poses = dict(zip(full['labels'], full['points']))
                self.assertEqual(t['points'], [car_poses[name] for name in t['labels']])
                self.assertAlmostEqual(t['length_m'], length)
                self.assertEqual(site.uav['prior_grid'], 'prior_grid_28.bin')
                self.assertEqual(self.c.cfg['press_policy'], 'fast_depth')
                self.assertEqual(self.c.policy, dict(end_xy_m=.05, middle_xy_m=.08, yaw_deg=3., frames=3,
                                 obstacle_frames=3, thresholds_sha256=DIGEST, winch='base-v1'))
                self.assertTrue(self.simulate())
                self.assertEqual(self.events[:6], ['prewind','record',('drive',100),('drive',101),'AUTO','arm'])
                self.assertEqual(self.points, [f'R{col:02}-{row:02}' for i,col in enumerate(cols)
                                               for row in ((3,5,7) if i%2 == 0 else (7,5,3))])
                self.assertEqual(self.points[-1], end)
                self.assertEqual([e[1] for e in self.events if e[0]=='follow'],
                                 [s['targets'][-1]['uav_map'][2] for s in t['stations'][:-1]])
                self.assertEqual([e.args[0] for e in self.uav.hover.call_args_list], [3.]+[1.]*len(self.points))
                self.assertEqual(self.car.goal, tuple(t['points'][-1]))
                self.assertFalse(self.photos)
                self.uav.return_to_roof.assert_called_once_with(
                    (0.,0.,.45), 0., t['stations'][-1]['targets'][-1]['xyz'][2], height_frame='map', precision=True)
                self.uav.land.assert_called_once_with(.10, precision=True)
        self.assertEqual(self.track['stations'][:5], load_four(self.site, FOUR_15)[1]['stations'])

    def test_sparse_return_and_obstacle_guards(self):
        for task_id in (FOUR_15, FOUR_42):
            self.use_level_route(task_id)
            for fault, message in [('edge','3/3'), ('lost','定位'), ('last_tf','返顶')]:
                with self.subTest(task=task_id, fault=fault), self.assertRaisesRegex((RuntimeError,ValueError), message):
                    self.simulate(fault)
                self.uav.land.assert_not_called()
            self.assertFalse(self.simulate('air'))
            self.uav.land.assert_not_called()
            self.assertEqual(self.events[-1], 'OBSTACLE')

    def test_56_geometry_and_full_trip(self):
        site = self.use_fifty_six()
        t = self.track
        _, short, _ = load_four(self.site, FOUR_40)
        self.assertEqual(t['stations'][:20], short['stations'])
        self.assertEqual(t['points'][:21], short['points'])
        self.assertEqual(t['grid'], short['grid'])
        self.assertEqual(site.uav['prior_sha256'], short['planning']['prior_sha256'])
        self.assertEqual(t['labels'], ['点 1']+[f'S{i:02}' for i in range(29,1,-1)])
        self.assertAlmostEqual(t['length_m'], 27.54)
        self.assertEqual(self.c.cfg['bounds_min'], [-9.6,-9.6,-.5])
        self.assertEqual(self.c.cfg['bounds_max'], [29.6,9.6,2.7])
        self.assertEqual(self.site.uav['local_max_m'], [9.6,9.6,4.7])
        self.assertEqual(self.c.cfg['press_policy'], 'fast_depth')
        self.assertEqual(self.c.policy, dict(end_xy_m=.05, middle_xy_m=.08, yaw_deg=3., frames=3,
                         obstacle_frames=3, thresholds_sha256=DIGEST, winch='base-v1'))
        self.assertTrue(self.simulate())
        self.assertEqual(self.events[:6], ['prewind','record',('drive',100),('drive',101),'AUTO','arm'])
        self.assertEqual(self.points, [f'R{col:02}-{row:02}' for col in range(29,1,-1)
                                       for row in ((2,3) if col%2 else (3,2))])
        self.assertEqual([e[1] for e in self.events if e[0]=='follow'],
                         [s['targets'][-1]['uav_map'][2] for s in t['stations'][:-1]])
        self.assertEqual([e[1] for e in self.events if e[0]=='drive'], list(range(100,129)))
        self.assertEqual([e.args[0] for e in self.uav.hover.call_args_list], [3.]+[1.]*56)
        self.assertFalse(self.photos)
        self.assertEqual(self.car.goal, tuple(t['points'][-1]))
        self.uav.return_to_roof.assert_called_once()
        self.uav.land.assert_called_once_with(.10, precision=True)

    def test_56_control_point_and_roof_volume(self):
        self.use_fifty_six()
        c, t = self.c, self.track
        r = c.air_from_map[:3,:3]
        offset = (0.,0.,.45)
        def check(z):
            shift = c.air_from_map[:3,3].copy()
            shift[2] = z - (c.base_z + offset[2])
            c.check_station(27, t['points'][-1], offset, (r, shift))
        # 控制点在范围内，机体下沿低于局部窗口，但整机仍在仓库和实际栅格内。
        check(-.423)
        with patch.dict(t, control_point_bounds=False), self.assertRaisesRegex(ValueError, '局部规划覆盖'):
            check(-.423)
        with self.assertRaisesRegex(ValueError, 'S02.*返顶.*控制点 uav_odom Z.*-0.5010.*-0.5000'):
            check(-.501)
        with patch.dict(c.cfg, warehouse_min_m=[-12.,-30.,.51]), self.assertRaisesRegex(
                ValueError, 'S02.*返顶.*机体包络 map Z'):
            check(-.423)
        target = t['stations'][-1]['targets'][-1]['uav_map']
        voxel = tuple(np.floor((np.array([*target[:2], .45])-c.origin)/c.ds).astype(int))
        for value, why in ((0,'未观测'), (2,'占用')):
            c.cells[voxel] = value
            with self.assertRaisesRegex(ValueError, 'S02.*'+why):
                check(-.423)
        c.cells[voxel] = 1
        with self.assertRaisesRegex(ValueError, '非有限'):
            check(float('nan'))

    def test_42_real_grid_and_runtime_contract(self):
        self.check_column_grid(self.use_level_route(FOUR_42), 16., 6., '42 点')

    def test_56_real_grid_and_runtime_contract(self):
        self.check_column_grid(self.use_fifty_six(), 20., 4., '56 点')

    def test_shifted_rack_grid_requires_active_center_and_checks_both_edges(self):
        self.use_level_route(FOUR_42)
        plan = self.track['planning']
        plan.update(ego_size_x_m=40., ego_size_y_m=17., ego_ceil_z_m=7.5, ego_center_x_m=10.,
                    local_max_x_m=29.6, local_half_y_m=8.1, local_max_z_m=7.2, press_policy='standard')
        site = flight_site(self.site, self.track)
        folder = Path(self.folder.name)
        cfg = dict(self.c.cfg, bounds_min=site.uav['local_min_m'], bounds_max=site.uav['local_max_m'],
                   warehouse_max_m=site.uav['warehouse_max_m'], press_policy='standard')
        loaded = dict(cfg, path=str(folder/'uav.yaml'))
        grid = dict(map_size_x=40., map_size_y=17., map_size_z=8.5, ground_height=-1.,
                    virtual_ceil_height=7.5, map_center_x=10., nav_radius=.4, nav_half_height=.3,
                    resolution=.1, column_inflation=True, column_inflation_active=True, column_inflation_layers=85,
                    prior_grid_file=str(site.mapping/site.uav['prior_grid']),
                    prior_map_sha256=site.uav['map_sha256'])
        params = {'/uav/loaded_config':loaded,'/uav/_ego/config':cfg,'/uav_ego/grid_map':grid}
        with self.assertRaisesRegex(ValueError, 'map_center_x_active'):
            check_long_flight(site, self.track, folder, params.get)
        grid['map_center_x_active'] = 10.
        check_long_flight(site, self.track, folder, params.get)
        for key, value in [('map_center_x_active',0.), ('map_center_x',0.), ('column_inflation',False),
                           ('column_inflation_active',False), ('column_inflation_layers',64),
                           ('nav_half_height',.4), ('nav_radius',.5)]:
            with self.subTest(key=key), patch.dict(grid, {key:value}), self.assertRaises(ValueError):
                check_long_flight(site, self.track, folder, params.get)
        for center in [9.9,10.1]:
            with patch.dict(plan, ego_center_x_m=center), \
                    patch.dict(grid, map_center_x=center, map_center_x_active=center):
                with self.assertRaisesRegex(ValueError, '膨胀范围 uav_odom X'):
                    check_long_flight(site, self.track, folder, params.get)

    def test_203_requires_actual_70_layer_column_inflation(self):
        site = self.use_level_route(FOUR_203)
        folder, cfg = Path(self.folder.name), self.c.cfg
        grid = dict(map_size_x=40., map_size_y=17., map_size_z=7., ground_height=-1.,
                    virtual_ceil_height=6., map_center_x=10., map_center_x_active=10.,
                    nav_radius=.4, nav_half_height=.3, resolution=.1,
                    column_inflation=True, column_inflation_active=True, column_inflation_layers=70,
                    prior_grid_file=str(site.mapping/site.uav['prior_grid']),
                    prior_map_sha256=site.uav['map_sha256'])
        params = {'/uav/loaded_config':dict(cfg,path=str(folder/'uav.yaml')),
                  '/uav/_ego/config':cfg, '/uav_ego/grid_map':grid}
        check_long_flight(site, self.track, folder, params.get)
        for key in ('column_inflation', 'column_inflation_active', 'column_inflation_layers'):
            with self.subTest(key=key), patch.dict(grid), self.assertRaisesRegex(ValueError, '203 点'):
                del grid[key]
                check_long_flight(site, self.track, folder, params.get)
        for layers in (64, 69, 85):
            with patch.dict(grid, column_inflation_layers=layers), self.assertRaisesRegex(ValueError, '70 层'):
                check_long_flight(site, self.track, folder, params.get)

    def test_left20_requires_its_own_inflation_and_body_coverage(self):
        site = self.use_level_route(ROUTE_TASKS['left20'])
        self.check_column_grid(site, 20., 4., '20 点', radius=.30, half=.20)

    def check_column_grid(self, site, width, height, label, radius=.4, half=.3):
        folder, cfg = Path(self.folder.name), self.c.cfg
        loaded = dict(cfg, path=str(folder/'uav.yaml'))
        grid = dict(map_size_x=60., map_size_y=width, map_size_z=height, ground_height=-1.,
                    virtual_ceil_height=height-1., nav_radius=radius, nav_half_height=half, resolution=.1,
                    column_inflation=True, column_inflation_active=True,
                    prior_grid_file=str(site.mapping/site.uav['prior_grid']),
                    prior_map_sha256=site.uav['map_sha256'])
        params = {'/uav/loaded_config':loaded,'/uav/_ego/config':cfg,'/uav_ego/grid_map':grid}
        check_long_flight(site, self.track, folder, params.get)
        if self.task == ROUTE_TASKS['left20']:
            for key, old in [('nav_radius', .4), ('nav_half_height', .3)]:
                with self.subTest(key=key), patch.dict(grid, {key:old}), self.assertRaisesRegex(ValueError,key):
                    check_long_flight(site, self.track, folder, params.get)
            with patch.dict(cfg, body_half_extent=[.31,.27,.15]), self.assertRaisesRegex(ValueError, '机体半尺寸'):
                check_long_flight(site, self.track, folder, params.get)
        for obj,key,value in [(grid,'map_size_x',40.), (grid,'map_size_y',20. if width==16. else 16.),
                              (grid,'map_size_z',height+1.), (grid,'nav_radius',.5),
                              (grid,'nav_half_height',.4), (grid,'nav_half_height',None),
                              (grid,'column_inflation',False), (grid,'column_inflation_active',False),
                              (grid,'prior_grid_file','wrong'), (loaded,'bounds_min',[-9.6,-9.6,-.65]),
                              (cfg,'bounds_max',[29.6,9.6,4.7]), (cfg,'press_policy','standard')]:
            with self.subTest(key=key), patch.dict(obj,{key:value}), self.assertRaisesRegex(ValueError,label):
                check_long_flight(site, self.track, folder, params.get)

    def test_56_rechecks_before_landing_and_aborts(self):
        self.use_fifty_six()
        for fault, message in [('edge','S02 .*3/3'), ('lost','定位'), ('last_tf','S02.*返顶.*控制点')]:
            with self.subTest(fault=fault), self.assertRaisesRegex((RuntimeError,ValueError), message):
                self.simulate(fault)
            self.uav.land.assert_not_called()
            if fault == 'last_tf':
                self.assertEqual(self.points[-1], 'R02-02')
        self.assertFalse(self.simulate('air'))
        self.uav.land.assert_not_called()
        self.assertEqual(self.events[-1], 'OBSTACLE')

    def test_203_serpentine_and_low_return(self):
        site = self.use_level_route(FOUR_203)
        t = self.track
        _, high, _ = load_four(self.site, FOUR_70)
        _, long, _ = load_four(self.site, FOUR_56)
        self.assertEqual(t['stations'][:10], high['stations'])
        self.assertEqual(t['points'][:-1], long['points'])
        self.assertEqual(t['grid'], long['grid'])
        self.assertEqual(site.uav['prior_grid'], 'prior_grid_203.bin')
        self.assertEqual(self.c.cfg['bounds_min'], [-9.6,-8.1,-.5])
        self.assertEqual(self.c.cfg['bounds_max'], [29.6,8.1,5.7])
        self.assertTrue(t['check_roof_volume'] and t['control_point_bounds'])
        self.assertEqual(t['labels'], ['点 1']+[f'S{k:02}' for k in range(29,0,-1)])
        self.assertAlmostEqual(t['length_m'], 28.56)
        self.assertTrue(self.simulate(capture_photos=False))
        self.assertEqual(self.events[:6], ['prewind','record',('drive',100),('drive',101),'AUTO','arm'])
        self.assertEqual(self.points, [f'R{col:02}-{row:02}' for col in range(29,0,-1)
                                       for row in (range(2,9) if col%2 else range(8,1,-1))])
        self.assertEqual(len(set(self.points)), 203)
        self.assertFalse(self.photos)
        self.assertEqual([c.args[0] for c in self.uav.hover.call_args_list], [3.] + [1.]*203)
        self.assertEqual([e[1] for e in self.events if e[0]=='follow'],
                         [high['stations'][i]['targets'][-1]['uav_map'][2] for i in (0,1)]*14)
        self.assertEqual(self.car.goal, tuple(t['points'][-1]))
        # 模拟车顶目标固定在原点，28 次随动前均需对正。
        self.assertEqual(self.uav.goto.call_count, 203+28+6)
        last = t['stations'][-1]['targets']
        self.assertEqual([c.args for c in self.uav.goto.call_args_list[-6:]],
                         [(*p['xyz'], t['yaw_deg']) for p in reversed(last[:-1])])
        self.uav.return_to_roof.assert_called_once_with(
            (0.,0.,.45), 0., last[0]['xyz'][2], height_frame='map', precision=True)
        self.uav.land.assert_called_once_with(.1, precision=True)

    def test_203_lost_or_shifted_during_recovery(self):
        self.use_level_route(FOUR_203)
        for fault, reason in [('last_tf','S01.*返顶'), ('return_lost','定位'), ('return_pilot','切回 POSCTL')]:
            with self.subTest(fault=fault), self.assertRaisesRegex((RuntimeError, ValueError), reason):
                self.simulate(fault, capture_photos=False)
            self.assertEqual(len(self.points), 203)
            self.uav.return_to_roof.assert_not_called()
            self.uav.land.assert_not_called()
            self.uav.stop.assert_called_once()
            self.assertNotIn('OFF', self.events)

    def test_70_geometry_and_full_trip(self):
        site = self.use_seventy()
        _, ten, _ = load_four(self.site, FOUR_20)
        high, four, _ = load_four(self.site, FOUR_28)
        t = self.track
        self.assertEqual(t['points'], ten['points'])
        self.assertEqual(t['grid'], ten['grid'])
        self.assertEqual(t['stations'][:4], four['stations'])
        self.assertEqual(self.cfg, high)
        self.assertEqual(t['planning'], dict(four['planning'], press_policy='fast_depth'))
        self.assertEqual(site.uav['prior_grid'], 'prior_grid_28.bin')
        self.assertEqual(self.c.cfg['bounds_max'], [9.6,9.6,5.7])
        self.assertEqual(self.c.cfg['press_policy'], 'fast_depth')
        self.assertTrue(t['check_roof_volume'])
        self.assertAlmostEqual(t['length_m'], 9.18)
        self.assertEqual(t['labels'], ['点 1']+[f'S{i}' for i in range(29,19,-1)])
        self.assertEqual([s['targets'][-1]['agl'] for s in t['stations'][:-1]], [5.89,1.33]*4+[5.89])
        self.assertTrue(self.simulate())
        self.assertEqual(self.points, [f'R{col}-{row:02d}' for col in range(29,19,-1)
                                       for row in (range(2,9) if col%2 else range(8,1,-1))])
        self.assertEqual(self.events[:6], ['prewind','record',('drive',100),('drive',101),'AUTO','arm'])
        self.assertEqual([e[1] for e in self.events if e[0]=='drive'], list(range(100,111)))
        self.assertEqual([e[1] for e in self.events if e[0]=='follow'],
                         [s['targets'][-1]['uav_map'][2] for s in t['stations'][:-1]])
        self.assertEqual(self.car.goal, tuple(t['points'][-1]))
        self.assertFalse(self.photos)
        self.assertNotIn('OFF', self.events)
        self.uav.land.assert_called_once_with(.10, precision=True)

    def test_70_station_and_airborne_guards(self):
        self.use_seventy()
        self.assertEqual(self.c.policy, dict(end_xy_m=.05, middle_xy_m=.08, yaw_deg=3., frames=3,
                         obstacle_frames=3, thresholds_sha256=DIGEST, winch='base-v1'))
        for fault in ('offset', 'pending'):
            self.assertTrue(self.simulate(fault))
            self.assertEqual(len(self.points), 70)
        for fault, message in [('miss','S29 .*3/3'), ('edge','S20 .*3/3'), ('winch','AUTO'),
                               ('old','回执'), ('expired','过期'), ('spike','S29 .*3/3')]:
            with self.subTest(fault=fault), self.assertRaisesRegex(RuntimeError, message):
                self.simulate(fault)
            self.uav.land.assert_not_called()
            self.assertNotIn('OFF', self.events)
        with self.assertRaises(PilotTakeover):
            self.simulate('pilot')
        self.uav.land.assert_not_called()
        self.assertNotIn('OFF', self.events)
        self.assertFalse(self.simulate('air'))
        self.assertEqual(len(self.points), 14)
        self.assertEqual(self.events[-1], 'OBSTACLE')
        self.assertNotIn('OFF', self.events)
        self.uav.land.assert_not_called()

    def test_40_geometry_and_full_trip(self):
        site = self.use_long_route()
        t = self.track
        _, short, _ = load_four(self.site, FOUR_20)
        self.assertEqual(t['stations'][:10], short['stations'])
        self.assertEqual(t['points'][:11], short['points'])
        self.assertEqual(t['grid']['width'], 660)
        self.assertTrue(t['check_roof_volume'])
        self.assertEqual(t['labels'][-1], 'S10')
        self.assertAlmostEqual(t['length_m'], 19.38)
        self.assertEqual(site.uav['prior_grid'], 'prior_grid_20.bin')
        self.assertEqual(self.c.cfg['bounds_max'], [19.6,9.6,4.7])
        self.assertEqual(self.c.cfg['press_policy'], 'fast_depth')
        self.assertEqual(self.site.uav['local_max_m'], [9.6,9.6,4.7])
        for task_id in (FOUR, FOUR_20, FOUR_28):
            self.assertNotIn('press_policy', load_four(self.site, task_id)[1].get('planning', {}))
        # 同时复查返顶段、实测偏置、车端回执和点序。
        self.assertTrue(self.simulate())
        self.assertEqual(self.points, [f'R{col}-{row:02d}' for col in range(29,9,-1)
                                       for row in ((2,3) if col%2 else (3,2))])
        self.assertEqual(len([e for e in self.events if e[0]=='follow']), 19)
        self.assertEqual([e[1] for e in self.events if e[0]=='drive'],list(range(100,121)))
        self.assertFalse(self.photos)
        self.assertEqual(self.car.goal, tuple(t['points'][-1]))
        self.uav.land.assert_called_once_with(.10, precision=True)
        self.assertEqual(self.events.count('OFF'), 0)
        self.c.cfg['bounds_max'] = self.site.uav['local_max_m']
        with self.assertRaisesRegex(ValueError, '局部规划覆盖'):
            self.c.check_all((0.,0.,.45), self.uav.transform.return_value)

    def test_40_runtime_contract(self):
        site = self.use_long_route()
        folder = Path(self.folder.name)
        cfg = self.c.cfg
        loaded = dict(cfg, path=str(folder/'uav.yaml'))
        grid = dict(map_size_x=40., map_size_y=20., map_size_z=6., ground_height=-1.,
                    virtual_ceil_height=5., nav_radius=.4, resolution=.1, column_inflation_active=True,
                    prior_grid_file=str(site.mapping/site.uav['prior_grid']),
                    prior_map_sha256=site.uav['map_sha256'])
        params = {'/uav/loaded_config':loaded, '/uav/_ego/config':cfg, '/uav_ego/grid_map':grid}
        check_long_flight(site, self.track, folder, params.get)
        for obj, key, value in [(loaded,'path','old'),(loaded,'press_policy','standard'),
                                (cfg,'press_policy',None),(grid,'map_size_x',20.),
                                (loaded,'bounds_max',[9.6,9.6,4.7]),(grid,'prior_grid_file','bad'),
                                (grid,'resolution',.2),(grid,'nav_radius',.5),(grid,'column_inflation_active',False)]:
            with self.subTest(key=key), patch.dict(obj, {key:value}), self.assertRaises(ValueError):
                check_long_flight(site, self.track, folder, params.get)

    def test_70_runtime_contract(self):
        site = self.use_seventy()
        folder = Path(self.folder.name)
        cfg = self.c.cfg
        loaded = dict(cfg, path=str(folder/'uav.yaml'))
        grid = dict(map_size_x=20., map_size_y=20., map_size_z=7., ground_height=-1.,
                    virtual_ceil_height=6., nav_radius=.4, nav_half_height=.3, resolution=.1,
                    column_inflation=False, prior_grid_file=str(site.mapping/site.uav['prior_grid']),
                    prior_map_sha256=site.uav['map_sha256'])
        params = {'/uav/loaded_config':loaded, '/uav/_ego/config':cfg, '/uav_ego/grid_map':grid}
        check_long_flight(site, self.track, folder, params.get)
        for obj, key, value in [(loaded,'path','old'),(loaded,'press_policy','standard'),
                                (cfg,'press_policy',None),(cfg,'bounds_max',[9.6,9.6,4.7]),
                                (grid,'map_size_x',40.),(grid,'map_size_z',6.),(grid,'virtual_ceil_height',5.),
                                (grid,'prior_grid_file',str(site.mapping/'prior_grid_20.bin')),
                                (grid,'prior_map_sha256','bad'),(grid,'nav_half_height',.4),
                                (grid,'column_inflation',True),(grid,'column_inflation_active',True)]:
            with self.subTest(key=key), patch.dict(obj, {key:value}), self.assertRaisesRegex(ValueError,'70 点'):
                check_long_flight(site, self.track, folder, params.get)

    def test_40_takeover(self):
        self.use_long_route()
        with self.assertRaises(PilotTakeover):
            self.simulate('pilot')
        self.uav.land.assert_not_called()
        self.assertEqual(self.points, ['R29-02'])

    def test_20_geometry_and_full_trip(self):
        low = self.track
        self.use_ten_stations()
        t = self.track
        self.assertEqual(t['stations'][:4], low['stations'])
        self.assertEqual(t['points'][:5], low['points'])
        self.assertAlmostEqual(t['length_m'], 9.18)
        self.assertEqual(t['labels'], ['点 1']+[f'S{i}' for i in range(29,19,-1)])
        self.assertNotEqual(t['grid']['sha256'], low['grid']['sha256'])
        self.assertEqual(flight_site(self.site,t).uav['prior_grid'], 'prior_grid_20.bin')
        self.assertEqual(flight_site(self.site,t).uav['local_max_m'], self.site.uav['local_max_m'])
        self.assertTrue(self.simulate())
        self.assertEqual(self.points, [f'R{col}-{row:02d}' for col in range(29,19,-1)
                                      for row in ((2,3) if col%2 else (3,2))])
        self.assertEqual([(p['index'], p['point']) for p in self.photos], list(enumerate(self.points, 1)))
        self.assertTrue(all(p['photo_start_ns'] > 0 and p['photo_end_mono'] > 0 for p in self.photos))
        self.assertEqual([a.args[0] for a in self.uav.hover.call_args_list], [3.]+[1.]*20)
        self.assertEqual([e[1] for e in self.events if e[0]=='follow'],
                         [s['targets'][-1]['uav_map'][2] for s in t['stations'][:-1]])
        self.assertEqual([e[1] for e in self.events if e[0]=='drive'],list(range(100,111)))
        self.assertEqual(self.car.goal,tuple(t['points'][-1]))
        self.uav.return_to_roof.assert_called_once()
        self.uav.land.assert_called_once_with(.10,precision=True)

    def test_20_terminal_same_stops_without_photo_windows(self):
        self.use_ten_stations()
        self.assertTrue(self.simulate(capture_photos=False))
        self.assertEqual(self.points, [p['name'] for s in self.track['stations'] for p in s['targets']])
        self.assertFalse(self.photos)
        self.assertEqual([a.args[0] for a in self.uav.hover.call_args_list], [3.]+[1.]*20)
        self.assertEqual(self.car.goal, tuple(self.track['points'][-1]))
        self.uav.land.assert_called_once_with(.10, precision=True)

    def test_20_rejects_wrong_grid_or_prior(self):
        from dataclasses import replace
        from map_manager.validator import read
        grid = read(self.site.paths['ugv_grid_20'])
        grid['grid']['origin'][0] += .05
        with patch('map_manager.roof.read', side_effect=lambda p: grid if p == self.site.paths['ugv_grid_20'] else read(p)):
            with self.assertRaisesRegex(ValueError,'专用车图'):
                load_four(self.site, FOUR_20)
            self.assertEqual(load_four(self.site)[1], self.track)
        self.use_ten_stations()
        s = flight_site(self.site,self.track)
        folder = Path(self.folder.name)/s.mapping.name
        folder.mkdir()
        src = folder/'map_world.pcd'
        src.write_bytes(b'map')
        from hashlib import sha256
        s = replace(s,uav=dict(s.uav,map_sha256=sha256(src.read_bytes()).hexdigest()))
        with self.assertRaisesRegex(ValueError,'缺少任务先验'):
            s.verify_map(folder)
        (folder/s.uav['prior_grid']).write_bytes(b'other')
        with self.assertRaisesRegex(ValueError,'指纹不一致'):
            s.verify_map(folder)

    def test_20_extended_corridor_guards(self):
        self.use_ten_stations()
        c = self.c
        t = self.track
        transform = (np.eye(3),np.array([0.,0.,-.88]))
        for i,stage in ((0,'S29.*起飞'),(-1,'S20.*返顶')):
            pt = t['stations'][i]['targets'][0]['uav_map']
            index = np.floor((np.array(pt)-c.origin)/c.ds).astype(int)
            index[2] = int((.35-c.origin[2])/c.ds)
            c.cells[tuple(index)] = 0
            c.check_all()  # 名义绳路仍有空闲观测，实测起降段的机体不允许该未知格。
            with self.assertRaisesRegex(ValueError, stage+'.*未观测'):
                c.check_all((0.,0.,.45),transform)
            c.cells[tuple(index)] = 1
        a,b = t['stations'][-2:]
        p = np.mean([a['targets'][-1]['uav_map'],b['targets'][0]['uav_map']],axis=0)
        cell = np.floor((p-c.origin)/c.ds).astype(int)
        cell[2] = int((.20-c.origin[2])/c.ds)
        c.cells[tuple(cell)] = 2
        with self.assertRaisesRegex(ValueError,'S21 至 S20.*占用'):
            self.simulate()
        self.car.pub['mn_roof_path'].publish.assert_not_called()
        c.cells[tuple(cell)] = 1
        with self.assertRaisesRegex(ValueError,'S20.*局部规划'):
            c.check_all((0.,0.,.45),(np.eye(3),np.array([0.,-5.5,-.88])))

    def test_28_geometry_and_full_trip(self):
        low = self.track
        self.use_high_route()
        self.assertNotEqual(load_four(self.site)[2],load_four(self.site,FOUR_28)[2])
        self.assertEqual(self.site.uav['local_max_m'][2],4.7)
        self.assertEqual(self.site.uav['prior_grid'],'prior_grid.bin')
        self.assertEqual(self.c.cfg['bounds_max'][2],5.7)
        self.assertEqual(self.track['points'],low['points'])
        shared = {p['name']:p for s in low['stations'] for p in s['targets']}
        all_points = [p for s in self.track['stations'] for p in s['targets']]
        self.assertEqual([p for p in all_points if p['name'] in shared],list(shared.values()))
        self.assertEqual([all_points[n-1]['agl'] for n in (7,14,21)], [5.89,1.33,5.89])
        self.assertLessEqual(max(p['agl'] for p in all_points),10.)
        self.assertTrue(self.simulate())
        self.assertEqual(self.points,[f'R{col}-{row:02d}' for col in (29,28,27,26)
                                     for row in (range(2,9) if col%2 else range(8,1,-1))])
        self.assertEqual(self.uav.hover.call_count,29)
        self.assertEqual([a.args[0] for a in self.uav.hover.call_args_list[1:]], [1.]*28)
        self.assertEqual([e[1] for e in self.events if e[0]=='follow'],
                         [s['targets'][-1]['uav_map'][2] for s in self.track['stations'][:-1]])
        self.uav.return_to_roof.assert_called_once()
        self.uav.land.assert_called_once_with(.10,precision=True)

    def test_28_protects_high_transfer(self):
        self.use_high_route()
        first,second=self.track['stations'][:2]
        p=np.mean([first['targets'][-1]['uav_map'],second['targets'][0]['uav_map']],axis=0)
        cell=tuple(np.floor((p-self.c.origin)/self.c.ds).astype(int))
        for value,why in [(0,'未观测'),(2,'占用')]:
            self.c.cells[cell]=value
            with self.assertRaisesRegex(ValueError, 'S29 至 S28.*'+why):
                self.simulate()
            self.uav.wait_arm.assert_not_called()
            self.car.pub['mn_roof_path'].publish.assert_not_called()
        self.c.cells[cell]=1
        with self.assertRaisesRegex(ValueError,'局部规划'):
            self.c.check_all(odom_from_map=(np.eye(3),np.zeros(3)))

    def test_only_fresh_armed_offboard_to_airborne_posctl(self):
        x=Inputs.__new__(Inputs)
        fcu,ext='/mavros/state','/mavros/extended_state'
        x.latest={}; x.posctl_after_offboard=False
        x.ttl={fcu:LIMITS['navigation']['fcu_timeout_s'],ext:LIMITS['landing']['feedback_age_s']}
        def mode(name,armed=True):
            x.save(NS(mode=name,connected=True,armed=armed),fcu)
        x.save(NS(landed_state=2),ext)
        mode('POSCTL')
        self.assertFalse(x.airborne_takeover())
        mode('OFFBOARD'); mode('POSCTL'); mode('POSCTL')
        self.assertTrue(x.airborne_takeover())
        x.save(NS(landed_state=1),ext)
        self.assertFalse(x.airborne_takeover())
        x.save(NS(landed_state=2),ext)
        mode('OFFBOARD'); mode('AUTO.LOITER'); mode('POSCTL')
        self.assertFalse(x.airborne_takeover())
        mode('OFFBOARD'); mode('POSCTL',False)
        self.assertFalse(x.airborne_takeover())
        mode('OFFBOARD')
        x.latest[fcu]=(0.,x.latest[fcu][1])
        mode('POSCTL')
        self.assertFalse(x.airborne_takeover())

    def test_takeover_retains_existing_auto_only_with_healthy_feedback(self):
        for key in (FOUR,FOUR_28):
            if key == FOUR_28:
                self.use_high_route()
            with self.subTest(task=key), self.assertRaises(PilotTakeover):
                self.simulate('pilot')
            self.assertEqual([e for e in self.events if e in ('OFF','AUTO')], ['AUTO'])
            self.assertEqual(self.events.count('AUTO'),1)
            self.uav.stop.assert_called_once()
            self.car.pub['stop'].publish.assert_called()
            self.uav.land.assert_not_called()
            for fault in ('pilot_bad','pilot_stale'):
                with self.assertRaises(RuntimeError) as err:
                    self.simulate(fault)
                self.assertNotIsInstance(err.exception,PilotTakeover)
                self.assertEqual(self.events.count('OFF'), 0)

    def test_coordinates_and_order(self):
        self.c.check(self.start)
        t = self.track
        self.assertAlmostEqual(t['approach_m'], .847, places=3)
        self.assertAlmostEqual(t['length_m'],3.06)
        self.assertAlmostEqual(t['yaw_deg'],.53779628)
        self.assertEqual(t['labels'], ['点 1','S29','S28','S27','S26'])
        self.assertAlmostEqual(math.degrees(approach(t,self.start,self.c.pnc)[2]-self.start[2]),152.21,places=2)
        for i,station in enumerate(t['stations']):
            a, b = station['targets']
            self.assertEqual((a['agl'],b['agl']), (2.09,1.33) if i%2 else (1.33,2.09))
            self.assertAlmostEqual(abs(b['xyz'][2]-a['xyz'][2]),.76,places=4)
            for p in (a,b):
                np.testing.assert_allclose((self.c.air_from_map @ [*p['xyz'],1])[:3],p['uav_map'])
                self.assertAlmostEqual(p['xyz'][2],p['agl'],delta=.04)
                xy = (self.c.map_from_car @ [*t['points'][i+1][:2],0,1])[:2]
                np.testing.assert_allclose(xy,p['xyz'][:2])
        self.c.check(t['points'][1])
        self.assertEqual(approach(t, t['points'][1], self.c.pnc), t['points'][1])
        with self.assertRaisesRegex(ValueError,'局部规划'):
            self.c.check_all(odom_from_map=(np.eye(3),np.array([0,0,6])))

    def test_measured_start_without_saved_position_or_heading_gate(self):
        x, y, a = self.start
        u, v, heading = self.track['points'][1]
        for dx, deg in ((.061, .24), (.062, .23), (0., 180.), (.062, 90.)):
            start = [x+dx, y, a+math.radians(deg)]
            self.c.check(start)
            self.assertEqual(approach(self.track, start, self.c.pnc),
                             [x+dx, y, math.atan2(v-y, u-x-dx)])
        for bad in ([math.nan,y,a], [x,math.inf,a], [x,y,math.nan]):
            with self.assertRaisesRegex(ValueError, '起点车姿无效'):
                self.c.check(bad)
        with self.assertRaisesRegex(ValueError, '未知或占据'):
            self.c.check([x,y+5.,a])
        for bad in ([u+.061,v,heading], [u,v,heading+math.pi]):
            with self.assertRaisesRegex(ValueError, 'S29未对准'):
                self.c.check_station(0, bad, (0.,0.,0.), None)

    def test_start_drift_still_prevents_dispatch(self):
        self.events = []
        car = self.transport(None)
        car.before_dispatch = Mock()
        x, y, a = self.start
        for stale in ([x+.061,y,a], [x,y,a+math.pi]):
            with self.assertRaisesRegex(ValueError, '实际发车位未对准'):
                car.send_path([stale, approach(self.track, stale, self.c.pnc)])
        car.before_dispatch.assert_not_called()
        car.pub['mn_roof_path'].publish.assert_not_called()

    def test_empty_car_confirms_live_pose_and_can_cancel(self):
        from tools.ugv.mn_empty import run_four
        x, y, a = self.start
        self.start = [x+.062,y,a+math.pi]
        car = self.transport(None, empty=True)
        confirm = Mock(return_value='NO')
        with patch('builtins.print'):
            run_four(car, Mock(), confirm=confirm)
        confirm.assert_called_once()
        self.assertNotIn('mn_roof_path', car.pub)
        car.pub['roof_path'].publish.assert_not_called()

    def test_cross_machine_revision(self):
        # 模拟不同 BLAS 产生的末位舍入差。配置本身仍须精确匹配。
        inv = np.linalg.inv
        _, _, revision = load_four(self.site)
        def alternative(matrix):
            result = inv(matrix)
            result[0,3] += 1e-14
            return result
        with patch.object(np.linalg,'inv',alternative):
            self.assertEqual(load_four(self.site)[2], revision)

    def test_unknown_or_blocked_prevents_start(self):
        target = np.asarray(self.track['stations'][-1]['targets'][0]['uav_map'])
        cell = tuple(np.floor((target - self.c.origin) / self.c.ds).astype(int))
        self.c.cells[cell] = 0
        with self.assertRaisesRegex(ValueError, 'S26.*未观测'):
            self.c.check(self.start)
        self.c.cells[cell] = 2
        with self.assertRaisesRegex(ValueError, 'S26.*占用'):
            self.c.check(self.start)
        self.track['grid']['data'] = [-1]*len(self.track['grid']['data'])
        with self.assertRaisesRegex(ValueError,'小车直线'):
            self.c.check(self.start)

    def test_prior_scope_matches_checked_tubes(self):
        scope = nominal_mask(self.c)
        self.assertFalse(scope[0,0,0])
        self.c.cells[~scope] = 2
        self.c.check_all()
        for station in self.track['stations']:
            pos = np.asarray(station['targets'][0]['uav_map'])
            cell = tuple(np.floor((pos-self.c.origin)/self.c.ds).astype(int))
            self.assertTrue(scope[cell])
            self.c.cells[cell] = 0
            with self.assertRaisesRegex(ValueError, station['name']+'.*未观测'):
                self.c.check_all()
            self.c.cells[cell] = 1

    def test_prior_only_uses_independent_passages(self):
        lim = LIMITS['prior_fusion']
        base = np.array([0,0,2,0,0,0,0,0,0,1], dtype=np.uint8).reshape(-1,1,1)
        ref = np.ones_like(base)
        ref[3] = 0
        mask = np.ones_like(base, dtype=bool)
        mask[1] = False
        idx = np.argwhere(np.ones_like(mask))
        hits = np.ones(len(idx), int)
        ref_hits = np.zeros(len(idx), int)
        kept = np.zeros(len(idx), bool)
        seconds = np.full(len(idx), lim['min_reference_seconds'])
        windows = np.full(len(idx), lim['min_pass_windows'])
        ref_hits[4] = 1
        hits[5] = 0
        kept[6] = True
        seconds[7] -= 1
        windows[8] -= 1
        grid, audit = combine(base,ref,mask,idx,ref_hits,hits,kept,seconds,windows)
        self.assertEqual(len(audit),1)
        self.assertEqual(grid[0,0,0],1)
        self.assertEqual(base[0,0,0],0)
        np.testing.assert_array_equal(grid[1:],base[1:])

    def test_passage_margin_and_distinct_windows(self):
        lim = LIMITS['prior_fusion']
        step = lim['window_s']
        end = 1.05 + lim['return_margin_m']
        def ray(time, length, y=.025):
            return [0.,y,.025,length,y,.025,time]
        rays = np.array([ray(0.,end+.01),ray(step/2,end+.01),ray(step,end+.01),
                         ray(2*step,end-.01),ray(3*step,1.5,0.),ray(4*step,.85)])
        result = pass_counts(rays, np.array([[1.,0.,0.],[1.,.05,0.]]), .05, .5, step)
        np.testing.assert_array_equal(result,[2,0])

    def transport(self, fault, *, empty=False):
        modules = {k:Mock() for k in ('rospy','geometry_msgs.msg','nav_msgs.msg','std_msgs.msg','ugv_bridge.msg')}
        clock = NS(now=10.)
        clock.monotonic = lambda: clock.now
        stamps = itertools.count(100)
        modules['rospy'].get_time.side_effect = clock.monotonic
        modules['rospy'].Time.now.side_effect = lambda: NS(to_nsec=lambda value=next(stamps): value)
        modules['rospy'].Publisher.side_effect = lambda *a,**k:Mock()
        modules['nav_msgs.msg'].Path.side_effect = lambda:NS(header=NS(), poses=[])
        modules['geometry_msgs.msg'].PoseStamped.side_effect = lambda header:NS(header=header,
            pose=NS(position=NS(),orientation=NS(x=0.,y=0.)))
        for p in (patch.dict(sys.modules,modules),patch.object(ros_client, 'time',clock)):
            p.start()
            self.addCleanup(p.stop)
        self.car = car = StationCar(self.track, self.c.pnc, mn_obstacles=not empty)
        car.connected = Mock(return_value=True)

        sequence = itertools.count(1)
        def sample(pose, state, roof, phase=None):
            x,y,a = pose
            car.receive(NS(ws_connected=True, ugv_alive=True, connection_gen=4, location_ok=True,
                           pose_fresh=True, odom_fresh=True, map_id=self.track['map_id'],
                           floor_id=self.track['floor_id']), 'status')
            car.receive(NS(data=state),'state')
            car.receive(NS(data=roof),'roof_state')
            if car.pace and (car.pace.mode != 'standard' or self.track.get('home_profile')):
                stage = phase or ('ARRIVED' if state == 'ARRIVED' else 'MOVING')
                profile = self.track.get('home_profile') or car.pace.car_profile
                tag = 'pace2-'+profile if profile else 'pace1'
                if fault == 'wrong_home_profile':
                    tag = 'pace2-v4'
                car.receive(NS(data=f'{tag} {DIGEST} {car.roof_token or 0} {round(clock.now*1e9)} '
                                    f'{next(sequence)} {stage}'), 'pace_receipt')
            car.receive(NS(header=NS(stamp=NS(to_nsec=lambda: round(clock.now*1e9))),pose=NS(position=NS(x=x,y=y,z=0.),
                                  orientation=NS(x=0.,y=0.,z=math.sin(a/2),w=math.cos(a/2)))),'pose')
            car.receive(NS(header=NS(stamp=NS(to_nsec=lambda: round(clock.now*1e9))),
                           twist=NS(twist=NS(linear=NS(x=0.),angular=NS(z=0.)))),'odom')

        car.test_clock, car.test_sample = clock, sample
        sample(self.start, 'IDLE', 'v1 0 READY' if empty else receipt(0, 'READY'))
        if empty:
            return car
        self.assertNotIn('roof_path', car.pub)
        self.assertEqual(car.receipt, 'mn_roof_state')
        def arrival(msg):
            continuous = car.pace.motion or self.track.get('home_profile')
            self.assertEqual(len(msg.poses),3 if continuous and car.leg == 2 else 2)
            self.assertEqual(msg.header.frame_id,'ugv_map')
            token = car.roof_token
            self.assertIsNone(car.check_ride())
            self.assertFalse(car.wait_arrived(0))
            goal = list(car.goal)
            self.events.append(('drive',token))
            if fault == 'ground' and car.leg==1 or fault == 'air' and car.leg==4 or fault == ('obstacle',car.leg):
                sample(goal,'IDLE',receipt(token, 'OBSTACLE'))
                return
            if fault == 'miss' and car.leg==2:
                goal[0] += .09
            if fault == 'offset' and car.leg==3 or fault == 'edge' and car.leg==len(car.route['points']):
                goal[0] += .07
            if fault == 'shift_turns' and car.leg in (5,7):
                goal[0] += .04
            if fault == 'cross_drift' and car.leg in (5,6):
                goal[0] += .05  # 每次偏移均小于 8 cm，第二次相对 R26 已超限
            if car.pace.d05s2c3:
                clock.now += .04  # 新车令的首帧轮速须晚于上段尾帧
            sample(goal,'MOVING',receipt(token, 'MOVING'))
            if car.arrival.window or car.pace.d05s2c3t:
                for _ in range(10):
                    clock.now += .1
                    sample(goal,'MOVING',receipt(token,'MOVING'), 'REST')
                    self.assertFalse(car.wait_arrived(0))
            direct = car.pace.d05s2c3t and car.leg > 2
            for i in range(1 if direct else 26):
                clock.now += .1
                sample(goal,'ARRIVED',receipt(token, 'ARRIVED'))
                if not direct and i < (10 if car.arrival.window and car.pace.timing else 20):
                    self.assertFalse(car.wait_arrived(0))
            self.assertTrue(car.wait_arrived(0))
            if fault == 'lost_ride' and car.leg == 3:
                clock.now += ros_client.FRESH+.01
            if (fault in ('old','expired') and car.leg==3) or (fault == 'cross_old' and car.leg == 7):
                # 旧段回执和轮速断流分别验证，不同时制造两个首发故障。
                clock.now += .1 if fault in ('old','cross_old') else ros_client.FRESH+.01
                reply = token-1 if fault in ('old','cross_old') else token
                sample(goal,'ARRIVED',receipt(reply, 'ARRIVED'))
        car.pub['mn_roof_path'].publish.side_effect = arrival
        if car.pace.motion:
            car.pub['mn_transfer_path'].publish.side_effect = arrival
        return car

    def simulate(self, fault=None, *, capture_photos=True, odom_from_map=None, roof_offset=(0.,0.,.45),
                 trigger=None):
        self.events, self.crossings = [], []
        car = self.transport(fault)
        self.uav = uav = Mock()
        uav.c = NS(**self.c.cfg)
        uav.fcu = NS(connected=True, armed=False, mode='POSCTL')
        uav.ext.landed_state=1
        uav.transform.return_value = (np.eye(3), np.array([0.,0.,-.88]))
        if self.task in SPARSE_TASKS or self.task in ROUTE_TASKS.values() or self.task in (FOUR_40, FOUR_56, FOUR_70, FOUR_203):
            # 走廊沿联合 map 的 -Y，沿本趟里程计的 +X。用场地标定还原两者的转角。
            tf = self.c.air_from_map
            uav.transform.return_value = (tf[:3,:3], tf[:3,3] - np.array([0.,0.,.54]))
        if odom_from_map is not None:
            uav.transform.return_value = odom_from_map
        uav.measure_roof_offset.return_value = (roof_offset,0.)
        uav.roof_goal.return_value = ((0.,0.,1.33,0.),1.13)
        uav.pose.return_value=(0.,0.,.65,0.)
        def takeoff(height):
            if self.task in SPARSE_TASKS:
                self.assertAlmostEqual(height, 1.851892895-.65)
            else:
                self.assertLess(height,1.)
            uav.pose.return_value=(0.,0.,height+.65,0.)
            if self.track.get('imported'):
                uav.pose.return_value=(*self.imported_roof(car, height+.65), 0.)
        uav.takeoff.side_effect=takeoff
        def goto(*point, frame, **kwargs):
            self.assertEqual(frame,'map')
            if fault == 'late_cross_drift' and len(self.points) == 28 and kwargs.get('waypoint'):
                # 8229c19f 端墙最后转正：报到初期合格，进首点时才连续超限。
                for dx in (.045, .051, .052, .0518):
                    car.test_clock.now += .065
                    pose = list(car.gate.reference)
                    pose[0] += dx
                    car.test_sample(pose, 'ARRIVED', receipt(car.roof_token, 'ARRIVED'))
                    uav.check_cancel()
            uav.pose.return_value=point
        uav.goto.side_effect=goto
        def wait(check,*args):
            uav.check_cancel()
            if not check():
                raise TimeoutError('未收到新反馈')
        uav.wait.side_effect=wait
        uav.wait_arm.side_effect=lambda **kw:self.events.append('arm')
        @contextmanager
        def lease(*args,**kwargs):
            mode = 'ugv_relative' if 'crossover' in self.track and 5 <= car.leg <= 7 else 'map_fixed'
            if self.track.get('imported'):
                index, phase = car.steps[car.leg-1]
                mode = 'ugv_relative' if phase is not None or self.track['stations'][index-1].get('pivot') else 'map_fixed'
            self.assertEqual(kwargs['yaw_mode'],mode)
            self.assertEqual(kwargs['height_frame'],'uav_map')
            self.events.append(('follow',args[1]))
            yield NS(lease_id='test', prepare_entry=lambda token, goal: self.assertEqual(token, car.roof_token))
            if self.track.get('imported'):
                uav.pose.return_value=(*self.imported_roof(car, args[1]-self.c.air_from_map[2,3]), 0.)
        uav.follow_ugv.side_effect=lease
        inputs, winch = Mock(), Mock()
        inputs.airborne_takeover.return_value=False
        inputs.grounded.return_value=True
        inputs.localized.return_value=True
        data={'/mavros/state':uav.fcu, '/winch/duty':NS(data=0), '/winch/distance':NS(data=.4),
              '/ugv/pose_map':NS(), '/uav/odom':NS()}
        def get(key):
            if key not in data:
                raise RuntimeError(key+' 反馈过期')
            return data[key]
        inputs.get.side_effect=get
        def mode(value):
            self.events.append(value)
            data['/winch/state']=NS(data='LOW' if value=='AUTO' else 'OFF')
            inputs.latest={k:(0. if fault=='stale' else time.monotonic(),v) for k,v in data.items()}
        winch.mode.side_effect = AssertionError('托管任务禁止直接切换绞盘')
        winch.prewind.side_effect = lambda **kw: self.events.append('prewind')
        winch.enable_auto.side_effect = lambda token, **kw: mode('AUTO')
        data['/winch/state'] = NS(data='OFF')
        self.points, self.photos, self.holds, self.alignments = [], [], [], []
        if car.pace.d05s2c3t:
            if fault in ('aligned', 'moving_during_hold'):
                uav.state = 'HOVER'
                uav.roof_goal.side_effect = lambda *a,**k:(uav.pose.return_value,1.13)
            def hover(seconds, *, observe=None):
                if observe and fault in ('aligned', 'moving_during_hold'):
                    r,t = uav.transform.return_value
                    x,y,z,angle = uav.pose.return_value
                    p = r @ [x,y,z]+t
                    a = math.atan2(r[1,0], r[0,0])+math.radians(angle)
                    pose = NS(position=NS(x=p[0],y=p[1],z=p[2]),
                              orientation=NS(x=0.,y=0.,z=math.sin(a/2),w=math.cos(a/2)))
                    for k in range(12):
                        car.test_clock.now += .1
                        car.test_sample(car.goal,'ARRIVED',receipt(car.roof_token,'ARRIVED'))
                        stamp = NS(to_sec=lambda:car.test_clock.now)
                        speed = .2 if fault == 'moving_during_hold' and k == 5 else 0.
                        data['/uav/odom'] = NS(header=NS(stamp=stamp,frame_id='uav_odom'),
                            child_frame_id='uav_control', pose=NS(pose=pose),
                            twist=NS(twist=NS(linear=NS(x=speed,y=0.,z=0.))))
                        observe()
                elif observe:
                    observe()
                if seconds == .5:
                    retry = fault == 'retract' and len(self.points) == 8
                    data['/winch/state'].data = 'MID' if retry else 'LOW'
                    data['/winch/duty'].data = 130 if retry else 0
                    if fault != 'no_new_winch' or len(self.points) != 8:
                        inputs.latest = {k:(time.monotonic(),v) for k,v in data.items()}
            uav.hover.side_effect = hover
        def report(phase, message, **kw):
            if phase == 'RETURN_ROW' and 'R01-05' in message:
                if fault == 'return_lost':
                    inputs.localized.return_value = False
                if fault == 'return_pilot':
                    inputs.airborne_takeover.return_value = True
            if phase == 'CROSSOVER' and fault == 'cross_skip':
                car.send_path([car.confirmed(),self.track['points'][5]])
            if phase in ('CROSSOVER_DONE','STATION') and 'relative_yaw_end_deg' in kw:
                self.crossings.append(kw)
                if fault == 'cross_pilot':
                    inputs.airborne_takeover.return_value=True
                if fault == 'cross_winch':
                    data['/winch/duty'].data=-1
            if phase == 'POINT':
                enabled = trigger is not None or (self.task == FOUR_20 and capture_photos)
                self.assertEqual('photo_start_ns' in kw, enabled)
                self.assertEqual('photo_end_mono' in kw, enabled)
                if trigger:
                    self.assertEqual(trigger.point.call_count, len(self.points)+1)
                if 'photo_start_ns' in kw:
                    self.photos.append(kw)
            if phase == 'POINT_DONE':
                self.points.append(kw['point'])
                self.holds.append(kw)
                if fault == 'lost':
                    inputs.localized.return_value=False
                if fault == 'last_tf' and kw['point']==self.track['stations'][-1]['targets'][-1]['name']:
                    uav.transform.return_value[1][2] -= .5
                total = sum(len(s['targets']) for s in self.track['stations'])
                self.assertTrue(message.startswith(f"{len(self.points)}/{total} · "))
                if fault in ('pilot','pilot_bad','pilot_stale'):
                    inputs.airborne_takeover.return_value=True
                    if fault=='pilot_bad':
                        data['/winch/duty'].data=-1
                    if fault=='pilot_stale':
                        del data['/ugv/pose_map']
            if phase == 'ROOF_ALIGN':
                self.assertIn(self.track['labels'][-1],message)
            if phase == 'STATION':
                if 'departure_reused' in kw:
                    self.alignments.append(kw['departure_reused'])
                if car.arrival.window:
                    self.assertGreater(kw['ugv_rest_shadow_s'], .9)
                    if car.pace.timing:
                        self.assertGreater(kw['ugv_rest_credit_s'], .9)
                    else:
                        self.assertIsNone(kw['ugv_rest_credit_s'])
                else:
                    self.assertNotIn('ugv_rest_credit_s', kw)
                self.assertGreater(kw['samples'],0)
                self.assertTrue(math.isfinite(kw['follow_peak_m']))
            if phase=='POINT_DONE' and fault=='planner' and len(self.points)==3:
                raise RuntimeError('模拟 EGO 失败')
            if phase=='POINT_DONE' and fault in ('pending', 'duplicate', 'drift') and len(self.points)==3:
                clock = car.test_clock
                def update(dx, delta):
                    clock.now += delta
                    pose = list(car.goal)
                    pose[0] += dx
                    car.test_sample(pose,'ARRIVED',receipt(car.roof_token, 'ARRIVED'))
                update(.09,.06)
                update(.09,.06)
                self.assertEqual(car.gate.counts, [2,0])
                if fault=='drift':
                    car.confirmed(dispatch_start=car.goal)
                # 等待车姿时只释放回调锁，不可越过待确认的站位去打点。
                before = uav.goto.call_count
                def resume(_):
                    self.assertEqual(len(self.points),3)
                    self.assertEqual(uav.goto.call_count,before)
                    update(0.,0.)
                    self.assertEqual(car.gate.counts, [2,0])
                    if fault=='duplicate':
                        clock.now += ros_client.FRESH + .01
                    else:
                        update(0.,.06)
                    car.cv.wait = old_wait
                old_wait = car.cv.wait
                car.cv.wait = resume
            if phase=='POINT_DONE' and fault=='spike' and len(self.points)==3:
                for seq in range(4):
                    clock = car.test_clock
                    clock.now += .06
                    pose = list(car.goal)
                    if seq < 3:
                        pose[0] += .085
                    car.test_sample(pose,'ARRIVED',receipt(car.roof_token, 'ARRIVED'))
            if fault=='winch' and len(self.points)==2:
                data['/winch/state']=NS(data='OFF')
            if phase=='OBSTACLE':
                self.events.append(phase)
        ctx=MissionContext(uav,car,winch,feedback=report)
        def record(*args,**kw):
            self.assertEqual(kw['task'],self.task)
            self.events.append('record')
            if kw.get('before_departure'):
                kw['before_departure'](kw['check_cancel'])
        with patch.object(task,'wait_recording',side_effect=record):
            return task.run(ctx,self.cfg,self.c,inputs,task=self.task,capture_photos=capture_photos,trigger=trigger)

    def imported_roof(self, car, z):
        offset, _ = self.uav.measure_roof_offset.return_value
        _, top = self.c.project_roof(car.goal, offset, self.uav.transform.return_value, z)
        return tuple(top)

    def test_candidate_is_diagnostic(self):
        from station_inspection import preview_entry
        cfg = NS(**self.c.cfg)
        inputs = Mock()
        inputs.get.return_value.twist.twist.linear = NS(x=.03,y=.04,z=0.)
        entry = preview_entry(inputs,(0.,0.,1.,179.),(.01,0.,1.,-179.),cfg)
        self.assertEqual(entry['next_point_yaw_deg'],2.)
        self.assertAlmostEqual(entry['entry_speed_mps'],.05)
        self.assertAlmostEqual(entry['candidate_line_s'],.8)
        inputs.get.side_effect = RuntimeError('失流')
        far = preview_entry(inputs,(0.,0.,1.,0.),(1.,0.,1.,0.),cfg)
        self.assertNotIn('entry_speed_mps',far)
        self.assertNotIn('candidate_line_s',far)

    def test_pace_end_to_end(self):
        from tools.uav.mn_pace import ENV, Pace
        for key in (FOUR_15, FOUR_56, FOUR_42):
            if key == FOUR_56:
                self.use_fifty_six()
            else:
                self.use_level_route(key)
            stops = self.track['stations']
            expected = [p['name'] for st in stops for p in st['targets']]
            for mode in ('shadow','timing','motion','fast'):
                pace = Pace('fast',4,4) if mode == 'fast' else Pace(mode)
                with self.subTest(key=key, mode=mode), patch.dict(os.environ, {ENV:json.dumps(pace.as_dict())}):
                    self.assertTrue(self.simulate(capture_photos=False))
                    self.assertEqual(self.points, expected)
                    self.assertEqual([x.args[0] for x in self.uav.hover.call_args_list],
                                     [3.] + [pace.dwell(1.)]*len(expected))
                    actions = [x.kwargs.get('inspection') for x in self.uav.goto.call_args_list]
                    self.assertEqual(actions.count('row'),len(expected)-len(stops))
                    self.assertEqual(actions.count('first'),int(pace.motion))
                    self.assertEqual(actions.count('entry'),len(stops)-1 if pace.motion else 0)
                    self.assertEqual(self.car.pub['mn_roof_path'].publish.call_count,
                                     1 if pace.motion else len(stops)+1)
                    self.uav.land.assert_called_once_with(.10, precision=True)

    def use_d05s2c3_fixture(self):
        # 用测试库双面七层路线模拟已导入车轨，独立测试无需现场签名资源。
        from map_manager.site import BCLEAR
        from tools.uav.mn_pace import D05S2C3
        self.use_level_route(ROUTE_TASKS['rl56'])
        track = self.track
        track.update(imported=True, track_id=BCLEAR+'_import', station_profile='pnc', terminal_aisle=D05S2C3)
        track['stations'][3].update(turns=True, relative_yaw_deg=track.pop('crossover')['relative_yaw_deg'])
        for station in track['stations']:
            for target in station['targets']:
                target.update(yaw_deg=station['yaw_deg'], hover_s=1.)

    def use_timed_fixture(self):
        from tools.uav.mn_pace import D05S2C3T, ENV, TIMED
        self.use_d05s2c3_fixture()
        self.track.update(terminal_aisle=D05S2C3T)
        for station in self.track['stations']:
            for target in station['targets'][1:-1]:
                target['hover_s'] = .5
        return patch.dict(os.environ, {ENV:json.dumps(TIMED.as_dict())})

    def test_timed_photos_require_fresh_probe_before_first_drive(self):
        with self.use_timed_fixture():
            trigger = Mock()
            trigger.probe.side_effect = RuntimeError('无新帧')
            with self.assertRaisesRegex(RuntimeError, '无新帧'):
                self.simulate(trigger=trigger)
            self.assertEqual(self.events[:2], ['prewind','record'])
            self.car.pub['mn_roof_path'].publish.assert_not_called()
            trigger.point.assert_not_called()
            self.uav.takeoff.assert_not_called()

    def test_photo_probe_rechecks_recording_and_ground_before_departure(self):
        import test7_recording as recording
        folder = self.folder.name
        path = folder+'/main.bag'
        session = dict(bag_dir=folder, bag_prefix=FOUR)
        modules = {key:Mock() for key in ('rospy','mavros_msgs.msg','std_msgs.msg')}
        modules['mavros_msgs.msg'].ExtendedState.LANDED_STATE_ON_GROUND = 1
        modules['rospy'].is_shutdown.return_value = False
        for fault in ('armed', 'lifted', 'winch', 'closed', 'changed', None):
            with self.subTest(fault=fault):
                received = {}
                data = {'/mavros/state':NS(connected=True,armed=False),
                        '/mavros/extended_state':NS(landed_state=1),
                        '/winch/state':NS(data='OFF'),
                        '/rc_record/session':NS(data=json.dumps(session)),
                        '/rc_record/status':NS(data='state=IDLE last=- rc_valid=True healthy=True')}
                def subscribe(key, kind, callback, *args, **kwargs):
                    received[key] = callback
                    callback(data[key],key)
                    return Mock()
                modules['rospy'].Subscriber.side_effect = subscribe
                def start(phase, message):
                    self.assertEqual(phase, 'WAIT_RECORD')
                    data['/rc_record/session'].data = json.dumps(dict(session, recording=True, active_bag_path=path))
                    data['/rc_record/status'].data = f'state=REC last={path} rc_valid=True healthy=True'
                def probe(check):
                    check()
                    if fault == 'armed':
                        data['/mavros/state'].armed = True
                    if fault == 'lifted':
                        data['/mavros/extended_state'].landed_state = 2
                    if fault == 'winch':
                        data['/winch/state'].data = 'LOW'
                    if fault == 'closed':
                        data['/rc_record/status'].data = 'state=IDLE last=- rc_valid=True healthy=True'
                    if fault == 'changed':
                        for key in ('/rc_record/status','/rc_record/session'):
                            data[key].data = data[key].data.replace('main.bag','next.bag')
                    for key, callback in received.items():
                        callback(data[key], key)
                kwargs = dict(task=FOUR, feedback=start, before_departure=probe)
                car = Mock(route={'labels':['开始','首站']})
                with patch.dict(sys.modules, modules), patch.dict(os.environ, ORANGE_TRIP_FOLDER=folder):
                    if fault:
                        with self.assertRaises(RuntimeError):
                            recording.wait_recording(car, **kwargs)
                    else:
                        recording.wait_recording(car, **kwargs)
                        self.assertGreaterEqual(car.check_ready.call_count,4)

    def test_timed_photo_error_and_retraction_do_not_repeat_or_wait(self):
        with self.use_timed_fixture():
            trigger = Mock()
            trigger.probe.side_effect = lambda check, seconds: (check(), self.assertEqual(seconds,.5))
            trigger.point.return_value = '通道已断开'
            self.assertTrue(self.simulate('retract', trigger=trigger))
            trigger.probe.assert_called_once()
            self.assertEqual([(c.args[0], c.args[1]) for c in trigger.point.call_args_list],
                             list(enumerate(self.points, 1)))
            self.assertEqual(len(self.photos),56)
            self.assertTrue(all(p['photo_error'] == '通道已断开' for p in self.photos))
            self.assertEqual([h['index'] for h in self.holds if h.get('winch_extended')],[9])
            self.assertEqual(self.uav.hover.call_count,58)
            self.uav.land.assert_called_once_with(.10, precision=True)

    def test_timed_rows_ground_waits_and_six_entry_handoffs(self):
        with self.use_timed_fixture():
            self.assertTrue(self.simulate(capture_photos=False))
            paths = self.car.pub['mn_roof_path'].publish.call_args_list
            self.assertEqual([len(c.args[0].poses) for c in paths], [2]*11)
            self.assertNotIn('mn_transfer_path', self.car.pub)
            self.assertEqual(self.events[:6], ['prewind','record',('drive',100),('drive',101),'AUTO','arm'])
            self.assertEqual([c.args[0] for c in self.uav.hover.call_args_list], [3.]+([1.]+[.5]*5+[1.])*8)
            descents = [r for r in self.holds if 'winch_extended' in r]
            self.assertEqual(len(descents), 20)
            self.assertFalse(any(r['winch_extended'] for r in descents))
            points = [c for c in self.uav.goto.call_args_list if 'waypoint' in c.kwargs]
            self.assertEqual(len(points),56)
            entries = []
            for i, (station, token) in enumerate(zip(self.track['stations'], (None,102,103,104,None,108,109,110))):
                first = points[7*i]
                self.assertEqual([c.kwargs.get('inspection') for c in points[7*i+1:7*i+7]], ['row_timed']*5+['row'])
                if token is None:
                    self.assertNotIn('inspection',first.kwargs)
                else:
                    self.assertEqual(first.kwargs['inspection'],'entry')
                    self.assertEqual(first.kwargs['handoff'], ('test',token))
                    self.assertEqual(first.args[3], station['targets'][0]['yaw_deg'])
                    entries.append(first.args[3])
            self.assertNotEqual(entries[0],entries[-1])
            self.assertEqual([e['roof_token'] for e in self.crossings],[105,106,107])
            self.uav.land.assert_called_once_with(.10,precision=True)

    def test_timed_winch_fallback_and_departure_evidence(self):
        with self.use_timed_fixture():
            for fault in ('retract', 'no_new_winch'):
                with self.subTest(fault=fault):
                    self.assertTrue(self.simulate(fault,capture_photos=False))
                    self.assertEqual([h['index'] for h in self.holds if h.get('winch_extended')],[9])
                    self.assertEqual(self.uav.hover.call_count,58)
                    self.assertEqual([c.args[0] for c in self.uav.hover.call_args_list[9:11]], [.5,.5])
            for fault, reuse in [('aligned', True),('moving_during_hold',False)]:
                with self.subTest(fault=fault):
                    self.assertTrue(self.simulate(fault,capture_photos=False))
                    self.assertEqual(self.alignments, [reuse]*6)
                    self.assertEqual(self.car.leg,11)

    def test_recovery_before_b10_never_reuses_high_departure(self):
        from station_inspection import HoverInspection
        from tools.uav.mn_pace import TIMED, D07P19
        self.use_level_route(FOUR_203)
        # 只取 25 站末点上升至 08 行、随后要退至 02 行的局部动作。旧趟的对正不能继承。
        station = self.track['stations'][24]
        for p in station['targets']:
            p['yaw_deg'] = self.track['yaw_deg']
        station['exit_via'] = station['targets'][-2::-1]
        self.track['terminal_release'] = D07P19
        monitor, roof, corridor = Mock(), Mock(), Mock()
        monitor.car.route, monitor.car.pace = self.track, TIMED
        monitor.car.pace_metrics = {}
        monitor.ctx.ugv = monitor.car
        corridor.check_leg.return_value = self.track['points'][25:27]
        with self.assertRaisesRegex(ValueError, '不允许拍照'):
            HoverInspection(self.cfg, corridor, monitor, Mock())
        visit = HoverInspection(self.cfg, corridor, monitor, False)
        visit.index = 168
        visit.departure = Mock()
        with patch('station_inspection.hover_point') as capture, patch('station_inspection.DepartureProof') as proof:
            visit.visit(monitor.ctx, 24, station, roof)
            self.assertEqual(visit.index, 175)
            self.assertEqual(capture.call_count, 7)
            proof.assert_not_called()
            self.assertTrue(all(call.kwargs['departure'] is None for call in capture.call_args_list))
        self.assertIsNone(visit.departure)
        self.assertEqual([call.args[:3] for call in monitor.ctx.uav.goto.call_args_list],
                         [tuple(p['xyz']) for p in station['exit_via']])
        self.assertEqual(corridor.check_station.call_count, 7)
        with patch('station_inspection.follow_leg', return_value='test') as follow:
            visit.transfer(monitor.ctx, 24, roof)
            self.assertIsNone(follow.call_args.kwargs['aligned'])
            self.assertEqual(follow.call_args.kwargs['height'], station['targets'][0]['uav_map'][2])

    def test_signed_full_scans_one_takeoff_and_no_photos(self):
        from tools.orange_task import plan, aisle
        from tools.uav.mn_pace import LONG_RELEASES, SINGLE_RELEASES, POINT_RELEASES, ENV, TIMED
        from import_route import build, loader
        for code in sorted(LONG_RELEASES):
            with self.subTest(code=code), patch.dict(os.environ, {ENV:json.dumps(TIMED.as_dict())}):
                if not (Path.home()/'.config/orange-task/terminal'/(code+'.orangetask')).is_file():
                    self.skipTest('隔离 HOME 内未安装整面任务')
                signed = aisle.read_release(code)
                self.site = plan.task_site(signed)
                _, selected = build(signed)
                self.cfg, self.track, _ = loader(signed, selected)(self.site)
                self.start = self.track['points'][0]
                chosen = flight_site(self.site, self.track)
                prior = chosen.verify_map(chosen.mapping) if code in POINT_RELEASES else None
                self.c = FourCorridor(chosen, self.track, prior)
                # K 入口朝端墙，与两版右排 203 点的起始朝向相反。
                single = code in SINGLE_RELEASES
                center = np.array([*chosen.uav['reloc_center_xy_m'],chosen.uav['reloc_center_z_m']])
                rotation = np.eye(3) if single else np.diag([-1.,-1.,1.])
                tf = self.c.air_from_map
                odom = rotation @ tf[:3,:3], rotation @ (tf[:3,3] - center)
                self.assertTrue(self.simulate('aligned', capture_photos=False, odom_from_map=odom))
                self.assertEqual(self.points, [p['id'] for s in signed['stations'] for p in s['targets']])
                self.assertEqual(len(self.points), 203 if single else 406)
                self.assertFalse(self.photos)
                self.assertEqual(self.events.count('arm'), 1)
                self.assertEqual(self.car.leg, 30 if single else 61)
                self.assertEqual(self.alignments, [True]*28 if single else [True]*24+[False]+[True]*31)
                self.assertEqual(len(self.crossings), 0 if single else 3)
                self.assertEqual([c.args[0] for c in self.uav.hover.call_args_list],
                                 [3.] + ([1.]+[.5]*5+[1.])*(29 if single else 58))
                self.uav.land.assert_called_once_with(.10, precision=True)

    def test_timed_late_drift_obstacle_and_takeover(self):
        with self.use_timed_fixture():
            with self.assertRaisesRegex(RuntimeError,'XY.*3/3'):
                self.simulate('late_cross_drift',capture_photos=False)
            self.assertEqual((len(self.points),self.car.leg),(28,8))
            self.uav.land.assert_not_called()
            self.uav.stop.assert_called()
            self.car.pub['stop'].publish.assert_called()
            self.assertFalse(self.simulate(('obstacle',7),capture_photos=False))
            self.assertEqual(len(self.points),28)
            with self.assertRaises(PilotTakeover):
                self.simulate('cross_pilot',capture_photos=False)
            self.uav.land.assert_not_called()
            for fault in ('wrong_home_profile','expired','lost_ride','old','cross_winch'):
                with self.subTest(fault=fault), self.assertRaises(RuntimeError):
                    self.simulate(fault,capture_photos=False)

    def test_d05s2c3_only_vertical_rows_and_standard_transfers(self):
        from tools.uav.mn_pace import ENV, EXPERIMENT
        self.use_d05s2c3_fixture()
        with patch.dict(os.environ, {ENV:json.dumps(EXPERIMENT.as_dict())}), \
                patch('station_inspection.preview_entry', side_effect=AssertionError('不应预交接')):
            self.assertTrue(self.simulate(capture_photos=False))
            self.assertEqual(self.events[:6], ['prewind','record',('drive',100),('drive',101),'AUTO','arm'])
            self.assertEqual([len(c.args[0].poses) for c in self.car.pub['mn_roof_path'].publish.call_args_list],
                             [2]*11)
            self.assertNotIn('mn_transfer_path', self.car.pub)
            self.assertEqual([e['roof_token'] for e in self.crossings], [105,106,107])
            self.assertEqual([c.args[0] for c in self.uav.hover.call_args_list], [3.]+[1.]*56)
            calls = self.uav.goto.call_args_list
            self.assertFalse(any('handoff' in c.kwargs for c in calls))
            points = [c for c in calls if 'waypoint' in c.kwargs]
            self.assertEqual([c.kwargs['waypoint'] for c in points], self.points)
            self.assertEqual([c.kwargs.get('inspection') for c in points], ([None]+['row']*6)*8)
            dz = [b.args[2]-a.args[2] for a,b in zip(calls,calls[1:]) if b.kwargs.get('inspection') == 'row']
            self.assertEqual((sum(z > 0 for z in dz), sum(z < 0 for z in dz)), (24,24))
            self.uav.land.assert_called_once_with(.10, precision=True)
            self.assertFalse(self.simulate(('obstacle',7), capture_photos=False))
            self.assertEqual((self.car.leg,len(self.points)), (7,28))
            self.uav.land.assert_not_called()
            with self.assertRaisesRegex(RuntimeError, '档位'):
                self.simulate('wrong_home_profile', capture_photos=False)
            self.car.pub['mn_roof_path'].publish.assert_not_called()
            self.uav.takeoff.assert_not_called()

    def test_d05s2c3_rejects_other_tracks_modes_and_nonvertical_rows(self):
        from tools.uav.mn_pace import ENV, EXPERIMENT, Pace
        self.use_d05s2c3_fixture()
        for pace in (Pace(), Pace('fast',2,3)):
            with patch.dict(os.environ, {ENV:json.dumps(pace.as_dict())}), self.assertRaisesRegex(ValueError,'签名'):
                StationCar(self.track, self.c.pnc, mn_obstacles=True)
        with patch.dict(os.environ, {ENV:json.dumps(EXPERIMENT.as_dict())}):
            for changed in (dict(terminal_aisle='D05'), dict(imported=False), dict(stations=self.track['stations'][:-1])):
                with self.assertRaisesRegex(ValueError,'D05S2C3'):
                    StationCar(dict(self.track, **changed), self.c.pnc, mn_obstacles=True)
            with self.assertRaisesRegex(ValueError,'签名'):
                StationCar(self.track, self.c.pnc, mn_obstacles=False)
            first, second = self.track['stations'][1]['targets'][:2]
            x, y, z = second['xyz']
            for changed in (dict(xyz=[x+.01,y,z]), dict(yaw_deg=second['yaw_deg']+1), dict(xyz=first['xyz'])):
                with patch.dict(second, changed), self.assertRaisesRegex(ValueError,'同列'):
                    StationCar(self.track, self.c.pnc, mn_obstacles=True)

    def test_one_approach_three_leases_eight_points(self):
        x, y, a = self.start
        self.start = [x+.062, y, a+math.pi]
        self.assertTrue(self.simulate())
        self.assertEqual(self.events[:6],['prewind','record',('drive',100),('drive',101),'AUTO','arm'])
        self.assertEqual(self.points,['R29-02','R29-03','R28-03','R28-02','R27-02','R27-03','R26-03','R26-02'])
        self.assertEqual([e[1] for e in self.events if e[0]=='drive'],list(range(100,105)))
        self.assertEqual([e[1] for e in self.events if e[0]=='follow'],
                         [s['targets'][-1]['uav_map'][2] for s in self.track['stations'][:-1]])
        self.assertEqual(self.events.count('OFF'), 0)
        self.uav.land.assert_called_once_with(.10,precision=True)
        self.car.pub['goal'].publish.assert_not_called()
        self.car.pub['path'].publish.assert_not_called()
        with self.assertRaisesRegex(RuntimeError,'已结束'):
            self.car.send_path(self.track['points'][-2:])

    def test_pending_holds_new_action_and_recovers(self):
        self.assertTrue(self.simulate('pending'))
        self.assertEqual(len(self.points),8)
        for fault, message in [('duplicate','过期|断开'),('drift','实际发车位'),('planner','EGO')]:
            with self.subTest(fault=fault), self.assertRaisesRegex((ValueError,RuntimeError),message):
                self.simulate(fault)
            self.assertEqual(len(self.points),3)
            self.assertNotIn('OFF',self.events)
            self.uav.stop.assert_called_once()

    def test_declared_policy_through_arrival_and_next_launch(self):
        for setup in (lambda:None,self.use_ten_stations,self.use_high_route):
            setup()
            with self.assertRaisesRegex(RuntimeError,'S28 .*3/3'):
                self.simulate('offset')
        self.use_long_route()
        self.assertTrue(self.simulate('offset'))
        self.assertEqual(len(self.points),40)
        with self.assertRaisesRegex(RuntimeError,'S10 .*3/3'):
            self.simulate('edge')
        self.uav.land.assert_not_called()
        self.assertNotIn('OFF',self.events)

    def test_station_fault_is_latched_before_next_action(self):
        with self.assertRaisesRegex(RuntimeError, 'S28 .*3/3'):
            self.simulate('spike')
        self.assertEqual(len(self.points), 3)
        self.assertNotIn('OFF', self.events)
        self.car.pub['stop'].publish.assert_called()
        self.uav.stop.assert_called_once()
        self.uav.land.assert_not_called()

    def test_ground_obstacle_and_failed_handoff(self):
        for fault in ('ground','miss','stale'):
            with self.subTest(fault=fault), self.assertRaises((RuntimeError,ValueError,TimeoutError)):
                self.simulate(fault)
            self.uav.wait_arm.assert_not_called()
            self.uav.takeoff.assert_not_called()
            self.assertEqual(self.events.count('OFF'), 0)
            self.car.pub['stop'].publish.assert_called()

    def test_no_reuse_of_receipt_or_failed_winch(self):
        for fault in ('old','winch','expired'):
            with self.subTest(fault=fault), self.assertRaisesRegex(RuntimeError,'过期' if fault=='expired' else '回执'):
                self.simulate(fault)
            self.uav.land.assert_not_called()
            self.assertEqual(len(self.points),2)
            self.car.pub['stop'].publish.assert_called()

    def test_missing_or_mixed_obstacle_policy_blocks_dispatch(self):
        car = self.transport(None)
        car.before_dispatch = Mock()
        turn = approach(self.track,self.start,self.c.pnc)
        for data in ('v1 0 READY', receipt(0,'READY').replace(DIGEST,'stale'),
                     receipt(0,'READY').replace('READY 3','READY 1')):
            car.receive(NS(data=data),'roof_state')
            with self.assertRaisesRegex(RuntimeError, '激光策略'):
                car.send_path([self.start, turn])
        car.pub['mn_roof_path'].publish.assert_not_called()
        car.before_dispatch.assert_not_called()
        self.assertEqual(car.leg, 0)

    def test_cancel_before_turn_and_wrong_first_goal(self):
        self.events = []
        car = self.transport(None)
        car.before_dispatch = Mock(side_effect=InterruptedError('取消'))
        with self.assertRaisesRegex(ValueError,'站序'):
            car.send_path(self.track['points'][:2])
        turn = approach(self.track,self.start,self.c.pnc)
        with self.assertRaises(InterruptedError):
            car.send_path([self.start,turn])
        self.assertEqual(car.leg,0)
        car.pub['mn_roof_path'].publish.assert_not_called()

    def test_air_obstacle_retains_healthy_auto(self):
        self.assertFalse(self.simulate('air'))
        self.assertEqual(len(self.points),4)
        self.assertEqual(self.events[-1],'OBSTACLE')
        self.car.pub['stop'].publish.assert_called()
        self.uav.land.assert_not_called()


if __name__=='__main__':
    unittest.main()
