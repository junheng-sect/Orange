"""MN 四站闭环测试。ROS 只替换传输，保留车端回执匹配、停稳计时和任务动作。"""
from contextlib import contextmanager
import itertools
import math
from pathlib import Path
import sys
import tempfile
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
from map_manager.four_stations import FOUR, FOUR_20, FOUR_28, load_four, flight_site
from ugv_bridge import ros_client
from four_route import FourCorridor, StationCar, approach
from skills import MissionContext, PilotTakeover
from base_inputs import Inputs
from tools.uav.four_prior import combine, nominal_mask, pass_counts
from orange_gates import LIMITS
import mission_mn_four as task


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
        self.car.pub['roof_path'].publish.assert_not_called()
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
            self.car.pub['roof_path'].publish.assert_not_called()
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
            self.assertEqual([e for e in self.events if e in ('OFF','AUTO')],['OFF','AUTO'])
            self.assertEqual(self.events.count('AUTO'),1)
            self.uav.stop.assert_called_once()
            self.car.pub['stop'].publish.assert_called()
            self.uav.land.assert_not_called()
            for fault in ('pilot_bad','pilot_stale'):
                with self.assertRaises(RuntimeError) as err:
                    self.simulate(fault)
                self.assertNotIsInstance(err.exception,PilotTakeover)
                self.assertEqual(self.events[-1],'OFF')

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
        car.pub['roof_path'].publish.assert_not_called()

    def test_empty_car_confirms_live_pose_and_can_cancel(self):
        from tools.ugv.mn_empty import run_four
        x, y, a = self.start
        self.start = [x+.062,y,a+math.pi]
        car = self.transport(None)
        confirm = Mock(return_value='NO')
        with patch('builtins.print'):
            run_four(car, Mock(), confirm=confirm)
        confirm.assert_called_once()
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

    def transport(self, fault):
        modules = {k:Mock() for k in ('rospy','geometry_msgs.msg','nav_msgs.msg','std_msgs.msg','ugv_bridge.msg')}
        clock = NS(now=10.)
        clock.monotonic = lambda: clock.now
        stamps = itertools.count(100)
        modules['rospy'].Time.now.side_effect = lambda: NS(to_nsec=lambda value=next(stamps): value)
        modules['rospy'].Publisher.side_effect = lambda *a,**k:Mock()
        modules['nav_msgs.msg'].Path.side_effect = lambda:NS(header=NS(), poses=[])
        modules['geometry_msgs.msg'].PoseStamped.side_effect = lambda header:NS(header=header,
            pose=NS(position=NS(),orientation=NS(x=0.,y=0.)))
        for p in (patch.dict(sys.modules,modules),patch.object(ros_client, 'time',clock)):
            p.start()
            self.addCleanup(p.stop)
        self.car = car = StationCar(self.track, self.c.pnc)
        car.connected = Mock(return_value=True)

        def sample(pose, state, roof):
            x,y,a = pose
            car.receive(NS(ws_connected=True, ugv_alive=True, connection_gen=4, location_ok=True,
                           pose_fresh=True, odom_fresh=True, map_id=self.track['map_id'],
                           floor_id=self.track['floor_id']), 'status')
            car.receive(NS(data=state),'state')
            car.receive(NS(data=roof),'roof_state')
            car.receive(NS(pose=NS(position=NS(x=x,y=y,z=0.),
                                  orientation=NS(x=0.,y=0.,z=math.sin(a/2),w=math.cos(a/2)))),'pose')
            car.receive(NS(twist=NS(twist=NS(linear=NS(x=0.),angular=NS(z=0.)))),'odom')

        sample(self.start, 'IDLE', 'v1 0 READY')
        def arrival(msg):
            self.assertEqual(len(msg.poses),2)
            self.assertEqual(msg.header.frame_id,'ugv_map')
            token = car.roof_token
            self.assertIsNone(car.check_ride())
            self.assertFalse(car.wait_arrived(0))
            goal = list(car.goal)
            self.events.append(('drive',token))
            if fault == 'ground' and car.leg==1 or fault == 'air' and car.leg==4:
                sample(goal,'IDLE',f'v1 {token} OBSTACLE')
                return
            if fault == 'miss' and car.leg==2:
                goal[0] += .09
            sample(goal,'MOVING',f'v1 {token} MOVING')
            for i in range(22):
                clock.now += .1
                sample(goal,'ARRIVED',f'v1 {token} ARRIVED')
                if i<20:
                    self.assertFalse(car.wait_arrived(0))
            self.assertTrue(car.wait_arrived(0))
            if fault == 'old' and car.leg==3:
                sample(goal,'ARRIVED',f'v1 {token-1} ARRIVED')
                clock.now += ros_client.FRESH+.01
                sample(goal,'ARRIVED',f'v1 {token-1} ARRIVED')
        car.pub['roof_path'].publish.side_effect = arrival
        return car

    def simulate(self, fault=None, *, capture_photos=True):
        self.events = []
        car = self.transport(fault)
        self.uav = uav = Mock()
        uav.c = NS(**self.c.cfg)
        uav.fcu = NS(connected=True, armed=False, mode='POSCTL')
        uav.ext.landed_state=1
        uav.transform.return_value = (np.eye(3), np.array([0.,0.,-.88]))
        uav.measure_roof_offset.return_value = ((0.,0.,.45),0.)
        uav.roof_goal.return_value = ((0.,0.,1.33,0.),1.13)
        uav.pose.return_value=(0.,0.,.65,0.)
        def takeoff(height):
            self.assertLess(height,1.)
            uav.pose.return_value=(0.,0.,height+.65,0.)
        uav.takeoff.side_effect=takeoff
        def goto(*point, frame):
            self.assertEqual(frame,'map')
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
            self.assertEqual(kwargs['yaw_mode'],'map_fixed')
            self.assertEqual(kwargs['height_frame'],'uav_map')
            self.events.append(('follow',args[1]))
            yield NS(lease_id='test')
        uav.follow_ugv.side_effect=lease
        inputs, winch = Mock(), Mock()
        inputs.airborne_takeover.return_value=False
        inputs.grounded.return_value=True
        inputs.localized.return_value=True
        data={'/mavros/state':uav.fcu, '/winch/duty':NS(data=0), '/winch/distance':NS(data=.4),
              '/ugv/pose_map':NS(), '/uav/odom':NS()}
        inputs.get.side_effect=data.__getitem__
        def mode(value):
            self.events.append(value)
            data['/winch/state']=NS(data='LOW' if value=='AUTO' else 'OFF')
            inputs.latest={k:(0. if fault=='stale' else task.time.monotonic(),v) for k,v in data.items()}
        winch.mode.side_effect=mode
        self.points, self.photos = [], []
        def report(phase, message, **kw):
            if phase == 'POINT':
                self.assertEqual('photo_start_ns' in kw, self.task == FOUR_20 and capture_photos)
                self.assertEqual('photo_end_mono' in kw, self.task == FOUR_20 and capture_photos)
                if 'photo_start_ns' in kw:
                    self.photos.append(kw)
            if phase == 'POINT_DONE':
                self.points.append(kw['point'])
                self.assertTrue(message.startswith(f"{len(self.points)}/{len(self.cfg['rows_agl_m'])*len(self.track['stations'])} · "))
                if fault in ('pilot','pilot_bad','pilot_stale'):
                    inputs.airborne_takeover.return_value=True
                    if fault=='pilot_bad':
                        data['/winch/duty'].data=-1
                    if fault=='pilot_stale':
                        del data['/ugv/pose_map']
            if phase == 'ROOF_ALIGN':
                self.assertIn(self.track['labels'][-1],message)
            if phase == 'STATION':
                self.assertGreater(kw['samples'],0)
                self.assertTrue(math.isfinite(kw['follow_peak_m']))
            if fault=='winch' and len(self.points)==2:
                data['/winch/state']=NS(data='OFF')
            if phase=='OBSTACLE':
                self.events.append(phase)
        ctx=MissionContext(uav,car,winch,feedback=report)
        def record(*args,**kw):
            self.assertEqual(kw['task'],self.task)
            self.events.append('record')
        with patch.object(task,'wait_recording',side_effect=record):
            return task.run(ctx,self.cfg,self.c,inputs,task=self.task,capture_photos=capture_photos)

    def test_one_approach_three_leases_eight_points(self):
        x, y, a = self.start
        self.start = [x+.062, y, a+math.pi]
        self.assertTrue(self.simulate())
        self.assertEqual(self.events[:6],['OFF','record',('drive',100),('drive',101),'AUTO','arm'])
        self.assertEqual(self.points,['R29-02','R29-03','R28-03','R28-02','R27-02','R27-03','R26-03','R26-02'])
        self.assertEqual([e[1] for e in self.events if e[0]=='drive'],list(range(100,105)))
        self.assertEqual([e[1] for e in self.events if e[0]=='follow'],
                         [s['targets'][-1]['uav_map'][2] for s in self.track['stations'][:-1]])
        self.assertEqual(self.events[-1],'OFF')
        self.uav.land.assert_called_once_with(.10,precision=True)
        self.car.pub['goal'].publish.assert_not_called()
        self.car.pub['path'].publish.assert_not_called()
        with self.assertRaisesRegex(RuntimeError,'已结束'):
            self.car.send_path(self.track['points'][-2:])

    def test_ground_obstacle_and_failed_handoff(self):
        for fault in ('ground','miss','stale'):
            with self.subTest(fault=fault), self.assertRaises((RuntimeError,ValueError,TimeoutError)):
                self.simulate(fault)
            self.uav.wait_arm.assert_not_called()
            self.uav.takeoff.assert_not_called()
            self.assertEqual(self.events[-1],'OFF')
            self.car.pub['stop'].publish.assert_called()

    def test_no_reuse_of_receipt_or_failed_winch(self):
        for fault in ('old','winch'):
            with self.subTest(fault=fault), self.assertRaisesRegex(RuntimeError,'回执'):
                self.simulate(fault)
            self.uav.land.assert_not_called()
            self.assertEqual(len(self.points),2)
            self.car.pub['stop'].publish.assert_called()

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
        car.pub['roof_path'].publish.assert_not_called()

    def test_air_obstacle_retains_healthy_auto(self):
        self.assertFalse(self.simulate('air'))
        self.assertEqual(len(self.points),4)
        self.assertEqual(self.events[-1],'OBSTACLE')
        self.car.pub['stop'].publish.assert_called()
        self.uav.land.assert_not_called()


if __name__=='__main__':
    unittest.main()
