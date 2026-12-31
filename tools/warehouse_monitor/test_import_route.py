"""仅临时目录、仿真硬件和原底座状态机。禁止访问真实设备或 ROS。"""
from contextlib import redirect_stdout
from io import StringIO
import json
import os
from pathlib import Path
from threading import Event
import unittest
from unittest.mock import patch

import numpy as np

import import_route as route
import mn_four
from console_protocol import expected_flight, start_catalog
from mn_four_sim import simulation
from tools.orange_task.plan import prepare, preset
from tools.uav.mn_pace import Pace
from trip_entry import check_flight


class ImportedTrip(unittest.TestCase):
    def setUp(self):
        for obj, name in ((mn_four.board,'rpc'), (mn_four.board,'start'), (mn_four,'observed_map')):
            guard = patch.object(obj, name, side_effect=AssertionError('不应访问板端'))
            guard.start()
            self.addCleanup(guard.stop)
        self.fixture = simulation(route.SITE)
        self.api = self.fixture.__enter__()
        self.addCleanup(self.fixture.__exit__, None, None, None)
        self.stop = Event()
        self.sent = []
        self.key = 'b'*32
        source = preset('uav_mn_four_56')
        source.update(id='demo', name='实测站位样例', stations=source['stations'][:3])
        source['stations'][0]['targets'][1].update(yaw_deg=39.4, hover_s=1.35)
        source['stations'][1]['yaw_deg'] += 90.
        self.task = prepare(source)

    def exercise(self, hook=None, *, attach=False):
        send = self.api.rpc
        count = 0
        def wrapped(verb, body):
            nonlocal count
            count += 1
            self.assertLess(count, 120)
            if verb != 'status':
                self.sent.append(verb)
            reply = send(verb, body)
            if hook:
                hook(verb, reply)
            if reply.get('recent') and reply['state'] == 'ready':
                self.stop.set()
            return reply
        display = mn_four.Display(True)
        with patch.object(self.api, 'rpc', wrapped), patch.object(mn_four.time, 'sleep'), redirect_stdout(StringIO()):
            if attach:
                return mn_four.run(None, self.stop, self.api, display, attach_only=True)
            return mn_four.run_imported(self.task, self.stop, self.api, display, request_id=self.key)

    def test_full_face_return_is_not_an_import_template(self):
        with self.assertRaisesRegex(ValueError, '模板'):
            preset('uav_mn_four_203')
        with self.assertRaisesRegex(ValueError, '模板'):
            prepare(dict(preset('uav_mn_four_70'), profile='uav_mn_four_203'))

    def test_freeze_and_run_once(self):
        self.assertEqual(self.exercise(), 0)
        self.assertEqual(self.sent, ['prepare','submit','down'])
        owner = json.loads((self.api.STATE/'mn_four.json').read_text())
        self.assertEqual(owner['id'], self.key)
        self.assertEqual(self.api.hw.executions, [self.task['profile']])
        folder = self.api.app.folder
        self.assertEqual(json.loads((folder/'import_task.json').read_text()), self.task)
        flight = self.api.app.flight
        self.assertEqual(flight['import_digest'], owner['importDigest'])
        self.assertFalse(flight['parameters']['capturePhotos'])
        self.assertEqual(flight['track']['stations'][0]['targets'][1]['hover_s'], 1.35)
        self.assertEqual(flight['track']['stations'][0]['targets'][1]['yaw_deg'], 39.4)
        with self.assertRaises(FileExistsError):
            route.freeze(self.api.STATE, mn_four.flight_binding(owner), self.task)

    def test_noetic_pose_and_child_environment(self):
        try:
            import rospy
        except ImportError:
            self.skipTest('仅隔离 Noetic')
        from types import SimpleNamespace as NS
        import console_hardware as h
        from map_manager.site import load_site
        from geometry_msgs.msg import PoseStamped
        from ugv_bridge.msg import UGVStatus  # 源码路径不能遮住 catkin 生成消息
        self.assertEqual(UGVStatus._type, 'ugv_bridge/UGVStatus')
        site = load_site(route.SITE)
        hw = h.Hardware.__new__(h.Hardware)
        hw.fixed = False
        hw.inputs = NS(ttl={}, subs=[])
        data, selected = route.build(self.task)
        with patch.multiple(h.base, site=site, owner='f'*32, mapping=site.mapping), \
                patch.object(h.base,'start'), patch.object(h,'fingerprint',return_value=self.task['mapSha256']), \
                patch.object(rospy,'Subscriber') as sub, patch.object(h.subprocess,'Popen') as proc:
            old, _ = mn_four.selection(56,route.SITE,level_ev=True)
            hw.start(old, lambda *_: None, level_ev=True)
            sub.assert_not_called()
            hw.start(data, lambda *_: None, level_ev=True)
            sub.assert_called_once_with('/uav/pose', PoseStamped, hw.receive, '/uav/pose', queue_size=1)
            self.assertEqual(hw.inputs.ttl['/uav/pose'], h.FRESH)
            hw.execute(selected, self.api.STATE, request_id=self.key)
            env = proc.call_args.kwargs['env']
            self.assertEqual(env['ORANGE_IMPORT_DIGEST'], selected['importDigest'])
            self.assertEqual(env['ORANGE_TRIP_ID'], self.key)
            self.assertEqual(env['ORANGE_CAPTURE_PHOTOS'], '0')

    def test_detach_prepared_never_resubmits(self):
        def cut(verb, reply):
            if (reply.get('active') or {}).get('state') == 'prepared':
                raise ConnectionError()
        with self.assertRaises(ConnectionError):
            self.exercise(cut)
        with self.assertRaisesRegex(ValueError, '不能重复启动'):
            self.exercise()
        self.assertEqual(self.sent, ['prepare'])
        def close(verb, reply):
            if (reply.get('active') or {}).get('state') == 'prepared':
                self.stop.set()
        self.exercise(close, attach=True)
        self.assertEqual(self.sent, ['prepare','cancel_ground','down'])
        self.assertEqual(self.api.hw.executions, [])

    def test_reject_legacy_up_and_changed_snapshot(self):
        _, task = route.build(self.task)
        binding = expected_flight(task, self.key)
        body = dict(siteId=route.SITE, profile='ugv', levelEv=True, levelFlight=binding)
        with self.assertRaisesRegex(ValueError, '验签入口'):
            start_catalog(body, state=self.api.STATE)
        def change(verb, reply):
            if verb == 'prepare':
                path = self.api.app.folder/'import_task.json'
                path.write_text('{}')
        with self.assertRaisesRegex(ValueError, '快照不符'):
            self.exercise(change)
        self.assertFalse(self.api.hw.executions)

    def test_airborne_cancel_from_legacy_web_is_not_queued(self):
        checked = []
        def incoming(verb, reply):
            if checked or (reply.get('active') or {}).get('phase') != 'TAKEOFF':
                return
            checked.append(True)
            self.assertFalse(reply['active']['canCancel'])
            body = dict(protocol=mn_four.PROTOCOL, id=self.key, session=reply['session'])
            for action in ('cancel', 'stop'):
                with self.assertRaisesRegex(ValueError, '着地上锁'):
                    self.api.app.command(action, body)
            self.assertTrue(self.api.app.command('cancel_ground', body)['cancelDenied'])
            self.assertIsNone(self.api.app.finishing)
            self.api.app.child.send_signal.assert_not_called()
        self.assertEqual(self.exercise(incoming), 0)
        self.assertTrue(checked)
        self.assertEqual(self.api.app.recent[0]['state'], 'done')

    def test_recheck_frozen_before_dispatch(self):
        def change(verb, reply):
            if verb == 'prepare':
                path = self.api.STATE/'imports'/(self.key+'.json')
                path.write_text(json.dumps(dict(self.task, name='变化')))
        with self.assertRaisesRegex(ValueError, '绑定已改变'):
            self.exercise(change)
        self.assertEqual(self.sent, ['prepare'])
        self.assertFalse(self.api.hw.executions)

    def test_trip_child_rechecks_snapshot(self):
        def inspect(verb, reply):
            if verb != 'submit':
                return
            app = self.api.app
            flight = app.flight
            env = dict(ORANGE_TRIP_FOLDER=str(app.folder), ORANGE_BASE_SESSION=app.session,
                       ORANGE_TRIP_ID=self.key, ORANGE_LEVEL_EV='1', ORANGE_SITE=route.SITE,
                       ORANGE_CAPTURE_PHOTOS='0', ORANGE_IMPORT_DIGEST=flight['import_digest'],
                       ORANGE_ROUTE_REVISION=flight['route_revision'], ORANGE_TASK_REVISION=flight['revision'])
            with patch.dict(os.environ, env):
                load = check_flight(flight['test'])
                from map_manager.site import load_site
                cfg, track, revision = load(load_site(route.SITE))
                self.assertEqual(revision, flight['route_revision'])
                self.assertEqual(track, app.task['ugvTrack'])
                snapshot = app.folder/'import_task.json'
                snapshot.write_text(json.dumps(dict(self.task, name='变化')))
                with self.assertRaisesRegex(ValueError, '摘要'):
                    check_flight(flight['test'])
        self.assertEqual(self.exercise(inspect), 0)

    def test_pace_only_exact_tasks_and_profile_identity(self):
        for n in (15, 42, 56):
            task = prepare(preset('uav_mn_four_'+str(n), Pace('fast', 1, 1)))
            data, selected = route.build(task)
            self.assertEqual(data['tasks'], [selected])
            self.assertTrue(selected['importPreset'])
            self.assertEqual(selected['dwell'], .5)
            self.assertFalse(selected['capturePhotos'])
            for key in ('mapSha256','profileRevision','siteSignature'):
                with self.assertRaises(ValueError):
                    route.build(dict(task, **{key:'1'*64}))
            target = task['stations'][0]['targets'][0]
            for key in ('hover_s','yaw_deg'):
                original = target[key]
                target[key] += .001
                with self.assertRaisesRegex(ValueError, '提速'):
                    route.build(task)
                target[key] = original
            task['stations'][0]['x'] += 1.e-10
            with self.assertRaisesRegex(ValueError, '提速'):
                route.build(task)


class ImportedFlight(unittest.TestCase):
    def setUp(self):
        # 与原 MN 无设备闭环测试共用替身，独立 UAV 构建无需打包任务签发工具。
        from tools.uav.test_mn_four import FourStations
        self.sim = FourStations()
        self.addCleanup(self.sim.doCleanups)
        self.sim.setUp()

    def imported(self):
        site = self.sim.use_fifty_six()
        source = preset('uav_mn_four_56')
        source['stations'] = a, b, c = source['stations'][:3]
        a['targets'][1]['xyz'][0] += .17
        a['targets'][1].update(yaw_deg=427., hover_s=1.7)
        b['targets'] = b['targets'][1:]
        b['yaw_deg'] += 450.
        c.update(x=b['x'], y=b['y'])
        c['targets'] = [dict(id='终点', xyz=[c['x']+.06, c['y'], 1.32], yaw_deg=-450., hover_s=2.1)]
        source = prepare(source)
        _, selected = route.build(source)
        self.sim.cfg, self.sim.track, revision = route.loader(source, selected)(self.sim.site)
        self.assertEqual(revision, selected['routeRevision'])
        from four_route import FourCorridor
        self.sim.c = FourCorridor(site, self.sim.track, Path(self.sim.folder.name)/'long-low')
        return self.sim.track

    def test_imported_poses_dwell_sequence_and_landing(self):
        track = self.imported()
        self.assertTrue(track['stations'][0]['turns'])
        self.assertTrue(track['stations'][1]['pivot'])
        self.assertTrue(self.sim.simulate(capture_photos=False))
        self.assertEqual(self.sim.points, ['R29-02','R29-03','R28-02','终点'])
        self.assertEqual([c.args[0] for c in self.sim.uav.hover.call_args_list], [3.,1.,1.7,1.,2.1])
        self.assertIn(67., [c.args[3] for c in self.sim.uav.goto.call_args_list])
        self.assertEqual(self.sim.uav.goto.call_args_list[-1].args[3], -90.)
        self.assertEqual(self.sim.car.goal, tuple(track['points'][-1]))
        self.assertEqual(self.sim.car.leg, 2+3+1)
        self.assertEqual(len(self.sim.crossings), 3)
        self.assertEqual([e['roof_token'] for e in self.sim.crossings], [102,103,104])
        self.assertEqual([c.kwargs['yaw_mode'] for c in self.sim.uav.follow_ugv.call_args_list],
                         ['ugv_relative']*4)
        self.sim.uav.return_to_roof.assert_called_once()
        self.sim.uav.land.assert_called_once_with(.10, precision=True)

    def test_exit_rows_are_checked_and_flown_without_counting(self):
        track = self.imported()
        first, _, last = track['stations']
        low = first['targets'][0]
        first['exit_via'] = [low]
        end = last['targets'][0]
        last['exit_via'] = [dict(end, name='末站低位', xyz=[*end['xyz'][:2], low['xyz'][2]],
                                 uav_map=[*end['uav_map'][:2], low['uav_map'][2]])]
        c = self.sim.c
        with patch.object(c, 'check_link', wraps=c.check_link) as links:
            self.assertTrue(self.sim.simulate(capture_photos=False))
        self.assertEqual(self.sim.points, ['R29-02', 'R29-03', 'R28-02', '终点'])
        self.assertEqual([a.args[0] for a in self.sim.uav.hover.call_args_list], [3., 1., 1.7, 1., 2.1])
        self.assertEqual([a.args[1] for a in self.sim.uav.follow_ugv.call_args_list[:3]],
                         [low['uav_map'][2]]*3)
        self.assertEqual(self.sim.uav.goto.call_args_list[2].args, (*low['xyz'], low['yaw_deg']))
        self.assertEqual(self.sim.uav.goto.call_args_list[-1].args, (*last['exit_via'][0]['xyz'], -90.))
        self.assertEqual(self.sim.uav.return_to_roof.call_args.args[2], low['xyz'][2])
        self.assertTrue(any(a.args[1] == 'R29-03 至 回收 R29-02' for a in links.call_args_list))
        for i, label, endpoint in [(1, '进站车顶', 3), (2, '转场对正', 4)]:
            checks = [a.args[endpoint][2] for a in links.call_args_list
                      if a.args[0] == i and a.args[1].startswith(label)]
            self.assertTrue(checks)
            for height in checks:
                self.assertAlmostEqual(height, low['xyz'][2])

    def test_exit_row_takeover_does_not_issue_next_descent(self):
        first = self.imported()['stations'][0]
        low, high = first['targets']
        # 闭环替身在 R01-05 的 RETURN_ROW 回执处模拟飞手切回 POSCTL。
        mid = dict(low, name='R01-05')
        for frame in ('xyz', 'uav_map'):
            mid[frame] = np.mean([low[frame], high[frame]], axis=0).tolist()
        first['exit_via'] = [mid, low]
        from skills import PilotTakeover
        with self.assertRaises(PilotTakeover):
            self.sim.simulate('return_pilot', capture_photos=False)
        self.assertEqual(self.sim.points, ['R29-02', 'R29-03'])
        self.assertEqual(self.sim.uav.goto.call_count, 2)
        self.sim.uav.follow_ugv.assert_not_called()
        self.sim.uav.stop.assert_called_once()
        self.sim.uav.land.assert_not_called()
        self.assertNotIn('OFF', self.sim.events)

    def test_exit_row_link_rejection_stops_before_transfer(self):
        first = self.imported()['stations'][0]
        first['exit_via'] = [first['targets'][0]]
        check = self.sim.c.check_link
        def reject_exit(index, label, *args):
            if index == 0 and label == '进入 R29-02' and len(self.sim.points) == 2:
                raise ValueError('模拟下降段未观测')
            return check(index, label, *args)
        with patch.object(self.sim.c, 'check_link', side_effect=reject_exit), \
                self.assertRaisesRegex(ValueError, '模拟下降段未观测'):
            self.sim.simulate(capture_photos=False)
        self.assertEqual(self.sim.points, ['R29-02', 'R29-03'])
        self.sim.uav.follow_ugv.assert_not_called()
        self.sim.uav.stop.assert_called_once()
        self.sim.car.pub['stop'].publish.assert_called()
        self.sim.uav.land.assert_not_called()

    def test_approach_only_profile_never_accelerates_transfers(self):
        track = self.imported()
        track.update(home_profile='d06', terminal_aisle='D06')
        self.assertTrue(self.sim.simulate(capture_photos=False))
        car = self.sim.car
        self.assertEqual([len(c.args[0].poses) for c in car.pub['mn_roof_path'].publish.call_args_list],
                         [3, 2, 2, 2, 2])
        self.assertNotIn('mn_transfer_path', car.pub)
        self.assertEqual(car.pace, Pace())
        self.assertEqual(self.sim.uav.hover.call_args_list[1].args[0], 1.)

    def test_approach_rejects_wrong_speed_receipt(self):
        self.imported().update(home_profile='d06', terminal_aisle='D06')
        with self.assertRaisesRegex(RuntimeError, '同版本'):
            self.sim.simulate('wrong_home_profile', capture_photos=False)
        self.sim.car.pub['mn_roof_path'].publish.assert_not_called()
        self.sim.uav.takeoff.assert_not_called()

    def test_imported_obstacle_during_turn_cancels_trip(self):
        self.imported()
        for leg in (3,4,5,6):
            with self.subTest(leg=leg):
                self.assertFalse(self.sim.simulate(('obstacle',leg),capture_photos=False))
                self.assertEqual(len(self.sim.points), 3 if leg == 6 else 2)
                self.assertEqual(self.sim.car.leg, leg)
                self.sim.uav.land.assert_not_called()
                self.assertNotIn('OFF',self.sim.events)
        from skills import PilotTakeover
        for fault, expected, text in [('cross_winch', RuntimeError, '绞盘'), ('cross_pilot', PilotTakeover, 'POSCTL'),
                                      ('expired', RuntimeError, '反馈过期')]:
            with self.subTest(fault=fault), self.assertRaisesRegex(expected, text):
                self.sim.simulate(fault,capture_photos=False)
            self.sim.car.pub['stop'].publish.assert_called()
            self.sim.uav.land.assert_not_called()
            self.assertNotIn('OFF',self.sim.events)

    def test_imported_station_body_and_tether_segments(self):
        track = self.imported()
        c = self.sim.c
        car = track['points'][1]
        targets = track['stations'][0]['targets']
        targets[1]['xyz'][1] -= 1.5
        c.check_station(0, car, (0.,0.,0.), None)
        anchor, _ = c.project_roof(car, (0.,0.,0.), None, targets[0]['xyz'][2])
        def block(point, pattern):
            uvw = (c.air_from_map @ [*point, 1.])[:3]
            key = tuple(np.floor((uvw-c.origin)/c.ds).astype(int))
            c.cells[key] = 2
            with self.assertRaisesRegex(ValueError, pattern):
                c.check_station(0, car, (0.,0.,0.), None)
            c.cells[key] = 1
        start, end = (np.array(t['xyz']) for t in targets)
        block((start+end)/2, 'R29-02 至 R29-03.*占用')
        block(anchor+.3*(end-anchor), '系留通道.*占用')
        block([*anchor[:2],end[2]], '回到车顶.*占用')
        # 到下一站前仍处于上一站末点高度，检查至本次第一点的下降段。
        b = track['stations'][1]['targets'][0]['xyz']
        key = tuple(np.floor(((c.air_from_map @ [*b[:2], end[2],1.])[:3]-c.origin)/c.ds).astype(int))
        c.cells[key] = 0
        with self.assertRaisesRegex(ValueError, '进站车顶.*未观测'):
            c.check_station(1, track['points'][2], (0.,0.,0.), None)
