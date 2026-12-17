"""test5 的离线命令边界、坐标、报到与退出约束。"""
from contextlib import redirect_stdout
from io import StringIO
from pathlib import Path
from types import SimpleNamespace
import ast
import math
import signal
import subprocess
import sys
import unittest
from unittest.mock import Mock, patch

import numpy as np
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parent / 'missions'))
import mission_test5 as m
from node import Control, ZERO
from roof_feed import OFFSET_TOPIC, RoofFeed
sys.path.insert(0, str(m.ROOT/'src/localization/car_bridge/src'))


class TestStraightLine(unittest.TestCase):
    def test_preview_does_not_connect(self):
        for args in ([], ['--dry-run']):
            with patch.object(sys, 'argv', ['test5'] + args), patch.object(m.os, 'execv') as ex, \
                    patch.object(m, 'UGVClient') as car, redirect_stdout(StringIO()) as out:
                m.main()
            self.assertIn('1.00 m', out.getvalue())
            ex.assert_not_called()
            car.assert_not_called()

    def test_native_heading(self):
        for a in (0., math.pi/2, -math.pi/2, math.pi, -3.03):
            path = m.line((1., -2., a))
            self.assertEqual(len(path), 31)
            self.assertEqual(path[0], (1., -2., a))
            np.testing.assert_allclose(path[-1], [1+math.cos(a), -2+math.sin(a), a])
            np.testing.assert_allclose(np.diff(path, axis=0)[:, 2], 0.)
            np.testing.assert_allclose(np.linalg.norm(np.diff(path, axis=0),axis=1), 1/30)

    def test_reject_invalid(self):
        with self.assertRaises(ValueError):
            m.line((0., float('nan'), 0.))

    def test_stale_and_stationary_arrival_do_not_pass(self):
        p = (1., 0., 0.)
        a = m.Arrival(p)
        for i, state in enumerate(('ARRIVED', 'IDLE', 'MOVING', 'ARRIVED', 'ARRIVED')):
            self.assertFalse(a.update(state,p,True,i*4,True))

    def test_arrival_needs_two_reports_and_continuous_rest(self):
        p = (1., 0., 0.)
        a = m.Arrival(p)
        a.update('MOVING', p, False, 0., False)
        self.assertFalse(a.update('ARRIVED', p, True, 1., False))
        self.assertFalse(a.update('ARRIVED', p, True, 4., True))
        self.assertFalse(a.update('ARRIVED', p, False, 5., True))
        self.assertFalse(a.update('ARRIVED', p, True, 6., True))
        self.assertFalse(a.update('ARRIVED', p, True, 7.99, True))
        self.assertTrue(a.update('ARRIVED', p, True, 8., True))

    def test_wrong_stop(self):
        for state in ('IDLE', 'ARRIVED'):
            a = m.Arrival((1., 0., 0.))
            a.update('MOVING', (0.,0.,0.), False, 0., False)
            with self.assertRaises(RuntimeError):
                a.update(state, (0.,0.,0.), True, 1., True)

    def test_grid_cannot_reuse_entry_or_stale_lease(self):
        g = m.Corridor()
        g.process = Mock()
        g.process.poll.return_value = None
        with patch('test5_grid.time.monotonic', return_value=10.):
            g.result = ('entry',10.,True,'')
            self.assertTrue(g.check('trajectory',[]))
            g.result = ('trajectory',10.-m.NAV['clearance_lease_s']-.01,True,'')
            self.assertTrue(g.check('trajectory',[]))
            g.result = ('trajectory',10.,False,'occupied')
            self.assertEqual(g.check('trajectory',[]),'occupied')
            g.result = ('trajectory',10.,True,'clear')
            self.assertFalse(g.check('trajectory',[]))

    def test_shutdown_needs_new_ground_and_disarmed(self):
        i = m.Inputs.__new__(m.Inputs)
        i.ttl = {'/mavros/state':2.,'/mavros/extended_state':1.}
        f = SimpleNamespace(connected=True,armed=True)
        e = SimpleNamespace(landed_state=2)
        i.latest = {'/mavros/state':(10., f), '/mavros/extended_state':(10., e)}
        with patch.object(m.time,'monotonic',return_value=10.1):
            self.assertFalse(i.grounded(9.))
            f.armed = False
            self.assertFalse(i.grounded(9.))
            e.landed_state = 1
            self.assertFalse(i.grounded(10.))
            self.assertTrue(i.grounded(9.))
            f.connected = False
            self.assertFalse(i.grounded(9.))

    def task(self):
        u, car = Mock(), Mock()
        u.fcu.armed, u.ext.landed_state = True, 2
        s = m.StraightFollow(u,car,Mock(),{},Mock(),Mock(),Mock(),Mock())
        s.check = Mock()
        s.path = m.line((0.,0.,0.))
        s.roof = Mock()
        s.roof.point.return_value = (0., 0., .70, 0.)
        s.route = []
        s.telemetry = Mock(return_value=((0.,0.,0.),True))
        s.monitor = Mock()
        s.speed = 0.
        return s

    def test_drive_clear_uses_both_map_and_scan(self):
        s = self.task()
        s.home = (0., 0., 0.)
        origin = dict(position=dict(x=-2., y=-2., z=0.), orientation=dict(x=0., y=0., z=0., w=1.))
        grid = dict(header=dict(frame_id='map'), data=[0]*1600,
                    info=dict(origin=origin, width=40, height=40, resolution=.1))
        scan = dict(header=dict(frame_id='scan'), ranges=[5.]*360,
                    angle_min=0., angle_increment=math.pi/180, range_min=.05, range_max=10.)
        s.bridge.get.side_effect = lambda topic, *args: {'/map': grid, '/scan': scan}[topic]
        s.drive_clear()
        grid['data'][20*40+25] = -1
        with self.assertRaisesRegex(RuntimeError, '未知栅格'):
            s.drive_clear()
        grid['data'][20*40+25] = 0
        scan['ranges'][0] = .8
        with self.assertRaisesRegex(RuntimeError, '实时激光障碍'):
            s.drive_clear()

    def test_deviation_only_warns_and_keeps_suppressed_samples(self):
        s = self.task()
        s.phase = 'ROUTE'
        s.uav.pose.return_value = (0., 0., .7, 0.)
        xy, yaw = m.FOLLOW['xy_error_m'], m.FOLLOW['yaw_error_deg']
        s.roof.point.return_value = (xy + .1, 0., .7, yaw + 1.)
        with patch.object(m.time, 'monotonic', return_value=10.), redirect_stdout(StringIO()) as out:
            self.assertFalse(s.sample()[3])
            s.roof.point.return_value = (xy + .2, 0., .7, yaw + 2.)
            self.assertFalse(s.sample()[3])
            self.assertEqual(out.getvalue().count('[WARN]'), 2)
            s.phase = 'PARK'
            s.sample()
            self.assertEqual(out.getvalue().count('[WARN]'), 4)
        rows = {r['metric']: r for r in s.warnings.summary() if r['phase'] == 'ROUTE'}
        self.assertEqual(rows['xy_error_m']['count'], 2)
        self.assertAlmostEqual(rows['xy_error_m']['peak'], xy + .2)
        self.assertAlmostEqual(rows['yaw_error_deg']['peak'], yaw + 2.)
        self.assertAlmostEqual(rows['yaw_error_deg']['excess'], 2.)
        s.car.stop.assert_not_called()
        s.uav.stop.assert_not_called()

    def test_guard_on_landing(self):
        s = self.task()
        s.phase = 'LANDING'
        s.uav.pose.return_value = (0.,0.,.20,0.)
        s.roof.point.return_value = (m.ROOF['descent_xy_m']+.001,0.,.70,0.)
        with self.assertRaisesRegex(RuntimeError, '下降偏心，请接管.*实测.*门限'):
            s.sample()

    def test_no_path_if_entry_fails(self):
        s = self.task()
        s.prepare = Mock()
        s.ground_clear = Mock(return_value='occupied')
        s.uav.fcu.armed = False
        with patch.object(m.time,'monotonic',side_effect=[0.,1.,90.]),redirect_stdout(StringIO()):
            with self.assertRaisesRegex(RuntimeError, 'occupied'):
                s.execute()
        s.uav.takeoff.assert_not_called()
        s.car.send_path.assert_not_called()

    def test_no_dispatch_after_lost_alignment(self):
        s = self.task()
        s.drive_clear = Mock()
        s.grid.check.return_value = ''
        clock = SimpleNamespace(now=0.)
        def tick(t):
            clock.now += t
        def step(state):
            return (0.,0.,True if s.phase!='ROUTE' else False)
        s.flying = step
        with patch.object(m.time,'monotonic',lambda:clock.now), patch.object(m.time,'sleep',tick),redirect_stdout(StringIO()):
            with self.assertRaisesRegex(RuntimeError,'发车前'):
                s.follow()
        s.car.send_path.assert_not_called()
        s.car.send_goal.assert_not_called()

    def test_disconnect_before_follow(self):
        s = self.task()
        s.telemetry = m.StraightFollow.telemetry.__get__(s)
        s.car._closed = True
        with self.assertRaisesRegex(RuntimeError, '小车连接已断开'):
            s.telemetry()
        s.car.send_path.assert_not_called()

    def test_missing_feedback_does_not_invent_an_age(self):
        with self.assertRaisesRegex(RuntimeError, '^车姿缺少反馈$'):
            self.task().recent('车姿', None, m.FOLLOW['pose_age_s'])

    def test_stale_pose_rejected(self):
        s = self.task()
        pose = {}
        with patch.object(m.time,'monotonic',return_value=1.):
            s.recent('车姿',pose,m.FOLLOW['pose_age_s'])
        with patch.object(m.time,'monotonic',return_value=2.):
            with self.assertRaisesRegex(RuntimeError, '车姿反馈过期.*接收龄.*门限'):
                s.recent('车姿',pose,m.FOLLOW['pose_age_s'])

    def test_abort_before_motion_owns_no_car(self):
        s = self.task()
        s.abort()
        s.car.stop.assert_not_called()
        s.uav.stop.assert_not_called()
        s.takeoff_requested = True
        s.abort()
        s.uav.stop.assert_called_once()


class TestShutdown(unittest.TestCase):
    def test_requests_cannot_bypass_ground(self):
        inputs = Mock()
        s = m.Shutdown(inputs, Mock())
        inputs.grounded.side_effect = [False, False, True, True]
        with patch.object(m.time, 'sleep', side_effect=lambda _: s.request(signal.SIGINT, None)) as sleep:
            s.wait_ground()
            s.wait_recording()
        self.assertEqual(sleep.call_count, 2)
        self.assertTrue(s.requested)
        inputs.get.assert_not_called()

    def test_ch6_or_one_interrupt(self):
        for interrupt in (False, True):
            inputs = Mock()
            s = m.Shutdown(inputs, Mock())
            inputs.get.side_effect = [SimpleNamespace(data='state=REC bags=1'),
                                      SimpleNamespace(data='state=IDLE bags=1')]
            s.wait_ground()
            with patch.object(m.time, 'sleep', side_effect=lambda _: interrupt and s.request(2, None)):
                s.wait_recording()
            self.assertEqual(inputs.get.call_count, 1 if interrupt else 2)

    def test_exit_notifies_all_before_wait_and_only_stops_owned_car(self):
        code = Path(m.HERE/'base_session.py').read_text()
        fn = next(f for f in ast.parse(code).body if getattr(f, 'name', '') == 'cleanup')
        for own, stuck in ((True, False), (False, True)):
            children = {name: Mock(pid=i) for i, name in enumerate(
                ('车桥', '绕线器', '手飞定位', '重定位', '无人机控制', '额外子进程'))}
            seen = []
            def wait(timeout):
                self.assertGreaterEqual(timeout, 0.)
                self.assertEqual(set(seen), set(children)-{'重定位'})
            for name, p in children.items():
                p.poll.return_value = 1 if name == '重定位' else None
                p.send_signal.side_effect = lambda sig, k=name: seen.append(k)
                p.wait.side_effect = wait
            if stuck:
                children['无人机控制'].wait.side_effect = subprocess.TimeoutExpired('roslaunch', 30)
            env = dict(children=children, time=m.time, signal=signal, subprocess=subprocess,
                       banner=Mock(), session='test5', own_car=own, manage_car=Mock())
            exec(ast.get_source_segment(code, fn), env)
            with patch.object(signal, 'signal'), \
                    redirect_stdout(StringIO()) as out:
                self.assertEqual(env['cleanup'](), not stuck)
            self.assertEqual(env['manage_car'].call_count, int(own))
            if own:
                env['manage_car'].assert_called_once_with('stop')
            children['重定位'].send_signal.assert_not_called()
            self.assertTrue(all(p.wait.called for p in children.values()))
            self.assertEqual(children['无人机控制'].send_signal.call_args_list[0].args[0], signal.SIGINT)
            if stuck:
                self.assertIn('无人机控制', out.getvalue())
                children['无人机控制'].send_signal.assert_called_with(signal.SIGTERM)


class TestRoofFeed(unittest.TestCase):
    def setUp(self):
        self.f = RoofFeed(Mock())
        self.f.frame = np.eye(3), ZERO, .7
        self.f.offset = np.zeros(2)

    def msg(self, stamp, frame='map'):
        return SimpleNamespace(header=SimpleNamespace(frame_id=frame,
                               stamp=SimpleNamespace(to_sec=lambda: stamp)))

    def pose(self, t, x=0., yaw=0.):
        p = self.msg(t)
        p.pose = SimpleNamespace(position=SimpleNamespace(x=x, y=0., z=0.),
                                 orientation=[0., 0., math.sin(yaw/2), math.cos(yaw/2)])
        self.f.receive(p, '/car/pose', t)

    def wheel(self, t, v, omega=0., frame='map'):
        o = self.msg(t)
        o.child_frame_id = frame
        o.twist = SimpleNamespace(twist=SimpleNamespace(
            linear=SimpleNamespace(x=v, y=0., z=0.), angular=SimpleNamespace(x=0., y=0., z=omega)))
        self.f.receive(o, '/car/odom', t)

    def test_pose_epoch_pairs_old_velocity_and_braking_keeps_travel(self):
        self.pose(10.)
        self.wheel(10., .15)
        self.wheel(10.1, 0.)
        self.wheel(10.19, 0.)
        stamp, xy, v = self.f.predict(10.2)
        np.testing.assert_allclose(xy, [.015, 0.])
        np.testing.assert_allclose(v, [0., 0.])
        self.assertIsNone(self.f.predict(10.36))

    def test_arm_rotation_in_map_then_transform_to_odom(self):
        self.f.offset = None
        offset = self.msg(10., 'car_base')
        offset.vector = SimpleNamespace(x=.1, y=0., z=.43)
        self.f.receive(offset, OFFSET_TOPIC, 10.)
        self.f.frame = np.array([[0., -1., 0.], [1., 0., 0.], [0., 0., 1.]]), ZERO, .7
        self.pose(10., yaw=math.pi/2)
        self.wheel(10., .15, .2)
        p, v = self.f.sample(10., .02)
        np.testing.assert_allclose(p, [-.1, 0., .7], atol=1e-12)
        np.testing.assert_allclose(v, [0., .13, 0.], atol=1e-12)

    def test_duplicate_pose_does_not_repeat_innovation(self):
        self.pose(10.)
        self.wheel(10., 0.)
        self.f.sample(10., .02)
        self.pose(10.02, .01)
        self.f.sample(10.02, .02)
        self.pose(10.02, 1.)
        self.pose(10.01, 2.)
        self.assertAlmostEqual(self.f.sample(10.04, .02)[0][0], .01*(1-math.exp(-.4)))

    def test_reject_mismatched_stale_and_nonfinite(self):
        self.pose(10.)
        self.wheel(10., .1, frame='car_base')
        self.wheel(10.01, math.nan)
        self.assertIsNone(self.f.predict(10.02))
        self.wheel(10.18, .1)
        self.assertIsNone(self.f.predict(10.18))
        self.pose(10.2)
        self.assertIsNotNone(self.f.sample(10.2, .02))
        self.assertIsNone(self.f.sample(10.6, .02))
        self.assertIsNone(self.f.position)

    def test_no_fallback_or_restart_with_late_target(self):
        c = SimpleNamespace(**yaml.safe_load((m.HERE.parent/'uav.yaml').read_text()))
        n = Control(c)
        n.roof, n.mode, n.state, n.cancel = self.f, 'OFFBOARD', 'HOVER', Mock()
        n.armed = n.ready = n.connected = True
        n.align.r, n.align.t = np.eye(3), ZERO
        n.px, n.pv, n.pa = ZERO, ZERO, 0.
        n.command(10., 'follow_target', (ZERO, 0.))
        self.assertEqual(n.state, 'HOVER')
        self.pose(10.)
        self.wheel(10., .15)
        for i in range(46):
            t = 10.+i*.02
            n.lio_at = n.px_at = n.fcu_at = t
            n.command(t, 'follow_target', (np.array([(-1)**i, 0., .7]), 0.))
            n.tick(t, .02)
            if i == 1:
                self.assertEqual(n.state, 'FOLLOWING')
                self.assertGreater(n.acc[0], 0.)
            if i == 20:
                self.assertIsNone(n.roof.position)
        self.assertEqual(n.state, 'HOVER')
        self.pose(11.)
        self.wheel(11., .1)
        n.command(11., 'follow_target', (ZERO, 0.))
        self.assertEqual(n.state, 'HOVER')


if __name__ == '__main__':
    unittest.main()
