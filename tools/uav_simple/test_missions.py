"""离线复现航点误差、降落保护和车机任务状态交错。"""
import sys
import threading
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import MagicMock, Mock, call, patch

import numpy as np
import yaml

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE/'missions')]
import node
from math_util import FollowFeed, follow_step, wrap
from node import Control, Z, ZERO
from mission_shelf_scan import inspect
from mission_test6 import Roof, run
from mission_test7 import scan_stations
from shelf_scan import ShelfScan

C = SimpleNamespace(**yaml.safe_load((HERE/'uav.yaml').read_text()))


class ArrivalTest(unittest.TestCase):
    def setUp(self):
        n = self.node = Control(C)
        n.warn, n.cancel, n.send_goal = Mock(), Mock(), Mock()
        n.mode, n.state = 'OFFBOARD', 'HOVER'
        n.armed = n.ready = n.connected = n.air = True
        n.measured, n.actual = Z, (Z, ZERO, 0.)
        n.ext_at = n.status_at = 11.

    def test_missing_ground(self):
        n = self.node
        n.command(11., 'land', .1)
        self.assertEqual(n.state, 'HOVER')
        n.ground_z = 0.
        n.command(11., 'land', .1)
        self.assertEqual(n.state, 'LANDING')
        n.stop(True)
        self.assertIsNone(n.ground_z)

    def test_state_receipt_time(self):
        n = self.node
        n.lock, n.armed = threading.Lock(), False
        with patch.object(node, 'rospy', create=True) as ros:
            ros.get_time.return_value = 20.
            state = Mock(mode='OFFBOARD', armed=True, connected=True)
            state.header.stamp.to_sec.return_value = 26.
            ext = Mock(landed_state=1)
            ext.header.stamp.to_sec.return_value = 0.
            node.Node.recv(n, state, 'state')
            node.Node.recv(n, ext, 'extended_state')
        self.assertEqual((n.arm_at, n.fcu_at, n.ext_at), (20., 20., 20.))
        self.assertTrue(n.on_ground(20.))
        self.assertFalse(n.on_ground(22.1))

    def test_goal_tolerance(self):
        n = self.node
        n.command(10., 'goal', (Z*1.5, 0.))
        n.spline_at = 10.
        n.spline = Mock(duration=1., return_value=(Z*1.455, ZERO, ZERO))
        n.measured = Z*1.34
        n.move(11., .02)
        n.cancel.assert_not_called()
        self.assertEqual(n.state, 'MOVING')
        n.measured = Z*1.36
        n.move(11.1, .02)
        n.move(12.09, .02)
        self.assertEqual(n.state, 'MOVING')
        n.move(12.1, .02)
        self.assertEqual(n.state, 'HOVER')

    def test_settling_requires_uninterrupted_feedback(self):
        for attr, bad in [('speed', .101*Z), ('heading', .09), ('a', .09), ('measured', .849*Z),
                          ('air', False), ('ext_at', 8.)]:
            with self.subTest(attr=attr):
                n = self.node
                n.ext_at = 11.
                n.command(10., 'goal', (Z, 0.))
                n.move(11., .02)
                self.assertEqual(n.settled_at, 11.)
                saved = getattr(n, attr)
                setattr(n, attr, bad)
                n.move(11.9, .02)
                self.assertIsNone(n.settled_at)
                setattr(n, attr, saved)
                n.move(12., .02)
                n.move(12.99, .02)
                self.assertEqual(n.state, 'MOVING')
                n.move(13., .02)
                self.assertEqual(n.state, 'HOVER')

    def test_same_tolerance_for_takeoff_and_short_goal(self):
        n = self.node
        self.assertEqual(n.c.arrival_m, .15)
        n.state, n.ground, n.air = 'IDLE', True, False
        n.command(11., 'takeoff', .5)
        n.prepare(11.)
        n.ground, n.air, n.ext_at, n.measured = False, True, 15., Z*1.36
        n.move(15., .02)
        self.assertEqual(n.state, 'MOVING')
        n.move(16., .02)
        self.assertEqual(n.state, 'HOVER')
        n.command(16., 'goal', (Z*1.54, 0.))
        self.assertEqual(n.phase, 'line')
        n.ext_at, n.measured = 18., Z*1.40
        n.move(18., .02)
        self.assertEqual(n.state, 'MOVING')
        n.move(19., .02)
        self.assertEqual(n.state, 'HOVER')


class PressGuardTest(unittest.TestCase):
    def setUp(self):
        n = self.node = Control(C)
        n.warn, n.cancel, n.request = Mock(), Mock(), Mock()
        n.mode, n.state = 'OFFBOARD', 'HOVER'
        n.armed = n.ready = n.connected = n.air = True
        n.align.r, n.align.t = np.eye(3), ZERO
        n.ground_z, n.pa, n.ext_at = 0., 0., 10.
        n.measured = n.px = .09*Z
        n.command(10., 'land', .1)

    def tick(self, t, vz, vx=0.):
        n = self.node
        n.pv = np.array([vx, 0., vz])
        n.ext_at = n.fcu_at = n.px_at = n.lio_at = t
        return n.tick(t, .02)

    def check_hold(self, result):
        p, v, _, acc, press = result
        self.assertEqual(self.node.state, 'HOVER')
        self.assertFalse(press)
        self.assertIsNone(acc)
        np.testing.assert_allclose(p, self.node.px)
        np.testing.assert_allclose(v, ZERO)
        self.node.request.assert_not_called()

    def test_normal_descent_then_fast_press(self):
        n = self.node
        n.p = n.px = .12*Z
        for i in range(51):
            result = self.tick(10+i*.02, -.10)
            self.assertFalse(result[4])
            self.assertAlmostEqual(result[1][2], -.10)
        self.assertTrue(n.saw_descent)
        n.px = .05*Z
        for i in range(25):
            self.assertFalse(self.tick(11.02+i*.02, -.04, .25)[4])
        result = self.tick(11.52, -.04, .25)
        self.assertTrue(result[4])
        self.assertAlmostEqual(result[1][2], -.65)

    def test_no_descent_slow_press_and_timeout(self):
        n = self.node
        # 让指令高度远离深度兜底，单独验证慢路径。
        n.p, n.px = .60*Z, .05*Z
        for i in range(150):
            if i == 50:
                n.px = .15*Z
            self.assertFalse(self.tick(10+i*.02, 0. if i < 50 else .25, .25)[4])
        self.assertFalse(n.saw_descent)
        self.assertTrue(self.tick(13., .25, .25)[4])
        self.assertTrue(self.tick(17.99, 0.)[4])
        self.check_hold(self.tick(18., 0.))
        self.assertIn('超时', n.warn.call_args.args[0])

    def test_candidate_timers_reset_independently(self):
        n = self.node
        self.tick(10., -.1)
        n.px = .04*Z
        self.tick(10.1, 0.)
        self.assertEqual((n.fast_low, n.slow_low), (10.1, 10.))
        self.tick(10.59, .041)
        self.assertEqual((n.fast_low, n.slow_low), (None, 10.))
        self.tick(10.6, 0.)
        self.tick(11., 0., .251)
        self.assertEqual((n.fast_low, n.slow_low), (None, None))
        self.assertFalse(self.tick(11.1, 0.)[4])
        self.assertTrue(self.tick(11.6, 0.)[4])

    def test_overspeed_on_entry(self):
        n = self.node
        n.p = -n.c.press_depth_m*Z
        self.check_hold(self.tick(10., -.41))
        n.warn.assert_called_once()
        self.assertIn('-0.41', n.warn.call_args.args[0])
        self.assertIn('0.40', n.warn.call_args.args[0])
        # 任务层收到 HOVER 后补发 stop，不能重新带入实测下降速度。
        n.command(10.01, 'stop')
        self.check_hold(self.tick(10.02, -.43))
        self.check_hold(self.tick(10.04, 0.))
        n.warn.assert_called_once()

    def test_boundary_and_rebound(self):
        self.tick(10., -.1)
        self.node.px = .04*Z
        self.tick(10.31, 0.)
        for t, vz in [(10.81, 0.), (10.83, -.40), (10.85, .40)]:
            result = self.tick(t, vz)
            self.assertTrue(result[4])
            self.assertAlmostEqual(result[1][2], -.65)
        self.check_hold(self.tick(10.87, .401))
        n = self.node
        n.command(10.88, 'land', .1)
        self.assertFalse(n.saw_descent)
        self.assertEqual((n.fast_low, n.slow_low), (None, None))
        self.assertAlmostEqual(self.tick(10.89, 0.)[1][2], -.10)

    def test_overspeed_during_press(self):
        self.tick(10., 0.)
        self.assertTrue(self.tick(13., 0.)[4])
        self.check_hold(self.tick(13.02, -.65))


class FollowTest(unittest.TestCase):
    def test_legacy_config_rejected_at_startup(self):
        for name in ('press_fast_vz_mps', 'press_max_vz_mps', 'follow_tau_s', 'settle_s'):
            cfg = SimpleNamespace(**vars(C))
            delattr(cfg, name)
            with self.assertRaisesRegex(ValueError, name):
                Control(cfg)

    def test_feed_reset_and_filter(self):
        f = FollowFeed(C)
        np.testing.assert_allclose(f.update(10., ZERO), ZERO)
        np.testing.assert_allclose(f.update(10.12, Z*.024), Z*.2*(1-np.exp(-1)))
        self.assertGreater(f.update(10.42, Z)[2], 0.)
        np.testing.assert_allclose(f.update(10.73, Z*2), ZERO)
        np.testing.assert_allclose(f.update(10.73, Z), ZERO)
        for i in range(1, 30):
            self.assertLessEqual(np.linalg.norm(f.update(10.73+i*.1, np.ones(3)*i)), .450001)

    def test_constant_speed_feed(self):
        f = FollowFeed(C)
        p = v = acc = ZERO
        speed = np.array([.15, 0., 0.])
        for i in range(400):
            t = i*.02
            target = speed*t
            p, v, acc, _ = follow_step(p, v, acc, 0., target, f.update(t, target), 0., .02, C)
        np.testing.assert_allclose(p, speed*8., atol=1e-7)
        np.testing.assert_allclose(v, speed, atol=1e-7)

    def test_reversal_and_heading_wrap(self):
        self.assertEqual((C.follow_max_vel, C.follow_max_acc, C.follow_tau_s), (.45, .40, .12))
        p = v = acc = ZERO
        a = np.pi-.01
        for i in range(500):
            target = np.array([10., 0., 0.]) if i < 150 else (10*Z if i < 300 else -10*Z)
            p, v, new, b = follow_step(p, v, acc, a, target, ZERO, -np.pi+.01, .02, C)
            if not i:
                self.assertAlmostEqual(wrap(b-a), .02*(1-np.exp(-.02/.12)))
            self.assertLessEqual(np.linalg.norm(v), .450001)
            self.assertLessEqual(np.linalg.norm(new), .400001)
            self.assertLessEqual(max(abs(v[2]), abs(new[2])), .300001)
            self.assertLessEqual(np.linalg.norm(new-acc)/.02, 2*.4/.12)
            a, acc = b, new

    def test_acceleration_output_and_restart(self):
        n = Control(C)
        n.mode, n.state, n.cancel = 'OFFBOARD', 'HOVER', Mock()
        n.armed = n.ready = n.connected = True
        n.align.r, n.align.t = np.eye(3), ZERO
        n.px, n.pv, n.pa = ZERO, ZERO, 0.
        n.lio_at = n.px_at = n.fcu_at = 10.4
        n.command(10.4, 'follow_target', (.01*Z, 0.))
        n.command(10.45, 'follow_target', (.02*Z, 0.))
        self.assertGreater(n.follow_feed.v[2], 0.)
        self.assertGreater(n.tick(10.45, .02)[3][2], 0.)
        with patch('node.follow_step', wraps=follow_step) as step:
            n.tick(10.76, .02)
            np.testing.assert_allclose(step.call_args.args[5], ZERO)
            self.assertEqual(n.state, 'FOLLOWING')
        n.lio_at = n.px_at = 11.
        self.assertIsNone(n.tick(11., .02)[3])
        self.assertEqual(n.state, 'HOVER')
        np.testing.assert_allclose(n.follow_acc, ZERO)
        n.command(11., 'follow_target', (Z, 0.))
        np.testing.assert_allclose(n.follow_feed.v, ZERO)


class RoofTest(unittest.TestCase):
    def setUp(self):
        self.uav = Mock()
        self.uav.pose.side_effect = self.pose
        self.heading = 30.
        self.roof = Roof(self.uav)

    def pose(self, frame='drone_map', car=False):
        if car:
            return 1., 2., .2, self.heading
        return 1., 2., .50, 40.

    def follow(self, *segments):
        car = SimpleNamespace(state=None, _closed=False)
        def send(path):
            car.state, car.feedback = None, iter(path)
        def wait(timeout):
            car.state = next(car.feedback)
            car._closed = car.state == 'CLOSED'
            return car.state == 'ARRIVED'
        car.send_path, car.wait_arrived = send, wait
        self.roof.follow(car, segments, [0.]*len(segments))

    def test_delayed_idle_per_leg(self):
        self.follow(['IDLE', 'MOVING', 'ARRIVED'], ['IDLE', 'MOVING', 'ARRIVED'])
        self.uav.stop.assert_called_once()

    def test_interruption(self):
        for events in (['MOVING', 'IDLE'], ['CLOSED']):
            with self.assertRaises(RuntimeError):
                self.follow(events)

    def test_idle_does_not_suppress_timeout(self):
        with patch('mission_test6.time.monotonic', side_effect=[0., 0., 91.]):
            with self.assertRaises(TimeoutError):
                self.follow(['IDLE'])

    def test_p2_heading(self):
        def arrive(*args):
            self.heading = 175.
        self.roof.follow = arrive
        scanner = Mock()
        scan_stations(self.uav, Mock(), self.roof, [], scanner)
        self.assertEqual([item.kwargs for item in scanner.scan_here.call_args_list], [{'retry': True}]*4)
        returns = [call.args for call in self.uav.goto.call_args_list if call.kwargs.get('frame') == 'map']
        np.testing.assert_allclose(returns, [[1., 2., 1.35, -89.5], [1., 2., 1.35, -175.]])

    def test_post_takeoff_pause_before_auto(self):
        for scan in (False, True):
            events, ros, winch, car = Mock(), Mock(), Mock(), MagicMock()
            car.__enter__.return_value.loc_score = .87
            self.uav.fcu.armed = False
            events.attach_mock(self.uav.takeoff, 'takeoff')
            events.attach_mock(ros.sleep, 'sleep')
            events.attach_mock(winch.mode, 'mode')
            modules = dict(rospy=ros, ugv_client=Mock(UGVClient=Mock(return_value=car)),
                           uav_client=Mock(UAVClient=Mock(return_value=self.uav)),
                           winch_client=Mock(WinchClient=Mock(return_value=winch)))
            with patch.dict(sys.modules, modules), patch('shelf_scan.ShelfScan'):
                run([[(0., 0., 0.)]], events.mission, scan)
            self.assertEqual(events.mock_calls[:4], [
                call.mode('OFF'), call.takeoff(.70), call.sleep(3.), call.mode('AUTO')])
            self.assertEqual(events.mock_calls[4][0], 'mission')


class ScanTest(unittest.TestCase):
    def setUp(self):
        s = self.scan = ShelfScan.__new__(ShelfScan)
        s.ros, s.uav, s.record, s.decode, s.cancel = Mock(), Mock(), Mock(), Mock(), Mock()
        s.active, s.frames, s.lever = None, [], ZERO
        s.layout = {'label': dict(tag_offset_x_meters=0., tag_offset_y_meters=0.)}
        s.uav.c, s.uav.pose.return_value = C, (0., 0., 1., 0.)
        s.ros.sleep.side_effect = self.capture
        self.miss = SimpleNamespace(success=False, error='decode_fail')
        self.hit = Mock(success=True, used_tag_roi=True, codes=[Mock(code='label')])
        self.hit.header.stamp.to_sec.return_value = 4.

    def capture(self, delay):
        s = self.scan
        if delay == 1.:
            self.assertIsNone(s.active)
            s.frames.append((99, 0., ZERO))
        elif delay == 2.:
            self.assertIsNone(s.active[2])
            self.assertEqual(s.frames, [])
            s.frames.extend((1, t, Z) for t in (1., 2., 3.))
        else:
            self.assertEqual(delay, .25)
            self.assertEqual(s.frames, [])
            s.frames.append((s.active[2], 4., None))

    def test_stationary_scan_once(self):
        s = self.scan
        s.decode.return_value = self.miss
        inspect(s.uav, s, [('P', (0., 0., 1., 0.))])
        self.assertEqual(s.ros.sleep.call_args_list, [call(1.), call(2.), call(.25)])
        s.decode.assert_called_once()
        s.record.assert_called_once_with(point='P', tag=1, error='decode_fail')

    def test_retry_only_at_same_label(self):
        s = self.scan
        s.decode.side_effect = [self.miss, self.hit]
        s.scan_here('P1', 0., retry=True)
        s.uav.goto.assert_called_once()
        self.assertEqual(s.decode.call_count, 2)
        s.record.assert_called_once_with(point='P1', tag=1, code='label')
        self.assertIsNone(s.active)

    def test_two_misses_then_next_label(self):
        s = self.scan
        s.decode.side_effect = [self.miss, self.miss, self.hit]
        for key in (1, 2):
            s.read_label('P2', None, key, True)
        self.assertEqual(s.record.call_args_list, [call(point='P2', tag=1, error='decode_fail'),
                                                   call(point='P2', tag=2, code='label')])
        self.assertEqual(s.decode.call_count, 3)

    def test_timeout_cancels_without_retry(self):
        s = self.scan
        s.decode.side_effect = TimeoutError('timeout')
        s.scan_here('P1', 0., retry=True)
        s.cancel.assert_called_once()
        s.decode.assert_called_once()
        s.record.assert_called_once_with(point='P1', tag=1, error='timeout')
        self.assertIsNone(s.active)
