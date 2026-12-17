"""离线复现航点误差、降落保护和车机任务状态交错。"""
import math
import sys
import tempfile
import threading
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import ANY, MagicMock, Mock, call, patch

import numpy as np
import yaml

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE/'missions')]
sys.path.insert(0, str(HERE.parents[1]/'src/navigation/orange_gates/src'))
import node
from math_util import FollowFeed, follow_step, wrap
from node import Control, Z, ZERO
from p2_landing import RoofAlignment, return_target
from roof_trip import RoofTrip, TRIP
from mission_shelf_scan import inspect, route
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


class P2LandingTest(unittest.TestCase):
    def setUp(self):
        n = self.n = Control(C)
        n.warn, n.cancel, n.request = Mock(), Mock(), Mock()
        n.mode, n.state = 'OFFBOARD', 'HOVER'
        n.armed = n.ready = n.connected = n.air = True
        n.ground_z, n.pa = 0., 0.
        n.align.r, n.align.t = np.eye(3), np.array([.2, .3, 0.])
        n.lock, n.tf = threading.RLock(), Mock(return_value=(np.eye(3), ZERO))
        n.px, n.pv, n.actual = Z, ZERO, (Z, ZERO, 0.)
        n.measured, n.speed = Z, ZERO
        self.header = {'callerid': '/mission_test7'}

    def send(self, key, now, frame='drone_odom', header=None):
        m = SimpleNamespace(_connection_header=self.header if header is None else header, data=.1,
                            header=SimpleNamespace(frame_id=frame), pose=SimpleNamespace(
                                position=SimpleNamespace(x=0., y=0., z=1.), orientation=(0., 0., 0., 1.)))
        with patch.object(node, 'rospy', create=True) as ros:
            ros.get_time.return_value = now
            node.Node.recv(self.n, m, key)

    def start(self):
        n = self.n
        self.send('goal', 10.)
        n.ext_at = 11.
        n.move(11., .02)
        n.move(12., .02)
        self.assertEqual((n.state, n.phase), ('MOVING', 'p2_align'))

    def sample(self, t, x=.04, speed=0., angle=0.):
        n = self.n
        n.ext_at = n.px_at = n.fcu_at = n.lio_at = t
        n.measured, n.speed, n.heading = np.array([x, 0., 1.]), Z*speed, math.radians(angle)
        n.observe_p2(t)
        return n.tick(t, .02)

    def align(self):
        self.start()
        for i in range(11):
            result = self.sample(12.1+i/10)
        self.assertEqual(self.n.state, 'HOVER')
        return result

    def test_continuous_alignment_and_one_descent(self):
        self.start()
        for i in range(10):
            self.sample(12.1+i/10, .05, .10, 5.)
        self.send('land', 13.)
        self.assertEqual(self.n.state, 'MOVING')
        before = self.sample(13.1, .05, .10, 5.)
        self.assertEqual(self.n.phase, 'p2_ready')
        self.send('land', 13.11, header={})
        self.assertEqual(self.n.state, 'HOVER')
        self.send('land', 13.12)
        self.assertEqual(self.n.state, 'LANDING')
        for i in range(8):
            after = self.sample(13.2+i/10, .12)
            np.testing.assert_array_equal(after[0][:2], before[0][:2])
            self.assertEqual(self.n.state, 'LANDING')
        self.send('land', 14.)
        self.assertLess(self.n.p[2], 1.)
        self.n.stop()
        self.send('land', 14.01)
        self.assertEqual((self.n.state, self.n.phase), ('HOVER', 'brake'))

    def test_out_of_bounds_restarts_window(self):
        self.start()
        for i, bad in enumerate([dict(x=.051), dict(speed=.101), dict(angle=5.1)]):
            t = 13. + i
            for j in range(9):
                self.sample(t-.9+j/10)
            self.sample(t, **bad)
            self.assertIsNone(self.n.p2.since)
        for i in range(10):
            self.sample(15.1+i/10)
        self.assertEqual(self.n.state, 'MOVING')
        self.sample(16.1)
        self.assertEqual(self.n.state, 'HOVER')

    def test_duplicate_gap_yaw_wrap(self):
        a = RoofAlignment(Z, math.radians(179.), C.odom_timeout_s)
        for t in [1., 1.25, 1.25, 1.1, 1.9, 2.2, 2.6]:
            a.observe(t, Z, ZERO, math.radians(-179.))
        self.assertFalse(a.aligned())
        a.observe(3., Z, ZERO, math.radians(-179.))
        self.assertTrue(a.aligned())

    def test_drift_or_stale_during_handoff(self):
        self.align()
        self.send('land', 13.7)
        self.assertEqual(self.n.state, 'HOVER')
        self.sample(13.75, .06)
        self.send('land', 13.76)
        self.assertEqual(self.n.state, 'HOVER')

    def test_takeover_and_normal_goals(self):
        self.send('goal', 8., frame='map')
        self.assertIsNone(self.n.p2)
        self.n.stop()
        self.send('goal', 9., header={'callerid': '/mission_shelf_scan'})
        self.assertIsNone(self.n.p2)
        self.n.stop()
        self.align()
        self.n.heartbeat(13.11, 'POSCTL', True, True)
        self.send('land', 13.12)
        self.assertIsNone(self.n.p2)
        self.assertEqual(self.n.state, 'IDLE')

    def test_invalid_p2_reference(self):
        car = (1., 2., .2, 90.)
        identity = (np.eye(3), ZERO)
        with self.assertRaisesRegex(ValueError, '竖直方向不一致'):
            return_target(car, ZERO, 0., identity, (np.diag([1., -1., -1.]), ZERO), 1.35)
        with self.assertRaisesRegex(ValueError, 'P2 车顶目标无效'):
            return_target(car, ZERO, 0., identity, identity, math.nan)

    def test_tilt_and_car_offset(self):
        angle = math.radians(3.)
        c, s = math.cos(angle), math.sin(angle)
        r = np.array([[1., 0., 0.], [0., c, -s], [0., s, c]])
        t = np.array([1., 2., .1])
        goal = return_target((1., 2., .2, 90.), np.array([.06, -.04, .3]), 0.,
                             (r.T, -r.T @ t), (r, t), 1.35)
        roof = r.T @ (np.array([1.04, 2.06, .5])-t)
        np.testing.assert_allclose(goal[:2], roof[:2])
        self.assertAlmostEqual((r @ goal[:3]+t)[2], 1.35)
        self.assertAlmostEqual(goal[3], 90.)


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


class RoofTripTest(unittest.TestCase):
    def setUp(self):
        n = self.n = Control(C)
        n.warn, n.cancel = Mock(), Mock()
        n.ready = n.connected = n.ground = True
        n.mode, n.ext_at = 'POSCTL', 10.
        n.align.r, n.align.t = np.eye(3), ZERO
        n.px, n.pv, n.pa = ZERO, ZERO, 0.

    def bind(self, key, stamp, x=.06):
        offset = SimpleNamespace(header=SimpleNamespace(frame_id='car_base',
                                 stamp=SimpleNamespace(to_sec=lambda: stamp)),
                                 vector=SimpleNamespace(x=x, y=-.03, z=.42),
                                 _connection_header={TRIP: key})
        self.n.bind_roof(stamp, offset)

    def test_fresh_pair_before_ack_and_takeoff(self):
        n = self.n
        self.bind('a', 10.)
        self.assertEqual(n.roof_status(10.), '')
        n.roof.pose = 10., np.zeros(2), 0.
        n.armed = True
        n.command(10., 'takeoff', .7, trip='a')
        self.assertEqual(n.state, 'IDLE')
        n.roof.wheels.append((10., np.zeros(2), 0.))
        self.assertEqual(n.roof_status(10.), 'a/IDLE')
        self.assertEqual(n.roof_status(10.4), '')
        n.command(10., 'takeoff', .7, trip='wrong')
        self.assertEqual(n.state, 'IDLE')
        n.command(10., 'takeoff', .7, trip='a')
        self.assertEqual(n.state, 'MOVING')

    def test_two_legs_one_filter_then_fresh_offset_after_stop(self):
        n = self.n
        self.bind('a', 10.)
        feed = n.roof
        feed.frame = np.eye(3), ZERO, .7
        n.state, n.mode, n.armed = 'HOVER', 'OFFBOARD', True
        n.p, n.a = .7*Z, math.pi-.01
        for i in range(200):
            t = 10.+i*.02
            heading = math.pi-.01 if i < 10 else -math.pi+.01
            speed = .15 if i < 50 or i >= 150 else 0.
            feed.pose = t, np.zeros(2), heading
            feed.wheels.append((t, np.array([speed, 0.]), 0.))
            n.lio_at = n.px_at = n.fcu_at = t
            n.command(t, 'follow_target', (.7*Z, heading), trip='a')
            old = n.a
            n.tick(t, .02)
            self.assertLessEqual(abs(wrap(n.a-old)), math.radians(C.yaw_rate_deg)*.02+1e-9)
            self.assertIs(n.roof, feed)
            self.assertEqual(n.roof_status(t), 'a/FOLLOWING')
        self.assertFalse(hasattr(n, 'follow_feed'))
        n.stop()
        self.assertIsNone(n.roof)
        self.assertTrue(n.roof_stopped)
        self.bind('a', 10.)
        n.command(14., 'follow_target', (.7*Z, heading), trip='a')
        n.command(14., 'follow_target', (.7*Z, heading))
        self.assertEqual(n.state, 'HOVER')
        n.stop(True)
        n.armed, n.ext_at = False, 15.
        n.lio_at = n.fcu_at = n.px_at = 15.
        n.tick(15., .02)
        self.assertFalse(n.roof_stopped)
        self.bind('b', 15., -.04)
        self.assertEqual(n.roof_id, 'b')
        self.assertFalse(n.roof.blocked)
        self.assertFalse(n.roof.wheels)
        self.assertIsNone(n.roof.position)
        np.testing.assert_allclose(n.roof.offset, [-.04, -.03])
        self.assertEqual(n.roof_status(15.), '')

    def test_confirm_rejects_previous_trip_wrong_phase_and_stale(self):
        trip = RoofTrip.__new__(RoofTrip)
        trip.id = 'b'
        with patch('roof_trip.time.monotonic', return_value=10.):
            for reply in ('a/IDLE', 'b/FOLLOWING', ''):
                trip._reply(SimpleNamespace(data=reply))
                self.assertFalse(trip.confirmed('IDLE', .5))
            trip._reply(SimpleNamespace(data='b/IDLE'))
            self.assertTrue(trip.confirmed('IDLE', .5))
        with patch('roof_trip.time.monotonic', return_value=11.):
            self.assertFalse(trip.confirmed('IDLE', .5))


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
        self.assertEqual(self.uav.confirm_roof.call_args_list, [call('FOLLOWING')]*2)
        self.uav.stop.assert_called_once()

    def test_no_path_until_confirmed(self):
        car = Mock()
        self.uav.confirm_roof.side_effect = TimeoutError()
        with self.assertRaises(TimeoutError):
            self.roof.follow(car, [[1]], [0.])
        car.send_path.assert_not_called()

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
        scanner.scan_here.return_value = True
        tf = SimpleNamespace(translation=SimpleNamespace(x=.2, y=.1, z=-.15), rotation=(0., 0., 1., 0.))
        identity = SimpleNamespace(translation=SimpleNamespace(x=0., y=0., z=0.), rotation=(0., 0., 0., 1.))
        self.uav.buf.lookup_transform.side_effect = [SimpleNamespace(transform=x) for x in (tf, identity, tf)]
        with patch.dict(sys.modules, rospy=Mock()):
            scan_stations(self.uav, Mock(), self.roof, [], scanner)
        self.assertEqual([item.kwargs for item in scanner.scan_here.call_args_list], [{'retry': True}]*4)
        self.uav.buf.lookup_transform.assert_has_calls([call('drone_map', 'map', ANY),
            call('drone_odom', 'map', ANY), call('drone_map', 'drone_odom', ANY)])
        points = [p for _, p in route()]
        np.testing.assert_allclose([item.args[2] for item in scanner.scan_here.call_args_list],
                                   [points[1][:3], [-.8, -1.9, 1.2], points[3][:3], points[3][:3]])
        self.assertEqual([c.args for c in self.uav.goto.call_args_list if not c.kwargs], points+[points[-1]])
        returns = [c for c in self.uav.goto.call_args_list if c.kwargs]
        self.assertEqual([c.kwargs['frame'] for c in returns], ['map', 'drone_odom'])
        np.testing.assert_allclose([c.args for c in returns], [[1., 2., 1.35, -89.5], [1., 2., 1.50, -175.]])

    def test_post_takeoff_pause_before_auto(self):
        for scan in (False, True):
            events, ros, winch, car = Mock(), Mock(), Mock(), MagicMock()
            ros.is_shutdown.return_value = False
            car.__enter__.return_value.loc_score = .87
            self.uav.fcu.connected, self.uav.ext.landed_state = True, 1
            self.uav.fcu.armed = False
            events.attach_mock(self.uav.wait, 'ground')
            events.attach_mock(winch.prewind, 'prewind')
            events.attach_mock(car.__enter__.return_value.send_goal, 'home')
            events.attach_mock(self.uav.prepare_roof, 'prepare_roof')
            events.attach_mock(self.uav.wait_arm, 'wait_arm')
            events.attach_mock(self.uav.takeoff, 'takeoff')
            events.attach_mock(ros.sleep, 'sleep')
            events.attach_mock(winch.mode, 'mode')
            modules = dict(rospy=ros, uav_client=Mock(UAVClient=Mock(return_value=self.uav)),
                           winch_client=Mock(WinchClient=Mock(return_value=winch)))
            modules['tools.ugv.ugv_client'] = Mock(UGVClient=Mock(return_value=car))
            with patch.dict(sys.modules, modules), patch('shelf_scan.ShelfScan'):
                run([[(0., 0., 0.)]], events.mission, scan)
            self.assertEqual(events.mock_calls[0][0], 'ground')
            modules['uav_client'].UAVClient.assert_called_once_with(roof_follow=True)
            self.assertEqual(events.mock_calls[1:-2], ([] if scan else [call.prewind()]) + [
                call.mode('OFF'), call.home(0., 0., 0.), call.prepare_roof(ANY),
                call.wait_arm(),
                call.takeoff(.70), call.sleep(3.), call.mode('AUTO')])
            self.assertEqual(events.mock_calls[-2][0], 'mission')
            self.assertIs(events.mission.call_args.args[2].offset, self.uav.prepare_roof.call_args.args[0])
            self.assertEqual(events.mock_calls[-1], call.mode('OFF'))

    def test_cancel_before_recording_never_dispatches(self):
        ros, winch, client = Mock(), Mock(), MagicMock()
        ros.is_shutdown.return_value = False
        self.uav.fcu.connected, self.uav.ext.landed_state, self.uav.fcu.armed = True, 1, False
        modules = dict(rospy=ros, uav_client=Mock(UAVClient=Mock(return_value=self.uav)),
                       winch_client=Mock(WinchClient=Mock(return_value=winch)))
        before = Mock(side_effect=KeyboardInterrupt)
        with patch.dict(sys.modules, modules), patch('shelf_scan.ShelfScan'):
            with self.assertRaises(KeyboardInterrupt):
                run([[(0., 0., 0.)]], Mock(), True, ugv_client_cls=client, before_home=before)
        car = client.return_value.__enter__.return_value
        before.assert_called_once_with(car)
        car.send_goal.assert_not_called()
        car.send_path.assert_not_called()
        self.uav.wait_arm.assert_not_called()
        winch.mode.assert_called_once_with('OFF')

    def test_prewind_interrupt_zeroes_without_car_or_flight_commands(self):
        ros, car, duty, mode = Mock(), Mock(), Mock(), Mock()
        ros.Publisher.side_effect = [mode, duty]
        ros.is_shutdown.return_value = False
        self.uav.fcu.armed = False
        modules = {'rospy': ros, 'std_msgs.msg': Mock(), 'tools.ugv.ugv_client': Mock(UGVClient=car),
                   'uav_client': Mock(UAVClient=Mock(return_value=self.uav))}
        # 使用真实 WinchClient，只替换 ROS 发布器和时钟，在第一次收线后中断。
        cfg = yaml.safe_load((HERE.parent/'winch/winch.yaml').read_text())['prewind']
        with patch.dict(sys.modules, modules):
            import winch_client
            with patch.object(winch_client, 'rospy', ros), patch.object(winch_client, 'time') as clock:
                clock.monotonic.return_value = 0.
                def interrupt(seconds):
                    if seconds == cfg['interval_s']:
                        raise KeyboardInterrupt
                clock.sleep.side_effect = interrupt
                with self.assertRaises(KeyboardInterrupt):
                    run([[(0., 0., 0.)]], Mock())
        self.assertEqual(duty.publish.call_args_list, [call(cfg['duty']), call(0)])
        clock.sleep.assert_called_with(cfg['settle_s'])
        mode.publish.assert_called_once_with('OFF')
        car.assert_not_called()
        self.uav.wait_arm.assert_not_called()
        self.uav.takeoff.assert_not_called()
        self.uav.stop.assert_not_called()

    def test_no_homing_after_shutdown_or_early_arm(self):
        for shutdown in (True, False):
            ros, car, winch = Mock(), Mock(), Mock()
            ros.is_shutdown.return_value = shutdown
            self.uav.fcu.connected, self.uav.ext.landed_state = True, 1
            self.uav.fcu.armed = False
            winch.prewind.side_effect = lambda: setattr(self.uav.fcu, 'armed', not shutdown)
            modules = dict(rospy=ros, uav_client=Mock(UAVClient=Mock(return_value=self.uav)),
                           winch_client=Mock(WinchClient=Mock(return_value=winch)))
            modules['tools.ugv.ugv_client'] = Mock(UGVClient=car)
            with patch.dict(sys.modules, modules), self.assertRaises(InterruptedError):
                run([[(0., 0., 0.)]], Mock())
            winch.prewind.assert_called_once_with()
            car.assert_not_called()


class ScanTest(unittest.TestCase):
    def new_trip(self):
        modules = {name: Mock() for name in ('rospy', 'geometry_msgs.msg', 'sensor_msgs.msg',
                   'ov13855_apriltag_vision.msg', 'barcode_reader_camera.srv', 'std_srvs.srv')}
        with tempfile.TemporaryDirectory() as home, patch.object(Path, 'home', return_value=Path(home)), \
                patch.dict(sys.modules, modules):
            s = self.scan = ShelfScan(Mock(c=C))
        s.record, s.decode, s.cancel, s.lever = Mock(), Mock(), Mock(), ZERO
        s.layout = {'label': dict(tag_offset_x_meters=0., tag_offset_y_meters=0.)}
        s.uav.pose.return_value = (0., 0., 1., 0.)
        s.ros.sleep.side_effect = self.capture
        return s

    def setUp(self):
        self.new_trip()
        self.samples = [(1, t, Z) for t in (1., 2., 3.)]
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
            self.assertFalse(s.frames)
            s.frames.extend(self.samples)
        else:
            self.assertEqual(delay, .25)
            self.assertFalse(s.frames)
            s.frames.append((s.active[2], 4., None))

    def test_stationary_scan_once(self):
        s = self.scan
        s.decode.return_value = self.miss
        inspect(s.uav, s, route())
        self.assertEqual(s.ros.sleep.call_args_list, [call(1.), call(2.), call(.25)] + [call(1.), call(2.)]*3)
        self.assertEqual(s.uav.goto.call_count, 5)  # 四个观察点和一个读码点
        s.decode.assert_called_once()
        s.record.assert_called_once_with(point='左下', tag=1, error='decode_fail')

    def test_retry_only_at_same_label(self):
        s = self.scan
        s.decode.side_effect = [self.miss, self.hit]
        self.assertTrue(s.scan_here('P1', 0., Z, retry=True))
        self.assertFalse(s.scan_here('P2', 0., Z, retry=True))
        s.uav.goto.assert_called_once()
        self.assertEqual(s.decode.call_count, 2)
        s.record.assert_called_once_with(point='P1', tag=1, code='label')
        self.assertIsNone(s.active)

    def test_next_waypoint_orders_new_tags_and_next_trip_resets(self):
        # 两个目标到起点等距，按 ID 排序会先去 1，但 1 更靠近下一观察点。
        self.samples = [(key, t, np.array([.8, y, 1.]))
                        for key, y in ((1, .3), (6, -.3)) for t in (1., 2., 3.)]
        s = self.scan
        for trip in range(2):
            if trip:
                s = self.new_trip()
            s.decode.return_value = self.hit
            inspect(s.uav, s, [('A', (0., 0., 1., 0.)), ('B', (0., .6, 1., 0.))])
            self.assertEqual([c.kwargs['tag'] for c in s.record.call_args_list], [6, 1])
            self.assertEqual(s.uav.goto.call_count, 4)

    def test_unstable_or_unreached_tag_can_be_scanned_later(self):
        s = self.scan
        self.samples.pop()
        self.assertFalse(s.scan_here('A', 0., Z))
        self.samples.append((1, 3., Z))
        s.uav.goto.side_effect = InterruptedError()
        with self.assertRaises(InterruptedError):
            s.scan_here('B', 0., Z)
        s.decode.assert_not_called()
        s.uav.goto.side_effect = None
        s.decode.return_value = self.hit
        self.assertTrue(s.scan_here('C', 0., Z))
        s.decode.assert_called_once()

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
        s.scan_here('P1', 0., Z, retry=True)
        self.assertFalse(s.scan_here('P2', 0., Z, retry=True))
        s.cancel.assert_called_once()
        s.decode.assert_called_once()
        s.record.assert_called_once_with(point='P1', tag=1, error='timeout')
        self.assertIsNone(s.active)
