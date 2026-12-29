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
from p2_landing import ROOF, RoofAlignment, return_target
from skills import MissionContext, scan_station
from mission_test7 import load_plan
from shelf_scan import ShelfScan

C = SimpleNamespace(**yaml.safe_load((HERE/'uav.yaml').read_text()))


class ArrivalTest(unittest.TestCase):
    def setUp(self):
        n = self.node = Control(C)
        n.warn, n.cancel, n.send_goal = Mock(), Mock(), Mock()
        n.mode, n.state = 'OFFBOARD', 'HOVER'
        n.armed = n.ready = n.connected = n.air = True
        n.p = n.measured = Z
        n.actual = (Z, ZERO, 0.)
        n.ext_at = n.status_at = 11.

    def test_segment_rejection_correlated_once(self):
        n = self.node
        n.on_reject = Mock()
        for i, (row, code) in enumerate([(False,'START_OCCUPIED'),(True,'GOAL_OCCUPIED'),
                                         (False,'GOAL_OCCUPIED')]):
            n.state, n.phase, n.inspection = 'MOVING','ego','row' if row else None
            n.pending_segment = (11,i)
            data = dict(sec=11,nsec=i,row=row,code=code,source='LiveCloud')
            for other in (dict(data,sec=10),dict(data,row=not row),dict(data,code='ACCEPTED'),
                          dict(data,nsec=float(i)),{},None):
                n.segment_result(other)
            self.assertEqual(n.phase,'ego')
            n.segment_result(data)
            n.segment_result(data)
            self.assertEqual((n.state,n.phase),('HOVER','brake'))
            self.assertEqual(n.on_reject.call_count,i+1)
            self.assertEqual(n.cancel.call_count,i+1)
        n.send_goal.assert_not_called()

    def test_dropped_result_preserves_candidate_timeout(self):
        n = self.node
        n.on_reject = Mock()
        n.state,n.phase,n.spline,n.begin = 'MOVING','ego',None,8.
        n.pending_segment = (8,1)
        n.move(11.,.02)
        n.on_reject.assert_not_called()
        n.move(11.01,.01)
        self.assertEqual(n.on_reject.call_args.args[0]['code'],'PLANNING_TIMEOUT')
        self.assertEqual(n.phase,'brake')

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

    def test_brake_rechecks_direct_range_and_stop_cancels_alignment(self):
        n = self.node
        goal = Z + [C.short_leg_m-.001, 0., 0.]
        n.actual = Z, np.array([-.05, 0., 0.]), 0.
        n.stop()
        n.command(10., 'goal', (goal, 0.), align=True)
        n.move(10.02, .02)
        n.send_goal.assert_not_called()
        n.command(10.03, 'stop')
        self.assertEqual((n.state, n.phase), ('HOVER','brake'))
        self.assertIsNone(n.alignment)
        n.command(11., 'goal', (goal, 0.), align=True)
        for i in range(1, 7):
            n.move(11.+i*.02, .02)
        self.assertEqual(n.phase, 'ego')
        n.send_goal.assert_called_once_with(goal, 0.)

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
        n.align.t = np.array([.2, .3, 0.])
        n.lock, n.tf = threading.RLock(), Mock(return_value=(np.eye(3), ZERO))
        n.px, n.pv, n.actual = Z, ZERO, (Z, ZERO, 0.)
        n.p = n.measured = Z
        n.speed = ZERO
        self.header = {'callerid': '/other_site/inspection'}

    def send(self, key, now, frame='uav_odom', header=None):
        m = SimpleNamespace(_connection_header=self.header if header is None else header, data=.1,
                            header=SimpleNamespace(frame_id=frame, stamp=SimpleNamespace(secs=int(now), nsecs=0)), pose=SimpleNamespace(
                                position=SimpleNamespace(x=0., y=0., z=1.), orientation=(0., 0., 0., 1.)))
        with patch.object(node, 'rospy', create=True) as ros:
            ros.get_time.return_value = now
            node.Node.recv(self.n, m, key)

    def start(self):
        n = self.n
        self.send('align_goal', 10.)
        n.ext_at = 11.
        n.move(11., .02)
        n.move(12., .02)
        self.assertEqual((n.state, n.phase), ('MOVING', 'align_wait'))

    def sample(self, t, x=.04, speed=0., angle=0.):
        n = self.n
        n.ext_at = n.px_at = n.fcu_at = n.lio_at = t
        n.measured, n.speed, n.heading = np.array([x, 0., 1.]), Z*speed, math.radians(angle)
        n.observe_alignment(t)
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
            self.sample(12.1+i/10, ROOF['alignment_xy_m'], .10, 5.)
        self.send('align_land', 13.)
        self.assertEqual(self.n.state, 'MOVING')
        before = self.sample(13.1, ROOF['alignment_xy_m'], .10, 5.)
        self.assertEqual(self.n.phase, 'align_ready')
        self.send('land', 13.11, header={'callerid': '/mission_test7'})
        self.assertEqual(self.n.state, 'HOVER')
        self.send('align_land', 13.12)
        self.assertEqual(self.n.state, 'LANDING')
        for i in range(8):
            after = self.sample(13.2+i/10, .12)
            np.testing.assert_array_equal(after[0][:2], before[0][:2])
            self.assertEqual(self.n.state, 'LANDING')
        self.send('align_land', 14.)
        self.assertLess(self.n.p[2], 1.)
        self.n.stop()
        self.send('align_land', 14.01)
        self.assertEqual((self.n.state, self.n.phase), ('HOVER', 'brake'))

    def test_out_of_bounds_restarts_window(self):
        self.start()
        for i, bad in enumerate([dict(x=ROOF['alignment_xy_m']+.001), dict(speed=.101), dict(angle=5.1)]):
            t = 13. + i
            for j in range(9):
                self.sample(t-.9+j/10)
            self.sample(t, **bad)
            self.assertIsNone(self.n.alignment.since)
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
        self.send('align_land', 13.7)
        self.assertEqual(self.n.state, 'HOVER')
        self.sample(13.75, ROOF['alignment_xy_m']+.01)
        self.send('align_land', 13.76)
        self.assertEqual(self.n.state, 'HOVER')

    def test_takeover_and_normal_goals(self):
        self.send('goal', 8., frame='map')
        self.assertIsNone(self.n.alignment)
        self.n.stop()
        self.send('goal', 9., header={'callerid': '/mission_test7'})
        self.assertIsNone(self.n.alignment)
        self.n.stop()
        self.align()
        self.n.heartbeat(13.11, 'POSCTL', True, True)
        self.send('align_land', 13.12)
        self.assertIsNone(self.n.alignment)
        self.assertEqual(self.n.state, 'IDLE')

    def test_explicit_alignment_in_all_frames(self):
        for frame in ('map', 'uav_map', 'uav_odom'):
            self.send('align_land', 9., header={})
            self.assertEqual(self.n.state, 'HOVER')
            self.send('align_goal', 10., frame=frame, header={})
            self.assertIsNotNone(self.n.alignment)
            self.n.stop()

    def test_invalid_p2_reference(self):
        ugv = (1., 2., .2, 90.)
        identity = (np.eye(3), ZERO)
        with self.assertRaisesRegex(ValueError, '竖直方向不一致'):
            return_target(ugv, ZERO, 0., identity, (np.diag([1., -1., -1.]), ZERO), 1.35)
        with self.assertRaisesRegex(ValueError, '车顶目标无效'):
            return_target(ugv, ZERO, 0., identity, identity, math.nan)

    def test_tilt_and_ugv_offset(self):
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
        n.align.t = ZERO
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

    def test_fast_depth_steady_descent_does_not_trigger_slow(self):
        n = self.node
        n.c = SimpleNamespace(**dict(vars(C), press_policy='fast_depth'))
        n.p = n.px = .15*Z
        for i in range(201):
            n.px = (.15-i*.002)*Z
            self.assertFalse(self.tick(10+i*.02, -.10)[4])
        self.assertIsNone(n.slow_low)
        self.assertLess(n.p[2], -n.c.press_depth_m)
        self.check_hold(self.tick(14.02,-.41))

    def test_fast_depth_timing_and_logging(self):
        n = self.node
        n.c = SimpleNamespace(**dict(vars(C), press_policy='fast_depth'))
        self.tick(10., -.10)
        n.px = .04*Z
        self.assertFalse(self.tick(10.1, .01)[4])
        n.lio_at = n.fcu_at = 10.6
        self.assertFalse(n.tick(10.6, .02)[4])  # 同一帧不累计
        self.assertFalse(self.tick(10.62, .041)[4])
        with patch('builtins.print') as log:
            for i in range(25):
                self.assertFalse(self.tick(10.64+i*.02, .04)[4])
            self.assertTrue(self.tick(11.14, .04)[4])
            self.assertTrue(self.tick(11.16, .04)[4])
            log.assert_called_once()
            self.assertRegex(log.call_args.args[0], '快速持续.*指令高度.*实测高度.*垂速.*水平速度')
        self.check_hold(self.tick(16.15,0.))

    def test_fast_depth_strict_boundary_and_pilot_override(self):
        n = self.node
        n.c = SimpleNamespace(**dict(vars(C), press_policy='fast_depth'))
        n.p = -n.c.press_depth_m*Z
        n.px = .20*Z
        self.assertFalse(self.tick(10.,0.)[4])
        self.assertFalse(self.tick(10.5,-.04)[4])
        self.assertFalse(self.tick(10.52,-.039)[4])
        self.assertFalse(self.tick(11.01,-.039)[4])
        with patch('builtins.print') as log:
            self.assertTrue(self.tick(11.03,-.039)[4])
            self.assertIn('深度兜底持续',log.call_args.args[0])
        n.heartbeat(11.04, 'POSCTL', True, True)
        self.assertIsNone(self.tick(11.05,0.))
        self.assertEqual(n.state, 'IDLE')
        n.request.assert_not_called()

    def test_invalid_press_policy_rejected(self):
        with self.assertRaisesRegex(ValueError,'未知下压策略'):
            Control(SimpleNamespace(**dict(vars(C), press_policy='bad')))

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

    def test_depth_requires_full_hold_after_crossing(self):
        n = self.node
        n.px = .20*Z  # 实测高度不满足前两条，仅测试指令深度兜底。
        for i in range(30):
            self.assertFalse(self.tick(10.+i*.02, 0.)[4])
        self.assertIsNone(n.depth_low)
        n.p = (n.descent*.02-n.c.press_depth_m)*Z
        for i in range(25):
            result = self.tick(11.+i*.02, -.039 if i%2 else .039)
            self.assertFalse(result[4])
            self.assertAlmostEqual(result[1][2], -.10)
        self.assertEqual(n.depth_low, 11.)
        self.assertTrue(self.tick(11.5, -.039)[4])
        self.assertAlmostEqual(n.v[2], -.65)

    def test_depth_strict_speed_and_reset(self):
        n = self.node
        n.px, n.p = .20*Z, -n.c.press_depth_m*Z
        for i, vz in enumerate((-.079, -.04, .04, .041)):
            start = 10.+i
            self.assertFalse(self.tick(start, 0.)[4])
            self.assertFalse(self.tick(start+.49, -.039)[4])
            self.assertFalse(self.tick(start+.50, vz)[4])
            self.assertIsNone(n.depth_low)
        self.assertFalse(self.tick(13.52, 0.)[4])
        self.assertFalse(self.tick(14., 0.)[4])
        self.assertTrue(self.tick(14.02, 0.)[4])

    def test_depth_does_not_count_repeated_feedback(self):
        n = self.node
        n.px, n.p = .20*Z, -n.c.press_depth_m*Z
        self.assertFalse(self.tick(10., 0.)[4])
        n.fcu_at = n.lio_at = 10.5
        self.assertFalse(n.tick(10.5, .02)[4])
        self.assertIsNone(n.tick(10.51, .01))
        self.assertEqual(n.state, 'IDLE')

    def test_depth_wait_does_not_block_slow_press(self):
        n = self.node
        n.p = -n.c.press_depth_m*Z
        for i in range(150):
            self.assertFalse(self.tick(10.+i*.02, -.08)[4])
        self.assertIsNone(n.depth_low)
        self.assertTrue(self.tick(13., -.08)[4])

    def test_depth_timer_cleared_on_new_landing(self):
        n = self.node
        n.px, n.p = .20*Z, -n.c.press_depth_m*Z
        self.assertFalse(self.tick(10., 0.)[4])
        self.assertEqual(n.depth_low, 10.)
        n.command(10.1, 'stop')
        n.command(10.2, 'land', .1)
        self.assertIsNone(n.depth_low)
        n.p = -n.c.press_depth_m*Z
        self.assertFalse(self.tick(10.5, 0.)[4])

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
        self.assertEqual((n.fast_low, n.slow_low, n.depth_low), (None, None, None))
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

    def test_default_stations_match_existing_scan_route(self):
        plan = load_plan()
        self.assertEqual([len(st) for st in plan.stations], [2, 2])
        self.assertEqual(len(plan.ugv_legs[0]), 31)
        self.assertEqual(plan.home_pose, tuple(plan.ugv_legs[0][0]))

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

    def test_trigger_decode_without_motion(self):
        s = self.scan
        s.decode.return_value = self.hit
        self.assertIs(s.decode_once(tag_id=1, yaw_deg=0.), self.hit)
        self.assertEqual(s.frames[-1][0], 1)
        self.assertIsNone(s.active)
        s.uav.goto.assert_not_called()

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
            scan_station(MissionContext(s.uav, scanner=s), [('A', (0., 0., 1., 0.)), ('B', (0., .6, 1., 0.))])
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
