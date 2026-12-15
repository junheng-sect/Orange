#!/usr/bin/env python3
"""Gateway slow landing: descent profile, land_start()/tick() with ROS transports mocked; no FCU I/O."""
import json
import math
import unittest
from contextlib import ExitStack
from unittest.mock import Mock, patch
import numpy as np
import rospy
from mavros_msgs.msg import EstimatorStatus, ExtendedState, PositionTarget, State
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool
from drone_navigation.core import descend_profile, rz
from drone_navigation.gateway import (FastPressCandidate, Gateway, LAND_PRESS, LAND_CONFIRM_GRACE,
                                      LAND_PRESS_TIMEOUT, LAND_CANDIDATE_HOLD, LAND_DISARM_TIMEOUT)
from drone_navigation.msg import NavigationCommand
from drone_navigation.srv import AnchorHoldRequest, PauseLandingRequest
from drone_navigation.ros_common import put, xyz

CONFIG = {'max_vel': 1., 'max_acc': 1., 'max_vel_z': .3, 'max_acc_z': .3, 'takeoff_height': 1.}
GROUND, AIR = ExtendedState.LANDED_STATE_ON_GROUND, ExtendedState.LANDED_STATE_IN_AIR


class DescendProfileTests(unittest.TestCase):
    def test_ramps_to_land_speed_then_holds_it(self):
        for v, a in ((.1, .3), (.5, .3), (.05, 1.)):
            t1 = v / a
            self.assertEqual(descend_profile(0., v, a), (0., 0.))
            np.testing.assert_allclose(descend_profile(t1, v, a), (v*v/(2*a), v))
            s, ds = descend_profile(t1 + 10., v, a)
            self.assertAlmostEqual(ds, v)
            self.assertAlmostEqual(s, v*v/(2*a) + v*10.)
            ts = np.linspace(0., 20., 2001)
            out = np.array([descend_profile(t, v, a) for t in ts])
            self.assertTrue(np.all(np.diff(out[:, 0]) >= -1e-12))
            self.assertLessEqual(out[:, 1].max(), v + 1e-9)
            np.testing.assert_allclose(np.gradient(out[:, 0], ts)[5:-5], out[:, 1][5:-5], atol=5e-3)

    def test_rejects_degenerate_profile(self):
        for args in ((0., .3), (.1, 0.), (.1, -1.)):
            with self.assertRaises(ValueError):
                descend_profile(0., *args)


class FastPressSampleTests(unittest.TestCase):
    def test_requires_prior_descent_target_crossing_and_unbroken_slow_samples(self):
        for interruption in (dict(height=.051), dict(height=-.10), dict(vz=-.041),
                             dict(vz=.041), dict(vxy=.251), dict(vz=float('nan'))):
            with self.subTest(interruption=interruption):
                candidate = FastPressCandidate()

                def sample(ms, **changes):
                    values = dict(height=.05, vz=-.04, vxy=.25, target_at_ground=True)
                    values.update(changes)
                    candidate.observe(ms*1_000_000, ms/1000., **values)
                    return candidate.ready_at(ms/1000.)

                for ms in range(0, 701, 100):
                    self.assertIsNone(sample(ms))
                self.assertIsNone(sample(800, height=.08, vz=-.15, target_at_ground=False))
                for ms in range(900, 1501, 100):
                    self.assertIsNone(sample(ms, target_at_ground=False))
                for ms in range(1600, 2001, 100):
                    self.assertIsNone(sample(ms))
                self.assertIsNone(sample(2100, **interruption))
                for ms in range(2200, 2610, 100):
                    self.assertIsNone(sample(ms))
                self.assertEqual(sample(2700), 2.7)

    def test_duplicate_and_gaps_do_not_complete_hold(self):
        for header_gap, arrival_gap in ((201, 100), (100, 201)):
            with self.subTest(header_gap=header_gap, arrival_gap=arrival_gap):
                c = FastPressCandidate()
                c.observe(0, 0., .1, -.1, 0., False)
                for ms in (100, 300, 500):
                    c.observe(ms*1_000_000, ms/1000., .02, 0., 0., True)
                c.observe(500_000_000, .6, .02, 0., 0., True)
                self.assertIsNone(c.ready_at(.6))
                for delta in (0, 100, 300, 500):
                    receipt = (500+arrival_gap+delta)/1000.
                    c.observe((500+header_gap+delta)*1_000_000, receipt, .02, 0., 0., True)
                    self.assertEqual(c.ready_at(receipt), receipt if delta == 500 else None)
                self.assertIsNone(c.ready_at(receipt + .201))


class GatewayLandTests(unittest.TestCase):
    def setUp(self):
        self.now = 100.
        self.workers=[]
        def thread(target,args=(),**kwargs):
            return Mock(start=lambda:self.workers.append((target,args)))
        worker_patch=patch('drone_navigation.gateway.threading.Thread',side_effect=thread)
        worker_patch.start();self.addCleanup(worker_patch.stop)
        for p in (patch('time.monotonic', side_effect=lambda: self.now),
                  patch.object(rospy.Time, 'now', side_effect=lambda: rospy.Time.from_sec(self.now))):
            p.start()
            self.addCleanup(p.stop)

    def odom(self, p=(1., 2., 1.05), yaw=.3):
        o = Odometry(); o.header.stamp = rospy.Time.now(); put(o.pose.pose.position, p)
        o.pose.pose.orientation.z = math.sin(yaw / 2); o.pose.pose.orientation.w = math.cos(yaw / 2)
        return o

    def gateway(self, config=CONFIG, params=None):
        params = dict(params or {})
        with ExitStack() as stack:
            stack.enter_context(patch('drone_navigation.gateway.config', return_value=dict(config)))
            stack.enter_context(patch('drone_navigation.gateway.loop'))
            for name in ('Publisher', 'Subscriber', 'Service', 'ServiceProxy'):
                stack.enter_context(patch.object(rospy, name, side_effect=lambda *a, **k: Mock()))
            stack.enter_context(patch.object(rospy, 'get_param',
                                             side_effect=lambda key, default=None: params.get(key, default)))
            stack.enter_context(patch('drone_navigation.gateway.message_filters.Subscriber'))
            stack.enter_context(patch('drone_navigation.gateway.message_filters.ApproximateTimeSynchronizer'))
            g = Gateway()
        g.real = True; g.output = Mock(); g.disarm_service=Mock(return_value=Mock(success=True)); g.alignment.r = np.eye(3); g.alignment.t = np.zeros(3)
        g.input_ok = g.owners_ok = True; g.input_at = g.owners_at = self.now
        g.on_state(State(connected=True, armed=True, mode='POSCTL'))
        self.refresh(g, p=(1., 2., .05), airborne=False)
        return g

    def refresh(self, g, p=(1., 2., 1.05), airborne=True, state=True, at_rest=False, velocity=None):
        """New paired PX4 sample, input heartbeat, estimator status and landed state."""
        px = self.odom(p)
        if velocity is None:
            g.px = px
            g.px_at = self.now
        else:
            nav = self.odom(p)
            nav.header.frame_id = 'drone_odom'
            px.header.frame_id, px.child_frame_id = 'px4_map', 'drone_base'
            put(px.twist.twist.linear, velocity)
            g.on_pair(nav, px)
        g.input_at = g.owners_at = self.now
        g.input_ok = g.owners_ok = True
        if state and g.state is not None and self.now - g.state_at >= 1.:
            g.on_state(State(connected=True, armed=g.state.armed, mode=g.state.mode))
        est = EstimatorStatus(); est.header.stamp = rospy.Time.now()
        for name in ('attitude_status_flag', 'velocity_horiz_status_flag', 'velocity_vert_status_flag',
                     'pos_horiz_rel_status_flag', 'pos_vert_abs_status_flag'):
            setattr(est, name, True)
        est.const_pos_mode_status_flag = at_rest or not airborne
        g.on_est(est)
        ext = ExtendedState(landed_state=AIR if airborne else GROUND)
        ext.header.stamp = rospy.Time.now()
        g.on_ext(ext)
        if g.vertical_test:
            g.vertical_permit(Bool(True))

    def sent(self, g):
        return g.output.publish.call_args[0][0]

    def airborne(self, z=1.05, config=CONFIG):
        """On the ground: record the ground reference with prepare_takeoff, then fly to z and re-prepare."""
        g = self.gateway(config)
        self.assertTrue(g.prepare_takeoff(None).success)
        self.assertAlmostEqual(g.ground_z, .05)
        g.on_state(State(connected=True, armed=True, mode='OFFBOARD'))
        self.now += 1.
        self.refresh(g, p=(1., 2., g.ground_z), airborne=False)
        g.tick()
        self.assertTrue(g.takeoff(None).success)
        self.now += 1.
        self.refresh(g, p=(1., 2., z), airborne=True)
        self.assertTrue(g.prepare(None).success)
        self.now += 1.
        self.refresh(g, p=(1., 2., z), airborne=True)
        g.tick()
        self.assertTrue(g.ready, g.fault)
        return g

    def descending(self):
        g = self.airborne(config=dict(CONFIG, vertical_test_guard=True))
        self.assertTrue(g.land_start(None).success)
        self.now += .2
        self.refresh(g, p=(1.082, 2., .45))
        g.tick()
        return g, PauseLandingRequest(g.run_seq, g.land_session, self.now)

    def anchoring(self):
        g = self.airborne(config=dict(CONFIG, bounds_min=[0., 0., 0.], bounds_max=[4., 4., 4.]))
        g.run_seq = 7
        g.odom = self.odom()
        req = AnchorHoldRequest(g.run_seq, 1.03, 1.98, .35, True, .06)
        return g, req

    def test_anchor_hold_updates_xy_and_yaw_preserving_z_and_flows_into_land(self):
        g, req = self.anchoring()
        r = g.alignment.r = rz(.4)
        measured = xyz(g.px.pose.pose.position)
        g.alignment.t = measured - r @ measured
        g.hold_p[2] += .015
        start_z = g.hold_p[2]
        req.yaw_odom -= .4
        expected_xy = (r @ [req.x_odom, req.y_odom, 1.05] + g.alignment.t)[:2]
        applied = g.anchor_hold(req)
        self.assertTrue(applied.success, applied.message)
        self.assertAlmostEqual(applied.applied_offset_m, math.hypot(.03, .02))
        self.assertEqual(g.hold_p[2], start_z)
        g.tick()
        np.testing.assert_allclose(xyz(self.sent(g).position), [*expected_xy, start_z])
        np.testing.assert_array_equal(xyz(self.sent(g).velocity), [0., 0., 0.])
        self.assertAlmostEqual(self.sent(g).yaw, .35)
        status = json.loads(g.stat.publish.call_args.args[0].data)
        self.assertTrue(status['hold_anchored'])
        self.assertEqual(status['hold_anchor_offset_m'], applied.applied_offset_m)

        self.assertTrue(g.land_start(None).success)
        for state, airborne in (('DESCENDING', True), ('PRESSING', True), ('TOUCHED', False)):
            self.now += .2
            self.refresh(g, p=(1., 2., .09 if airborne else .05), airborne=airborne)
            source = 'low_slow_hold' if state == 'PRESSING' else None
            with patch.object(g, 'press_source', return_value=source):
                g.tick()
            self.assertEqual(g.land_state, state)
            np.testing.assert_allclose(xyz(self.sent(g).position)[:2], expected_xy)
            self.assertAlmostEqual(self.sent(g).yaw, .35)

    def test_anchor_hold_rejects_excessive_xy_or_yaw_offset(self):
        for changes, reason in ((dict(x_odom=1.061), 'XY offset'), (dict(max_offset_m=.081), 'max_offset_m'),
                                (dict(yaw_odom=.3 + math.radians(8.1)), 'yaw offset')):
            with self.subTest(changes=changes):
                g, req = self.anchoring()
                for key, value in changes.items():
                    setattr(req, key, value)
                before = g.hold_p.copy(), g.hold_yaw
                reply = g.anchor_hold(req)
                self.assertFalse(reply.success)
                self.assertIn(reason, reply.message)
                np.testing.assert_array_equal(g.hold_p, before[0])
                self.assertEqual(g.hold_yaw, before[1])
                self.assertFalse(g.hold_anchored)
        g, req = self.anchoring()
        req.anchor_yaw, req.yaw_odom = False, 1.5
        before_yaw = g.hold_yaw
        self.assertTrue(g.anchor_hold(req).success)
        self.assertEqual(g.hold_yaw, before_yaw)
        req.x_odom, req.y_odom = .945, 2.
        reply = g.anchor_hold(req)
        self.assertFalse(reply.success)
        self.assertIn('XY jump', reply.message)
        np.testing.assert_allclose(g.hold_p[:2], [1.03, 1.98])

    def test_anchor_hold_rejects_stale_run_seq_or_non_stationary_state(self):
        for changes in (dict(run_seq=8), dict(prepared=False), dict(ready=False), dict(fault='test'),
                        dict(running=True), dict(climb=object()), dict(land=object()),
                        dict(land_state='DESCENDING'), dict(land_state='PRESSING'),
                        dict(land_state='TOUCHED'), dict(land_state='PAUSED'), dict(was_offboard=False),
                        dict(state_at=0.), dict(odom=None), dict(px_at=0.), dict(input_at=0.),
                        dict(input_ok=False), dict(owners_ok=False)):
            with self.subTest(changes=changes):
                g, req = self.anchoring()
                for key, value in changes.items():
                    setattr(g, key, value)
                before = g.hold_p.copy()
                self.assertFalse(g.anchor_hold(req).success)
                np.testing.assert_array_equal(g.hold_p, before)
                self.assertFalse(g.hold_anchored)

    def test_anchor_hold_rejects_out_of_bounds_or_non_finite(self):
        for key, value in (('x_odom', 4.01), ('x_odom', math.nan), ('y_odom', math.inf),
                           ('yaw_odom', -math.inf), ('max_offset_m', math.nan), ('max_offset_m', 0.)):
            with self.subTest(key=key, value=value):
                g, req = self.anchoring()
                before = g.hold_p.copy()
                setattr(req, key, value)
                self.assertFalse(g.anchor_hold(req).success)
                np.testing.assert_array_equal(g.hold_p, before)

    def test_anchor_hold_flag_resets_on_prepare_or_motion(self):
        for reset in ('prepare', 'command', 'fault', 'takeover', 'state_timeout', 'brake'):
            with self.subTest(reset=reset):
                g, req = self.anchoring()
                self.assertTrue(g.anchor_hold(req).success)
                if reset == 'prepare':
                    self.assertTrue(g.prepare(None).success)
                elif reset == 'command':
                    cmd = NavigationCommand(generation=3)
                    cmd.header.seq, cmd.header.stamp, cmd.header.frame_id = 3, rospy.Time.now(), 'drone_odom'
                    g.on_goal(cmd)
                    g.on_cmd(cmd)
                    self.assertTrue(g.running)
                elif reset == 'fault':
                    g.fail('test fault')
                elif reset == 'takeover':
                    g.on_state(State(connected=True, armed=True, mode='POSCTL'))
                elif reset == 'state_timeout':
                    g.state_at = self.now - 2.1
                    g.tick()
                else:
                    g.capture_brake()
                self.assertFalse(g.hold_anchored)
                self.assertEqual(g.hold_anchor_offset_m, 0.)

    def test_pause_freezes_measured_pose_and_never_resumes_old_descent(self):
        g, req = self.descending()
        self.assertTrue(g.pause_landing(req).success)
        self.assertFalse(g.pause_landing(req).success)
        self.assertFalse(g.land_start(None).success)
        for _ in range(5):
            self.now += .1
            self.refresh(g, p=(1.084, 2., .43))
            g.tick()
            self.assertEqual(g.land_state, 'PAUSED')
            self.assertTrue(g.ready)
            self.assertIsNone(g.land)
            np.testing.assert_allclose(xyz(self.sent(g).position), [1.082, 2., .45])
            np.testing.assert_allclose(xyz(self.sent(g).velocity), 0.)
            self.assertAlmostEqual(g.ground_z, .05)
        self.assertFalse(self.workers)
        self.assertTrue(g.prepare(None).success)
        self.now += 1.1
        self.refresh(g)
        g.tick()
        self.assertTrue(g.land_start(None).success)
        req.status_stamp = self.now
        self.assertFalse(g.pause_landing(req).success)
        self.assertEqual(g.land_state, 'DESCENDING')

    def test_pause_rejects_stale_session_near_ground_and_faults(self):
        for case in ('run', 'stamp', 'ground', 'low', 'press', 'touched', 'stale', 'abort', 'takeover',
                     'disarm', 'limit', 'permit', 'fault', 'input', 'owners'):
            with self.subTest(case=case):
                g, req = self.descending()
                if case == 'run': req.run_seq += 1
                if case == 'stamp': req.status_stamp -= .4
                if case == 'ground': self.refresh(g, airborne=False)
                if case == 'low': self.refresh(g, p=(1., 2., .24))
                if case == 'press': g.land_state = 'PRESSING'
                if case == 'touched': g.land_state = 'TOUCHED'
                if case == 'stale': g.ext_at -= 2.
                if case == 'abort': g.vertical_permit(Bool(False))
                if case == 'takeover': g.on_state(State(connected=True, armed=True, mode='POSCTL'))
                if case == 'disarm': g.land_disarm_pending = True
                if case == 'limit': g.land_limit_reached = True
                if case == 'permit': g.vertical_guard_at -= .6
                if case == 'fault': g.fail('test fault')
                if case == 'input': g.input_ok = False
                if case == 'owners': g.owners_ok = False
                before = (g.land_state, g.fault, g.vertical_aborted)
                self.assertFalse(g.pause_landing(req).success)
                self.assertEqual((g.land_state, g.fault, g.vertical_aborted), before)

    def test_ground_posctl_once_per_flight_requires_fresh_disarmed_ground_and_echo(self):
        g = self.gateway()
        g.posctl_service = Mock(return_value=Mock(mode_sent=True))

        def state(armed, mode='OFFBOARD', connected=True):
            msg = State(connected=connected, armed=armed, mode=mode)
            msg.header.stamp = rospy.Time.now()
            g.on_state(msg)

        state(False)
        g.restore_ground_mode()
        g.posctl_service.assert_not_called()
        for flight in (1, 2):
            g.prepared = True
            self.refresh(g, airborne=True, state=False)
            state(True)
            g.restore_ground_mode()
            state(False)
            g.restore_ground_mode()
            self.refresh(g, airborne=False, state=False)
            g.ext.header.stamp = rospy.Time.from_sec(self.now - 2.)
            g.restore_ground_mode()
            self.assertEqual(g.posctl_service.call_count, flight - 1)
            self.refresh(g, airborne=False, state=False)
            g.restore_ground_mode()
            g.restore_ground_mode()
            self.assertEqual(g.postflight_mode, 'requested')
            self.assertEqual(g.posctl_service.call_count, flight)
            g.posctl_service.assert_called_with(base_mode=0, custom_mode='POSCTL')
            state(False, 'POSCTL')
            self.assertEqual(g.postflight_mode, 'confirmed')
        # A pilot selection between touchdown and the request takes precedence.
        g.prepared = True
        self.refresh(g, airborne=True, state=False)
        state(True)
        self.refresh(g, airborne=False, state=False)
        state(False)
        state(False, 'ALTCTL')
        g.restore_ground_mode()
        self.assertEqual(g.posctl_service.call_count, 2)

    def test_ground_posctl_refusal_or_missing_echo_is_visible_without_repeat(self):
        for sent in (False, True):
            g = self.gateway()
            g.posctl_service = Mock(return_value=Mock(mode_sent=sent))
            g.prepared = True
            self.refresh(g, airborne=True, state=False)
            for armed in (True, False):
                m = State(connected=True, armed=armed, mode='OFFBOARD')
                m.header.stamp = rospy.Time.now()
                g.on_state(m)
            self.refresh(g, airborne=False, state=False)
            g.restore_ground_mode()
            self.now += 4.1
            g.tick()
            g.restore_ground_mode()
            self.assertEqual(g.postflight_mode, 'unconfirmed')
            g.posctl_service.assert_called_once()

    def test_land_start_requires_ready_and_a_ground_reference(self):
        g = self.gateway()  # never prepared a takeoff, so the ground reference is unknown
        self.assertTrue(g.prepare(None).success)
        g.on_state(State(connected=True, armed=True, mode='OFFBOARD'))
        self.now += 1.; self.refresh(g); g.tick()
        self.assertTrue(g.ready, g.fault)
        self.assertIn('ground reference', g.land_start(None).message)
        self.assertEqual(g.land_state, '')
        g = self.airborne()
        g.on_state(State(connected=True, armed=True, mode='POSCTL')); g.tick()
        self.assertFalse(g.land_start(None).success)  # not READY outside OFFBOARD
        g = self.airborne()
        g.hold_p[2] = g.ground_z - LAND_PRESS + .04
        self.assertFalse(g.land_start(None).success)  # already at the ground reference

    def test_prepare_invalidates_cached_ready_before_next_land_request(self):
        g=self.airborne();self.assertTrue(g.ready)
        self.assertTrue(g.prepare(None).success)
        self.assertFalse(g.ready)
        self.assertFalse(g.land_start(None).success)
        self.now+=1.1;self.refresh(g);g.tick()
        self.assertTrue(g.ready,g.fault)
        self.assertTrue(g.land_start(None).success)

    def test_descent_continues_past_old_endpoint_until_real_touchdown(self):
        g = self.airborne()
        reply = g.land_start(None)
        self.assertTrue(reply.success, reply.message)
        self.assertEqual(g.land_state, 'DESCENDING')
        self.assertFalse(g.land_start(None).success)  # no second descent
        z1, t0, seen = g.ground_z - LAND_PRESS, self.now, []
        floor, contact_at = g.ground_z-.02, None
        while g.land_state == 'DESCENDING':
            self.now += .02
            # Return surface is 2 cm lower; actual tracking lags the target by 2 cm.
            # The old ground-2cm endpoint would stop 2 cm above this surface.
            actual=min(1.05,max(floor,g.hold_p[2]+.02))
            if actual <= floor+1e-8:contact_at=contact_at or self.now
            confirmed=contact_at is not None and self.now-contact_at >= .6
            self.refresh(g, p=(1., 2., actual), airborne=not confirmed)
            g.tick()
            seen.append((self.now - t0, self.sent(g)))
            self.assertLess(self.now - t0, 20., 'descent never finished')
        for t, m in seen[:-1]:
            s, ds = descend_profile(t, g.land_v, g.takeoff_a)
            self.assertAlmostEqual(m.position.z, max(z1,1.05-s), places=6)
            self.assertAlmostEqual(m.velocity.z, -ds, places=6)
            self.assertEqual((m.position.x, m.position.y), (1., 2.))
            expected=PositionTarget.IGNORE_AFX | PositionTarget.IGNORE_AFY | PositionTarget.IGNORE_AFZ | PositionTarget.IGNORE_YAW_RATE
            if m.position.z<=z1+1e-9:expected|=PositionTarget.IGNORE_PZ
            self.assertEqual(m.type_mask,expected)
        self.assertEqual(g.land_state, 'TOUCHED'); self.assertIsNone(g.land)
        last = self.sent(g)
        self.assertTrue(g.on_ground())
        self.assertGreaterEqual(last.position.z,z1)
        self.assertLess(last.position.z,g.ground_z-.02)
        np.testing.assert_allclose(xyz(last.velocity), 0.)
        frozen=xyz(last.position).copy()
        self.now+=.02;self.refresh(g,p=(1.,2.,floor),airborne=False);g.tick()
        np.testing.assert_allclose(xyz(self.sent(g).position),frozen)
        self.assertFalse(g.land_start(None).success)
        # 1 m at 0.1 m/s, not PX4's AUTO.LAND speed.
        self.assertGreater(seen[-1][0], 9.)
        self.assertLess(seen[-1][0], 13.)

    def advance(self,g,seconds,p=(1.,2.,.07),airborne=True,velocity=(0.,0.,0.)):
        until=self.now+seconds
        while self.now<until-1e-8:
            self.now=min(until,self.now+.02);self.refresh(g,p=p,airborne=airborne,velocity=velocity)
            g.tick()

    def run_workers(self):
        while self.workers:
            target,args=self.workers.pop(0);target(*args)

    def test_low_slow_stall_uses_bounded_velocity_press_without_false_touchdown(self):
        g=self.airborne();self.assertTrue(g.land_start(None).success)
        self.advance(g,LAND_CANDIDATE_HOLD+.1)
        self.assertEqual(g.land_state,'PRESSING')
        m=self.sent(g)
        self.assertTrue(m.type_mask & PositionTarget.IGNORE_PZ)
        self.assertFalse(m.type_mask & (PositionTarget.IGNORE_PX|PositionTarget.IGNORE_PY|PositionTarget.IGNORE_VZ))
        self.assertAlmostEqual(m.velocity.z,-.35)
        self.assertEqual((m.position.x,m.position.y,m.yaw),(1.,2.,.3))
        self.assertEqual(g.land_disarm_count,0)
        self.advance(g,LAND_PRESS_TIMEOUT+.1)
        self.assertEqual(g.land_state,'STOPPED')
        self.assertIn('landing not detected',g.fault)
        self.assertAlmostEqual(self.sent(g).position.z,.07)
        np.testing.assert_allclose(xyz(self.sent(g).velocity),0.)
        self.assertFalse(self.sent(g).type_mask & PositionTarget.IGNORE_PZ)
        self.assertFalse(g.land_start(None).success)

    def test_vertical_preset_fast_press_stops_on_measured_descent(self):
        g = self.airborne(z=.55, config=dict(CONFIG, vertical_test_guard=True, takeoff_height=.50))
        self.assertTrue(g.land_start(None).success)
        self.advance(g, 2.9)
        self.assertEqual(g.land_state, 'DESCENDING')
        self.assertAlmostEqual(self.sent(g).velocity.z, -.10)
        self.advance(g, .2)
        self.assertEqual(g.land_state, 'PRESSING')
        self.assertTrue(self.sent(g).type_mask & PositionTarget.IGNORE_PZ)
        self.assertAlmostEqual(self.sent(g).velocity.z, -.65)
        self.advance(g, .02, velocity=(0., 0., -.40))
        self.assertEqual(g.land_state, 'PRESSING')
        self.advance(g, .02, velocity=(0., 0., -.50))
        self.assertEqual(g.land_state, 'STOPPED')
        self.assertIn('lost low/slow condition', g.fault)
        self.assertAlmostEqual(self.sent(g).velocity.z, 0.)
        self.assertEqual(g.land_disarm_count, 0)

    def test_position_endpoint_keeps_velocity_and_cannot_claim_contact_high_up(self):
        g=self.airborne();self.assertTrue(g.land_start(None).success)
        while not g.land_limit_reached:
            self.advance(g,.02,p=(1.,2.,1.))
            self.assertGreaterEqual(self.sent(g).position.z,g.land_limit_z)
        self.assertEqual(g.land_state,'DESCENDING')
        self.assertAlmostEqual(self.sent(g).velocity.z,-g.land_v)
        self.assertTrue(self.sent(g).type_mask & PositionTarget.IGNORE_PZ)
        self.advance(g,LAND_CONFIRM_GRACE+.1,p=(1.,2.,1.))
        self.assertEqual(g.land_state,'STOPPED')
        self.assertIn('before near-ground',g.fault)
        self.assertEqual(g.land_disarm_count,0)

    def test_selected_descent_speed_continues_through_final_15cm_until_press(self):
        for speed in (.15, .20):
            with self.subTest(speed=speed):
                g = self.airborne(z=.55, config=dict(CONFIG, vertical_test_guard=True, vertical_test_land_vel=speed))
                self.assertTrue(g.land_start(None).success)
                near_ground = False
                for _ in range(400):
                    # Follow the preceding target until the feet reach the original surface.
                    z = max(g.ground_z, g.hold_p[2])
                    vz = g.hold_v[2] if z > g.ground_z else 0.
                    self.advance(g, .02, p=(1., 2., z), velocity=(0., 0., vz))
                    if g.land_state != 'DESCENDING':
                        break
                    if g.ground_z < z <= g.ground_z + .15:
                        near_ground = True
                        self.assertAlmostEqual(self.sent(g).velocity.z, -speed)
                self.assertTrue(near_ground)
                self.assertEqual(g.land_state, 'PRESSING')
                self.assertEqual(g.land_press_source, 'near_ground_slowdown')
                self.assertAlmostEqual(self.sent(g).velocity.z, -.65)
                self.assertEqual(g.land_disarm_count, 0)
                self.advance(g, .02)
                self.assertEqual(json.loads(g.stat.publish.call_args[0][0].data)['land_press_source'],
                                 'near_ground_slowdown')

    def test_fast_path_yields_to_ground_or_takeover_and_resets_on_next_descent(self):
        for interrupt in ('ground', 'takeover'):
            with self.subTest(interrupt=interrupt):
                g = self.airborne(z=.55, config=dict(CONFIG, vertical_test_guard=True, vertical_test_land_vel=.20))
                self.assertTrue(g.land_start(None).success)
                self.advance(g, 3., p=(1., 2., .23), velocity=(0., 0., -.20))
                self.advance(g, .50)
                self.assertEqual(g.land_state, 'DESCENDING')
                if interrupt == 'ground':
                    self.advance(g, .02, airborne=False)
                    self.assertEqual(g.land_state, 'TOUCHED')
                else:
                    g.on_state(State(connected=True, armed=True, mode='POSCTL'))
                    self.assertEqual(g.land_state, 'STOPPED')
                    self.assertEqual(g.land_disarm_count, 0)
                    g.on_state(State(connected=True, armed=True, mode='OFFBOARD'))
                self.assertIsNone(g.land_press_source)
                self.refresh(g, p=(1., 2., .55))
                self.assertTrue(g.prepare(None).success)
                self.advance(g, 1.1, p=(1., 2., .55))
                self.assertTrue(g.land_start(None).success)
                self.assertFalse(g.fast_press.saw_descent)
                self.advance(g, 3., p=(1., 2., .23))
                self.advance(g, .7)
                self.assertEqual(g.land_state, 'DESCENDING')
                self.assertIsNone(g.land_press_source)

    def test_vertical_candidate_allows_margin_at_max_descent_setpoint(self):
        g = self.airborne(z=.55, config=dict(CONFIG, vertical_test_guard=True, vertical_test_land_vel=.20))
        self.assertTrue(g.land_start(None).success)
        self.advance(g, 1.5, velocity=(0., 0., -.21))
        started = g.land_candidate_at
        self.assertIsNotNone(started)
        self.advance(g, 1.4, velocity=(0., 0., -.25))
        self.assertEqual(g.land_candidate_at, started)
        self.assertEqual(g.land_state, 'DESCENDING')
        self.assertAlmostEqual(self.sent(g).velocity.z, -.20)
        self.advance(g, .2, velocity=(0., 0., -.25))
        self.assertEqual(g.land_state, 'PRESSING')
        self.assertEqual(g.land_press_source, 'low_slow_hold')
        self.assertAlmostEqual(self.sent(g).velocity.z, -.65)

    def test_other_presets_keep_candidate_speed_limit(self):
        g = self.airborne()
        self.assertTrue(g.land_start(None).success)
        self.assertIsNone(g.fast_press)
        self.advance(g, .5, velocity=(0., 0., -.20))
        self.assertIsNotNone(g.land_candidate_at)
        self.advance(g, .02, velocity=(0., 0., -.201))
        self.assertIsNone(g.land_candidate_at)

    def test_vertical_over_candidate_speed_resets_timer_and_times_out_at_target_limit(self):
        g = self.airborne(z=.55, config=dict(CONFIG, vertical_test_guard=True, vertical_test_land_vel=.20))
        self.assertTrue(g.land_start(None).success)
        self.advance(g, 1.)
        self.assertIsNotNone(g.land_candidate_at)
        self.advance(g, .02, velocity=(0., 0., -.251))
        self.assertIsNone(g.land_candidate_at)
        self.advance(g, 2.1)
        self.assertEqual(g.land_state, 'DESCENDING')
        self.advance(g, 2.4, velocity=(0., 0., -.251))
        self.assertTrue(g.land_limit_reached)
        self.assertEqual(g.land_state, 'STOPPED')
        self.assertIn('before near-ground confirmation', g.fault)
        self.assertEqual(g.land_disarm_count, 0)

    def test_candidate_timer_resets_and_never_requests_disarm_in_air(self):
        g=self.airborne();self.assertTrue(g.land_start(None).success)
        self.advance(g,2.)
        self.advance(g,.1,p=(1.,2.,.4))
        self.advance(g,2.)
        self.assertEqual(g.land_state,'DESCENDING')
        self.assertEqual(g.land_disarm_count,0)
        self.advance(g,1.1)
        self.assertEqual(g.land_state,'PRESSING')
        self.assertEqual(g.land_disarm_count,0)

    def test_velocity_press_stops_at_measured_ground_minus_ten_centimetres(self):
        g=self.airborne();self.assertTrue(g.land_start(None).success)
        self.advance(g,3.1)
        self.advance(g,.02,p=(1.,2.,g.land_limit_z))
        self.assertEqual(g.land_state,'STOPPED')
        self.assertIn('measured 0.10 m',g.fault)
        self.assertEqual(g.error_code, '0803')
        row, = g.error_event['metrics']
        self.assertTrue(row['minimum'] and row['at_limit'])
        self.assertEqual(row['limit'], g.land_limit_z)
        self.assertEqual(self.sent(g).velocity.z,0.)
        self.assertEqual(g.land_disarm_count,0)

    def test_pressing_discriminates_height_vertical_and_horizontal_speed(self):
        for expected, z, velocity in [('0806', .19, (0., 0., 0.)),
                                      ('0807', .04, (0., 0., -.45)),
                                      ('0808', .04, (.30, 0., 0.))]:
            with self.subTest(code=expected):
                g = self.airborne()
                self.assertTrue(g.land_start(None).success)
                self.advance(g, 3.1)
                self.assertEqual(g.land_state, 'PRESSING')
                self.advance(g, .02, p=(1., 2., g.ground_z + z), velocity=velocity)
                self.assertEqual(g.error_code, expected)
                self.assertEqual(g.land_state, 'STOPPED')
                self.assertEqual(g.land_disarm_count, 0)

    def test_pressing_aborts_on_motion_or_mode_takeover_and_never_disarms(self):
        for fault in ('motion','mode'):
            g=self.airborne();self.assertTrue(g.land_start(None).success)
            self.advance(g,3.1)
            if fault=='motion':
                self.advance(g,.02,velocity=(0.,0.,.5))
                self.assertAlmostEqual(g.error_event['metrics'][1]['excess'], .1)
            else:g.on_state(State(connected=True,armed=True,mode='POSCTL'))
            self.assertEqual(g.land_state,'STOPPED')
            self.assertEqual(g.land_disarm_count,0)

    def test_ordinary_disarm_is_ground_gated_rate_limited_and_awaits_actual_state(self):
        g=self.airborne();self.assertTrue(g.land_start(None).success)
        self.advance(g,3.1)
        self.advance(g,.02,airborne=False)
        self.assertEqual(g.land_state,'TOUCHED')
        self.assertEqual(g.land_disarm_count,1)
        self.assertEqual(self.sent(g).velocity.z,0.)
        self.run_workers();g.disarm_service.assert_called_once_with(value=False)
        self.advance(g,.5,airborne=False)
        self.assertEqual(g.land_disarm_count,1)
        self.advance(g,.6,airborne=False);self.run_workers()
        self.assertEqual(g.land_disarm_count,2)
        self.assertTrue(g.state.armed) # service acknowledgement is not a state transition
        g.on_state(State(connected=True,armed=False,mode='OFFBOARD'))
        self.assertEqual(g.land_state,'DONE')
        self.assertFalse(g.prepared)
        self.assertFalse(g.fault)

    def test_px4_auto_disarm_before_next_tick_requires_fresh_ground(self):
        for stale in (False,True):
            g=self.airborne();self.assertTrue(g.land_start(None).success)
            self.refresh(g,airborne=False)
            if stale:g.ext_at=self.now-1.1
            g.on_state(State(connected=True,armed=False,mode="OFFBOARD"))
            self.assertEqual(g.land_state,"STOPPED" if stale else "DONE")
            self.assertFalse(g.prepared)
            self.assertEqual(g.land_disarm_count,0)
            self.assertEqual(bool(g.fault),stale)

    def test_ground_without_disarm_times_out_with_distinct_reason(self):
        g=self.airborne();self.assertTrue(g.land_start(None).success)
        self.advance(g,.02,airborne=False);self.run_workers()
        self.advance(g,LAND_DISARM_TIMEOUT+.1,airborne=False)
        self.assertEqual(g.land_state,'TOUCHED')
        self.assertFalse(g.fault)
        self.assertTrue(g.state.armed)
        count=g.disarm_service.call_count
        self.run_workers()
        self.assertEqual(g.disarm_service.call_count,count) # queued work cancelled on stop

    def test_pending_disarm_does_not_block_ticks_and_takeover_cancels_worker(self):
        g=self.airborne();self.assertTrue(g.land_start(None).success)
        self.advance(g,.02,airborne=False)
        n=g.output.publish.call_count
        self.advance(g,1.1,airborne=False)
        self.assertGreater(g.output.publish.call_count,n+40)
        self.assertEqual(g.land_disarm_count,1) # no overlapping RPC while the first is pending
        g.on_state(State(connected=True,armed=True,mode='POSCTL'))
        self.run_workers();g.disarm_service.assert_not_called()

    def test_delayed_touchdown_during_limit_grace_is_accepted(self):
        g=self.airborne();self.assertTrue(g.land_start(None).success)
        while not g.land_limit_reached:
            self.now+=.02;self.refresh(g,p=(1.,2.,.05),airborne=True);g.land_candidate_at=None;g.tick()
        self.advance(g, .98, p=(1.,2.,.05))
        self.now+=.02;self.refresh(g,p=(1.,2.,.05),airborne=False);g.tick()
        self.assertEqual(g.land_state,'TOUCHED')
        self.assertEqual(g.fault,'')
        self.assertEqual(self.sent(g).velocity.z,0.)

    def test_stale_landed_feedback_never_marks_touched(self):
        g=self.airborne();self.assertTrue(g.land_start(None).success)
        self.now+=.02;self.refresh(g,airborne=False)
        old,at=g.ext,g.ext_at
        for _ in range(55):
            self.now+=.02;self.refresh(g,airborne=True)
            if self.now-at >= 1.:
                g.ext,g.ext_at=old,at
            g.tick()
        self.assertTrue(g.motion_blocked)
        self.assertIsNone(g.error_event)
        self.assertEqual(g.land_state,'DESCENDING')
        self.assertFalse(g.land_velocity_only)
        self.assertEqual(g.land_disarm_count, 0)

    def test_offboard_exit_stops_the_descent_without_resuming(self):
        g = self.airborne()
        self.assertTrue(g.land_start(None).success)
        for _ in range(100):  # 2 s of descent
            self.now += .02; self.refresh(g, p=(1., 2., max(g.hold_p[2], 0.))); g.tick()
        z = self.sent(g).position.z
        g.on_state(State(connected=True, armed=True, mode='POSCTL'))
        self.assertIsNone(g.land); self.assertEqual(g.land_state, 'STOPPED')
        g.on_state(State(connected=True, armed=True, mode='OFFBOARD'))
        self.now += 1.; self.refresh(g, p=(1., 2., z)); g.tick()
        self.assertLess(abs(self.sent(g).position.z - z), .02)  # holds the last descent point
        self.assertIsNone(g.land)

    def test_navigation_command_is_ignored_during_the_descent(self):
        g = self.airborne()
        self.assertTrue(g.land_start(None).success)
        c = NavigationCommand(); c.header.stamp = rospy.Time.now(); c.header.frame_id = 'drone_odom'
        put(c.position, (2., 2., 1.)); put(c.velocity, (0., 0., 0.)); put(c.acceleration, (0., 0., 0.))
        c.generation = 0; g.goal_stamp = rospy.Time.from_sec(self.now); g.expected_gen = 0
        g.on_cmd(c)
        self.assertFalse(g.running)
        self.now+=.02;self.refresh(g,p=(1.,2.,.05),airborne=False);g.tick()
        self.assertEqual(g.land_state,'TOUCHED')
        c.header.stamp=rospy.Time.now();g.on_cmd(c)
        self.assertFalse(g.running) # landing retains ownership while waiting for auto-disarm

    def test_const_pos_in_the_last_centimetres_keeps_the_descent_ready(self):
        g = self.airborne()
        self.assertTrue(g.land_start(None).success)
        self.now += .02; self.refresh(g, p=(1., 2., .95), at_rest=True); g.tick()
        self.assertEqual(g.fault, 'PX4 local estimate unavailable')  # still a metre up: a real fault
        g = self.airborne()
        self.assertTrue(g.land_start(None).success)
        self.now += .02; self.refresh(g, p=(1., 2., .08), at_rest=True); g.tick()
        self.assertEqual(g.fault, '')
        self.assertEqual(g.land_state, 'DESCENDING')
        self.assertTrue(g.ready)

    def test_land_vel_param_is_validated(self):
        for bad in (0., -.1, .6):
            with self.assertRaises(ValueError):
                self.gateway(params={'~land_vel': bad})
        g = self.gateway(params={'~land_vel': .2})
        self.assertAlmostEqual(g.land_v, .2)
        for bad in (.09, .21, float('nan'), True):
            with self.subTest(bad=bad), self.assertRaises(ValueError):
                self.gateway(config=dict(CONFIG, vertical_test_guard=True, vertical_test_land_vel=bad))
        g = self.gateway(config=dict(CONFIG, vertical_test_land_vel=.2), params={'~land_vel': .12})
        self.assertEqual(g.land_v, .12)


if __name__ == '__main__':
    unittest.main()
