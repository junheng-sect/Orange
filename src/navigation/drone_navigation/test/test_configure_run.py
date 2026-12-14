"""Unit tests for Gateway planner decoupling and ground /drone_nav/configure_run."""
import json
import math
import time
import unittest
from contextlib import ExitStack
from unittest.mock import patch

import numpy as np
import rospy
from geometry_msgs.msg import PoseStamped
from mavros_msgs.msg import EstimatorStatus, ExtendedState, State
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool

from drone_navigation.gateway import Gateway, STOPPED
from drone_navigation.msg import NavigationCommand
from drone_navigation.srv import AnchorHoldRequest, ConfigureRunRequest, SetRoofFollowRequest


def _sample_config():
    return dict(
        deployment_verified=True,
        map_id='/tmp/test_map',
        lever_body=[0.0, 0.0, 0.0],
        sensor_offset_imu=[0.0, 0.0, 0.0],
        body_half_extent=[0.20, 0.20, 0.12],
        clearance=0.10,
        bounds_min=[-5.0, -5.0, -0.2],
        bounds_max=[5.0, 5.0, 3.0],
        max_vel=0.5,
        max_acc=0.5,
        max_vel_z=0.3,
        max_acc_z=0.3,
        takeoff_height=0.70,
        vertical_test_guard=True,
        vertical_test_land_vel=0.10,
        allow_short_goals=True,
        odom_timeout=0.5,
    )


class _DummyPub:
    def __init__(self, *args, **kwargs):
        self.messages = []

    def publish(self, msg):
        self.messages.append(msg)


def _make_gateway(params):
    pubs = {}

    def _pub(topic, *args, **kwargs):
        p = _DummyPub()
        pubs[topic] = p
        return p

    def _get_param(key, default=None):
        if key in params:
            return params[key]
        if default is not None:
            return default
        raise KeyError(key)

    with ExitStack() as stack:
        stack.enter_context(patch.object(rospy, 'Publisher', side_effect=_pub))
        for name in ('Subscriber', 'Service', 'ServiceProxy'):
            stack.enter_context(patch.object(rospy, name))
        stack.enter_context(patch.object(rospy, 'get_param', side_effect=_get_param))
        stack.enter_context(patch.object(rospy, 'set_param'))
        stack.enter_context(patch.object(rospy, 'Time'))
        stack.enter_context(patch('drone_navigation.gateway.loop'))
        rospy.Time.now.return_value = rospy.Time.from_sec(100.0)
        rospy.Time.from_sec = lambda s: type('T', (), {'to_sec': lambda self: s, '__gt__': lambda self, o: s > o.to_sec(), '__ge__': lambda self, o: s >= o.to_sec(), 'to_nsec': lambda self: int(s * 1e9)})()
        gw = Gateway()
    return gw, pubs


def _set_ground_state(gw, *, connected=True, armed=False, mode='POSCTL', landed=ExtendedState.LANDED_STATE_ON_GROUND):
    st = State(connected=connected, armed=armed, mode=mode)
    ext = ExtendedState(landed_state=landed)
    gw.state = st
    gw.state_at = time.monotonic()
    gw.was_offboard = (connected and armed and mode == 'OFFBOARD')
    gw.ext = ext
    gw.ext_at = time.monotonic()


class ConfigureRunAndDecouplingTests(unittest.TestCase):
    def test_roof_follow_owns_gateway_until_finish_or_cancel(self):
        from drone_navigation.msg import NavigationCommand

        gw, _ = _make_gateway({'/drone_nav/config': _sample_config(), '~require_planner': False})
        request = SetRoofFollowRequest(run_seq=1, start=True)
        gw.run_seq = 1
        self.assertFalse(gw.set_roof_follow(request).success)
        gw.ready = gw.prepared = True
        gw.takeoff_state = 'DONE'
        gw.alignment.r, gw.alignment.t = np.eye(3), np.zeros(3)
        request.profile = 'invalid'
        self.assertFalse(gw.set_roof_follow(request).success)
        request.profile = 'legacy-pv'
        self.assertTrue(gw.set_roof_follow(request).success)
        request.profile = 'legacy-pva'
        self.assertFalse(gw.set_roof_follow(request).success)
        self.assertEqual(gw.follow_profile, 'legacy-pv')
        self.assertFalse(gw.land_start(None).success)
        goal = PoseStamped()
        goal.header.stamp = rospy.Time.from_sec(10.)
        gw.on_goal(goal)
        self.assertIsNone(gw.goal_stamp)
        cmd = NavigationCommand(generation=2)
        cmd.header.frame_id = 'drone_odom'
        cmd.header.stamp = rospy.Time.from_sec(10.)
        cmd.position.z = .70
        with patch.object(rospy.Time, 'now', return_value=cmd.header.stamp):
            gw.on_follow_cmd(cmd)
            self.assertIsNone(gw.cmd)
            cmd.generation = 1
            gw.on_follow_cmd(cmd)
            self.assertTrue(gw.running)
            self.assertTrue(gw.set_roof_follow(SetRoofFollowRequest(run_seq=1, start=False)).success)
        self.assertFalse(gw.running)
        self.assertAlmostEqual(gw.hold_p[2], .70)
        self.assertFalse(gw.set_roof_follow(request).success)
        gw.run_seq = request.run_seq = 2
        self.assertTrue(gw.set_roof_follow(request).success)
        with patch.object(rospy.Time, 'now', return_value=cmd.header.stamp):
            gw.on_cancel(None)
        self.assertFalse(gw.roof_follow)
        self.assertTrue(gw.fault)

    def test_real_gateway_starts_without_ego_when_require_planner_false(self):
        cfg = _sample_config()
        params = {
            '/drone_nav/config': cfg,
            '~enable_output': True,
            '~require_planner': False,
        }
        gw, _ = _make_gateway(params)
        self.assertTrue(gw.real)
        self.assertFalse(gw.require_planner)

        # Default require_planner=True still fails without EGO inflation params.
        params_strict = {
            '/drone_nav/config': dict(cfg),
            '~enable_output': True,
            '~require_planner': True,
        }
        with self.assertRaises(ValueError):
            _make_gateway(params_strict)

    def test_on_goal_rejects_missing_or_small_inflation_without_stopping_hold(self):
        cfg = _sample_config()
        params = {
            '/drone_nav/config': cfg,
            '~enable_output': True,
            '~require_planner': False,
        }
        gw, pubs = _make_gateway(params)
        gw.prepared = True
        gw.fault = ''
        goal = PoseStamped()
        goal.header.seq = 7
        goal.header.stamp = rospy.Time.from_sec(101.0)

        # Missing EGO params -> goal rejected, cancel sent, gateway remains prepared with no fault.
        with patch.object(rospy, 'get_param', side_effect=KeyError('missing')):
            gw.on_goal(goal)
        self.assertIsNone(gw.goal_stamp)
        self.assertEqual(gw.fault, '')
        self.assertTrue(gw.prepared)
        self.assertIn('planner inflation', gw.planner_inflation_error)
        self.assertEqual(len(pubs['/drone_nav/cancel'].messages), 1)

        # Sufficient inflation -> goal accepted.
        valid_params = {
            '/drone_0_ego_planner_node/grid_map/nav_radius': 0.35,
            '/drone_0_ego_planner_node/grid_map/nav_half_height': 0.25,
        }
        with patch.object(rospy, 'get_param', side_effect=lambda k: valid_params[k]):
            gw.on_goal(goal)
        self.assertEqual(gw.expected_gen, 7)
        self.assertEqual(gw.planner_inflation_error, '')

    def test_cancel_during_inflation_check_rejects_path_and_command(self):
        from drone_navigation.ros_common import PATH_GENERATION, path_of
        from drone_navigation.msg import NavigationCommand
        gw, _ = _make_gateway({'/drone_nav/config': _sample_config(), '~enable_output': True,
                               '~require_planner': False})
        gw.prepared = True
        with patch.object(rospy.Time, 'now', return_value=rospy.Time(100)):
            path = path_of([[0., 0., 1.], [.3, 0., 1.]])
            path.header.seq = 7
            with patch.object(gw, 'check_planner_inflation', side_effect=lambda: gw.on_cancel(None)) as check:
                gw.on_path(path)
                check.assert_called_once()
            cmd = NavigationCommand()
            cmd.header = path.header
            cmd.generation = PATH_GENERATION + 7
            gw.on_cmd(cmd)
        self.assertIsNone(gw.expected_gen)
        self.assertFalse(gw.running)

    def test_fixed_gateway_disallows_planning_even_with_valid_old_params(self):
        from drone_navigation.msg import NavigationCommand
        gw, _ = _make_gateway({'/drone_nav/config': _sample_config(), '~enable_output': True,
                               '~require_planner': False, '~allow_planner_motion': False})
        gw.prepared = True
        with patch.object(rospy, 'get_param', return_value=.5) as stale, \
                patch.object(rospy.Time, 'now', return_value=rospy.Time(100)):
            goal = PoseStamped()
            goal.header.frame_id = 'drone_odom'
            goal.header.stamp = rospy.Time(100)
            gw.on_goal(goal)
            self.assertIsNone(gw.goal_stamp)
            cmd = NavigationCommand()
            cmd.header = goal.header
            gw.on_cmd(cmd)
            self.assertFalse(gw.running)
            stale.assert_not_called()

    def test_configure_run_guards_and_atomic_reset(self):
        cfg = _sample_config()
        params = {
            '/drone_nav/config': cfg,
            '~enable_output': True,
            '~require_planner': False,
        }
        gw, pubs = _make_gateway(params)
        gw.vertical_aborted = True
        gw.fault = 'vertical test aborted or supervisor heartbeat lost'

        req = ConfigureRunRequest(
            takeoff_height=0.85,
            vertical_test_land_vel=0.16,
            vertical_test_guard=True,
            allow_short_goals=True,
            reset_aborted=True,
            map_id='/tmp/test_map',
        )

        # Reject when armed or airborne.
        _set_ground_state(gw, armed=True, mode='POSCTL', landed=ExtendedState.LANDED_STATE_ON_GROUND)
        with patch.object(rospy, 'set_param'):
            r = gw.configure_run(req)
        self.assertFalse(r.success)
        self.assertTrue(gw.vertical_aborted)
        self.assertEqual(gw.run_seq, 0)

        _set_ground_state(gw, armed=False, mode='POSCTL', landed=ExtendedState.LANDED_STATE_IN_AIR)
        with patch.object(rospy, 'set_param'):
            r = gw.configure_run(req)
        self.assertFalse(r.success)
        self.assertTrue(gw.vertical_aborted)

        # Reject invalid land_vel atomically without changing state.
        _set_ground_state(gw, armed=False, mode='POSCTL', landed=ExtendedState.LANDED_STATE_ON_GROUND)
        bad_req = ConfigureRunRequest(
            takeoff_height=0.85,
            vertical_test_land_vel=0.35,
            vertical_test_guard=True,
            allow_short_goals=True,
            reset_aborted=True,
            map_id='/tmp/test_map',
        )
        with patch.object(rospy, 'set_param'):
            r = gw.configure_run(bad_req)
        self.assertFalse(r.success)
        self.assertTrue(gw.vertical_aborted)
        self.assertAlmostEqual(gw.takeoff_h, 0.70)

        # Succeed on ground disarmed: clears vertical_aborted, increments run_seq, updates echoed status.
        with patch.object(rospy, 'set_param'):
            r = gw.configure_run(req)
        self.assertTrue(r.success)
        self.assertEqual(r.run_seq, 1)
        self.assertFalse(r.vertical_aborted)
        self.assertAlmostEqual(r.takeoff_height, 0.85)
        self.assertAlmostEqual(r.vertical_test_land_vel, 0.16)
        self.assertFalse(gw.vertical_aborted)
        self.assertEqual(gw.fault, '')

        # Verify status topic echoes new run_seq & parameters.
        with patch.object(rospy, 'Time') as mock_time:
            mock_time.now.return_value = type('T', (), {'to_sec': lambda self: 102.0})()
            gw.tick()
        echoed = json.loads(pubs['/drone_nav/gateway_status'].messages[-1].data)
        self.assertEqual(echoed['run_seq'], 1)
        self.assertFalse(echoed['vertical_aborted'])
        self.assertAlmostEqual(echoed['vertical_test_height'], 0.85)
        self.assertAlmostEqual(echoed['vertical_test_land_vel'], 0.16)


class ScanGatewayTests(unittest.TestCase):
    """Ground configuration, climb, EGO/follow/EGO handoff using the gateway callbacks."""

    def setUp(self):
        self.now = 100.
        for mock in (patch.object(rospy.Time, 'now', side_effect=lambda: rospy.Time.from_sec(self.now)),
                     patch('time.monotonic', side_effect=lambda: self.now),
                     patch.object(rospy, 'set_param')):
            mock.start()
            self.addCleanup(mock.stop)
        self.request = ConfigureRunRequest(takeoff_height=.70, vertical_test_land_vel=.10,
                                           vertical_test_guard=True, allow_short_goals=True,
                                           reset_aborted=True, map_id='/tmp/test_map')

    def ground(self):
        g, self.pubs = _make_gateway({'/drone_nav/config': _sample_config()})
        g.last_path_cancel = rospy.Time(0)
        g.alignment.r, g.alignment.t = np.eye(3), np.zeros(3)
        _set_ground_state(g)
        return g

    def telemetry(self, g, *, airborne=True):
        stamp = rospy.Time.now()
        g.input_at = g.owners_at = g.px_at = self.now
        g.input_ok = g.owners_ok = True
        g.px = Odometry()
        g.px.header.stamp = stamp
        g.px.pose.pose.position.z = .70 if airborne else 0.
        g.px.pose.pose.orientation.w = 1.
        g.odom = g.px
        est = EstimatorStatus(attitude_status_flag=True, velocity_horiz_status_flag=True,
                              velocity_vert_status_flag=True, pos_horiz_rel_status_flag=True,
                              pos_vert_abs_status_flag=True)
        est.header.stamp = stamp
        g.on_est(est)
        ext = ExtendedState(landed_state=(ExtendedState.LANDED_STATE_IN_AIR if airborne
                                          else ExtendedState.LANDED_STATE_ON_GROUND))
        ext.header.stamp = stamp
        g.on_ext(ext)
        g.vertical_permit(Bool(True))
        g.on_state(State(connected=True, armed=True, mode='OFFBOARD' if g.prepared else 'POSCTL'))
        g.tick()

    def airborne(self, *, scan=True):
        g = self.ground()
        configure = g.configure_scan_run if scan else g.configure_run
        self.assertTrue(configure(self.request).success)
        self.telemetry(g, airborne=False)
        self.assertTrue(g.prepare_takeoff(None).success)
        self.telemetry(g, airborne=False)
        self.assertTrue(g.takeoff(None).success)
        for _ in range(20):
            self.now += .2
            self.telemetry(g)
        self.assertEqual(g.takeoff_state, 'DONE')
        self.assertTrue(g.ready)
        return g

    def planner_terminal(self, g, *, terminal=True):
        self.now += .05
        goal = PoseStamped()
        goal.header.stamp = rospy.Time.now()
        goal.header.seq = g.cancel_count + 1
        g.on_goal(goal)
        cmd = NavigationCommand(generation=goal.header.seq, terminal=terminal)
        cmd.header.frame_id = 'drone_odom'
        cmd.header.stamp = rospy.Time.now()
        cmd.position.z = .70
        g.on_cmd(cmd)
        g.tick()
        self.assertTrue(g.running)
        return goal

    def next_leg(self, g, *, cancel_first=False):
        old = self.planner_terminal(g)
        first, second = (g.on_cancel, g.on_arrived) if cancel_first else (g.on_arrived, g.on_cancel)
        first(None)
        if g.scan_run:
            self.assertFalse(g.prepare(None).success)
        second(None)
        g.tick()
        self.assertEqual(g.fault, STOPPED)
        echoed = json.loads(self.pubs['/drone_nav/gateway_status'].messages[-1].data)
        self.assertEqual(echoed['scan_arrived'], g.scan_run)
        # The arrival remains usable while the scanner waits for the QR response.
        for _ in range(15):
            self.now += 3./15
            self.telemetry(g)
        self.assertTrue(g.prepare(None).success)
        g.tick()
        self.assertTrue(g.ready)
        self.assertFalse(g.scan_arrived)
        if g.scan_run:
            g.on_goal(old)
            self.assertIsNone(g.goal_stamp)

    @staticmethod
    def follow(g, *, start=True, run=None):
        return g.set_roof_follow(SetRoofFollowRequest(run_seq=g.run_seq if run is None else run,
                                                      start=start, profile='shaped-pva')).success

    @staticmethod
    def anchor(g):
        return g.anchor_hold(AnchorHoldRequest(run_seq=g.run_seq, anchor_yaw=True, max_offset_m=.06)).success

    def transferred(self):
        g = self.airborne()
        self.assertFalse(self.follow(g))
        self.assertFalse(g.land_start(None).success)
        self.next_leg(g, cancel_first=True)
        self.next_leg(g)
        self.assertFalse(self.anchor(g))
        self.assertFalse(g.land_start(None).success)
        self.assertEqual(g.takeoff_state, 'DONE')
        self.assertFalse(self.follow(g, run=g.run_seq - 1))
        self.assertTrue(self.follow(g))
        self.assertFalse(self.follow(g))
        self.assertFalse(g.prepare(None).success)
        self.assertFalse(g.land_start(None).success)
        cmd = NavigationCommand(generation=g.run_seq)
        cmd.header.frame_id = 'drone_odom'
        cmd.header.stamp = rospy.Time.now()
        cmd.position.z = .70
        g.on_follow_cmd(cmd)
        self.assertTrue(g.running)
        self.assertTrue(self.follow(g, start=False))
        self.assertFalse(self.anchor(g))
        self.assertFalse(g.land_start(None).success)
        return g

    def anchor_and_descend(self, g):
        self.next_leg(g)
        self.assertFalse(self.follow(g))
        self.assertFalse(g.land_start(None).success)
        self.assertTrue(self.anchor(g))
        self.assertFalse(g.land_start(None).success)
        for _ in range(5):
            self.now += 1.01/5
            self.telemetry(g)
        self.assertTrue(g.land_start(None).success)

    def test_scan_handoff_after_multiple_goals_then_resume_ego(self):
        g = self.transferred()
        self.anchor_and_descend(g)
        # A paused landing may still re-align via EGO, never via another follow.
        from drone_navigation.srv import PauseLandingRequest
        pause = PauseLandingRequest(run_seq=g.run_seq, land_session=g.land_session, status_stamp=self.now)
        self.assertTrue(g.pause_landing(pause).success)
        self.assertFalse(g.land_start(None).success)
        self.anchor_and_descend(g)

    def test_scan_anchor_cannot_authorize_descent_after_new_goal_or_loss_of_rest(self):
        for case in ('pending_goal', 'running', 'wrong_run', 'stale_odom', 'moving', 'lost_permit'):
            with self.subTest(case=case):
                g = self.transferred()
                self.next_leg(g)
                self.assertTrue(self.anchor(g))
                for _ in range(5):
                    self.now += 1.01/5
                    self.telemetry(g)
                if case == 'pending_goal':
                    goal = PoseStamped()
                    goal.header.stamp = rospy.Time.now()
                    g.on_goal(goal)
                    self.assertIsNotNone(g.goal_stamp)
                elif case == 'running':
                    self.planner_terminal(g)
                elif case == 'wrong_run':
                    g.follow_used_run = g.run_seq - 1
                elif case == 'stale_odom':
                    g.odom = Odometry()
                elif case == 'moving':
                    g.odom.twist.twist.linear.x = .11
                elif case == 'lost_permit':
                    g.vertical_permit(Bool(False))
                self.assertFalse(g.land_start(None).success)
                self.assertIsNone(g.land)

    def test_ordinary_run_does_not_require_scan_anchor(self):
        g = self.airborne(scan=False)
        self.assertTrue(g.land_start(None).success)

    def test_scan_prepare_rejects_non_arrival_fault_and_stale_pair(self):
        for case in ('cancel_only', 'old_arrival', 'stale_arrival', 'nonterminal', 'duplicate_cancel',
                     'fault', 'aborted', 'not_airborne', 'takeover'):
            with self.subTest(case=case):
                g = self.airborne()
                if case == 'old_arrival':
                    self.next_leg(g)
                    g.on_arrived(None)
                self.planner_terminal(g, terminal=case != 'nonterminal')
                if case not in ('cancel_only', 'old_arrival'):
                    g.on_arrived(None)
                if case == 'stale_arrival':
                    self.now += .31
                    self.telemetry(g)
                g.on_cancel(None)
                if case == 'duplicate_cancel':
                    g.on_cancel(None)
                elif case == 'fault':
                    g.fail('trajectory fault')
                elif case == 'aborted':
                    g.vertical_permit(Bool(False))
                elif case == 'not_airborne':
                    g.ext.landed_state = ExtendedState.LANDED_STATE_ON_GROUND
                elif case == 'takeover':
                    g.on_state(State(connected=True, armed=True, mode='POSCTL'))
                self.assertFalse(g.prepare(None).success)
                self.assertFalse(self.follow(g))

    def test_cancel_or_supervisor_loss_at_handoff_revokes_follow(self):
        for case in ('cancel', 'aborted', 'stale_ext', 'stale_supervisor', 'stale_owner'):
            with self.subTest(case=case):
                g = self.airborne()
                self.next_leg(g)
                if case == 'cancel':
                    g.on_cancel(None)
                elif case == 'aborted':
                    g.vertical_permit(Bool(False))
                elif case == 'stale_ext':
                    g.ext_at -= 2.
                elif case == 'stale_supervisor':
                    g.vertical_guard_at -= 1.
                elif case == 'stale_owner':
                    g.owners_at -= 2.
                self.assertFalse(self.follow(g))

    def test_ordinary_runs_do_not_inherit_scan_prepare_privileges(self):
        g = self.airborne(scan=False)
        self.next_leg(g)
        self.assertEqual(g.takeoff_state, '')
        self.assertFalse(self.follow(g))
        self.assertFalse(g.configure_scan_run(self.request).success)
        self.assertFalse(g.scan_run)

        g = self.ground()
        self.request.allow_short_goals = False
        self.assertFalse(g.configure_scan_run(self.request).success)
        self.assertEqual(g.run_seq, 0)
        self.request.allow_short_goals = True
        self.assertTrue(g.configure_scan_run(self.request).success)
        g.scan_arrived = g.scan_follow_ready = True
        self.assertTrue(g.configure_run(self.request).success)
        self.assertFalse(g.scan_run or g.scan_arrived or g.scan_follow_ready)


if __name__ == '__main__':
    unittest.main()
