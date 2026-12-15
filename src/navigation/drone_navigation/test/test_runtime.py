#!/usr/bin/env python3
"""Exercise actual runtime callbacks with ROS transports/timers mocked; no FCU I/O."""
import copy
import json
import math
import threading
import unittest
from contextlib import ExitStack
from types import SimpleNamespace
from unittest.mock import Mock, patch
import numpy as np
import rospy
from geometry_msgs.msg import Point, PoseStamped, TransformStamped
from nav_msgs.msg import Odometry
from mavros_msgs.msg import PositionTarget, State, EstimatorStatus
from std_msgs.msg import String
from traj_utils.msg import Bspline, PathStart, PathTrajectory
from drone_navigation.core import rz
from drone_navigation.gateway import Gateway, STOPPED
from drone_navigation.msg import NavigationCommand
from drone_navigation.executor import Executor
from drone_navigation.mission import Mission
from drone_navigation.msg import ExecuteRouteGoal
from drone_navigation.ros_common import PATH_GENERATION, path_of, put, xyz


class RuntimeTests(unittest.TestCase):
    def setUp(self):
        from drone_navigation.ros_common import reset_warnings
        reset_warnings()
        self.now = 100.
        self.wall = patch('time.monotonic', side_effect=lambda: self.now)
        self.clock = patch.object(rospy.Time, 'now', side_effect=lambda: rospy.Time.from_sec(self.now))
        self.wall.start(); self.clock.start()
        self.addCleanup(self.wall.stop); self.addCleanup(self.clock.stop)

    def build(self, cls, module):
        with ExitStack() as stack:
            stack.enter_context(patch(module+'.config', return_value={'max_vel': .5, 'max_acc': .5, 'bounds_min': [-10.]*3, 'bounds_max': [10.]*3}))
            stack.enter_context(patch(module+'.loop'))
            for name in ('Publisher', 'Subscriber', 'Service', 'ServiceProxy'):
                stack.enter_context(patch.object(rospy, name, side_effect=lambda *a, **k: Mock()))
            stack.enter_context(patch.object(rospy, 'get_param', side_effect=lambda key, default=None: default))
            if cls is Gateway:
                stack.enter_context(patch(module+'.message_filters.Subscriber'))
                stack.enter_context(patch(module+'.message_filters.ApproximateTimeSynchronizer'))
            return cls()

    def odom(self, p=(0., 0., 1.), yaw=0.):
        o = Odometry(); o.header.stamp = rospy.Time.now()
        put(o.pose.pose.position, p)
        o.pose.pose.orientation.z = math.sin(yaw/2)
        o.pose.pose.orientation.w = math.cos(yaw/2)
        return o

    def gateway(self):
        g = self.build(Gateway, 'drone_navigation.gateway')
        # Exercise real-output gating but retain the mocked output transport.
        g.real = True; g.output = Mock(); g.px = self.odom(); g.px_at = self.now
        g.alignment.r = np.eye(3); g.alignment.t = np.zeros(3)
        g.input_ok = g.owners_ok = True; g.input_at = g.owners_at = self.now
        est = EstimatorStatus(); est.header.stamp = rospy.Time.now()
        for name in ('attitude_status_flag', 'velocity_horiz_status_flag',
                     'velocity_vert_status_flag', 'pos_horiz_rel_status_flag', 'pos_vert_abs_status_flag'):
            setattr(est, name, True)
        g.on_est(est)
        g.on_state(State(connected=True, armed=True, mode='POSCTL'))
        self.assertTrue(g.prepare(None).success)
        return g

    def test_vertical_command_limit_is_independent_of_speed_norm(self):
        for direction in (-1, 1):
            for eps in (-1e-6, 0., 1e-6):
                g = self.running_gateway(np.eye(3), np.zeros(3))
                vz = direction*(g.takeoff_v*1.001+eps)
                g.on_cmd(self.command((0., 0., 1.), (0.,0.,vz)))
                self.assertEqual(g.running, eps<=0)
                self.assertFalse(g.fault)

    def test_process_exit_requires_positive_local_identity_and_active_goal(self):
        from drone_navigation import process_health
        g = self.gateway()
        with patch.object(process_health, '_identity', return_value=('123', 'R')) as identity:
            g.on_process(String('remote 999'), 'planner')
            identity.assert_not_called()
            g.on_process(String(process_health.process_token()), 'planner')
            identity.side_effect = PermissionError()
            g.check_processes()
            self.assertIsNone(g.error_event)
            identity.side_effect = FileNotFoundError()
            g.check_processes()
            self.assertIsNone(g.error_event)
            g.goal_stamp = rospy.Time.now()
            g.check_processes()
            self.assertEqual(g.error_code, '0601')

    def test_final_stream_boundary_and_brake_fallback(self):
        for gap in (.099999, .10, .100001, .499999, .50, .500001):
            from drone_navigation.ros_common import reset_warnings
            reset_warnings()
            g = self.running_gateway(np.eye(3), np.zeros(3))
            g.output_at = self.now-gap
            g.tick()
            self.assertEqual(g.error_code, '0302' if gap>.5 else None)
            rows = json.loads(g.stat.publish.call_args[0][0].data)['warnings']
            self.assertEqual(any(row['code']=='0315' for row in rows), gap>.1)
        g = self.running_gateway(np.eye(3), np.zeros(3))
        g.px_at -= .6
        g.on_cmd(self.command((0.,0.,1.), acc=(.6,0.,0.)))
        self.assertEqual(g.error_code, '0310')

    def test_route_rejection_distinguishes_occupied_brake_corridor(self):
        for clear in (True,False):
            e = self.executor()
            e.check.side_effect = [SimpleNamespace(valid=False, reason='occupied inflated footprint'),
                                   SimpleNamespace(valid=clear, reason='occupied inflated footprint')]
            e.validate()
            self.assertEqual(e.error_code, None if clear else '0701')
            self.assertEqual(e.active, clear)

    def test_boundary_and_stopping_point_use_different_margins(self):
        for x, velocity, expected in ((.69,0.,None), (.71,0.,'0506'), (.85,.45,'0502'), (1.01,0.,'0501')):
            from drone_navigation.ros_common import reset_warnings
            reset_warnings()
            g = self.running_gateway(np.eye(3), np.zeros(3))
            g.c.update(bounds_min=[-1,-1,0], bounds_max=[1,1,2])
            g.odom = self.odom((x,0.,1.))
            g.odom.twist.twist.linear.x = velocity
            g.tick()
            rows = json.loads(g.stat.publish.call_args[0][0].data)['warnings']
            self.assertEqual(g.error_code or next((r['code'] for r in rows if r['code']=='0506'),None), expected)

    def test_prepare_move_one_metre_then_offboard_freezes_switch_pose(self):
        for switch_p in ((1., 0., 1.), (0., 0., 2.)):
            with self.subTest(switch_p=switch_p):
                g = self.gateway(); initial = xyz(g.px.pose.pose.position)
                # Pre-stream follows measured position and yaw on every tick.
                midpoint = (initial+np.array(switch_p))*.5
                g.px = self.odom(midpoint, .2); g.tick()
                before = g.output.publish.call_args[0][0]
                np.testing.assert_allclose(xyz(before.position), midpoint)
                np.testing.assert_allclose(xyz(before.velocity), 0.)
                self.assertAlmostEqual(before.yaw, .2)
                # Move again between ticks: the OFFBOARD edge must capture this pose.
                g.px = self.odom(switch_p, .4); g.px.twist.twist.linear.x = .3
                g.on_state(State(connected=True, armed=True, mode='OFFBOARD')); g.tick()
                first = g.output.publish.call_args[0][0]
                np.testing.assert_allclose(xyz(first.position), switch_p)
                np.testing.assert_allclose(xyz(first.velocity), 0.)
                self.assertAlmostEqual(first.yaw, .4)
                g.px = self.odom(np.array(switch_p)+[.1, 0, 0], .5); g.tick()
                frozen = g.output.publish.call_args[0][0]
                np.testing.assert_allclose(xyz(frozen.position), switch_p)
                self.assertAlmostEqual(frozen.yaw, .4)

    def running_gateway(self, r, t):
        g = self.gateway(); g.alignment.r = r; g.alignment.t = t
        g.on_state(State(connected=True, armed=True, mode='OFFBOARD'))
        # READY needs 1 s of pre-stream after prepare; refresh the inputs that age meanwhile.
        self.now += 1.; g.px = self.odom(); g.px_at = g.input_at = g.owners_at = self.now
        g.on_state(State(connected=True, armed=True, mode='OFFBOARD'))
        g.on_goal(self.goal(seq=1))
        return g

    def command(self, p, v=(0., 0., 0.), acc=(0., 0., 0.), terminal=False):
        c = NavigationCommand(); c.header.stamp = rospy.Time.now(); c.header.frame_id = 'drone_odom'
        put(c.position, p); put(c.velocity, v); put(c.acceleration, acc)
        c.generation = 1; c.terminal = terminal
        return c

    def test_trajectory_stream_sends_acceleration_feedforward(self):
        r, t = rz(math.pi/2), np.array([2., 3., .3])
        g = self.running_gateway(r, t)
        g.on_cmd(self.command((.5, 0., 1.), (.2, 0., 0.), (-.3, .1, 0.))); g.tick()
        m = g.output.publish.call_args[0][0]
        self.assertEqual(m.type_mask, PositionTarget.IGNORE_YAW_RATE)
        np.testing.assert_allclose(xyz(m.position), r@[.5, 0., 1.]+t)
        np.testing.assert_allclose(xyz(m.acceleration_or_force), r@[-.3, .1, 0.])
        # Hold / brake stream keeps the position + velocity mask.
        g.on_cancel(None); g.tick()
        self.assertEqual(g.output.publish.call_args[0][0].type_mask, 2496)
        g = self.running_gateway(r, t); g.on_cmd(self.command((.5, 0., 1.), acc=(.6, 0., 0.)))
        self.assertFalse(g.fault)
        self.assertIsNone(g.cmd)
        self.assertFalse(g.running)

    def test_normal_arrival_holds_final_trajectory_point(self):
        r, t, end = rz(math.pi/2), np.array([2., 3., .3]), np.array([1., 0., 1.])
        for order in ('cancel first', 'arrived first'):
            with self.subTest(order=order):
                g = self.running_gateway(r, t)
                g.on_cmd(self.command(end, terminal=True)); g.tick()
                # The settle check fires while the vehicle is still 5 cm past the endpoint.
                g.px = self.odom(r@end+t+[.05, 0., 0.]); g.px_at = self.now
                events = (g.on_cancel, g.on_arrived) if order == 'cancel first' else (g.on_arrived, g.on_cancel)
                for event in events: event(None)
                g.tick(); m = g.output.publish.call_args[0][0]
                self.assertEqual(g.fault, STOPPED); self.assertEqual(m.type_mask, 2496)
                np.testing.assert_allclose(xyz(m.position), r@end+t)
                np.testing.assert_allclose(xyz(m.velocity), 0.)
                self.assertAlmostEqual(m.yaw, math.pi/2)

    def test_other_stops_still_brake_in_place(self):
        end = np.array([1., 0., 1.]); here = end+[.05, 0., 0.]
        def fault(g):
            g.on_executor(String(json.dumps({'state': 'FAULT'}))); g.on_arrived(None); g.on_cancel(None)
        def stale(g):
            g.on_arrived(None); self.now += .4; g.px = self.odom(here); g.px_at = self.now; g.on_cancel(None)
        cases = {'cancel without arrival': (True, lambda g: g.on_cancel(None)),
                 'arrival after a fault': (True, fault),
                 'stale arrival': (True, stale),
                 'arrival mid-trajectory': (False, lambda g: (g.on_arrived(None), g.on_cancel(None)))}
        for name, (terminal, stop) in cases.items():
            with self.subTest(case=name):
                g = self.running_gateway(np.eye(3), np.zeros(3))
                g.on_cmd(self.command(end, (0. if terminal else .2, 0., 0.), terminal=terminal)); g.tick()
                g.px = self.odom(here); g.px_at = self.now
                stop(g); g.tick()
                np.testing.assert_allclose(xyz(g.output.publish.call_args[0][0].position), here)

    def goal(self, seq=1, yaw=0.):
        g = PoseStamped(); g.header.stamp = rospy.Time.from_sec(self.now-.1)
        g.header.seq = seq; g.header.frame_id = 'drone_odom'
        g.pose.orientation.z = math.sin(yaw/2); g.pose.orientation.w = math.cos(yaw/2)
        return g

    def spline(self, seq, x=0.):
        b = Bspline(); b.order = 3; b.knots = list(range(8))
        b.pos_pts = [Point(x=x, z=1.) for _ in range(4)]
        b.start_time = rospy.Time.now(); b.traj_id = seq
        return b

    def executor(self):
        e = self.build(Executor, 'drone_navigation.executor')
        e.on_odom(self.odom()); e.on_plan(String('4')); e.on_goal(self.goal())
        e.check.return_value = SimpleNamespace(valid=True, reason='clear')
        e.on_spline(self.spline(1)); e.validate(); e.tick()
        self.assertTrue(e.active); self.assertEqual(e.spline.id, 1)
        return e

    def refresh(self, e):
        e.on_odom(self.odom()); e.on_plan(String('4'))

    def test_alignment_reports_both_residuals_without_changing_ground_reset(self):
        for x, degrees, ground, failed in ((.15, 0., False, False), (.186, 4.2, False, True),
                                           (.1, 4., False, True), (.2, 0., True, False)):
            with self.subTest(x=x, degrees=degrees, ground=ground):
                g = self.gateway()
                if ground:
                    g.state.armed = g.prepared = False
                    g.on_ground = lambda: True
                self.now += .01
                o, p = self.odom(), self.odom((x, 0., 1.), math.radians(degrees))
                o.header.frame_id, p.header.frame_id, p.child_frame_id = 'drone_odom', 'px4_map', 'drone_base'
                g.on_pair(o, p)
                self.assertFalse(g.fault)
                self.assertIsNone(g.error_event)
                if ground:
                    self.assertIsNone(g.alignment.r)
                if failed:
                    self.assertTrue(g.prepared)
                    self.assertIsNot(g.px, p)
                    g.tick()
                    warnings = json.loads(g.stat.publish.call_args[0][0].data)['warnings']
                    self.assertIn('0123', {w['code'] for w in warnings})
                    self.assertAlmostEqual(next(w for w in warnings if w['metric']=='yaw_residual')['actual'], degrees)

    def test_stale_alignment_uses_each_source_stamp(self):
        g = self.gateway()
        o, p = self.odom(), self.odom()
        o.header.frame_id, p.header.frame_id, p.child_frame_id = 'drone_odom', 'px4_map', 'drone_base'
        o.header.stamp -= rospy.Duration(.8)
        g.on_pair(o, p)
        self.assertEqual((g.error_code, g.error_event['source']), ('0108', 'G05'))
        lio, px = g.error_event['metrics']
        self.assertAlmostEqual(lio['actual'], .8)
        self.assertAlmostEqual(lio['excess'], .8 - g.odom_age)
        self.assertAlmostEqual(px['excess'], 0.)

    def test_rejected_pair_distinguishes_timestamp_from_invalid_px4_position(self):
        for invalid_position in (True, False):
            g = self.gateway()
            self.now += .01
            o, p = self.odom(), self.odom()
            o.header.frame_id, p.header.frame_id, p.child_frame_id = 'drone_odom', 'px4_map', 'drone_base'
            if invalid_position:
                p.pose.pose.position.x = float('nan')
            else:
                p.header.stamp = g.px.header.stamp
            g.on_pair(o, p)
            self.assertFalse(g.prepared)
            self.assertEqual(g.error_code, '0109' if invalid_position else '0107')
            if invalid_position:
                self.assertEqual(g.error_event['source'], 'G11')
                self.assertIn('非有限', g.error_event['reason'])
                self.assertEqual(g.error_event['metrics'], [])
            else:
                self.assertEqual(g.error_event['source'], 'G05')
                self.assertEqual(g.error_event['metrics'][0]['metric'], 'px4_rollback')

    def test_invalid_commands_preserve_limits_and_nonfinite_reason(self):
        for follow in (False, True):
            for kind in ('at_limit', 'both', 'nan', 'outside'):
                if kind == 'outside' and not follow:
                    continue
                g = self.running_gateway(np.eye(3), np.zeros(3))
                g.c.update(bounds_min=[-1., -1., 0.], bounds_max=[1., 1., 2.], goal_boundary_margin=.1)
                g.roof_follow, g.ready = follow, True
                vmax, amax = (.45, .4) if follow else (.5, .5)
                c = self.command((0., 0., 1.), (vmax*1.001, 0., 0.), (amax*1.001, 0., 0.))
                if kind == 'both':
                    c.velocity.x = c.acceleration.x = .61
                if kind == 'nan':
                    c.acceleration.z = float('nan')
                if kind == 'outside':
                    c.position.x = -1.2
                if follow:
                    c.generation = g.run_seq
                    g.on_follow_cmd(c)
                else:
                    g.on_cmd(c)
                if kind == 'at_limit':
                    self.assertTrue(g.running)
                    self.assertIsNone(g.error_event)
                    continue
                self.assertIsNone(g.error_code)
                self.assertFalse(g.running)
                self.assertIsNone(g.cmd)
                g.tick()
                metrics = json.loads(g.stat.publish.call_args[0][0].data)['warnings']
                expected = {'outside': {'0507'}, 'nan': {'0319'}, 'both': {'0320', '0321'}}[kind]
                self.assertTrue(expected <= {w['code'] for w in metrics})
                if kind == 'nan':
                    self.assertTrue(any('非有限' in str(w['actual']) for w in metrics))
                elif kind == 'outside':
                    self.assertAlmostEqual(metrics[-1]['excess'], .3)
                    self.assertTrue(metrics[-1]['minimum'])
                else:
                    self.assertTrue(any(w['limit'] == vmax*1.001 for w in metrics))

    def test_stream_ages_and_clock_are_distinct(self):
        for case, expected in [('gap','command_gap'), ('source','command_age'), ('future','command_future'),
                               ('stall','clock_stall'), ('back','clock_rollback'), ('missing','first_command_wait')]:
            with self.subTest(case=case):
                g = self.running_gateway(np.eye(3), np.zeros(3))
                g.on_cmd(self.command((0., 0., 1.)))
                g.last_clock = self.now
                g.clock_at = self.now
                if case == 'gap': g.cmd_at -= .527
                if case == 'source': g.cmd.header.stamp -= rospy.Duration(.51)
                if case == 'future': g.cmd.header.stamp += rospy.Duration(.11)
                if case == 'stall': g.clock_at -= .42
                if case == 'back': g.last_clock += .18
                if case == 'missing':
                    g.running, g.roof_follow, g.follow_started_at = False, True, self.now - .54
                g.tick()
                self.assertEqual(g.error_code, {'back':'0312', 'stall':'0313', 'missing':'0303'}.get(case, '0301'))
                self.assertEqual([m['metric'] for m in g.error_event['metrics'] if m['excess'] > 0], [expected])
                event = g.error_event
                g.fail('secondary', '0302')
                self.assertIs(g.error_event, event)

    def test_follow_first_frame_uses_configured_command_timeout(self):
        from drone_navigation import gateway
        g = self.running_gateway(np.eye(3), np.zeros(3))
        g.on_cmd(self.command((0., 0., 1.)))
        g.last_clock = g.clock_at = self.now
        g.running, g.roof_follow, g.follow_started_at = False, True, self.now - .24
        with patch.object(gateway, 'NAV', dict(gateway.NAV, command_timeout_s=.21)):
            g.tick()
        self.assertEqual(g.error_code, '0303')
        metric, = g.error_event['metrics']
        self.assertEqual((metric['metric'], metric['limit']), ('first_command_wait', .21))
        self.assertAlmostEqual(metric['excess'], .03)

    def test_heartbeat_revoke_is_not_a_timeout(self):
        for age in (None, .73):
            g = self.gateway()
            g.abort_vertical(age)
            self.assertTrue(g.vertical_aborted)
            if age is None:
                self.assertIsNone(g.error_event)
            else:
                self.assertEqual(g.error_code, '0305')
                self.assertAlmostEqual(g.error_event['metrics'][1]['excess'], .23)

    def test_executor_reference_limits_and_forwarded_snapshot(self):
        for kind in ('jump', 'vertical', 'limits', 'rollback', 'map'):
            with self.subTest(kind=kind):
                e = self.executor()
                if kind == 'map':
                    e.check.return_value = SimpleNamespace(valid=False, reason='occupied footprint')
                    e.validate()
                elif kind == 'rollback':
                    e.spline.start += .2
                elif kind == 'jump':
                    e.last_reference = np.array([.2, 0., 1.]), self.now - .1
                else:
                    e.path_mode = kind == 'vertical'
                    e.c.update(max_vel_z=.3, max_acc_z=.3)
                    e.spline.state = lambda t: (np.array([0., 0., 1.]), np.array([0., 0., .4]),
                                                np.array([0., 0., .42 if e.path_mode else .8]))
                e.tick()
                self.assertTrue(e.active)
                self.assertIsNone(e.error_event)
                msg = json.loads(e.stat.publish.call_args[0][0].data)
                self.assertEqual(msg['state'], 'VALIDATING')
                code = {'rollback':'0613', 'map':'0705', 'jump':'0322', 'vertical':'0320', 'limits':'0321'}[kind]
                self.assertIn(code, {w['code'] for w in msg['warnings']})
                e.cancel.publish.assert_not_called()
                e.on_goal(self.goal(seq=2))
                self.assertIsNone(e.error_event)

    def test_input_jump_and_cloud_timeout_forward_actual_evidence(self):
        from drone_navigation.inputs import Inputs
        from geometry_msgs.msg import Vector3Stamped
        from nav_msgs.msg import Odometry
        with patch('drone_navigation.inputs.loop'), patch('drone_navigation.inputs.config',
                return_value=dict(lever_body=[0., 0., 0.], odom_timeout=.5)), \
                patch('drone_navigation.inputs.tf2_ros.TransformListener'), \
                patch('drone_navigation.inputs.tf2_ros.Buffer'), \
                patch('drone_navigation.inputs.message_filters.Subscriber'), \
                patch('drone_navigation.inputs.message_filters.TimeSynchronizer'), \
                patch.object(rospy, 'Subscriber'), patch.object(rospy, 'Publisher', side_effect=lambda *a, **k: Mock()):
            inputs = Inputs()
        def pair(x):
            o = self.odom((x, 0., 1.))
            p, v = self.odom(), Vector3Stamped()
            v.header.stamp = o.header.stamp
            o.header.frame_id, p.header.frame_id, v.header.frame_id = 'drone_odom', 'px4_map', 'camera_init'
            o.child_frame_id = p.child_frame_id = 'drone_base'
            with patch('drone_navigation.inputs.tf_matrix', return_value=(np.eye(3), np.zeros(3))):
                inputs.on_state(o, v, p)
            inputs.tick()
            return inputs.stat.publish.call_args[0][0]
        inputs.cloud_receipt = self.now
        self.assertEqual(json.loads(pair(0.).data)['state'], 'READY')
        self.now += .1
        msg = pair(.34)
        event, = json.loads(msg.data)['warnings']
        self.assertEqual(event['code'], '0121')
        self.assertAlmostEqual(event['limit'], .28)
        self.assertAlmostEqual(event['excess'], .06)
        self.assertEqual(len(inputs.records), 1)
        g = self.gateway()
        g.on_input(msg)
        g.tick()
        self.assertIsNone(g.error_event)
        self.now += .6
        data = json.loads(pair(.34).data)
        self.assertEqual(data['state'], 'WAITING')
        self.assertTrue(data['pose_ok'])
        self.assertIn('0713', {w['code'] for w in data['warnings']})
        inputs.cloud_receipt = self.now
        inputs.tick()
        self.assertIsNone(inputs.error_event)
        self.now += .52
        inputs.tick()
        self.assertAlmostEqual(inputs.error_event['metrics'][0]['excess'], .02)

    def test_planner_evidence_is_passive_fresh_and_goal_scoped(self):
        for cause in ('collision', 'no_cloud', 'prior', 'odom', 'expired', 'malformed'):
            e = self.executor()
            plan = '5' if cause == 'collision' else 'FAULT'
            msg = dict(state=plan, stamp=self.now, reason=cause, actual=.24, limit=.8)
            if cause == 'odom':
                msg.update(actual=.51, limit=.5)
            before = e.plan_at
            e.on_plan_evidence(String('{' if cause == 'malformed' else json.dumps(msg)))
            self.assertEqual(e.plan_at, before)
            self.assertTrue(e.active)
            if cause == 'expired':
                self.now += .4
                e.on_odom(self.odom())
            e.on_plan(String(plan))
            e.tick()
            self.assertTrue(e.active)
            self.assertIsNone(e.error_event)
            rows = json.loads(e.stat.publish.call_args[0][0].data)['warnings']
            row = rows[-1]
            self.assertIn({'collision':'0704', 'prior':'0714', 'no_cloud':'0715', 'odom':'0715'}.get(cause, '0716'), {w['code'] for w in rows})
            if cause == 'collision':
                self.assertTrue(row['minimum'])
                self.assertAlmostEqual(row['excess'], .56)
            if cause == 'odom':
                self.assertIn('配对里程计', row['last_message'])
                self.assertAlmostEqual(row['excess'], .01)
            e.on_goal(self.goal(2))
            self.assertIsNone(e.plan_evidence)

    def test_mislabeled_warning_does_not_become_input_failure(self):
        g = self.running_gateway(np.eye(3), np.zeros(3))
        g.on_cmd(self.command((0., 0., 1.)))
        self.assertTrue(g.running)
        g.fail('参考间隔', '0314', source='G14')
        g.on_executor(String(json.dumps(dict(state='FAULT', error_code='0615', error_policy_version=4))))
        self.assertTrue(g.running)
        self.assertFalse(g.fault)
        self.assertIsNone(g.error_event)
        g.cancel.publish.assert_not_called()

    def test_warning_does_not_revoke_a_valid_command(self):
        e = self.executor()
        before = e.checked_id, e.approved_next, e.last_reference, e.braking
        e.fail('候选轨迹迟到', '0615')
        self.assertEqual((e.checked_id, e.approved_next, e.last_reference, e.braking), before)
        self.assertTrue(e.active)
        self.assertIsNone(e.error_code)
        e.cancel.publish.assert_not_called()
        e.pub.publish.reset_mock()
        e.tick()
        e.pub.publish.assert_called_once()

    def test_executor_timeout_metrics(self):
        for source, code, metric in (('odom','0101','odom_gap'), ('plan','0603','planner_gap'),
                                     ('candidate','0604','candidate_elapsed')):
            e = self.executor()
            if source == 'odom':
                e.odom_at -= .71
            elif source == 'plan':
                e.plan_at -= .48
            else:
                e.spline_goal = None
                e.goal_at -= 3.24
            e.tick()
            if source != 'odom':
                self.assertTrue(e.active)
                rows = json.loads(e.stat.publish.call_args[0][0].data)['warnings']
                self.assertTrue(any(r['code']==code and r['metric']==metric and r['excess']>0 for r in rows))
                continue
            self.assertEqual(e.error_event['code'], code)
            self.assertEqual(e.error_event['metrics'][0]['metric'], metric)
            self.assertGreater(e.error_event['metrics'][0]['excess'], 0.)

    def test_fcu_state_facts_and_estimate_age(self):
        g = self.gateway()
        g.est.velocity_vert_status_flag = False
        g.tick()
        self.assertEqual((g.error_code, g.error_event['source']), ('0116', 'G11'))
        self.assertIn('垂直速度', g.error_event['reason'])
        self.assertEqual(g.error_event['metrics'], [])
        g = self.gateway()
        g.est_at -= 2.7
        g.tick()
        self.assertTrue(g.motion_blocked)
        self.assertIsNone(g.error_event)
        g = self.gateway()
        g.est = None
        g.tick()
        self.assertTrue(g.motion_blocked)
        self.assertIsNone(g.error_event)
        self.assertIn('0208', {w['code'] for w in json.loads(g.stat.publish.call_args[0][0].data)['warnings']})
        g = self.gateway()
        g.px_at -= g.odom_age + .1
        g.tick()
        self.assertEqual((g.error_code, g.error_event['source']), ('0112', 'G05'))
        self.assertIn('配对', g.error_event['reason'])
        g = self.running_gateway(np.eye(3), np.zeros(3))
        g.on_state(State(connected=False, armed=True, mode='OFFBOARD'))
        self.assertEqual((g.error_code, g.error_event['source']), ('0201', 'D11'))
        self.assertFalse(g.prepared)
        self.assertFalse(g.error_event.get('mode_exit'))
        g.on_state(State(connected=True, armed=True, mode='POSCTL'))
        self.assertEqual(g.error_code, '0201')
        g = self.running_gateway(np.eye(3), np.zeros(3))
        g.on_state(State(connected=True, armed=True, mode='POSCTL'))
        self.assertEqual((g.error_code, g.error_event['source']), ('0401', 'D15'))
        self.assertIn('POSCTL', g.error_event['reason'])
        g = self.gateway()
        g.owners_ok, g.competitors = False, ['/second_publisher']
        g.tick()
        self.assertIn('/second_publisher', g.error_event['reason'])
        self.assertEqual(g.error_event['source'], 'G06')

    def test_stationary_spline_before_goal_is_buffered_then_map_validated(self):
        e=self.build(Executor, 'drone_navigation.executor')
        e.on_odom(self.odom());e.on_plan(String('4'))
        e.on_spline(self.spline(1))
        self.assertIsNone(e.spline)
        self.assertEqual(e.last_id,-1)
        e.on_goal(self.goal())
        self.assertIsNotNone(e.pending_spline)
        self.assertIsNone(e.spline)
        e.check.return_value=SimpleNamespace(valid=True,reason='clear')
        e.validate();e.tick()
        self.assertEqual(e.spline.id,1)

    def test_early_spline_expiry_old_goal_and_cancel_do_not_resume(self):
        for case in ('expired','old_goal','cancelled'):
            e=self.build(Executor, 'drone_navigation.executor')
            e.on_spline(self.spline(1))
            if case=='expired':self.now+=.31
            elif case=='old_goal':self.now+=.2
            else:e.on_cancel(None)
            goal=self.goal()
            if case=='old_goal':goal.header.stamp=rospy.Time.from_sec(self.now)
            e.on_goal(goal)
            self.assertIsNone(e.pending_spline,case)

    def test_mission_rejects_short_translation_before_publishing_goal(self):
        for target,anchor,speed in (((.1,0,1),None,0),((.1,0,1),(0,0,1),0),
                                    ((0,0,1),(0,0,1),.11),((.18,0,1),(.18,0,1),0)):
            m=self.short_mission(anchor,speed)
            goal=PoseStamped();goal.header.frame_id='drone_map';put(goal.pose.position,target);goal.pose.orientation.w=1.
            m.execute(ExecuteRouteGoal(map_id='synthetic',waypoints=[goal]))
            m.goal_pub.publish.assert_not_called()
            self.assertIn('below 0.2m',m.abort.call_args[0][0])

    def short_mission(self, anchor, speed=0.):
        m=Mission.__new__(Mission)
        m.task_lock=threading.Lock()
        m.c=dict(map_id='synthetic',bounds_min=[-5,-5,.4],bounds_max=[5,5,2.5])
        m.ready=True;m.gw_at=self.now;m.map_ok=lambda:True
        m.odom=self.odom();m.odom.twist.twist.linear.x=speed;m.odom_at=self.now
        m.last_completed_goal=None if anchor is None else np.array(anchor)
        tr=TransformStamped();tr.header.stamp=rospy.Time.now();tr.transform.rotation.w=1.
        m.buf=Mock();m.buf.lookup_transform.return_value=tr
        m.check=Mock(return_value=SimpleNamespace(valid=True))
        m.server=Mock();m.server.is_preempt_requested.return_value=True
        m.abort=Mock();m.goal_pub=Mock()
        return m

    def test_mission_allows_turn_at_completed_identical_anchor(self):
        m=self.short_mission((0,0,1))
        goal=PoseStamped();goal.header.frame_id='drone_map';put(goal.pose.position,(0,0,1))
        goal.pose.orientation.z=math.sin(math.pi/4);goal.pose.orientation.w=math.cos(math.pi/4)
        m.execute(ExecuteRouteGoal(map_id='synthetic',waypoints=[goal]))
        m.goal_pub.publish.assert_called_once()
        self.assertEqual(m.abort.call_args[0][0],'cancelled by client')

    def test_command_carries_spline_acceleration_and_zero_at_end(self):
        e = self.build(Executor, 'drone_navigation.executor')
        e.on_odom(self.odom()); e.on_plan(String('4')); e.on_goal(self.goal())
        e.check.return_value = SimpleNamespace(valid=True, reason='clear')
        b = self.spline(1); b.pos_pts = [Point(x=x, z=1.) for x in (0., 0., .1, .3)]
        e.on_spline(b); e.validate()
        self.now += .5; self.refresh(e); e.validate(); e.tick()
        acc = e.spline.state(.5)[2]; self.assertGreater(np.linalg.norm(acc), .05)
        np.testing.assert_allclose(xyz(e.pub.publish.call_args[0][0].acceleration), acc)
        self.now += .6; self.refresh(e); e.validate(); e.tick()
        cmd = e.pub.publish.call_args[0][0]
        self.assertTrue(cmd.terminal)
        np.testing.assert_allclose(xyz(cmd.velocity), 0.); np.testing.assert_allclose(xyz(cmd.acceleration), 0.)

    def test_replan_keeps_approved_stream_until_candidate_passes(self):
        e = self.executor(); e.on_spline(self.spline(2, .02))
        e.pub.publish.reset_mock(); e.tick()
        np.testing.assert_allclose(xyz(e.pub.publish.call_args[0][0].position), [0, 0, 1])
        calls = []
        def check(path):
            calls.append(path)
            if len(calls) == 2:
                # While the new candidate's RPC is outstanding, ticks use the old one.
                e.tick(); self.assertEqual(e.spline.id, 1)
                np.testing.assert_allclose(xyz(e.pub.publish.call_args[0][0].position), [0, 0, 1])
            return SimpleNamespace(valid=True, reason='clear')
        e.check.side_effect = check; e.validate(); e.tick()
        self.assertEqual(len(calls), 2); self.assertEqual(e.spline.id, 2)
        np.testing.assert_allclose(xyz(e.pub.publish.call_args[0][0].position), [.02, 0, 1])

    def test_rejected_candidate_preserves_still_clear_current_spline(self):
        e = self.executor(); e.on_spline(self.spline(2, .02))
        e.check.side_effect = [SimpleNamespace(valid=True, reason='clear'),
                               SimpleNamespace(valid=False, reason='unknown footprint')]
        e.validate(); e.pub.publish.reset_mock(); e.tick()
        self.assertTrue(e.active); self.assertEqual(e.spline.id, 1)
        e.pub.publish.assert_called_once()

    def test_waypoint_handoff_stream_survives_over_gateway_stale_window(self):
        e = self.executor(); self.now += 1.1; self.refresh(e); e.validate(); e.tick()
        e.on_goal(self.goal(seq=2, yaw=1.))
        for _ in range(5):
            self.now += .1; self.refresh(e); e.validate(); e.tick()
            self.assertTrue(e.active)
            cmd = e.pub.publish.call_args[0][0]
            self.assertEqual(cmd.generation, 2); self.assertAlmostEqual(cmd.yaw, 0.)
            np.testing.assert_allclose(xyz(cmd.position), [0, 0, 1])
            np.testing.assert_allclose(xyz(cmd.velocity), 0.)
        e.on_spline(self.spline(2, .02)); e.validate(); e.tick()
        self.assertIs(e.spline_goal, e.goal); self.assertEqual(e.spline.id, 2)

    def test_wait_target_diagnostic_preserves_validated_trajectory(self):
        e = self.executor(); e.on_plan(String('FAULT')); e.on_plan(String('1'))
        e.pub.publish.reset_mock(); e.tick()
        self.assertTrue(e.active)
        self.assertIn('0612', {w['code'] for w in json.loads(e.stat.publish.call_args[0][0].data)['warnings']})
        e.pub.publish.assert_called_once()
        e.cancel.publish.assert_not_called()

    def test_wait_target_at_normal_endpoint_and_initial_planning_is_allowed(self):
        e = self.executor(); self.now += .995; self.refresh(e); e.validate()
        e.on_plan(String('1')); e.tick(); self.assertTrue(e.active)
        self.now += .01; self.refresh(e); e.validate(); e.on_plan(String('1')); e.tick()
        self.assertTrue(e.pub.publish.call_args[0][0].terminal)
        e.on_cancel(None); e.on_goal(self.goal(seq=2)); e.on_plan(String('1')); e.tick()
        self.assertTrue(e.active); self.assertIsNone(e.spline)

    def test_pending_candidate_does_not_bypass_expired_map_validation(self):
        e = self.executor(); e.on_spline(self.spline(2))
        self.now += .31; self.refresh(e); e.pub.publish.reset_mock(); e.tick()
        e.pub.publish.assert_called_once()
        braking = e.pub.publish.call_args[0][0]
        self.assertFalse(braking.terminal)
        np.testing.assert_allclose(xyz(braking.position), [0., 0., 1.])
        np.testing.assert_allclose(xyz(braking.velocity), [0., 0., 0.])
        self.assertTrue(e.active)
        e.cancel.publish.assert_not_called()

    def test_current_collision_cancels_both_current_and_pending(self):
        e = self.executor(); e.on_spline(self.spline(2))
        e.check.return_value = SimpleNamespace(valid=False, reason='occupied')
        e.validate(); self.assertTrue(e.active)
        self.assertIsNone(e.checked_id); self.assertIsNone(e.approved_next)

    def test_cancel_during_validation_cannot_activate_old_candidate(self):
        e = self.executor(); e.on_spline(self.spline(2))
        def check(path):
            e.on_cancel(None)
            return SimpleNamespace(valid=True, reason='clear')
        e.check.side_effect = check; e.validate(); e.pub.publish.reset_mock(); e.tick()
        self.assertFalse(e.active); self.assertIsNone(e.spline)
        e.pub.publish.assert_not_called()

    def test_cancel_before_path_motion_rejects_delayed_path_and_command(self):
        g = self.running_gateway(np.eye(3), np.zeros(3))
        self.now += .02
        path = path_of([[.3, 0, 1], [.6, 0, 1]])
        path.header.seq = 1
        g.on_path(path)
        self.assertEqual(g.expected_gen, PATH_GENERATION+1)
        g.on_cancel(None)
        g.on_path(path)
        command = self.command((.02, 0, 1), (.1, 0, 0))
        command.generation = PATH_GENERATION+1
        g.on_cmd(command)
        self.assertFalse(g.running)
        self.assertIsNone(g.cmd)

    def test_path_candidate_waits_for_alignment_and_validates_session(self):
        e = self.build(Executor, 'drone_navigation.executor')
        e.on_odom(self.odom())
        e.on_plan(String('4'))
        path = path_of([[.3, 0, 1], [.6, 0, 1]])
        path.header.seq = 2
        e.on_path(path)
        spline = self.spline(8)
        spline.pos_pts = [Point(x=x, z=1.) for x in (0., .1, .2, .3)]
        ident = PathStart(path_seq=1, path_stamp=path.header.stamp, trajectory_id=8)
        message = PathTrajectory(identity=ident, pending_start=True, spline=spline)
        e.on_path_trajectory(message)
        self.assertIsNone(e.path_candidate)
        message.identity.path_seq = 2
        e.on_path_trajectory(message)
        e.check.return_value = SimpleNamespace(valid=False, reason='unknown footprint')
        e.validate()
        e.tick()
        e.pub.publish.assert_not_called()
        e.check.return_value = SimpleNamespace(valid=True, reason='clear')
        for _ in range(12):
            self.now += .1
            self.refresh(e)
            e.validate()
            e.tick()
        self.assertEqual(e.gen, PATH_GENERATION + 2)
        self.assertIsNone(e.spline)
        self.assertEqual(e.start_pub.publish.call_args[0][0].trajectory_id, 8)
        self.assertFalse(e.pub.publish.call_args[0][0].terminal)
        np.testing.assert_allclose(xyz(e.pub.publish.call_args[0][0].velocity), 0.)
        e.on_cancel(None)
        message.pending_start = False
        e.on_path_trajectory(message)
        e.on_path(path)
        self.assertFalse(e.active)
        self.assertIsNone(e.pending_spline)

    def test_tangent_wrap_and_low_speed_heading_hold(self):
        e = self.build(Executor, 'drone_navigation.executor')
        e.on_odom(self.odom())
        e.yaw = math.radians(179.92)
        e.heading_at = self.now
        target = math.radians(-179.92)
        self.assertTrue(e.path_heading(.2*np.array([math.cos(target), math.sin(target), 0]), self.now+.02)[0])
        self.assertAlmostEqual(e.yaw, target)
        self.assertTrue(e.path_heading(np.array([0., 0., .2]), self.now+.04)[0])
        self.assertAlmostEqual(e.yaw, target)

    def test_sustained_measured_sideways_motion_warns(self):
        e = self.build(Executor, 'drone_navigation.executor')
        o = self.odom(yaw=math.pi/2)
        o.twist.twist.linear.y = .2
        e.on_odom(o)
        e.active = True
        v = np.zeros(3)
        ok, angle = e.path_heading(v, self.now)
        self.assertTrue(ok)
        self.assertAlmostEqual(angle, math.pi/2)
        self.now += .51
        with patch('drone_navigation.executor.warn') as warning:
            self.assertTrue(e.path_heading(v, self.now)[0])
            warning.assert_not_called()
        self.assertTrue(e.active)
        e.cancel.publish.assert_not_called()

    def test_new_candidate_keeps_discontinuity_guard(self):
        e = self.executor(); e.on_spline(self.spline(2, 1.)); e.validate(); e.tick()
        self.assertTrue(e.active); self.assertIn('discontinuous', e.check_reason)


if __name__ == '__main__':
    unittest.main()
