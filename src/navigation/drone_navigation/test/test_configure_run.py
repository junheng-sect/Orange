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

from drone_navigation.gateway import Gateway
from drone_navigation.srv import ConfigureRunRequest, SetRoofFollowRequest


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


if __name__ == '__main__':
    unittest.main()
