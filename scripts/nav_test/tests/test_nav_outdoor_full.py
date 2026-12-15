#!/usr/bin/env python3
"""No master/FCU: actual ROS types, fake time and bounded flight services."""
import json
import math
import os
import sys
import unittest
import threading
from types import SimpleNamespace as NS
from unittest.mock import Mock, patch

import numpy as np
import rospy
from geometry_msgs.msg import TwistStamped
from mavros_msgs.msg import ExtendedState, EstimatorStatus
from nav_msgs.msg import Odometry
from std_msgs.msg import String

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import nav_outdoor_full as nav
import nav_global
import nav_land
import drone_navigation.ros_common as ros_common
from nav_indoor_takeoff_land import VerticalFlight
import test_nav_square as base


class FlightClient(base.Client):
    def send_goal(self, goal):
        super().send_goal(goal)
        self.finish_at = self.h.clock.t + .4
        self.arrive_at = self.h.clock.t + .15


class Harness(base.Harness):
    def __init__(self, runner_type=nav.FullRunner):
        super().__init__()
        self.patches.extend([patch.object(nav, 'time', self.clock),
                             patch.object(nav_global, 'time', self.clock),
                             patch.object(nav_land, 'time', self.clock),
                             patch.object(nav, 'say', side_effect=lambda _: None)])
        for p in self.patches[-4:]:
            p.start()
        self.position, self.translation = np.zeros(3), np.zeros(3)
        self.r = np.eye(3)
        self.yaw = self.map_yaw = 0.
        self.state = nav.FullState()
        self.fc = nav.Fc(self.state)
        self.state.fc = self.fc
        self.mode, self.armed, self.landed = 'POSCTL', False, 1
        self.const_pos = True
        self.ground_z = 0.
        self.takeoff_state = ''
        self.auto_arm = True
        self.auto_arm_at = None
        self.climb_at = None
        self.land_at = None
        self.land_state, self.land_calls, self.land_z0, self.land_z_at = '', 0, None, None
        self.climb_converges = True
        self.auto_disarm = True
        self.land_accepts = True
        self.never_touch = False
        self.takeoff_calls = self.prepare_takeoff_calls = 0
        self.mode_calls = []
        self.fcu_velocity = 0.
        self.freeze_action = False
        self.client = FlightClient(self)
        self.cfg.update(map_id='synthetic', takeoff_height=1., yaw_rate_deg=45.,
                        max_vel=1., max_acc=1., max_vel_z=.3, max_acc_z=.3, goal_boundary_margin=.30)
        self.args = NS(preview=False, delay=3., out=self.tmp.name)
        self.runner = runner_type(self.args, self.cfg, self.state, self, self.prepare, self.check,
                                  self.client, self.fc, self.prepare_takeoff, self.takeoff,
                                  self.land_start, self.set_mode)
        self.publish()
        self.publish()

    def publish(self):
        if not hasattr(self, 'mode'):
            return super().publish()
        s = self.state
        if 'fcu' not in self.stale:
            s.on_fcu(NS(connected=self.connected, armed=self.armed, mode=self.mode))
        if 'odom' not in self.stale:
            o = Odometry()
            o.pose.pose.position.x, o.pose.pose.position.y, o.pose.pose.position.z = self.position
            o.pose.pose.orientation.z, o.pose.pose.orientation.w = math.sin(self.yaw/2), math.cos(self.yaw/2)
            s.on_odom(o)
        if 'fc_odom' not in self.stale:
            o = Odometry()
            o.pose.pose.position.x, o.pose.pose.position.y, o.pose.pose.position.z = self.position
            self.fc.on_odom(o)
        if 'fc_vel' not in self.stale:
            v = TwistStamped()
            v.twist.linear.z = self.fcu_velocity
            self.fc.on_vel(v)
        if 'ext' not in self.stale:
            ext = ExtendedState(landed_state=self.landed)
            ext.header.stamp = rospy.Time.now()
            self.fc.on_ext(ext)
        if 'input_status' not in self.stale:
            self.status('input_status', state=self.input_state, reason='')
        if 'reloc' not in self.stale:
            self.status('reloc', state='LOCALIZED', valid=self.reloc_valid)
        if 'gateway_status' not in self.stale:
            self.status('gateway_status', state=self.gw, reason=self.reason, real_output=True,
                        takeoff=self.takeoff_state, land=self.land_state)
        self.status('executor_status', state=self.exec_state, reason='')
        s.on_result(String(json.dumps(dict(confirmed=True, map='synthetic'))))
        if 'est' not in self.stale:
            e = EstimatorStatus()
            e.header.stamp = rospy.Time.now()
            for k in ('attitude_status_flag', 'velocity_horiz_status_flag', 'velocity_vert_status_flag',
                      'pos_horiz_rel_status_flag', 'pos_vert_abs_status_flag'):
                setattr(e, k, True)
            e.const_pos_mode_status_flag = self.const_pos
            s.on_est(e)

    def tick(self):
        now = self.clock.t
        if self.state.phase == 'WAIT_ARM' and self.auto_arm and self.auto_arm_at is None:
            self.auto_arm_at = now + .15
        if self.auto_arm_at is not None and now >= self.auto_arm_at:
            self.armed, self.auto_arm_at = True, None
        if self.ready_at is not None and now >= self.ready_at:
            self.gw, self.reason, self.ready_at = 'READY', '', None
        if self.climb_at is not None and self.state.phase == 'TAKEOFF':
            dt = now - self.climb_at
            if dt > .10:
                self.landed, self.const_pos, self.position[2] = 2, False, .82
            if dt > .20:
                self.takeoff_state = 'DONE'
            if dt > .60 and self.climb_converges:
                self.position[2] = 1.
        c = self.client
        if c.state == 1 and not self.freeze_action:
            point = c.goals[-1][1].waypoints[0].pose
            goal = np.array([point.position.x, point.position.y, point.position.z])
            if now >= c.arrive_at:
                self.position = self.r.T @ (goal-self.translation)
                self.exec_state = 'HOLD'
            if now >= c.finish_at:
                self.yaw = math.atan2(2*point.orientation.w*point.orientation.z,
                                      1-2*point.orientation.z**2)-self.map_yaw
                c.state, c.result, c.finish_at = 3, NS(success=self.action_success, reason='settled'), None
                self.gw, self.reason, self.exec_state = 'FAULT', nav.STOP_REASON, 'IDLE'
        if self.land_state in ('DESCENDING', 'TOUCHED') and not self.never_touch:
            if self.land_state == 'DESCENDING':
                # PX4 tracks the gateway hold: 0.1 m/s down from the return point to the ground reference.
                self.position[2] = max(0., self.land_z0 - .1*(now - self.land_at))
                if self.position[2] <= 0.:
                    self.land_state, self.land_z_at = 'TOUCHED', now
                    self.landed, self.const_pos = 1, True
            elif self.auto_disarm and now - self.land_z_at > .35:
                self.armed = False
        self.publish()
        self.inject()

    def prepare_takeoff(self):
        self.prepare_takeoff_calls += 1
        self.gw, self.reason, self.takeoff_state = 'READY', '', 'GROUND'
        self.publish()
        return NS(success=True, message='prepared')

    def takeoff(self):
        self.takeoff_calls += 1
        self.climb_at, self.takeoff_state = self.clock.t, 'CLIMBING'
        return NS(success=True, message='climbing')

    def set_mode(self, base_mode, custom_mode):
        self.mode_calls.append((self.clock.t, custom_mode))
        if custom_mode == 'OFFBOARD':
            self.mode = 'OFFBOARD'
        self.publish()
        return NS(mode_sent=True)

    def land_start(self):
        self.land_calls += 1
        if not self.land_accepts:
            self.publish()
            return NS(success=False, message='not READY in OFFBOARD')
        self.land_at, self.land_z0 = self.clock.t, float(self.position[2])
        self.land_state, self.gw, self.reason = 'DESCENDING', 'READY', ''
        self.publish()
        return NS(success=True, message='descending')


class FullTests(unittest.TestCase):
    def harness(self, runner_type=nav.FullRunner):
        h = Harness(runner_type)
        self.addCleanup(h.close)
        return h

    def test_vertical_takeoff_transition_during_service_delivery(self):
        for scenario in ('clears', 'expires', 'reasserts', 'invalid', 'stale', 'before_request'):
            with self.subTest(scenario=scenario):
                with patch.object(rospy, 'Publisher'):
                    h = self.harness(VerticalFlight)
                s = h.state
                s.phase = 'TAKEOFF'
                h.mode, h.armed = 'OFFBOARD', True
                h.publish()
                s.begin(True, 'synthetic')
                with patch.object(ros_common, 'time', h.clock):
                    if scenario == 'before_request':
                        h.const_pos = False
                        h.landed = 2
                        h.publish()
                        h.landed = 1
                        h.publish()
                        self.assertIn('发出起飞请求前已离地', s.issue)
                        continue
                    def service():
                        h.landed = 2
                        h.publish()
                        self.assertFalse(s.ekf_problem())
                        h.clock.t += .6
                        h.landed = 1
                        h.publish()
                        h.landed = 2
                        h.clock.t += 1.41 if scenario == 'expires' else .4
                        h.publish()
                        if scenario in ('clears', 'reasserts'):
                            h.const_pos = False
                            h.publish()
                            self.assertFalse(s.ekf_problem())
                            if scenario == 'reasserts':
                                h.const_pos = True
                                h.publish()
                        elif scenario == 'invalid':
                            s.est.pos_vert_abs_status_flag = False
                            s.on_est(s.est)
                        elif scenario == 'stale':
                            s.est.header.stamp = rospy.Time.from_sec(rospy.Time.now().to_sec() - 2.1)
                        return True
                    self.assertTrue(h.runner.dispatch_takeoff(service))
                    self.assertEqual(bool(s.ekf_problem()), scenario != 'clears')

    def test_route_and_profile(self):
        h = self.harness()
        nav.profile(h.cfg)
        pts = np.array([p[:3] for p in nav.ROUTE])
        d = np.diff(np.vstack([[0,0,1], pts]), axis=0)
        np.testing.assert_array_equal(d, [[2,0,0],[0,-2,0],[0,0,1],[-2,0,0],[0,0,-1],[0,2,0]])
        self.assertEqual(sum(np.linalg.norm(x[:2]) for x in d), 8.)
        self.assertEqual(nav.HOLDS, (0.,0.,1.,0.,1.,2.))
        with self.assertRaises(ValueError):
            nav.profile(dict(h.cfg, takeoff_height=1.5))

    def test_initial_altctl_waits_for_posctl_then_runs_preflight(self):
        h = self.harness()
        h.mode = 'ALTCTL'
        h.publish()
        start = h.clock.t
        def inject():
            self.assertEqual(h.mode_calls, [])
            self.assertEqual(h.checked, [])
            if h.clock.t-start >= .5:
                h.mode = 'POSCTL'
                h.publish()
        h.inject = inject
        nav.wait_ground_ready(h.runner)
        h.inject = lambda: None
        self.assertGreaterEqual(h.clock.t-start, .5+nav.STARTUP_READY_STABLE)
        self.assertEqual(h.state.issue, '')
        self.assertTrue(h.runner.run_once())

    def test_warm_runner_waits_for_parent_and_continuously_healthy_inputs(self):
        h = self.harness()
        start = h.clock.t
        def inject():
            elapsed = h.clock.t - start
            h.mode = 'ALTCTL' if 2.1 < elapsed < 2.6 else 'POSCTL'
            h.publish()
        h.inject = inject
        nav.wait_ground_ready(h.runner, released=lambda: h.clock.t-start > 3.)
        self.assertGreaterEqual(h.clock.t-start, 2.6 + nav.STARTUP_READY_STABLE)
        self.assertFalse(h.mode_calls or h.prepare_takeoff_calls)

    def test_initial_altctl_timeout_does_not_send_flight_requests(self):
        h = self.harness()
        h.mode = 'ALTCTL'
        h.publish()
        with patch.object(nav, 'STARTUP_READY_TIMEOUT', .3):
            with self.assertRaisesRegex(nav.Stopped, 'ALTCTL'):
                nav.wait_ground_ready(h.runner)
        self.assertEqual(h.mode_calls, [])
        self.assertEqual(h.checked, [])
        self.assertEqual(h.prepare_takeoff_calls, 0)

    def test_startup_arming_is_latched_even_if_disarmed_again(self):
        h = self.harness()
        def inject():
            h.state.on_fcu(NS(connected=True, mode='POSCTL', armed=True))
            h.state.on_fcu(NS(connected=True, mode='POSCTL', armed=False))
        h.inject = inject
        with self.assertRaisesRegex(nav.Stopped, '启动等待期间已解锁'):
            nav.wait_ground_ready(h.runner)
        self.assertTrue(h.state.startup_armed)
        self.assertEqual(h.mode_calls, [])
        h.inject = lambda: None
        self.assertFalse(h.runner.run_once())

    def test_startup_mode_stability_window_resets(self):
        h = self.harness()
        start = h.clock.t
        def inject():
            dt = h.clock.t-start
            h.mode = 'ALTCTL' if dt < .2 or .8 <= dt < 1.2 else 'POSCTL'
            h.publish()
        h.mode = 'ALTCTL'
        h.publish()
        h.inject = inject
        nav.wait_ground_ready(h.runner)
        self.assertGreaterEqual(h.clock.t-start, 1.2+nav.STARTUP_READY_STABLE)
        self.assertEqual(h.mode_calls, [])

    def test_startup_in_air_never_waits_to_trigger_a_flight(self):
        h = self.harness()
        h.landed = 2
        h.publish()
        with self.assertRaisesRegex(nav.Stopped, '启动时不在地面'):
            nav.wait_ground_ready(h.runner)
        self.assertEqual(h.mode_calls, [])

    def test_mode_change_after_preflight_is_still_a_takeover(self):
        h = self.harness()
        def inject():
            if h.state.phase == 'WAIT_ARM':
                h.mode = 'ALTCTL'
                h.publish()
        h.inject = inject
        self.assertFalse(h.runner.run_once())
        self.assertIn('ALTCTL', h.runner.flight['reason'])
        self.assertEqual(h.mode_calls, [])

    def test_full_once_ground_constpos_height_gate_phase_records(self):
        h = self.harness()
        self.assertTrue(h.runner.run_once())
        self.assertEqual(len(h.client.goals), 6)
        self.assertEqual(h.prepare_takeoff_calls, 1)
        self.assertEqual(h.takeoff_calls, 1)
        self.assertEqual([x[1] for x in h.mode_calls], ['OFFBOARD'])
        self.assertEqual(h.land_calls, 1)
        self.assertGreaterEqual(h.mode_calls[0][0]-h.state.arm_at, 3.)
        self.assertGreaterEqual(h.client.goals[0][0]-h.climb_at if h.climb_at else
                                h.client.goals[0][0]+1000-h.runner.flight['takeoff_request_wall'], 2.6)
        self.assertEqual(h.runner.flight['end'], 'SUCCEEDED')
        self.assertEqual(h.runner.flight['touchdown_disarmed']['landed'], 1)
        self.assertFalse(h.runner.flight['touchdown_disarmed']['armed'])
        for i in (0,2):
            self.assertIn('TURN', [x['phase'] for x in h.runner.record['legs'][i]['phases']])
        self.assertIn('HOLD', [x['phase'] for x in h.runner.record['legs'][5]['phases']])
        with open(h.runner.flight_path) as f:
            self.assertEqual(json.load(f)['end'], 'SUCCEEDED')
        before = list(h.mode_calls)
        with self.assertRaises(nav.Stopped):
            h.runner.run_once()
        self.assertEqual(h.mode_calls, before)

    def test_startup_armed_or_wrong_ground_mode_rejected(self):
        for mode, armed in [('POSCTL',True), ('OFFBOARD',False), ('AUTO.LAND',False)]:
            with self.subTest(mode=mode, armed=armed):
                h = self.harness()
                h.mode, h.armed = mode, armed
                h.publish()
                self.assertFalse(h.runner.run_once())
                self.assertEqual(h.takeoff_calls, 0)
                self.assertEqual(h.mode_calls, [])

    def test_bad_origin_yaw_and_future_goal_bounds_rejected_before_arm(self):
        for position,yaw,translation in [([.31,0,0],0,[0,0,0]),([0,0,0],.18,[0,0,0]),
                                          ([0,0,0],0,[0,0,.2])]:
            with self.subTest(position=position,yaw=yaw):
                h = self.harness()
                h.position, h.yaw, h.translation = np.array(position,dtype=float), yaw, np.array(translation)
                h.publish()
                self.assertFalse(h.runner.run_once())
                self.assertEqual(h.prepare_takeoff_calls,0)
        h = self.harness()
        h.cfg['bounds_max']=[1.9,3,2.5]
        self.assertFalse(h.runner.run_once())
        self.assertEqual(h.prepare_takeoff_calls,0)

    def test_occupied_future_target_never_starts(self):
        h = self.harness()
        h.check_valid = False
        self.assertFalse(h.runner.run_once())
        self.assertEqual(h.mode_calls, [])

    def test_ground_map_unknown_waits_then_checks_every_target_before_arm(self):
        h = self.harness()
        original = h.runner.check
        replies = [NS(valid=False, reason='unknown footprint at 0,-.3,.8; no observed voxel below')]*2
        def check(path):
            return replies.pop(0) if replies else original(path)
        with patch.object(h.runner, 'check', side_effect=check):
            self.assertTrue(h.runner.run_once())
        checks = h.runner.flight['preflight_checks']
        self.assertEqual([x['valid'] for x in checks[:3]], [False, False, True])
        self.assertEqual([x['target_index'] for x in checks[2:]], list(range(7)))
        self.assertGreaterEqual(checks[2]['elapsed_s'], 1.)
        request = next(x['request'] for x in h.runner.flight['services']
                       if x['service'] == 'check_trajectory')
        self.assertEqual(request['frame_id'], 'drone_odom')
        self.assertEqual(len(request['positions']), 1)

    def test_persistent_unknown_stops_on_ground_with_target_diagnostics(self):
        h = self.harness()
        with patch.object(h.runner, 'check', return_value=NS(
                valid=False, reason='unknown footprint at 0,-.3,.8; no observed voxel below')):
            self.assertFalse(h.runner.run_once())
        checks = h.runner.flight['preflight_checks']
        elapsed = h.clock.time()-h.runner.flight['start_wall']
        self.assertGreaterEqual(elapsed, nav.PREFLIGHT_MAP_TIMEOUT)
        self.assertLess(elapsed, nav.PREFLIGHT_MAP_TIMEOUT+.6)
        self.assertGreaterEqual(checks[-1]['elapsed_s'], nav.PREFLIGHT_MAP_TIMEOUT-.6)
        self.assertIn('预计起飞终点', h.runner.flight['reason'])
        self.assertIn('no observed voxel below', h.runner.flight['reason'])
        self.assertEqual(h.prepare_takeoff_calls, 0)
        self.assertEqual(h.mode_calls, [])
        self.assertEqual(h.client.goals, [])

    def test_occupied_map_does_not_wait_or_retry(self):
        h = self.harness()
        with patch.object(h.runner, 'check', return_value=NS(
                valid=False, reason='occupied inflated footprint at 0,0,1')) as check:
            self.assertFalse(h.runner.run_once())
        self.assertEqual(check.call_count, 1)
        self.assertEqual(h.runner.flight['preflight_checks'][0]['elapsed_s'], 0.)
        self.assertEqual(h.mode_calls, [])

    def test_arming_during_map_wait_never_enters_offboard(self):
        h = self.harness()
        def inject():
            if h.state.phase == 'PREFLIGHT':
                h.armed = True
                h.publish()
        h.inject = inject
        with patch.object(h.runner, 'check', return_value=NS(valid=False, reason='unknown path center at 0,0,1')):
            self.assertFalse(h.runner.run_once())
        self.assertIn('预检未结束就解锁', h.runner.flight['reason'])
        self.assertEqual(h.mode_calls, [])

    def test_input_loss_during_map_wait_is_not_retried(self):
        h = self.harness()
        def inject():
            h.input_state = 'FAULT'
            h.publish()
        h.inject = inject
        with patch.object(h.runner, 'check', return_value=NS(valid=False, reason='unknown path center at 0,0,1')):
            self.assertFalse(h.runner.run_once())
        self.assertEqual(h.mode_calls, [])
        self.assertEqual(h.prepare_takeoff_calls, 0)

    def test_ground_movement_during_map_wait_stops(self):
        h = self.harness()
        def inject():
            h.position[0] = .08
            h.publish()
        h.inject = inject
        with patch.object(h.runner, 'check', return_value=NS(valid=False, reason='unknown path center at 0,0,1')):
            self.assertFalse(h.runner.run_once())
        self.assertIn('移动超过5 cm', h.runner.flight['reason'])
        self.assertEqual(h.mode_calls, [])

    def test_future_unknown_is_deferred_without_being_marked_free(self):
        h = self.harness()
        replies = [NS(valid=True)]*3 + [NS(valid=False, reason='unknown footprint at 2,-2,1')]
        def check(path):
            return replies.pop(0) if replies else NS(valid=True)
        with patch.object(h.runner, 'check', side_effect=check):
            self.assertTrue(h.runner.run_once())
        self.assertEqual([x['target_index'] for x in h.runner.flight['preflight_checks']], list(range(7)))
        deferred = h.runner.flight['deferred_ground_targets']
        self.assertEqual([x['target_index'] for x in deferred], [3])
        self.assertFalse(deferred[0]['valid'])
        self.assertEqual({x['leg'] for x in h.runner.flight['leg_coverage_checks']}, set(range(1,7)))

    def test_unknown_future_goal_observed_from_next_hold_point_then_completes(self):
        h = self.harness()
        def check(path):
            p = path.poses[0].pose.position
            missing = p.x > 1.5 and p.y < -1.5 and p.z < 1.5 and h.position[0] < 1.5
            return NS(valid=not missing, reason='unknown footprint; no observed voxel below' if missing else 'clear')
        with patch.object(h.runner, 'check', side_effect=check):
            self.assertTrue(h.runner.run_once())
        self.assertEqual([x['target_index'] for x in h.runner.flight['deferred_ground_targets']], [2])
        self.assertEqual(len(h.client.goals), 6)
        leg2 = next(x for x in h.runner.flight['leg_coverage_checks'] if x['leg'] == 2)
        self.assertGreater(leg2['hold_odom'][0], 1.5)
        self.assertTrue(leg2['valid'])

    def test_persistent_future_unknown_stops_at_previous_hold_without_sending_that_leg(self):
        h = self.harness()
        def check(path):
            p = path.poses[0].pose.position
            missing = p.x > 1.5 and p.y < -1.5 and p.z < 1.5
            return NS(valid=not missing, reason='unknown footprint; no observed voxel below' if missing else 'clear')
        with patch.object(h.runner, 'check', side_effect=check):
            self.assertFalse(h.runner.run_once())
        self.assertEqual(h.takeoff_calls, 1)
        self.assertEqual(len(h.client.goals), 1)
        self.assertEqual(h.land_calls, 0)
        self.assertIn('#2 目标包络等待', h.runner.flight['reason'])
        self.assertTrue(all(x['leg'] in (1,2) for x in h.runner.flight['leg_coverage_checks']))

    def test_known_future_obstacle_still_rejected_after_an_unknown_goal(self):
        h = self.harness()
        replies = [NS(valid=True)]*2 + [NS(valid=False, reason='unknown footprint')] + [
            NS(valid=False, reason='occupied inflated footprint')]
        with patch.object(h.runner, 'check', side_effect=replies):
            self.assertFalse(h.runner.run_once())
        self.assertIn('occupied inflated footprint', h.runner.flight['reason'])
        self.assertEqual(h.takeoff_calls, 0)
        self.assertEqual(h.mode_calls, [])

    def test_done_but_low_height_never_sends_route(self):
        h = self.harness()
        h.climb_converges=False
        h.inject = lambda: setattr(h, 'mode', 'POSCTL') if h.climb_at and h.clock.t - h.climb_at > 21 else None
        self.assertFalse(h.runner.run_once())
        self.assertEqual(h.client.goals, [])
        self.assertEqual([x[1] for x in h.mode_calls], ['OFFBOARD'])

    def test_stable_window_resets_on_height_excursion(self):
        h = self.harness()
        resets=[]
        def inject():
            if h.climb_at and 1.5 < h.clock.t-h.climb_at < 1.7:
                h.position[2]=.85
                h.publish()
                resets.append(h.clock.t)
        h.inject=inject
        self.assertTrue(h.runner.run_once())
        self.assertGreaterEqual(h.client.goals[0][0]-max(resets), 2.)

    def test_countdown_disarm_cancelled_no_offboard(self):
        h = self.harness()
        def inject():
            if h.state.phase=='COUNTDOWN':
                h.state.on_fcu(NS(connected=True,armed=False,mode='POSCTL'))
                h.state.on_fcu(NS(connected=True,armed=True,mode='POSCTL'))
        h.inject=inject
        self.assertFalse(h.runner.run_once())
        self.assertEqual(h.mode_calls,[])

    def test_takeover_and_input_loss_are_latched_on_recovery(self):
        for kind in ('mode','input','map'):
            with self.subTest(kind=kind):
                h=self.harness()
                def inject():
                    if h.client.state==1:
                        if kind=='mode':
                            h.state.on_fcu(NS(connected=True,armed=True,mode='POSCTL'))
                            h.state.on_fcu(NS(connected=True,armed=True,mode='OFFBOARD'))
                        elif kind=='input':
                            h.status('input_status',state='FAULT',reason='brief fault')
                            h.status('input_status',state='READY',reason='')
                        else:
                            h.state.on_result(String(json.dumps(dict(confirmed=True,map='wrong'))))
                            h.state.on_result(String(json.dumps(dict(confirmed=True,map='synthetic'))))
                h.inject=inject
                if kind == 'map':
                    self.assertTrue(h.runner.run_once(), h.runner.flight.get('reason'))
                    self.assertEqual(h.land_calls, 1)
                    continue
                self.assertFalse(h.runner.run_once())
                self.assertEqual(len(h.client.goals),1)
                self.assertEqual(h.client.cancelled,1)
                self.assertEqual(h.land_calls, 0)

    def test_map_reset_during_takeoff_detected_not_recaptured(self):
        h=self.harness()
        def inject():
            if h.climb_at and h.clock.t-h.climb_at>.2:
                h.translation[0]=.02
        h.inject=inject
        self.assertTrue(h.runner.run_once(), h.runner.flight.get('reason'))
        self.assertIn(('0139', 'D09', 'm'), {(e['code'], e['source'], e['unit']) for e in h.runner.flight['warnings']})
        self.assertEqual(h.runner.reference[1][0],0.)

    def test_leg_deadline_does_not_wait_125_seconds(self):
        h=self.harness()
        h.freeze_action=True
        start=h.clock.t
        h.inject = lambda: setattr(h, 'mode', 'POSCTL') if h.clock.t-start>28 else None
        self.assertFalse(h.runner.run_once())
        self.assertLess(h.clock.t-start,30)
        self.assertIn(('0811', 'D26', 's'), {(e['code'], e['source'], e['unit']) for e in h.runner.flight['warnings']})
        self.assertEqual(h.client.cancelled,1)

    def test_false_route_result_never_lands(self):
        h=self.harness()
        h.action_success=False
        self.assertFalse(h.runner.run_once())
        self.assertEqual(len(h.client.goals),1)
        self.assertEqual(h.land_calls, 0)

    def test_land_failure_and_no_disarm_timeout(self):
        for kind in ('service', 'disarm', 'touch'):
            with self.subTest(kind=kind):
                h = self.harness()
                h.land_accepts = kind != 'service'
                h.auto_disarm = kind != 'disarm'
                h.never_touch = kind == 'touch'
                h.inject = lambda: setattr(h, 'mode', 'POSCTL') if h.land_at and h.clock.t-h.land_at>41 else None
                self.assertFalse(h.runner.run_once())
                self.assertEqual(len(h.client.goals), 6)
                self.assertEqual(h.runner.flight['end'], 'ABORTED')
                self.assertEqual([x[1] for x in h.mode_calls], ['OFFBOARD'])
                self.assertEqual(h.land_calls, 1)
                if kind != 'service':
                    self.assertIn(('0819', 'D29', 's'), {(e['code'], e['source'], e['unit']) for e in h.runner.flight['warnings']})
                    self.assertIn('接管', h.runner.flight['reason'])

    def test_land_limit_failure_preserves_reason_and_never_retries(self):
        h=self.harness()
        def inject():
            if h.land_state == 'DESCENDING':
                h.land_state='STOPPED'
                h.status('gateway_status',state='FAULT',real_output=True,land='STOPPED',
                         reason='landing not detected at 0.10 m below ground after 2.0 s grace',
                         land_target_z=.02,land_ground_z=0.,land_limit_z=-.1,land_limit_reached=True)
        h.inject=inject
        self.assertFalse(h.runner.run_once())
        self.assertIn('landing not detected',h.runner.flight['reason'])
        self.assertTrue(h.runner.flight['stop_state']['land_limit_reached'])
        self.assertEqual(h.land_calls,1)
        self.assertEqual([x[1] for x in h.mode_calls],['OFFBOARD'])

    def test_velocity_press_status_and_diagnostics_do_not_abort_landing(self):
        h=self.harness()
        h.state.phase='LANDING';h.state.land_requested=True
        h.status('gateway_status',state='READY',real_output=True,land='PRESSING',
                 land_z_velocity_only=True,land_command_vz=-.35,land_disarm_requests=0)
        self.assertIsNotNone(h.state.land_confirmed_at)
        self.assertFalse(h.state.issue)
        snap=h.runner.snapshot()
        self.assertTrue(snap['land_z_velocity_only'])
        self.assertAlmostEqual(snap['land_command_vz'],-.35)

    def test_land_takeover_latched_does_not_reassert_modes(self):
        h = self.harness()
        def inject():
            if h.land_state == 'DESCENDING':
                h.state.on_fcu(NS(connected=True, armed=True, mode='POSCTL'))
                h.state.on_fcu(NS(connected=True, armed=True, mode='OFFBOARD'))
        h.inject = inject
        self.assertFalse(h.runner.run_once())
        self.assertEqual([x[1] for x in h.mode_calls], ['OFFBOARD'])
        self.assertEqual(h.land_calls, 1)

    def test_const_pos_before_the_landed_state_does_not_abort(self):
        h = self.harness()
        seen = {'done': False}
        def inject():
            # PX4 raises const_pos a moment before the landed state flips at touchdown.
            if h.land_state == 'DESCENDING' and h.position[2] <= .03 and not seen['done']:
                seen['done'] = True
                h.const_pos = True
                h.publish()
        h.inject = inject
        self.assertTrue(h.runner.run_once())
        self.assertTrue(seen['done'])

    def test_required_feedback_waits_then_recovers_or_stops_on_real_fault(self):
        for key in ('ext','fc_odom','fc_vel','fcu','odom','est','gateway_status'):
            with self.subTest(key=key):
                h=self.harness()
                def inject():
                    if h.climb_at:
                        if .35 < h.clock.t-h.climb_at < 3.0:
                            h.stale.add(key)
                        else:
                            h.stale.discard(key)
                h.inject=inject
                if key in ('ext','fc_odom','fc_vel','est'):
                    self.assertTrue(h.runner.run_once(), h.runner.flight.get('reason'))
                    self.assertIn({'ext':'0207', 'fc_odom':'0205', 'fc_vel':'0206', 'est':'0208'}[key], {w['code'] for w in h.runner.flight['warnings']})
                else:
                    self.assertFalse(h.runner.run_once())
                    self.assertEqual(h.client.goals,[])

    def test_airborne_disarm_is_not_complete_success(self):
        h = self.harness()
        h.never_touch = True
        h.inject = lambda: setattr(h, 'armed', False) if h.land_state == 'DESCENDING' else None
        self.assertFalse(h.runner.run_once())
        self.assertNotIn('touchdown_disarmed', h.runner.flight)

    def test_nonidentity_map_keeps_absolute_goals(self):
        h=self.harness()
        h.map_yaw=.4
        h.r=np.array([[math.cos(.4),-math.sin(.4),0],[math.sin(.4),math.cos(.4),0],[0,0,1]])
        h.yaw=-.4
        h.publish()
        self.assertTrue(h.runner.run_once())
        np.testing.assert_allclose(h.runner.record['goals_map'],np.array(nav.ROUTE)[:,:3])

    def test_return_drift_never_triggers_land(self):
        h=self.harness()
        def inject():
            if len(h.client.goals)==6 and h.client.state==3:
                h.position[0]=.2
                h.publish()
        h.inject=inject
        self.assertFalse(h.runner.run_once())
        self.assertEqual(h.land_calls, 0)

    def test_arbitrary_gateway_fault_never_cleared(self):
        h=self.harness()
        def inject():
            if h.client.state==1:
                h.status('gateway_status',state='FAULT',reason='alignment residual',real_output=True)
                h.status('gateway_status',state='READY',reason='',real_output=True)
        h.inject=inject
        self.assertFalse(h.runner.run_once())
        self.assertEqual(h.prepare_calls,[])
        self.assertEqual(h.land_calls, 0)

    def test_stalled_service_aborts_without_followup_or_retry(self):
        for name in ('check_trajectory', 'takeoff', 'set_mode', 'land'):
            with self.subTest(service=name):
                h = self.harness()
                release, calls = threading.Event(), []
                self.addCleanup(release.set)
                def stalled(*args, **kw):
                    calls.append(kw)
                    release.wait(5)
                    return NS(success=True, mode_sent=True, valid=True)
                if name == 'check_trajectory':
                    h.runner.check = lambda path: h.runner.service_call(name, stalled, path)
                elif name == 'takeoff':
                    h.runner.takeoff = lambda: h.runner.service_call(name, stalled)
                elif name == 'land':
                    h.runner.land_start = lambda: h.runner.service_call(name, stalled)
                else:
                    h.runner.set_mode = lambda **kw: h.runner.service_call(name, stalled, **kw)
                with patch.object(nav, 'SERVICE_TIMEOUT', .10):
                    self.assertFalse(h.runner.run_once())
                self.assertEqual(len(calls), 1)
                self.assertEqual(len(h.client.goals), 6 if name == 'land' else 0)
                self.assertIn('服务调用超时', h.runner.flight['reason'])
                with self.assertRaises(nav.Stopped):
                    h.runner.run_once()
                release.set()

    def test_offboard_heartbeat_during_entry_guard_uses_one_mode_snapshot(self):
        h = self.harness()
        original = h.fc.ext_fresh
        requests = []
        def request(**kw):
            requests.append(kw)
            return NS(mode_sent=True)
        h.runner.set_mode = request
        def heartbeat():
            if requests and h.state.phase == 'OFFBOARD_ENTRY' and h.state.offboard_entered_at is None:
                h.mode, h.gw = 'OFFBOARD', 'READY'
                h.state.on_fcu(NS(connected=True, armed=True, mode=h.mode))
            return original()
        with patch.object(h.fc, 'ext_fresh', side_effect=heartbeat):
            self.assertTrue(h.runner.run_once(), h.runner.flight.get('reason'))

    def test_offboard_entry_recovery_is_takeover_not_retry(self):
        h = self.harness()
        def mode_call(**kw):
            h.mode_calls.append((h.clock.t, kw['custom_mode']))
            for mode in ('OFFBOARD', 'POSCTL', 'OFFBOARD'):
                h.state.on_fcu(NS(connected=True, armed=True, mode=mode))
            return NS(mode_sent=True)
        h.runner.set_mode = lambda **kw: h.runner.service_call('set_mode', mode_call, **kw)
        self.assertFalse(h.runner.run_once())
        self.assertEqual(h.takeoff_calls, 0)
        self.assertEqual(len(h.mode_calls), 1)

    def test_invalid_telemetry_still_writes_abort_record(self):
        h = self.harness()
        def inject():
            if h.climb_at:
                h.position[0] = float('nan')
                h.publish()
        h.inject = inject
        self.assertFalse(h.runner.run_once())
        with open(h.runner.flight_path) as f:
            record = json.load(f)
        self.assertEqual(record['end'], 'ABORTED')
        self.assertIsNone(record['stop_state']['odom_position'])

    def test_cancel_failure_preserves_abort_record(self):
        h = self.harness()
        h.freeze_action = True
        h.client.cancel_goal = lambda: (_ for _ in ()).throw(RuntimeError('mock cancel transport'))
        self.assertFalse(h.runner.run_once())
        self.assertIn('取消请求异常', h.runner.flight['reason'])
        self.assertEqual(h.runner.flight['end'], 'ABORTED')

    def test_preview_never_constructs_flight_services(self):
        h = self.harness()
        args = NS(preview=True, delay=3., out=h.tmp.name)
        with patch.object(nav, 'arguments', return_value=args), \
                patch.object(rospy, 'ServiceProxy', side_effect=AssertionError('flight service constructed')), \
                patch.object(nav_global, 'serve', return_value=0) as serve:
            self.assertEqual(nav.main(), 0)
        self.assertEqual(serve.call_args[0][0], 'nav_test10_preview')
        runner_cls = serve.call_args[0][2]
        with self.assertRaises(ValueError):
            runner_cls(args, dict(h.cfg, yaw_rate_deg=30.), h.state, h, h.prepare, h.check, h.client)

    def test_main_loads_the_config_and_constructs_the_flight_runner(self):
        """Exercises the real (non-preview) main() body: no name may be missing there."""
        h = self.harness()
        cfg = dict(h.cfg)
        state_calls = {'est': 0}
        def est_problem():
            # The estimator stream comes up late on cold MAVROS/FCU starts (11-12 test10): stale, then fine.
            state_calls['est'] += 1
            state.fcu_at = h.clock.t
            return '飞控 /mavros/estimator_status 2 s 没更新' if state_calls['est'] <= 2 else ''
        state = NS(fcu=NS(armed=False, connected=True, mode='POSCTL'), initial_armed=False,
                   startup_armed=False, fcu_at=h.clock.t,
                   ekf_problem=est_problem, resting_only=lambda: False)
        client = Mock(); client.wait_for_server.return_value = True
        runner = Mock(); runner.inputs_problem.return_value = ''
        runner.run_once.return_value = True
        fc = Mock(); fc.ext_fresh.return_value = True
        fc.pos.return_value, fc.descent.return_value = np.zeros(3), 0.
        runner.s, runner.fc = state, fc
        args = NS(preview=False, delay=3., out=h.tmp.name, nav_config='')
        wanted = []
        with patch.object(nav, 'say') as say_mock, \
                patch.object(nav, 'arguments', return_value=args), \
                patch.object(rospy, 'init_node'), \
                patch.object(rospy, 'wait_for_service',
                             side_effect=lambda name, timeout=None: wanted.append(name)), \
                patch.object(rospy, 'has_param', return_value=True), \
                patch.object(rospy, 'get_param', return_value=cfg), \
                patch.object(rospy, 'Duration'), patch.object(rospy, 'ServiceProxy'), \
                patch.object(nav.actionlib, 'SimpleActionClient', return_value=client), \
                patch.object(nav, 'FullState', return_value=state), \
                patch.object(nav, 'Fc', return_value=fc), \
                patch.object(nav.tf2_ros, 'Buffer'), patch.object(nav.tf2_ros, 'TransformListener'), \
                patch.object(nav, 'FullRunner', return_value=runner) as ctor:
            self.assertEqual(nav.main(), 0)
        self.assertIn('/drone_nav/land', wanted)
        self.assertEqual(len(wanted), 6)
        self.assertGreaterEqual(state_calls['est'], 42)  # waited the 2 s stability window
        self.assertTrue(any('estimator_status' in str(c.args[0]) for c in say_mock.call_args_list))


if __name__=='__main__':
    unittest.main()
