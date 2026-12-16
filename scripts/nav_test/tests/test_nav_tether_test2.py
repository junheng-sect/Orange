"""Noetic message types and production flight runner, with synthetic FC, M65 and winch feedback."""
from contextlib import ExitStack, nullcontext
import math
import os
from pathlib import Path
import subprocess
import tempfile
from types import SimpleNamespace as NS
import unittest
from unittest.mock import Mock, patch

import numpy as np
import rospy
from geometry_msgs.msg import PoseStamped, TransformStamped
from nav_msgs.msg import Odometry
from drone_navigation import mission
from drone_navigation.msg import ExecuteRouteGoal, NavigationCommand

from test_nav_outdoor_full import Harness, ros_common
from test_nav_square import Clock
from test_tether_m65 import Vendor, m
import nav_tether_test2 as follow
import nav_indoor_takeoff_land as vertical
import tether_test2_entry as entry


class CoupledTests(unittest.TestCase):
    def test_tether_cleanup_requires_ground_evidence_even_after_chain_error(self):
        common = Path(follow.__file__).with_name('common.sh')
        script = """
source "$1"
NT_GROUND_CLEANUP=1
RUN_DIR=$2/run; OUT=$2; LOG=$2/log
PF_NAV=nav; PF_CAR=car; PF_RELOC=reloc; PF_FUSION=fusion; NT_DLL=0
child_pid() { [[ $1 == fusion ]]; }
sleep() { :; }; sync() { :; }; nt_archive_logs() { :; }
hr() { :; }; warn() { :; }; log() { :; }
probes=0
nt_ground_stop() { (( ++probes )); [[ $probes -ge 4 && $probes != 5 ]]; }
stop_child() { echo "$1:$probes"; }
finish 130  # signal while airborne (or stale): keep all children
echo "retained:$SHUTTING_DOWN"
finish 1 force  # internal failure: do not tear down or fall through before fresh ground state
echo resumed
"""
        with tempfile.TemporaryDirectory() as directory:
            run = subprocess.run(['bash', '-c', script, '_', str(common), directory],
                                 capture_output=True, text=True, timeout=5)
        self.assertEqual(run.returncode, 1, run.stderr)
        self.assertEqual(run.stdout.splitlines(), ['retained:0', 'nav:6', 'car:6', 'reloc:6', 'fusion:6'])

    def run_flight(self, stop_x, scenario='ok', yaw=.9, distance=1., odom_hook=None):
        st = ExitStack()
        owner_dir = st.enter_context(tempfile.TemporaryDirectory())
        st.enter_context(patch.dict(os.environ, ORANGE_WINCH_STATE_DIR=owner_dir))
        self.addCleanup(st.close)
        st.enter_context(patch.object(rospy, 'Publisher'))
        services = st.enter_context(patch.object(rospy, 'ServiceProxy', return_value=lambda **kw: NS(success=False)))
        st.enter_context(patch.object(vertical, 'MAP', 'synthetic'))

        def build(args, cfg, state, h, *services):
            args.frames, args.height, args.land_vel, args.hover = 'mock', 1., .10, 3.
            args.distance = distance
            cfg.update(vertical_test_guard=True, vertical_test_land_vel=.1, allow_unknown_above=False)
            for module in (m, vertical, follow, ros_common):
                st.enter_context(patch.object(module, 'time', h.clock))
            v = Vendor(h.clock, yaw=yaw, stop_x=stop_x, scenario=scenario)
            car = v.open()
            # Nonidentity car_map <- drone_map and a nonzero vehicle-relative takeoff offset.
            r = .4
            car_from_map = np.array([[math.cos(r),-math.sin(r),0, .56],
                                     [math.sin(r), math.cos(r),0,-.11], [0,0,1,0], [0,0,0,1]])
            h.yaw = yaw-r
            st.enter_context(patch.object(follow, 'open_trip', return_value=(car, dict(car_drone=car_from_map))))
            runner = follow.FollowFlight(args, cfg, state, h, *services)
            h.vendor = v
            return runner

        h = Harness(build)
        self.addCleanup(h.close)
        runner = h.runner
        h.anchor_calls = []

        def anchor(**request):
            h.anchor_calls.append(request)
            return NS(success=scenario != 'anchor_reject', message='anchor denied', applied_offset_m=.02)

        def pause(**request):
            h.land_state = 'PAUSED'
            return NS(success=True, message='hold')

        services.side_effect = lambda name, kind: {
            '/drone_nav/anchor_hold': anchor,
            '/drone_nav/pause_landing': pause,
        }.get(name, services.return_value)
        if scenario == 'retry':
            # Publish the session on every status, including service callbacks.
            publish = h.publish

            def with_session():
                publish()
                h.state.st['gateway_status'].update(
                    run_seq=7, stamp=rospy.Time.now().to_sec(), vertical_aborted=False,
                    land_session=len(h.prepare_calls), land_disarm_requests=0,
                    land_limit_reached=False, land_z_velocity_only=False)
            h.publish = with_session
        displaced = False
        def telemetry():
            nonlocal displaced
            if (scenario == 'roof_error' and not displaced and runner.step == '飞机前飞'
                    and h.client.goals and h.client.get_state() == 3):
                h.position[:2] += m.rotate([.045, 0.], h.yaw)
                displaced = True
            h.vendor.sample()
            status = NS(_connection_header={'anchor_mode':'car'}, transport='tcp', header=NS(stamp=rospy.Time.now()),
                        enabled=True, input_valid=True, command_valid=True, mode='LOW', communication_error='',
                        last_send_time=rospy.Time.now(), last_sent_duty=0., reason='')
            if scenario == 'winch_fault' and runner.car.motion_at is not None:
                status.mode = 'FAULT'
            runner.on_winch(status)
            if scenario == 'manual_winch' and runner.car.sent and not displaced:
                owner = runner.winch_owner
                owner.command('take', 'a'*64, owner.read()['revision'])
                displaced = True
            if scenario == 'takeover' and runner.car.sent:
                h.mode = 'POSCTL'
            h.state.st['gateway_status'].update(vertical_test_height=1., vertical_test_land_vel=.10, run_seq=7)
            if scenario == 'retry':
                if h.land_state == 'DESCENDING' and h.land_calls == 1 and h.clock.t - h.land_at > 1.6:
                    h.position[0] = runner.landing_goal[0] + .081
                    h.publish()
            if odom_hook is not None:
                odom_hook(h)
        h.inject = telemetry
        h.clock.hook = h.tick
        h.publish()
        telemetry()
        result = runner.run_once()
        self.assertNotIn('/tether_winch_control/set_enabled', [call.args[0] for call in services.call_args_list])
        return h, result

    def test_rotated_vehicle_coasts_then_corrects_and_lands(self):
        h, result = self.run_flight(.94)
        self.assertTrue(result, h.runner.flight.get('reason'))
        car = h.runner.car
        self.assertEqual(car.report['goal_attempts'], 1)
        self.assertEqual(len(h.client.goals), 2)
        self.assertEqual([goal.roof_alignment for _, goal in h.client.goals], [False, True])
        waited = h.runner.flight['forward_settled_wall'] - h.runner.record['legs'][0]['hold_end_wall']
        self.assertGreaterEqual(waited, 1.)
        self.assertLess(waited, 1.1)
        self.assertGreater(h.land_at-h.vendor.still_at, 3.)
        anchor, = h.runner.flight['landing_anchor']
        np.testing.assert_allclose(anchor['target_xy_odom'], h.runner.landing_goal[:2])
        self.assertEqual(anchor['yaw_odom'], h.runner.home_yaw)
        self.assertGreater(anchor['wall'], h.prepare_calls[-1])
        self.assertGreaterEqual(h.runner.flight['land_service_wall'] - anchor['wall'], 1. - 1e-9)
        self.assertEqual([e['service'] for e in h.runner.flight['services'][-3:]], ['prepare', 'anchor_hold', 'land'])
        self.assertEqual(h.land_calls, 1)
        self.assertAlmostEqual(car.report['stop_error_m'], .06)
        np.testing.assert_allclose(h.runner.landing_goal[:2],
                                   .94*np.array([math.cos(h.yaw), math.sin(h.yaw)]), atol=1e-6)

    def test_roof_descent_drift_repeats_only_landing(self):
        h, success = self.run_flight(1., 'retry')
        self.assertTrue(success, h.runner.flight.get('reason'))
        self.assertEqual((h.takeoff_calls, h.land_calls), (1, 2))
        self.assertEqual(h.runner.car.report['goal_attempts'], 1)
        self.assertEqual([a['result'] for a in h.runner.flight['landing_attempts']], ['drift', 'landed'])

    def test_anchor_rejection_aborts_before_land(self):
        h, result = self.run_flight(.94, scenario='anchor_reject')
        self.assertFalse(result)
        self.assertIn('锚定车顶降落靶心失败：anchor denied', h.runner.flight['reason'])
        self.assertEqual(len(h.anchor_calls), 1)
        self.assertEqual(h.land_calls, 0)

    def test_reconstructs_off_center_touchdown_with_car_rotation_and_map_tilt(self):
        runner = object.__new__(follow.FollowFlight)
        tilt = .05
        c, s = math.cos(tilt), math.sin(tilt)
        runner.car_from_odom = np.array([[c, 0., s, .6], [0., 1., 0., -.3],
                                         [-s, 0., c, 0.], [0., 0., 0., 1.]])
        runner.home = np.array([.2, -.1, .35])
        runner.a = NS(height=.7)
        runner.roof_offset = np.array([.18, -.07])
        car = np.array([1.2, .4, math.pi/2])
        target = runner.target_above(car)
        at_touchdown = runner.car_from_odom @ np.r_[target[:2], runner.home[2], 1.]
        np.testing.assert_allclose(at_touchdown[:2], [1.27, .58])
        self.assertAlmostEqual(target[2], 1.05)

    def test_no_correction_when_already_aligned(self):
        h, result = self.run_flight(1., yaw=-1.7)
        self.assertTrue(result, h.runner.flight.get('reason'))
        self.assertEqual(len(h.client.goals), 1)
        self.assertGreaterEqual(h.land_at-h.vendor.still_at, 3.)
        self.assertEqual(h.land_calls, 1)

    def test_forward_settle_restarts_after_speed_spike(self):
        def interrupt(h):
            if h.runner.step != '飞机前飞' or not h.runner.record['legs']:
                return
            start = h.runner.record['legs'][0].get('hold_end_wall')
            if start is None:
                return
            elapsed = h.clock.time() - start
            odom = h.state.odom
            odom.pose.pose.position.x = h.runner.forward_goal[0] + .10
            odom.twist.twist.linear.y = .11 if .40 <= elapsed < .60 else .10

        h, success = self.run_flight(1., odom_hook=interrupt)
        self.assertTrue(success, h.runner.flight.get('reason'))
        waited = h.runner.flight['forward_settled_wall'] - h.runner.record['legs'][0]['hold_end_wall']
        self.assertGreaterEqual(waited, 1.60)
        self.assertLess(waited, 1.72)
        self.assertEqual(h.runner.car.report['goal_attempts'], 1)

    def test_forward_timeout_withholds_car_goal(self):
        def miss(h):
            if h.runner.step == '飞机前飞' and h.client.goals and h.client.get_state() == 3:
                h.state.odom.pose.pose.position.x = h.runner.forward_goal[0] + .101
                if any(e['source'] == 'D27' for e in h.runner.journal.warnings.summary()):
                    h.mode = 'POSCTL'

        h, success = self.run_flight(1., odom_hook=miss)
        self.assertFalse(success)
        event = next(w for w in h.runner.flight['warnings'] if w['source'] == 'D27')
        self.assertEqual((event['code'], event['unit'], event['limit']), ('0828', 's', 10.))
        self.assertGreaterEqual(event['actual'], event['limit'])
        self.assertAlmostEqual(event['detail']['xy_mm'], 101.)
        waited = h.runner.flight['end_wall'] - h.runner.record['legs'][0]['hold_end_wall']
        self.assertAlmostEqual(waited, 10., delta=.1)
        self.assertEqual(h.runner.car.report['goal_attempts'], 0)
        self.assertEqual(h.land_calls, 0)

    def test_drone_at_follow_limits_can_continue(self):
        samples = []
        def at_limit(h):
            if h.runner.step == '小车跟进' and h.runner.car.motion_at is not None and h.vendor.still_at is None:
                h.state.odom.pose.pose.position.x = h.runner.forward_goal[0] - .15
                h.state.odom.twist.twist.linear.z = .20
                samples.append(h.clock.t)

        h, success = self.run_flight(1., odom_hook=at_limit)
        self.assertTrue(samples)
        self.assertTrue(success, h.runner.flight.get('reason'))

    def test_drone_outside_follow_limits_is_offline(self):
        for limit in ('position', 'speed'):
            with self.subTest(limit=limit):
                def violate(h):
                    if h.runner.car.motion_at is None or h.runner.step != '小车跟进':
                        return
                    if limit == 'position':
                        h.state.odom.pose.pose.position.x = h.runner.forward_goal[0] - .151
                    else:
                        h.state.odom.twist.twist.linear.x = .201

                h, success = self.run_flight(1., odom_hook=violate)
                self.assertTrue(success, h.runner.flight.get('reason'))
                self.assertNotIn('S04', {w['source'] for w in h.runner.flight['warnings']})
                self.assertEqual(h.land_calls, 1)

    def test_roof_boundary_and_speed_on_final_hold(self):
        ready_at = None

        def hover(h):
            nonlocal ready_at
            if h.runner.step == '停车对准':
                v = h.state.odom.twist.twist.linear
                v.y = .10
                if h.gw == 'READY':
                    if ready_at is None:
                        ready_at = h.clock.t
                    if .5 <= h.clock.t - ready_at < .7:
                        v.y = .11

        h, success = self.run_flight(.95, yaw=0., odom_hook=hover)
        self.assertTrue(success, h.runner.flight.get('reason'))
        self.assertEqual(len(h.client.goals), 1)
        self.assertGreaterEqual(h.land_at - ready_at, 1.7)
        self.assertLess(h.land_at - ready_at, 1.85)
        self.assertEqual(h.land_calls, 1)

    def check_short_goal_settle(self, roof_alignment, early_error, early_speed):
        clock = Clock()
        task = Mock()
        task.c = dict(map_id='mock', allow_short_goals=True, bounds_min=[-1,-1,0], bounds_max=[1,1,2])
        task.ready = True
        task.motion_blocked = False
        task.executor_state = {}
        task.checked_targets.side_effect = lambda *args: mission.Mission.checked_targets(task, *args)
        task.map_ok.return_value = True
        task.check.return_value.valid = True
        task.server.is_preempt_requested.return_value = False
        transform = TransformStamped()
        transform.transform.rotation.w = 1.
        task.buf.lookup_transform.return_value = transform
        task.odom = Odometry()
        task.odom.pose.pose.orientation.w = 1.
        task.odom.pose.pose.position.z = .7
        goal = PoseStamped()
        goal.header.frame_id = 'drone_map'
        goal.pose.orientation.w = 1.
        goal.pose.position.x, goal.pose.position.z = .06, .7
        route = ExecuteRouteGoal(map_id='mock', waypoints=[goal], roof_alignment=roof_alignment)
        task.command = NavigationCommand(terminal=True, position=goal.pose.position)
        start = clock.t

        def feedback():
            stamp = rospy.Time.from_sec(clock.time())
            transform.header.stamp = task.command.header.stamp = task.odom.header.stamp = stamp
            task.gw_at = task.odom_at = clock.t
            if clock.t-start > 5.:
                raise AssertionError('模拟航点超时，未满足预期放行条件')
            if task.goal_pub.publish.called:
                if clock.t - start < 1.5:
                    task.odom.pose.pose.position.x = goal.pose.position.x + early_error
                    task.odom.twist.twist.linear.x = early_speed
                else:
                    task.odom.pose.pose.position.x = goal.pose.position.x
                    task.odom.twist.twist.linear.x = .05

        clock.hook = feedback
        with patch.object(mission, 'time', clock), patch.object(ros_common, 'time', clock), \
                patch.object(rospy.Time, 'now', side_effect=lambda: rospy.Time.from_sec(clock.time())), \
                patch.object(rospy, 'is_shutdown', return_value=False):
            feedback()
            task.odom.twist.twist.linear.x = .08
            mission.Mission.execute_route(task, route)
            task.abort.assert_called_once_with('short goal requires a settled start at <=0.05 m/s')
            task.goal_pub.publish.assert_not_called()
            task.abort.reset_mock()
            task.odom.twist.twist.linear.x = .05
            mission.Mission.execute_route(task, route)
        task.abort.assert_not_called()
        task.server.set_succeeded.assert_called_once()
        return clock.t - start

    def test_short_roof_correction_uses_wider_finish_tolerances(self):
        elapsed = self.check_short_goal_settle(True, .045, .08)
        self.assertGreaterEqual(elapsed, 1.)
        self.assertLess(elapsed, 1.1)

    def test_short_roof_correction_waits_when_either_finish_tolerance_is_exceeded(self):
        for error, speed in ((.051, .08), (.045, .081)):
            with self.subTest(error=error, speed=speed):
                self.assertGreaterEqual(self.check_short_goal_settle(True, error, speed), 2.5)

    def test_other_short_goals_require_default_finish_tolerances(self):
        for error, speed in ((.045, .05), (.03, .08)):
            with self.subTest(error=error, speed=speed):
                self.assertGreaterEqual(self.check_short_goal_settle(False, error, speed), 2.5)

    def test_hand_push_rejected_before_takeoff_or_car_goal(self):
        h, result = self.run_flight(1., scenario='hand_push')
        self.assertFalse(result)
        self.assertIn('自由手推', h.runner.flight['reason'])
        self.assertEqual(h.takeoff_calls, 0)
        self.assertFalse(any(f['op'] == 'publish' for f in h.vendor.frames))

    def test_detour_rejected_before_unlock_and_rechecked_before_car_motion(self):
        for stage in ('preflight', 'navigation'):
            with self.subTest(stage=stage):
                h, result = self.run_flight(1., scenario='detour_' + stage)
                self.assertFalse(result)
                self.assertIn('厂家路径绕行', h.runner.flight['reason'])
                car = h.runner.car
                self.assertEqual(car.report['goal_attempts'], 0)
                self.assertGreater(car.report['plans'][stage]['lateral_m'], m.PLAN_LATERAL_LIMIT)
                self.assertEqual(h.land_calls, 0)
                queries = [f['id'] for f in h.vendor.frames if f['op'] == 'call_service']
                self.assertEqual(queries[0], 'test2-plan-preflight')
                if stage == 'preflight':
                    self.assertEqual(len(queries), 1)
                    self.assertEqual(h.takeoff_calls, 0)
                    self.assertFalse(any(f['op'] == 'publish' for f in h.vendor.frames))
                else:
                    self.assertEqual(queries[1:], ['test2-plan-navigation'])
                    self.assertEqual(h.takeoff_calls, 1)
                    self.assertTrue(h.runner.winch.enabled)

    def test_shared_distance_sets_both_goals_in_their_respective_frames(self):
        for distance in (.5, 1.4):
            with self.subTest(distance=distance):
                h, result = self.run_flight(distance, distance=distance)
                self.assertTrue(result, h.runner.flight.get('reason'))
                car = h.runner.car
                np.testing.assert_allclose(car.goal[:2] - car.start[:2],
                                           m.rotate([distance, 0.], car.start[2]))
                goal = h.client.goals[0][1].waypoints[0].pose.position
                np.testing.assert_allclose([goal.x, goal.y], m.rotate([distance, 0.], h.yaw))
                self.assertEqual(h.runner.flight['parameters']['distance'], distance)
                self.assertEqual(car.report['distance_m'], distance)
                self.assertEqual(car.report['goal_attempts'], 1)
                self.assertEqual(h.land_calls, 1)

    def test_locked_prewind_handoff_to_car_anchor(self):
        with ExitStack() as st:
            car, lock, check_fcu = Mock(), Mock(), Mock()
            st.enter_context(patch.object(entry, 'startup_lock', return_value=nullcontext(lock)))
            st.enter_context(patch.object(entry, 'prewind_guard', return_value=nullcontext(check_fcu)))
            st.enter_context(patch.object(entry, 'resolve_winch_config', return_value=('127.0.0.1', 18081)))
            st.enter_context(patch.object(entry, 'probe_fixed_winch'))
            st.enter_context(patch.object(entry, 'open_trip', return_value=(car, {})))
            pulse = st.enter_context(patch.object(entry, 'prewind', side_effect=lambda client, duty, check: check()))
            st.enter_context(patch.object(entry.os, 'dup2'))
            launch = st.enter_context(patch.object(entry.os, 'execve'))
            entry.start_fusion('frames.yaml', ['--bag-prefix', 'tether_test2'])
            self.assertEqual(pulse.call_args[0][1], 220)
            car.capture.assert_called_once()
            car.check.assert_called_once()
            check_fcu.assert_called_once()
            car.close.assert_called_once()
            fusion, argv, env = launch.call_args[0]
            self.assertEqual(Path(fusion), entry.ROOT/'scripts/legacy/fusion.sh')
            self.assertEqual(argv[1:], ['--winch-car', '--bag-prefix', 'tether_test2'])
            self.assertEqual(env['WINCH_PORT'], '18081')
            self.assertEqual(env['ORANGE_FUSION_INHERITED_LOCK'], '1')

    def test_winch_warnings_and_roof_correction_keep_trip(self):
        for scenario, stop_x in [('manual_winch', 1.), ('winch_fault', 1.), ('roof_error', .92)]:
            with self.subTest(scenario=scenario):
                h, success = self.run_flight(stop_x, scenario)
                self.assertTrue(success, h.runner.flight.get('reason'))
                self.assertEqual(h.land_calls, 1)
                if scenario == 'manual_winch':
                    self.assertNotIn('J17', {w['source'] for w in h.runner.flight['warnings']})
                    self.assertEqual([e['source'] for e in h.runner.flight['fault_summary']['manual_events']], ['J17'])
                elif scenario == 'winch_fault':
                    self.assertIn(('0907', 'J16'), {(w['code'], w['source']) for w in h.runner.flight['warnings']})

    def test_rejects_bad_landing_or_interruption(self):
        for scenario, stop_x in [('ok', 1.12), ('disconnect', 1.), ('old_only', 1.),
                                 ('takeover', 1.)]:
            with self.subTest(scenario=scenario):
                h, success = self.run_flight(stop_x, scenario)
                self.assertFalse(success)
                self.assertEqual(h.land_calls, 0)
                self.assertEqual(h.runner.car.report['goal_attempts'], 1)
                self.assertFalse(h.runner.permit.publish.call_args[0][0])
                self.assertIn('停车', h.runner.flight['car_abort_stop'])


if __name__ == '__main__':
    unittest.main()
