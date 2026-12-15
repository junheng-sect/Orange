"""Static-car four-point flight against the SDK with synthetic ROS telemetry."""
from contextlib import ExitStack
import json
import math
from pathlib import Path
import subprocess
import threading
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import numpy as np
import rospy
from std_msgs.msg import String

from test_nav_outdoor_full import Harness, ros_common
from mission_sdk import CarMotionClient, CarSkill, DroneSkill, FlightJournal, MissionAbort
from mission_sdk import car as car_sdk
import nav_indoor_takeoff_land as vertical
import nav_tether_test3 as four


class FourPointHarness(Harness):
    def publish(self):
        # The shared FC mock rises by 1 m. Limit it to this trip's configured height.
        if hasattr(self, 'mode') and self.state.phase == 'TAKEOFF':
            self.position[2] = min(self.position[2], self.climb_height)
        super().publish()
        if hasattr(self, 'mode'):
            self.state.st['gateway_status'].update(vertical_test_height=self.cfg['takeoff_height'],
                                                   vertical_test_land_vel=.10, run_seq=7)


class FourPointFlightFixture:
    def flight(self, scenario='', *, mission_factory=None, extra_telemetry=None, reject_anchor=None, **params):
        scope = ExitStack()
        self.addCleanup(scope.close)
        scope.enter_context(patch.object(vertical, 'MAP', 'synthetic'))
        backend = CarMotionClient.__new__(CarMotionClient)
        backend.lock = threading.RLock()
        backend.start = None
        backend.status = None
        backend.expected_map_id = 'synthetic M65'
        backend.stop_and_verify = Mock(return_value='已复核停车')
        backend.close = Mock()
        backend.checked_plan = Mock()
        backend.navigate = Mock()
        winch = Mock()
        winch.problem.return_value = ''
        recorder = Mock()
        callback = Mock()
        say = Mock()
        height = params.pop('height', .50)

        def build(args, cfg, state, h, prepare, check, client, fc, prepare_takeoff, takeoff, land, set_mode):
            cfg.update(takeoff_height=height, vertical_test_guard=True, vertical_test_land_vel=.10,
                       allow_unknown_above=False, bounds_min=[-4., -4., -.2], bounds_max=[4., 4., 2.5])
            h.climb_height = height - .015 if scenario == 'short_climb' else height
            h.translation = np.array([.31, -.32, .55 if scenario == 'high_roof' else .489])
            h.map_yaw, h.yaw = math.pi / 6, -.4
            c, s = math.cos(h.map_yaw), math.sin(h.map_yaw)
            h.r = np.array([[c, -s, 0.], [s, c, 0.], [0., 0., 1.]])
            journal = FlightJournal(clock=h.clock)
            h.anchor_calls = []

            def anchor(**request):
                h.anchor_calls.append(request)
                offset = float(np.linalg.norm(h.position[:2] - [request['x_odom'], request['y_odom']]))
                accepted = len(h.anchor_calls) != reject_anchor
                return SimpleNamespace(success=accepted, message='anchor denied', applied_offset_m=offset)

            drone = DroneSkill(cfg, state, h, fc, prepare=prepare, check=check, client=client,
                               prepare_takeoff=prepare_takeoff, takeoff=takeoff, land=land, set_mode=set_mode,
                               anchor_hold=anchor, journal=journal, clock=h.clock, say_fn=say)
            drone.sample_param = Mock(return_value=None)
            if scenario == 'unknown':
                def check_future(path):
                    result = check(path)
                    if len(h.checked) > 1:
                        result.valid, result.reason = False, 'unknown footprint'
                    return result
                drone._check_srv = check_future
            scope.enter_context(patch.object(ros_common, 'time', h.clock))
            scope.enter_context(patch.object(car_sdk, 'time', h.clock))
            car = CarSkill(backend, dict(car_drone=np.eye(4)))
            options = dict(drone=drone, car=car, winch=winch, recorder=recorder, height=height,
                           out_dir=h.tmp.name, clock=h.clock, on_waypoint=callback, say_fn=say, **params)
            if mission_factory is not None:
                return mission_factory(h, scope, options)
            return four.TetherFourPointMission(**options)

        h = FourPointHarness(build)
        self.addCleanup(h.close)
        mission = h.runner
        car_yaw = h.map_yaw + h.yaw + math.pi / 2
        corrected = False

        def telemetry():
            nonlocal corrected
            route = h.state.phase == 'ROUTE'
            moving = route and scenario == 'moving'
            fault = route and scenario == 'car_fault'
            unconfirmed = route and scenario == 'stop_unconfirmed'
            backend._on_status(String(json.dumps(dict(error_policy_version=4,
                online=True, drive_mode_ok=scenario != 'motor_locked', stopped=not moving,
                allow_landing=not (moving or scenario == 'deny_landing'),
                state='STOP_UNCONFIRMED' if unconfirmed else 'FAULT' if fault else 'READY',
                error='测试故障' if fault else '', map_ok=True, localized=True, map_id='synthetic M65',
                pose_xyyaw=[.06 if route and scenario == 'car_shift' else 0.,
                            0., car_yaw + (math.radians(6) if route and scenario == 'car_yaw' else 0.)],
            ))))
            if route and scenario == 'winch_fault':
                winch.guard.side_effect = MissionAbort('绞盘故障')
            if route and scenario in ('low', 'high'):
                h.position[2] = .19 if scenario == 'low' else 1.22
                h.publish()
            if (scenario == 'correction' and len(h.client.goals) == 5
                    and h.client.get_state() == 3 and not corrected):
                corrected = True
                h.position[0] += .06
                h.publish()
            if scenario == 'resettle' and route and len(h.prepare_calls) == 5:
                after_prepare = h.clock.t - h.prepare_calls[-1]
                outside = 1.55 <= after_prepare <= 1.75
                h.position[0] = mission.home[0] + (.051 if outside else 0.)
                if outside:
                    h.last_alignment_excursion = h.clock.time()
                h.publish()
            if h.state.phase == 'LANDING' and scenario in ('drift_ok', 'drift_abort'):
                h.position[0] = mission.home[0] + (.06 if scenario == 'drift_ok' else .081)
                h.publish()
            if h.state.phase == 'LANDING' and h.landed == 1 and not h.armed and scenario != 'no_posctl':
                h.mode = 'POSCTL'
                h.publish()
            if extra_telemetry is not None:
                extra_telemetry(h, backend, winch)

        h.inject = telemetry
        h.publish()
        telemetry()
        ok = mission.run_once()
        backend.navigate.assert_not_called()
        backend.checked_plan.assert_not_called()
        recorder.close.assert_called_once()
        return h, backend, winch, callback, say, ok


class FourPointTests(FourPointFlightFixture, unittest.TestCase):
    def test_four_shelf_holds_and_roof_return_with_perpendicular_car(self):
        h, car, _, callback, say, ok = self.flight('correction', low_z=.90, hold_s=.40)
        journal = h.runner.journal
        self.assertTrue(ok, journal.flight.get('reason'))
        self.assertEqual(len(h.client.goals), 6)
        self.assertEqual(len(journal.flight['preflight_checks']), 6)
        self.assertAlmostEqual(car._last_distance, 0.)
        self.assertAlmostEqual(journal.flight['roof_yaw_offset_deg'], -90.)
        self.assertEqual(h.land_calls, 1)
        self.assertEqual(journal.record['end'], 'SUCCEEDED')
        self.assertGreaterEqual(journal.flight['posctl_confirmed_wall'], journal.flight['landed_wall'])
        legs = journal.record['legs']
        for i, (name, xyz) in enumerate(four.load_tether_four_point_route(.90)):
            self.assertEqual(legs[i]['direction'], name)
            np.testing.assert_allclose(legs[i]['goal_map'], xyz)
            self.assertAlmostEqual(legs[i]['goal_yaw_map_deg'], -89.5)
            self.assertAlmostEqual(legs[i]['hold_elapsed_s'], .40)
            self.assertEqual(callback.call_args_list[i].args, (name, xyz))
        self.assertEqual(callback.call_count, 4)
        np.testing.assert_allclose(legs[4]['goal_map'], [.31, -.32, .90])
        self.assertAlmostEqual(legs[4]['goal_yaw_map_deg'], math.degrees(h.map_yaw - .4))
        self.assertEqual(legs[5]['direction'], '车顶落点微调')
        say.assert_any_call('[ OK ] 本趟小车已复核停车，允许车顶下降')
        self.assertGreaterEqual(journal.flight['land_service_wall'] - legs[5]['end_wall'], 1.)
        anchor, = journal.flight['landing_anchor']
        np.testing.assert_allclose(anchor['target_xy_odom'], h.runner.home[:2], atol=1e-12)
        self.assertAlmostEqual(anchor['yaw_odom'], h.runner.home_yaw)
        self.assertGreater(anchor['wall'], h.prepare_calls[-1])
        self.assertGreaterEqual(journal.flight['land_service_wall'] - anchor['wall'], 1. - 1e-9)
        self.assertEqual([event['service'] for event in journal.flight['services'][-3:]],
                         ['prepare', 'anchor_hold', 'land'])
        car.stop_and_verify.assert_not_called()

    def test_anchor_rejection_aborts_before_land(self):
        h, _, _, _, _, ok = self.flight(reject_anchor=1)
        self.assertFalse(ok)
        self.assertIn('锚定车顶降落靶心失败：anchor denied', h.runner.journal.flight['reason'])
        self.assertEqual(len(h.anchor_calls), 1)
        self.assertEqual(h.land_calls, 0)

    def test_other_car_tasks_keep_default_yaw_guard(self):
        car = CarSkill(None, dict(car_drone=np.eye(4)))
        car.bind_drone_frame((np.eye(3), np.zeros(3)))
        with self.assertRaisesRegex(MissionAbort, '车机起飞航向不一致'):
            car.capture_roof_offset([.1, 0., 0.], math.pi / 2, [0., 0., 0.])
        np.testing.assert_allclose(
            car.capture_roof_offset([.1, 0., 0.], math.pi / 2, [0., 0., 0.], max_yaw_diff_deg=None),
            [.1, 0.],
        )
        self.assertAlmostEqual(car.roof_yaw_offset, math.pi / 2)

    def test_ground_rejects_low_target_lock_and_unknown_map_cell(self):
        for scenario, params, reason in (
            ('high_roof', dict(low_z=.75), '须高于车顶至少 0.25 m'),
            ('motor_locked', {}, '电机锁'),
            ('unknown', {}, 'unknown footprint'),
        ):
            with self.subTest(scenario=scenario):
                h, car, winch, _, _, ok = self.flight(scenario, **params)
                self.assertFalse(ok)
                self.assertIn(reason, h.runner.journal.flight['reason'])
                self.assertEqual(h.takeoff_calls, 0)
                car.stop_and_verify.assert_called_once()
                winch.publish_permit.assert_called_once_with(False)

    def test_runtime_height_car_and_winch_failures_revoke_permit_and_stop(self):
        for scenario, reason in (
            ('low', '低于车顶'), ('high', '超过室内地图限高'),
            ('moving', '未保持停车'), ('car_shift', '偏移超过'), ('car_yaw', '偏移超过'),
            ('car_fault', 'M65 故障'), ('stop_unconfirmed', 'STOP_UNCONFIRMED'), ('winch_fault', '绞盘故障'),
            ('deny_landing', '禁止自动下降'),
        ):
            with self.subTest(scenario=scenario):
                h, car, winch, _, _, ok = self.flight(scenario, hold_s=.05)
                self.assertFalse(ok)
                self.assertIn(reason, h.runner.journal.flight['reason'])
                self.assertEqual(h.land_calls, 0)
                car.stop_and_verify.assert_called_once()
                winch.publish_permit.assert_called_once_with(False)

    def test_slow_descent_uses_eighty_mm_and_records_peak(self):
        for scenario, expected, peak in [('drift_ok', True, .06), ('drift_abort', False, .081)]:
            with self.subTest(scenario=scenario):
                h, car, winch, _, _, ok = self.flight(scenario, hold_s=.05)
                self.assertEqual(ok, expected, h.runner.journal.flight.get('reason'))
                self.assertEqual(h.land_calls, 1)
                self.assertAlmostEqual(h.runner.journal.flight['landing_max_xy_error_m'], peak)
                if not expected:
                    self.assertIn('未确认可暂停', h.runner.journal.flight['reason'])
                    self.assertEqual(h.runner.journal.flight['fault_summary']['retry_count'], 0)
                    self.assertAlmostEqual(h.runner.journal.flight['landing_attempts'][0]['error_m'], peak)
                    car.stop_and_verify.assert_called_once()
                    winch.publish_permit.assert_called_once_with(False)

    def test_fifty_mm_alignment_requires_a_new_continuous_second_after_drift(self):
        h, _, _, _, _, ok = self.flight('resettle', hold_s=.05)
        self.assertTrue(ok, h.runner.journal.flight.get('reason'))
        self.assertGreaterEqual(h.runner.journal.flight['land_service_wall'] - h.last_alignment_excursion, 1.)

    def test_touchdown_without_posctl_confirmation_does_not_report_closed_loop(self):
        h, _, _, _, _, ok = self.flight('no_posctl', hold_s=.05)
        self.assertTrue(ok)
        self.assertNotIn('posctl_confirmed_wall', h.runner.journal.flight)
        self.assertIn(('0821', 'F31', 's'), {(w['code'], w['source'], w['unit']) for w in h.runner.journal.flight['warnings']})
        self.assertIn('touchdown_disarmed', h.runner.journal.flight)
        self.assertEqual([mode for _, mode in h.mode_calls], ['OFFBOARD'])

    def test_minimum_takeoff_height_allows_normal_tracking_error(self):
        h, _, _, _, _, ok = self.flight('short_climb', height=.30, hold_s=.05)
        self.assertTrue(ok, h.runner.journal.flight.get('reason'))
        self.assertEqual(h.takeoff_calls, 1)

    def test_web_values_and_shell_dry_run(self):
        script = Path(four.__file__).resolve().parents[1] / 'nav_tether_test3.sh'
        for args, low_z in (([], '0.950'), (['--height', '.55', '--low-z', '.90',
                                            '--hold', '2.5', '--land-vel', '.12'], '0.900')):
            run = subprocess.run([str(script), '--dry-run', *args], capture_output=True, text=True, check=True)
            self.assertIn(f'左下 {low_z} m → 左上 1.350 m → 右上 1.350 m → 右下 {low_z} m'
                          f' → 车顶等高返航 {low_z} m', run.stdout)
        for key, value in (('height', '1.01'), ('low-z', '1.21'), ('hold', '-1'), ('land-vel', 'nan')):
            with self.subTest(key=key):
                run = subprocess.run([str(script), '--dry-run', '--' + key, value], capture_output=True, text=True)
                self.assertEqual(run.returncode, 2)
        with self.assertRaises(ValueError):
            four.validate_web(four.TASK_NAME, dict(height=.50, low_z=.95, land_vel=.10))
