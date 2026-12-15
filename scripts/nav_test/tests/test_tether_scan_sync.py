"""Test7 mission with synthetic FCU, projected camera frames and M65 action boundaries."""
import json
import math
from pathlib import Path
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import numpy as np
import rospy
from car_bridge.calib import load, yaw
from car_motion import orange_path, scan_track as route
from drone_navigation.core import wrap
from mission_sdk.runtime import MissionAbort, FlightJournal
from mission_sdk.tether_scan_sync import TetherScanSyncMission
from nav_tether_test3 import SHELF_YAW_DEG
from test_nav_tether_test3 import FourPointFlightFixture
from test_nav_tether_test4 import ScanRig
from vertical_profile import TETHER_SCAN_SYNC, TETHER_SCAN_SYNC_VALUES, validate_web

ROOT = Path(__file__).resolve().parents[3]


class ScanSyncTests(FourPointFlightFixture, unittest.TestCase):
    def run_scan(self, scenario=''):
        def build(h, scope, options):
            car = options['car']
            backend = car.backend
            car.site = load(ROOT / 'src/localization/car_bridge/config/map_frame_indoor_fly.yaml')
            h.at = route.START.copy()
            h.translation[:2] = (np.linalg.inv(car.site['car_drone']) @ np.r_[h.at[:2], 0., 1.])[:2]
            h.yaw = wrap(h.at[2] - yaw(car.site['car_drone']) - h.map_yaw)
            h.following = False
            h.preps, h.events, h.modes, h.pauses = [], [], [], []
            scope.enter_context(patch('mission_sdk.tether_scan_sync.TripGrid'))
            scope.enter_context(patch('mission_sdk.tether_scan_sync.RoofFollow'))
            scope.enter_context(patch('test_nav_tether_test4.TetherScanMission', TetherScanSyncMission))
            h.rig = ScanRig(h, scenario, scope, options)
            mission = h.rig.mission
            if scenario == 'all_missed':
                from barcode_reader_camera.srv import DecodeBarcodesResponse
                h.rig.vision.decode = Mock(return_value=DecodeBarcodesResponse(
                    session_dir=h.rig.scanner.session_dir, error='no_tag'))
            mission.drone.scan_run_seq = 7
            mission.status = Mock()
            mission.status.publish.side_effect = lambda msg: h.events.append(json.loads(msg.data))
            mission.grid.name = '/synthetic'
            mission.grid.path.return_value = SimpleNamespace(valid=scenario != 'blocked', reason='fixture obstacle')
            follow = mission.follow
            follow.profile, follow.first_fault, follow.samples = 'shaped-pva', None, []
            follow._check_async.return_value = [dict(reason='')]
            backend.sent = backend.arrived = False
            backend._lease_seq = 0
            backend._lease_root = 'test7'
            backend.start_heartbeat = Mock()
            backend.report = {}
            h.lease = {}
            h.holds = []

            def operator_cancel(reason, *, guard):
                h.holds.append(reason)
                mission.ctx.waiting_for_operator = reason
                guard()
                raise MissionAbort('模拟人工结束，' + reason)

            mission.ctx.wait_for_operator = operator_cancel
            mode_name = 'lower' if scenario == 'lower' else 'laser'

            def targets(i):
                origin = np.asarray(mission.route[i][1])
                ids = [(6, 1), (2, 1), (4, 0, 1), (0, 1)][i]
                return {key: origin + [.06 * j, -.09, .03] for j, key in enumerate(ids)}
            h.rig.targets = targets

            def status():
                if backend.status is not None:
                    backend.status.update(h.lease, pose_xyyaw=h.at.tolist())
                h.state.st['gateway_status'].update(
                    scan_arrived=h.gw == 'FAULT', scan_run=True, roof_follow=h.following,
                    roof_follow_streaming=h.following, follow_profile=follow.profile, vertical_aborted=False,
                    stamp=rospy.Time.now().to_sec(), land_session=len(h.prepare_calls))
            h.scan_status = status
            publish = h.publish

            def publish_scan():
                publish()
                status()
            h.publish = publish_scan

            def prepare(*, mode, distance, lease_id):
                self.assertEqual(distance, route.LENGTH)
                h.modes.append(mode)
                if mode == 'scan_release':
                    self.assertFalse(h.armed)
                    self.assertEqual(h.mode, 'POSCTL')
                    self.assertTrue(route.at_end(h.at) or scenario == 'bad_end')
                    h.lease = {}
                    return SimpleNamespace(success=True)
                transfer = mode == 'scan_transfer'
                goal = route.END if transfer else route.START
                h.lease = dict(lease_active=True, lease_id=lease_id, track_id=route.TRACK_ID,
                               track_phase=mode, state='READY', allow_landing=False,
                               path_backend='orange' if transfer else 'vendor',
                               pnc=dict(owned=True, ready=True, mode=mode_name, laser_only=mode_name == 'laser',
                                        track_id=route.TRACK_ID))
                status()
                h.preps.append((mode, lease_id, h.clock.time()))
                report = dict(mode=mode, track_id=route.TRACK_ID, already_at_start=True,
                              path_backend=h.lease['path_backend'], pnc_version=orange_path.VERSION,
                              pnc_mode=mode_name, laser_only=mode_name == 'laser',
                              preview_only=transfer and (len(h.preps) == 2 or scenario == 'expired'),
                              plan_xyyaw=(route.POINTS if transfer else np.array([h.at, goal])).tolist())
                if transfer and len(h.preps) == 3:
                    if scenario == 'vendor':
                        report['path_backend'] = 'vendor'
                    if scenario == 'mode_changed':
                        report.update(pnc_mode='lower', laser_only=False)
                return SimpleNamespace(success=True, start_xyyaw=h.at, goal_xyyaw=goal, report_json=json.dumps(report))
            backend.prepare_motion = prepare

            def start(z, direction, axis, guard):
                self.assertEqual(len(mission.journal.record['batches']), 2)
                self.assertEqual(h.gw, 'READY')
                self.assertAlmostEqual(wrap(direction + h.map_yaw), math.radians(SHELF_YAW_DEG))
                self.assertAlmostEqual((h.r @ h.position + h.translation)[2], 1.35)
                np.testing.assert_allclose(h.position, mission._above(h.at), atol=1e-6)
                h.following = True
                status()
                guard()
            follow.start.side_effect = start

            def move(guard, *, distance):
                self.assertTrue(h.following and h.armed)
                self.assertEqual(distance, route.LENGTH)
                backend.sent = True
                h.lease.update(stopped=False, state='MOVING')
                status()
                guard()
                if scenario == 'obstacle':
                    raise MissionAbort('转场障碍')
                h.at = route.END.copy()
                if scenario == 'bad_end':
                    h.at[0] += .08
                h.position = mission._above(h.at)
                follow.reference = h.position[:2], np.zeros(2)
                backend.arrived = True
                h.lease.update(stopped=True, state='STOPPED', allow_landing=True)
                h.publish()
                status()
                return h.at.copy()
            car.go_to = Mock(side_effect=move)

            def finish(guard):
                self.assertTrue(route.at_end(h.at) or scenario == 'bad_end')
                h.following = False
                status()
            follow.finish.side_effect = finish

            def pause(**kw):
                h.pauses.append(kw)
                h.land_state = 'PAUSED'
                return SimpleNamespace(success=True)
            scope.enter_context(patch.object(rospy, 'ServiceProxy', return_value=pause))
            return mission

        def telemetry(h, backend, winch):
            if scenario == 'shift' and h.runner.stage == 'SCAN_LEFT':
                h.at[0] += .07
            if scenario == 'lost' and h.state.phase == 'WAIT_ARM':
                h.lease['lease_active'] = False
            if scenario == 'pnc_lost' and h.runner.stage == 'SCAN_LEFT':
                h.lease['pnc']['ready'] = False
            if scenario == 'parking' and h.runner.stage == 'SCAN_RIGHT':
                h.lease['stopped'] = False
            if (scenario == 'retry' and h.land_calls == 1 and h.land_state == 'DESCENDING'
                    and h.clock.t - h.land_at >= 1.6):
                h.position[0] = h.runner._landing_start[0] + .082
                h.publish()
            h.scan_status()
            if scenario != 'camera_lost' or not h.runner.camera_ready:
                h.rig.emit()

        h, _, _, _, _, ok = self.flight(height=.70, mission_factory=build, extra_telemetry=telemetry)
        return h, ok

    def test_program(self):
        h, ok = self.run_scan()
        m = h.runner
        self.assertTrue(ok, m.journal.flight.get('reason'))
        self.assertEqual(h.modes, ['scan_start', 'scan_transfer', 'scan_transfer', 'scan_release'])
        self.assertGreater(h.preps[-1][2] - h.preps[1][2], 10.)
        self.assertNotEqual(h.preps[-1][1], h.preps[1][1])
        self.assertEqual([b['name'] for b in m.journal.record['batches']], ['左下', '左上', '右上', '右下'])
        self.assertEqual(sorted(s['id'] for s in m.journal.record['scans']), [0, 1, 2, 4, 6])
        self.assertEqual(h.events[-1]['scan_ok'], 5)
        self.assertEqual(h.events[-1]['stage'], 'DONE')
        self.assertEqual([s['stage'] for s in m.journal.flight['stages']],
                         ['VERIFY', 'WAIT_ARM', 'TAKEOFF', 'SCAN_LEFT', 'TRANSFER_PREP', 'TRANSFER',
                          'SCAN_RIGHT', 'RETURN', 'LANDING', 'DONE'])
        self.assertTrue(all(e['ready'] == (e['stage'] == 'WAIT_ARM') for e in h.events))
        self.assertEqual(h.land_calls, 1)
        self.assertAlmostEqual(np.linalg.norm(h.position[:2] - m.home[:2]), route.LENGTH, places=5)
        np.testing.assert_allclose(h.position[:2], m._roof_odom()[:2], atol=1e-6)
        self.assertAlmostEqual(wrap(h.yaw - m.home_yaw), 0.)
        m.follow.start.assert_called_once()
        m.follow.finish.assert_called_once()

    def test_lower_mode(self):
        h, ok = self.run_scan('lower')
        self.assertTrue(ok, h.runner.journal.flight.get('reason'))
        self.assertEqual(h.runner.journal.flight['pnc_mode'], 'lower')

    def test_p2_retry_does_not_go_back_to_p1(self):
        h, ok = self.run_scan('retry')
        self.assertTrue(ok, h.runner.journal.flight.get('reason'))
        self.assertEqual((len(h.pauses), h.land_calls), (1, 2))
        np.testing.assert_allclose(h.runner._landing_start, h.runner._roof_odom(), atol=1e-6)

    def test_quality_does_not_cancel_motion(self):
        for scenario in ('bad_end', 'countdown_loss', 'camera_lost'):
            with self.subTest(scenario=scenario):
                h, ok = self.run_scan(scenario)
                self.assertTrue(ok, h.runner.journal.flight.get('reason'))
                self.assertFalse(h.holds)
                self.assertEqual(h.land_calls, 1)
                self.assertEqual(h.events[-1]['stage'], 'DONE')
                if scenario == 'bad_end':
                    self.assertAlmostEqual(h.runner.journal.flight['stop_error']['xy_m'], .08)
                    np.testing.assert_allclose(h.position[:2], h.runner._roof_odom()[:2], atol=1e-6)
                else:
                    self.assertTrue(any(w['code']=='1007' for w in h.runner.journal.flight['warnings']))
                    if scenario == 'camera_lost':
                        self.assertEqual(h.events[-1]['scan_missing'], 4)
                        self.assertEqual(h.events[-1]['scan_ok'], 0)

    def test_all_missed_still_lands_after_one_retry_per_tag(self):
        h, ok = self.run_scan('all_missed')
        self.assertTrue(ok, h.runner.journal.flight.get('reason'))
        self.assertEqual(h.events[-1]['scan_failed'], 5)
        self.assertEqual(h.rig.vision.decode.call_count, 10)
        self.assertEqual(h.land_calls, 1)
        self.assertEqual(h.runner.journal.record['end'], 'SUCCEEDED')
        self.assertTrue(all(len(row['attempts']) == 2 for row in h.runner.journal.record['scans']))

    def test_camera_required_before_approach(self):
        h, ok = self.run_scan('missing_decode')
        self.assertFalse(ok)
        self.assertFalse(h.modes)
        self.assertEqual(h.land_calls, 0)

    def test_interlocks(self):
        for scenario, message, dispatched in [('lost', '租约', False), ('shift', '偏移', False),
                                              ('blocked', '净空', False), ('expired', '执行阶段', False),
                                              ('vendor', 'OrangePNC', False), ('mode_changed', 'OrangePNC', False),
                                              ('pnc_lost', 'OrangePNC', False),
                                              ('obstacle', '转场障碍', True),
                                              ('parking', '停车', True)]:
            with self.subTest(scenario=scenario):
                h, ok = self.run_scan(scenario)
                self.assertFalse(ok)
                self.assertIn(message, h.runner.journal.flight.get('reason', ''))
                self.assertEqual(h.runner.car.go_to.called, dispatched)
                h.runner.car.backend.stop_and_verify.assert_called_once()
                self.assertEqual(h.land_calls, 0)
                self.assertEqual(h.events[-1]['stage'], 'ABORTED')
                if scenario in ('lost', 'shift', 'expired', 'vendor', 'mode_changed', 'pnc_lost', 'parking', 'blocked'):
                    self.assertTrue(h.holds)
                    self.assertIn('HOLD', [event['stage'] for event in h.events])

    def test_record_failure_does_not_mask_other_record(self):
        from tempfile import TemporaryDirectory
        with TemporaryDirectory() as folder:
            journal = FlightJournal()
            journal.best_effort = True
            journal.record_path = str(Path(folder) / 'absent' / 'goal.json')
            journal.flight_path = str(Path(folder) / 'flight.json')
            journal.record, journal.flight = {}, dict(end='SUCCEEDED', phases=[])
            journal.save()
            flight = json.loads(Path(journal.flight_path).read_text())
            self.assertEqual(flight['end'], 'SUCCEEDED')
            self.assertEqual(flight['warnings'][0]['source'], 'O07')
            self.assertEqual(flight['warnings'][0]['code'], '1005')
            self.assertEqual(journal.unsaved, {'goal'})

    def test_fixed_profile(self):
        self.assertEqual(validate_web(TETHER_SCAN_SYNC, None), TETHER_SCAN_SYNC_VALUES)
        with self.assertRaises(ValueError):
            validate_web(TETHER_SCAN_SYNC, dict(TETHER_SCAN_SYNC_VALUES, height=.5))
