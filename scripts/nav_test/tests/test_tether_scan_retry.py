"""Test7 scanner and short EGO handoffs with synthetic telemetry, no ROS master."""
from orange_gates import DIGEST
from collections import Counter
import json
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import numpy as np
import rospy
from barcode_reader_camera.srv import DecodeBarcodesResponse
from std_msgs.msg import String

from test_nav_square import Clock
from test_nav_tether_test3 import FourPointFlightFixture
from test_nav_tether_test4 import ScanRig
from mission_sdk import DroneSkill, MissionAbort
from mission_sdk.drone import configure_gateway_run


class ScanRetryTests(FourPointFlightFixture, unittest.TestCase):
    def scan_flight(self, scenario=''):
        def build(h, scope, options):
            # Exercise the production scanner and projected observations in
            # the stationary fixture. Only the test7 call opts into a retry.
            rig = h.scan_rig = ScanRig(h, '', scope, options)
            scan = rig.scanner.scan_waypoint
            rig.scanner.scan_waypoint = lambda *a, **kw: scan(*a, retry_failed=True, **kw)
            rig.calls = Counter()

            def decode():
                tag = rig.vision.target[1]
                rig.calls[tag] += 1
                if tag == 1 and rig.calls[tag] == 1:
                    return DecodeBarcodesResponse(session_dir=rig.scanner.session_dir, error='decode_fail')
                if tag == 2:
                    return DecodeBarcodesResponse(session_dir=rig.scanner.session_dir, error='no_tag')
                if tag == 1 and scenario == 'cancel':
                    return DecodeBarcodesResponse(session_dir=rig.scanner.session_dir, error='cancelled')
                if tag == 1 and scenario == 'wrong_session':
                    return DecodeBarcodesResponse(session_dir='/other/session', error='no_tag')
                result = rig.decode()
                if tag == 1 and scenario == 'old_image':
                    result.header.stamp = rospy.Time.from_sec(1.)
                return result

            rig.vision.decode = decode
            return rig.mission

        return self.flight(mission_factory=build, extra_telemetry=lambda h, *_: h.scan_rig.emit())

    def test_single_tag_record_after_retry_and_no_extra_flight(self):
        h, _, _, _, _, ok = self.scan_flight()
        journal = h.runner.journal
        self.assertTrue(ok, journal.flight.get('reason'))
        self.assertEqual(h.scan_rig.calls, {1: 2, 2: 2, 3: 1, 4: 1})
        self.assertEqual([leg['direction'] for leg in journal.record['legs'] if '读码点' in leg['direction']],
                         ['Tag %d 读码点' % tag for tag in range(1, 5)])
        self.assertEqual(journal.record['tag_counts'], dict(discovered=4, passed_precheck=4, arrived=4, read_ok=3))
        scans = journal.record['scans']
        self.assertEqual([s['id'] for s in scans], [1, 2, 3, 4])
        self.assertEqual([len(s['attempts']) for s in scans], [2, 2, 1, 1])
        self.assertEqual([a['status'] for a in scans[0]['attempts']], ['failed', 'success'])
        first, retry = scans[0]['attempts']
        self.assertEqual(first['reason'], 'decode_fail')
        self.assertGreater(retry['started_ns'], first['started_ns'])
        self.assertGreaterEqual(retry['frame_ns'], retry['started_ns'])
        self.assertEqual(scans[0]['qr'], 'QR-1')
        self.assertNotIn('reason', scans[0])
        self.assertEqual(scans[1]['reason'], 'no_tag')
        self.assertEqual(scans[1]['status'], 'failed')
        events = [json.loads(args[0].split(' ', 1)[1]) for args, _ in h.scan_rig.scanner._say.call_args_list
                  if args and args[0].startswith('TETHER_SCAN_EVENT ')]
        endings = [event for event in events if event['action'] == '读码结束' and event['tagId'] == 1]
        self.assertEqual([(e['attempt'], e['willRetry']) for e in endings], [(1, True), (2, False)])

    def test_old_image_cannot_turn_retry_into_success(self):
        h, _, _, _, _, ok = self.scan_flight('old_image')
        self.assertTrue(ok, h.runner.journal.flight.get('reason'))
        scan = h.runner.journal.record['scans'][0]
        self.assertEqual(scan['status'], 'failed')
        self.assertEqual(len(scan['attempts']), 2)
        self.assertNotIn('qr', scan)

    def test_cancelled_or_cross_session_retry_rejected_without_failing_flight(self):
        for scenario in ('cancel', 'wrong_session'):
            with self.subTest(scenario=scenario):
                h, _, _, _, _, ok = self.scan_flight(scenario)
                self.assertTrue(ok, h.runner.journal.flight.get('reason'))
                self.assertEqual(h.scan_rig.calls[1], 2)
                scan = h.runner.journal.record['scans'][0]
                self.assertEqual(scan['status'], 'failed')
                self.assertNotIn('qr', scan)
                self.assertEqual([a['status'] for a in scan['attempts']], ['failed', 'failed'])
                self.assertEqual(h.land_calls, 1)


class ScanRunClientTests(unittest.TestCase):
    def test_mismatched_gateway_thresholds_are_not_accepted(self):
        def subscribe(topic, kind, callback, **options):
            callback(String(json.dumps(dict(run_seq=7, error_policy_version=4, thresholds_sha256='stale', scan_run=False))))
            return Mock()
        with patch.object(rospy, 'wait_for_service'), patch.object(rospy, 'ServiceProxy') as proxy, \
                patch.object(rospy, 'Subscriber', side_effect=subscribe):
            proxy.return_value.return_value = SimpleNamespace(success=True, run_seq=7)
            with self.assertRaisesRegex(RuntimeError, '门限配置'):
                configure_gateway_run(.7, .1, 'map', timeout_s=.01)

    def test_gateway_policy_must_match_even_with_same_thresholds(self):
        for extra in ({}, dict(error_policy_version=3)):
            def subscribe(topic, kind, callback, **kwargs):
                echo = dict(run_seq=7, thresholds_sha256=DIGEST, scan_run=False, **extra)
                callback(String(json.dumps(echo)))
                return Mock()
            with self.subTest(extra=extra), patch.object(rospy, 'wait_for_service'), \
                    patch.object(rospy, 'ServiceProxy') as proxy, \
                    patch.object(rospy, 'Subscriber', side_effect=subscribe):
                proxy.return_value.return_value = SimpleNamespace(success=True, run_seq=7)
                with self.assertRaisesRegex(RuntimeError, '错误码版本'):
                    configure_gateway_run(.7, .1, 'map', timeout_s=.01)

    def test_uses_scan_endpoint_and_requires_matching_gateway_echo(self):
        for scan, echo in ((False, False), (True, True), (True, False), (False, True)):
            with self.subTest(scan=scan, echo=echo):
                def subscribe(topic, kind, callback, **_):
                    callback(String(json.dumps(dict(run_seq=7, error_policy_version=4, thresholds_sha256=DIGEST, vertical_aborted=False, vertical_test_height=.70,
                                                    vertical_test_land_vel=.1, allow_short_goals=True, scan_run=echo))))
                    return Mock()

                with patch.object(rospy, 'wait_for_service') as wait, patch.object(rospy, 'ServiceProxy') as proxy, \
                        patch.object(rospy, 'Subscriber', side_effect=subscribe):
                    proxy.return_value.return_value = SimpleNamespace(success=True, run_seq=7)
                    if scan == echo:
                        result = configure_gateway_run(.7, .1, 'map', timeout_s=.01, scan_run=scan)
                        self.assertEqual(result['run_seq'], 7)
                    else:
                        with self.assertRaisesRegex(RuntimeError, '回读确认超时'):
                            configure_gateway_run(.7, .1, 'map', timeout_s=.01, scan_run=scan)
                    endpoint = '/drone_nav/configure_scan_run' if scan else '/drone_nav/configure_run'
                    wait.assert_called_once_with(endpoint, timeout=.01)
                    self.assertEqual(proxy.call_args[0][0], endpoint)

    def short_leg(self, *, scan=True, distance=.12, settle_after=.2):
        clock = Clock()
        self.clock = clock
        state = SimpleNamespace(phase='ROUTE',
                                pose=lambda: (np.array([0., 0., .8]), 0., .08 if clock.t < 100 + settle_after else .05))
        self.client = Mock()
        self.client.get_state.return_value = 3
        self.client.get_result.return_value = SimpleNamespace(success=True, reason='settled')
        self.check = Mock(return_value=SimpleNamespace(valid=True))
        cfg = dict(bounds_min=[-3., -3., -.2], bounds_max=[3., 3., 2.], map_id='synthetic')
        drone = DroneSkill(cfg, state, None, Mock(), client=self.client, check=self.check, clock=clock, say_fn=Mock())
        drone.scan_run_seq = 7 if scan else None
        drone.reference = np.eye(3), np.zeros(3)
        self.guard = Mock()
        with patch.object(rospy.Time, 'now', side_effect=lambda: rospy.Time.from_sec(clock.t)):
            drone.fly_to([distance, 0., .8], 0., name='交接', guard=self.guard, wait_coverage=False)

    def test_short_leg_waits_and_rechecks_segment(self):
        self.short_leg()
        self.assertGreaterEqual(self.clock.t, 100.2)
        self.assertEqual(len(self.check.call_args[0][0].poses), 2)
        self.client.send_goal.assert_called_once()
        self.assertGreater(self.guard.call_count, 5)

    def test_short_leg_waits_for_fresh_speed_past_warning(self):
        self.short_leg(settle_after=5.)
        self.assertGreaterEqual(self.clock.t, 105.)
        self.check.assert_called_once()
        self.client.send_goal.assert_called_once()

    def test_non_scan_and_long_goals_keep_existing_thresholds(self):
        for case in (dict(scan=False), dict(distance=.21)):
            with self.subTest(case=case):
                self.short_leg(**case)
                self.assertAlmostEqual(self.clock.t, 100.)
                self.client.send_goal.assert_called_once()


if __name__ == '__main__':
    unittest.main()
