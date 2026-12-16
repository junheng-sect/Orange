"""No hardware or car management RPC. Test the real v2 adapter with a synthetic socket."""
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import Mock, patch

import numpy as np

import sys
sys.path.insert(0, str(Path(__file__).resolve().parent))
import test_car_motion as harness
from car_motion import orange_path as wire, scan_track, track
from car_motion.orange_owner import Owner, command
from car_motion.m65_core import CarClearanceStop, MotionError, GOAL, CUSTOM_PATH
from orange_gates.events import clearance_event


class TestOrangePath(unittest.TestCase):
    def setUp(self):
        self.h = harness.TrackMotionTests()
        self.h.setUp()
        self.addCleanup(self.h.doCleanups)
        self.link = self.h.link
        self.link.lap_backend = 'orange'
        self.key = 'e'*16
        self.link.orange = wire.Session(self.key, 'lower')
        self.link.pnc_owner = True
        self.seq = 0
        self.status('IDLE')

    def status(self, state, **kw):
        self.seq += 1
        packet = dict(thresholds_sha256=wire.DIGEST, id=self.link.orange.sid, seq=self.seq, state=state, ready='', drive=True,
                      laser_only=self.link.orange.laser_only, sensor_mode=self.link.orange.sensor_mode,
                      lower_depth=dict(fresh=True), map_ok=True, walls_ok=True, floor_ok=True,
                      stopped=state not in ('TRACKING', 'PENDING'))
        self.link.observe(wire.STATUS, dict(data=json.dumps(dict(packet, **kw))), self.h.now)

    def start(self):
        self.h.prepare('track_lap')
        self.link.sent, self.link.sent_at = True, self.h.now
        self.link.report.update(legs=[])
        self.link._start_leg(False, lambda: None)
        self.assertEqual(self.h.published[0]['topic'], wire.PATH)

    def transfer(self, *, mode='lower', fault=None, start=scan_track.START, end=scan_track.END):
        self.link.orange = wire.Session(self.key, mode)
        self.h.hold(start)
        self.status('IDLE')
        points = self.h.prepare('scan_transfer')
        samples = iter(np.linspace(start, end, len(scan_track.POINTS)))

        def tick(_):
            pose = next(samples, None)
            if fault:
                self.status('FAULT', reason=fault)
            elif pose is None:
                self.h.frame(end)
                self.status('ARRIVED')
            else:
                self.h.frame(pose, .15)
                self.status('TRACKING')

        self.link.pnc_wake.wait = tick
        return self.link.navigate(scan_track.LENGTH, lambda: None, prepared=('scan_transfer', points))

    def test_transfer_single_path_fixed_pose_and_shared_controller(self):
        pnc = self.link.pnc_status()
        self.assertEqual(pnc['track_id'], '')
        self.assertCountEqual(pnc['supported_track_ids'], [track.TRACK_ID, scan_track.TRACK_ID])
        parked = self.transfer(mode='laser')
        self.assertEqual(self.link.snapshot()['path_backend'], 'orange')
        self.assertEqual(self.link.pnc_status()['track_id'], scan_track.TRACK_ID)
        self.assertTrue(self.link.snapshot()['scan_complete'])
        self.assertEqual([x['topic'] for x in self.h.published if x['topic'] != wire.HEARTBEAT], [wire.PATH])
        self.assertEqual(len(self.h.published[0]['msg']['poseEntrys']), 31)
        self.assertEqual(self.link.report['legs'][0]['name'], 'P1P2')
        self.assertNotIn(self.key, json.dumps(self.link.report))
        self.assertTrue(self.link.report['path_echo'])
        self.h.hold(parked + [.031, 0., 0.])
        self.assertFalse(self.link.stopped())
        self.assertFalse(self.link.snapshot()['scan_complete'])
        np.testing.assert_array_equal(self.link.rest_pose, parked)
        self.link.reset_trip()
        self.h.hold(track.START)
        self.status('ARRIVED')
        self.h.prepare('track_lap')
        self.assertEqual(self.link.pnc_status()['track_id'], track.TRACK_ID)
        self.assertEqual(self.link.report['pnc_mode'], 'laser')
        self.assertFalse(self.link.orange.sid)

    def test_scan_accuracy_is_not_authorization(self):
        start = np.array([1.25775, .63999, scan_track.START[2] - np.deg2rad(.08)])
        end = scan_track.END + [.063, 0., np.deg2rad(6.)]
        parked = self.transfer(start=start, end=end)
        np.testing.assert_allclose(parked[:2], end[:2])
        self.assertAlmostEqual(np.arctan2(np.sin(parked[2]-end[2]), np.cos(parked[2]-end[2])), 0.)
        self.assertTrue(self.link.snapshot()['scan_complete'])
        self.assertAlmostEqual(self.link.report['stop_error_m'], .063)
        self.assertAlmostEqual(self.link.report['stop_yaw_error_deg'], 6.)
        self.assertGreater(self.link.report['remaining_m'], .05)
        paths = [f for f in self.h.published if f['topic'] == wire.PATH]
        self.assertEqual(len(paths), 1)
        entries = paths[0]['msg']['poseEntrys']
        self.assertTrue(all(p['point_name'] == scan_track.TRACK_ID for p in entries))
        self.assertEqual(entries[0]['position']['x'], scan_track.START[0])
        self.h.hold(parked + [.031, 0., 0.])
        self.assertFalse(self.link.snapshot()['scan_complete'])
        np.testing.assert_array_equal(self.link.rest_pose, parked)

    def test_external_controller_must_match_thresholds(self):
        self.status('IDLE', thresholds_sha256='0' * 64)
        with self.assertRaisesRegex(MotionError, '门限摘要'):
            self.h.prepare('scan_start')
        self.assertFalse(self.h.published)

    def test_legacy_binary_cannot_start_v3_trip(self):
        self.link.orange.version = wire.LEGACY_VERSION
        self.assertEqual(self.link.pnc_status()['supported_track_ids'], [track.TRACK_ID])
        with self.assertRaisesRegex(MotionError, '版本'):
            self.h.prepare('scan_start')
        self.assertFalse(self.h.published)
        with self.assertRaisesRegex(MotionError, '版本'):
            self.h.prepare('track_lap')
        self.assertIn(wire.VERSION, command(self.key, 'lower', wire.VERSION, 'f'*64))
        with self.assertRaises(ValueError):
            command(self.key, 'lower', wire.VERSION)

    def test_transfer_fault_is_not_arrival_or_vendor_fallback(self):
        for fault, code in [('brake_map', '0703'), ('other_command', '0405'), ('heartbeat', '0307')]:
            with self.subTest(fault=fault):
                self.link.reset_trip()
                self.h.published.clear()
                with self.assertRaises(CarClearanceStop if code == '0703' else MotionError):
                    self.transfer(fault=fault)
                self.assertEqual(self.link.snapshot()['pnc_fault']['code'], code)
                self.assertFalse(self.link.snapshot()['scan_complete'])
                self.assertEqual([x['topic'] for x in self.h.published], [wire.PATH])

    def test_transfer_mode_checks_and_held_requires_explicit_current_lease(self):
        node = self.h.make_node()
        self.h.hold(scan_track.START)
        self.link.orange = wire.Session(self.key, 'car')
        self.status('IDLE')
        with self.assertRaises(MotionError):
            node._require_route_pnc('scan_start', 'tether_test7-flight#1')
        node._require_route_pnc('scan_start', 'tether_test7_car-test#1')
        self.link.orange = wire.Session(self.key, 'laser')
        self.status('IDLE')
        with self.assertRaises(MotionError):
            node._require_route_pnc('scan_transfer', 'tether_test7_car-test#3')
        self.h.prepare('scan_transfer')
        self.link.sent = True
        self.link.orange.sid = 'held'
        self.link.leg = dict(name='P1P2')
        self.status('HELD')
        self.assertFalse(self.link.snapshot()['scan_complete'])
        self.assertFalse(self.h.published)
        node.lease_active, node.lease_last_at, node.lease_timeout_s = True, self.h.now, .8
        with patch('car_motion.node.time', self.h.clock):
            self.assertTrue(node._resume_path(None).success)
            node.lease_last_at -= 1.
            self.assertFalse(node._resume_path(None).success)
        self.assertEqual([x['topic'] for x in self.h.published], [wire.RESUME])

    def test_timeout_wrong_session_duplicate_echo(self):
        self.start()
        session = self.link.orange
        self.status('PENDING')
        sent = Mock()
        self.assertFalse(session.tick(self.h.now, sent))
        self.status('PENDING', seq=self.seq-1)
        self.status('ARRIVED', id='earlier')
        session.tick(self.h.now, sent)
        sent.assert_called_once()
        with self.assertRaisesRegex(ValueError, '超时'):
            session.tick(self.h.now+2., sent)
        self.link.observe(wire.PATH, self.h.published[0]['msg'], self.h.now)
        self.assertIn('重复', self.link.error)
        self.status('TRACKING', id='other')
        self.assertIn('其他行车会话', self.link.error)
        self.assertNotIn(self.key, json.dumps(self.link.report))

    def test_held_explicit_resume_requires_lease_and_stationary_feedback(self):
        self.start()
        self.status('HELD')
        node = self.h.make_node()
        self.assertFalse(node._resume_path(None).success)
        node.lease_active = True
        node.lease_last_at = self.h.now
        node.lease_timeout_s = .8
        with patch('car_motion.node.time', self.h.clock):
            self.assertTrue(node._resume_path(None).success)
            self.assertEqual(self.h.published[-1]['topic'], wire.RESUME)
            self.h.frame(track.START, .10)
            self.assertFalse(node._resume_path(None).success)
        self.assertEqual(sum(m['topic'] == wire.RESUME for m in self.h.published), 1)

    def test_q_bad_heading_cannot_start_return_or_correction(self):
        self.start()
        with self.assertRaisesRegex(MotionError, '禁止厂家补位'):
            self.link._station_ready(track.Q+[0, 0, .2], lambda: None)
        self.assertEqual([m['topic'] for m in self.h.published], [wire.PATH])
        self.assertFalse(self.link.snapshot()['lap_complete'])

    def arrive_q(self):
        self.start()
        self.status('TRACKING')
        for p in track.POINTS[1:track.Q_INDEX+1]:
            self.h.frame(p, .1)
        self.h.hold(track.Q)
        self.status('ARRIVED')
        for _ in range(9):
            self.h.frame(track.Q)
            self.status('ARRIVED', ready='other_activity')
        self.h.frame(track.Q)
        self.h.frame(track.Q)

    def test_q_waits_for_current_ready_frame_without_creating_return_leg(self):
        self.arrive_q()
        self.assertTrue(self.link.orange.tick(self.h.now, self.link._send))
        self.assertFalse(self.link._station_ready(track.Q, lambda: None))
        self.status('ARRIVED', ready='other_activity')
        self.assertFalse(self.link._station_ready(track.Q, lambda: None))
        self.assertIn('M27', {w['source'] for w in self.link.report['warnings']})
        self.assertEqual(self.link.report['goal_attempts'], 1)
        self.assertEqual(len(self.link.report['legs']), 1)
        self.assertEqual([m['topic'] for m in self.h.published], [wire.PATH])
        first = self.link.orange.sid
        self.h.frame(track.Q)
        self.status('ARRIVED')
        self.assertFalse(self.link._station_ready(track.Q, lambda: None))
        self.assertNotEqual(self.link.orange.sid, first)
        self.assertEqual(self.link.leg['name'], 'QDAP')
        self.assertEqual([m['topic'] for m in self.h.published], [wire.PATH, wire.PATH])

    def test_q_cannot_borrow_another_arrival_or_ignore_sensor_loss(self):
        self.arrive_q()
        self.status('ARRIVED', ready='camera_scan')
        with self.assertRaisesRegex(MotionError, 'camera_scan'):
            self.link._station_ready(track.Q, lambda: None)
        self.status('ARRIVED', id='previous')
        with self.assertRaisesRegex(MotionError, '会话不符'):
            self.link._station_ready(track.Q, lambda: None)
        self.assertEqual([m['topic'] for m in self.h.published], [wire.PATH])

    def test_vendor_probe_only_reads_graph_and_rejects_competition(self):
        self.link.orange = None
        self.link.pnc_owner = False
        node = self.h.make_node()
        node.prepared_route, node.stop_confirmed = None, True
        node._ground_only = Mock()
        node.owner = Mock()
        node.owner.path.exists.return_value = False
        socket = Mock()
        def replies(extra):
            return [json.dumps(dict(id='pnc-probe-%d' % n, result=True, values={key: value}))
                    for n, (key, value) in enumerate([
                        ('subscribers', ['/clean_pnc']), ('subscribers', ['/clean_pnc']),
                        ('publishers', ['/clean_pnc']), ('node', '/clean_pnc'), ('publishers', extra)])]
        with patch.object(self.link, '_ws_connect', return_value=socket):
            socket.recv.side_effect = replies(['/orange_pnc_live'])
            self.assertFalse(node._pnc_control('vendor').success)
            self.assertFalse(self.link.pnc_status()['ready'])
            socket.recv.side_effect = replies([])
            self.assertTrue(node._pnc_control('vendor').success)
            self.assertEqual(self.link.pnc_status()['backend'], 'vendor')
            with self.assertRaises(MotionError):
                node._require_route_pnc('track_start', 'tether_test6-abc')
            with self.assertRaises(MotionError):
                node._require_route_pnc('scan_start', 'tether_test7-abc')
        for call in socket.send.call_args_list:
            req = json.loads(call.args[0])
            self.assertEqual(req['op'], 'call_service')
            self.assertTrue(req['service'].startswith('/rosapi/'))
        node.owner.start.assert_not_called()
        self.assertFalse(self.h.published)

    def test_cold_start_subscriptions_declare_types(self):
        sock = Mock()
        with patch.object(self.link, '_ws_connect', return_value=sock), patch('car_motion.m65_core.threading.Thread'):
            self.link.connect()
        frames = [json.loads(c.args[0]) for c in sock.send.call_args_list]
        types = {m['topic']: m.get('type') for m in frames if m['op'] == 'subscribe'}
        self.assertEqual(types[wire.STATUS], 'std_msgs/String')
        self.assertEqual(types[wire.PATH], 'map_msgs/PoseEntryList')
        self.assertFalse(any(m['op'] == 'publish' for m in frames))

    def test_vendor_approach_stays_vendor(self):
        self.h.hold(track.START-[.2, .1, 0])
        self.status('IDLE')
        path = self.h.prepare('track_start')
        poses = np.linspace(self.link.start, track.START, 12)
        self.h.run_route('track_start', path, ((p, .1) for p in poses))
        self.assertEqual([m['topic'] for m in self.h.published], [GOAL])

    def test_stop_does_not_replay_after_disconnect(self):
        self.start()
        self.link.connected = False
        with patch.object(self.link, 'recover_stop_once', return_value=False):
            self.assertFalse(self.link.stop_and_verify()[0])
        self.assertTrue(self.link.stop_unconfirmed)
        self.assertEqual(len(self.h.published), 1)

    def test_confirmed_controller_failure_is_scoped_to_current_leg(self):
        self.start()
        self.status('FAULT', reason='heartbeat', id='other')
        self.assertNotIn('pnc_fault', self.link.report)
        self.status('FAULT', reason='heartbeat')
        self.assertEqual(self.link.report['pnc_fault']['code'], '0307')
        self.assertEqual(self.link.snapshot()['pnc_fault']['code'], '0307')
        self.assertNotIn(self.key, json.dumps(self.link.report))

    def test_existing_wire_reasons_do_not_invent_measurements(self):
        self.start()
        for reason, code in [('pose_timeout', '0102'), ('unexpected_velocity', '0881'),
                             ('control_gap', '0308'), ('control_overrun', '0308'),
                             ('output_unavailable', '0309'), ('second_path', '0405'),
                             ('map_change', '0115'), ('lost', '0118'), ('localization', '0118')]:
            with self.subTest(reason=reason):
                self.link.report.pop('pnc_fault', None)
                self.status('FAULT', reason=reason, v=.05, w=0.)
                event = self.link.report['pnc_fault']
                self.assertEqual((event['code'], event['level'], event['error_policy_version']),
                                 (code, 'ERROR', 4))
                self.assertIn(reason, event['reason'])
                self.assertEqual(event['metrics'], [])

    def test_obstacle_hold_does_not_use_historical_minimum_or_stale_camera_cause(self):
        self.start()
        self.status('HELD', reason='obstacle', min_gap_m=.01,
                    lower_depth=dict(fresh=True, last_failure='near_point'))
        row, = self.link.report['warnings']
        self.assertEqual((row['code'], row['level'], row['cause']), ('0709', 'WARN', 'obstacle'))
        self.assertIsNone(row['actual'])
        self.assertNotIn('pnc_fault', self.link.report)
        self.status('TRACKING')
        self.status('HELD', reason='bad_ranges', lower_depth=dict(fresh=False, last_failure='sparse_cloud'))
        self.assertEqual([r['code'] for r in self.link.report['warnings']], ['0709', '0724'])

    def test_fresh_challenge_wakes_guard_and_duplicate_cannot_feed(self):
        self.start()
        self.status('TRACKING', v=.14, w=-.34)
        self.assertTrue(self.link.pnc_wake.is_set())
        self.assertEqual([m['topic'] for m in self.h.published], [wire.PATH])
        leg, send = self.link.leg, Mock()
        self.link.orange.tick(self.h.now + .005, send, leg)
        self.link.pnc_wake.clear()
        self.status('TRACKING', seq=self.seq-1)
        self.assertFalse(self.link.pnc_wake.is_set())
        self.link.orange.tick(self.h.now + .025, send, leg)
        send.assert_called_once()
        self.h.frame(track.START)
        self.status('TRACKING')
        self.link.orange.tick(self.h.now + .005, send, leg)
        self.assertEqual(leg['heartbeat_count'], 2)
        self.assertAlmostEqual(leg['max_reply_delay_s'], .005)
        self.assertAlmostEqual(leg['max_heartbeat_gap_s'], .2)
        self.assertAlmostEqual(leg['peak_cmd_radps'], .34)

    def test_fault_or_refused_session_needs_explicit_release(self):
        for state in ('FAULT', 'REJECTED'):
            self.status(state, reason='heartbeat')
            with self.assertRaisesRegex(MotionError, '释放'):
                self.link.require_pnc(True)

    def test_brake_map_fault_e10(self):
        path = self.h.prepare('track_lap')
        def trigger(_):
            self.status('FAULT', reason='brake_map')
        self.link.pnc_wake.wait = trigger
        with self.assertRaises(CarClearanceStop) as ctx:
            self.link.navigate(track.LENGTH, lambda:None, prepared=('track_lap',path))
        event = clearance_event(ctx.exception, 'ROUTE')
        self.assertEqual((event['code'],event['source']), ('0703','M10'))
        self.assertNotIn(CUSTOM_PATH, [m['topic'] for m in self.h.published])

    def test_lower_scan_diagnostics_preserve_camera_interlock(self):
        d = dict(state='verified_empty', verified_empty=12, min_bin_points=108, fresh=True)
        self.status('IDLE', lower_depth=d)
        self.assertEqual(self.link.pnc_status()['lower_depth'], d)
        self.status('IDLE', lower_depth=d, ready='camera_scan')
        self.assertFalse(self.link.pnc_status()['ready'])
        self.status('IDLE', lower_depth=d)
        self.start()
        self.status('TRACKING', lower_depth=d)
        self.assertEqual(self.link.leg['lower_depth'], d)
        self.status('HELD', reason='bad_ranges', ready='camera_scan',
                    lower_depth=dict(d, fresh=False, last_failure='near_point'))
        self.assertEqual(self.link.leg['lower_depth']['last_failure'], 'near_point')
        self.assertFalse(self.link.pnc_status()['ready'])

    def test_single_depth_and_legacy_modes(self):
        with self.assertRaises(ValueError):
            wire.Session(self.key, 'full')
        self.assertIn(wire.DUAL_DEPTH_VERSION, command(self.key, 'release', wire.DUAL_DEPTH_VERSION))
        for mode in wire.MODES:
            with self.assertRaises(ValueError):
                command(self.key, mode, wire.DUAL_DEPTH_VERSION, 'a'*64)
            self.link.orange = wire.Session(self.key, mode)
            unloaded = mode in wire.CAR_MODES
            self.status('IDLE', lower_depth={'fresh': False})
            self.assertEqual(self.link.pnc_status()['ready'], mode in ('laser', 'car'))
            self.status('IDLE', sensor_mode='full')
            self.assertFalse(self.link.pnc_status()['ready'])
            self.status('IDLE')
            self.link.require_pnc(unloaded)
            with self.assertRaises(MotionError):
                self.link.require_pnc(not unloaded)

    def test_pre_camera_v3_release_only(self):
        self.assertIn(wire.PREVIOUS_V3_VERSION, command(self.key, 'release', wire.PREVIOUS_V3_VERSION))
        for mode in wire.MODES:
            with self.assertRaises(ValueError):
                command(self.key, mode, wire.PREVIOUS_V3_VERSION, 'a'*64)

    def test_unloaded_session_never_enables_flight(self):
        self.link.orange = wire.Session(self.key, 'car')
        self.status('IDLE')
        self.link.require_pnc(True)
        with self.assertRaisesRegex(MotionError, '空车会话'):
            self.link.require_pnc(False)
        self.status('IDLE', ready='camera_scan')
        self.assertFalse(self.link.pnc_status()['ready'])
        self.link.orange = None
        with self.assertRaises(MotionError):
            self.h.prepare('track_lap')
        self.assertFalse(self.h.published)

    def test_supervised_laser_flight_is_explicit_and_requires_ground(self):
        node = self.h.make_node()
        node.prepared_route, node.stop_confirmed, node.status_period = None, True, .1
        node.owner = Mock()
        node.owner.path.exists.return_value = False
        self.link.pnc_owner = False
        node._ground_only = Mock(side_effect=MotionError('未着地'))
        self.assertFalse(node._pnc_control('laser').success)
        node._ground_only.assert_called_once_with(False)
        node.owner.start.assert_not_called()
        node.owner.start.return_value = wire.Session(self.key, 'laser')
        node.owner.path.exists.return_value = True
        node._ground_only.side_effect = None
        with patch('car_motion.node.time', self.h.clock):
            node.shutdown_event.wait = lambda _: self.status('IDLE')
            self.assertTrue(node._pnc_control('laser').success)
        node.owner.start.assert_called_once_with('laser')
        self.link.require_pnc(False)
        self.h.prepare('track_lap')
        self.assertEqual(self.link.report['pnc_mode'], 'laser')
        self.assertTrue(self.link.report['laser_only'])
        self.status('IDLE', laser_only=False)
        with self.assertRaises(MotionError):
            self.link.require_pnc(False)
        self.status('IDLE', ready='stale_sensor')
        with self.assertRaises(MotionError):
            self.link.require_pnc(False)
        self.assertFalse(self.h.published)

    def test_lifecycle_requires_ground_no_lease_and_no_movement(self):
        node = self.h.make_node()
        node.prepared_route, node.stop_confirmed, node.status_period = None, True, .1
        node.owner = Mock()
        node.owner.path.exists.return_value = False
        node.owner.start.return_value = self.link.orange
        node._ground_only = Mock(side_effect=MotionError('未着地'))
        self.link.pnc_owner = False
        self.assertFalse(node._pnc_control('lower').success)
        node.owner.start.assert_not_called()
        node._ground_only.side_effect = None
        node.owner.path.exists.return_value = True
        with patch('car_motion.node.time', self.h.clock):
            node.shutdown_event.wait = lambda _: self.status('IDLE')
            result = node._pnc_control('lower')
            self.assertTrue(result.success, result.message)
            self.assertTrue(self.link.pnc_status()['ready'])
            node.lease_active = True
            self.assertFalse(node._pnc_control('release').success)
            node.lease_active = False
            node.owner.path.exists.return_value = False
            self.assertTrue(node._pnc_control('release').success)
            node.owner.release.assert_called_once()
        self.assertFalse(self.h.published)

    def test_owner_never_retries_unknown_start_or_kills_by_name(self):
        with tempfile.TemporaryDirectory() as tmp, patch('car_motion.orange_owner.Path.home', return_value=Path(tmp)):
            pin = Path(tmp)/'.config'/'orange'/('pnc-' + wire.VERSION + '.sha256')
            pin.parent.mkdir(parents=True)
            with self.assertRaisesRegex(RuntimeError, '禁止回退'):
                Owner('ws://mock', Mock()).start('car')
            pin.write_text('b'*64)
            runner = Mock()
            runner.return_value.run.side_effect = TimeoutError()
            owner = Owner('ws://mock', runner, Path(tmp)/'receipt')
            with self.assertRaises(RuntimeError):
                owner.start('car')
            with self.assertRaises(FileExistsError):
                owner.start('car')
            self.assertEqual(runner.return_value.run.call_count, 1)
            self.assertEqual(owner.path.stat().st_mode & 0o777, 0o600)
            runner.return_value.run.side_effect = None
            runner.return_value.run.return_value = (0, 'TEST6_PNC_OK')
            owner.release()
            self.assertFalse(owner.path.exists())
            self.assertTrue(owner.start('laser').laser_only)
            self.assertFalse(owner.car_only())
            owner.release()
        self.assertIn('--supervised-laser-only', command(self.key, 'car', wire.VERSION, 'f'*64))
        self.assertIn('--supervised-laser-only', command(self.key, 'laser', wire.VERSION, 'f'*64))
        self.assertNotIn('--supervised-laser-only', command(self.key, 'lower', wire.VERSION, 'f'*64))
        self.assertIn('readlink', command(self.key, 'release'))
        with self.assertRaises(ValueError):
            command('bad', 'release')
        self.assertIn(wire.PREVIOUS_V4_VERSION, command(self.key, 'release', wire.PREVIOUS_V4_VERSION))
        with self.assertRaises(ValueError):
            command(self.key, 'lower', wire.PREVIOUS_V4_VERSION, 'a'*64)

    def test_count_only_warnings_and_auto_resume_state_events(self):
        self.link.sent = True
        self.link.track_phase = 'track_lap'
        self.link.leg = dict(name='PQ')
        self.link.orange.sid = self.key + '-1'
        base = dict(id=self.link.orange.sid, thresholds_sha256=wire.DIGEST, drive=True, laser_only=False,
                    sensor_mode='lower', ready='', floor_ok=True, map_ok=True, walls_ok=True, stopped=False,
                    min_gap_m=0.45, max_ms=3.0, stamp=100.)
        self.link.observe(wire.STATUS, dict(data=json.dumps(dict(
            base, seq=10, state='TRACKING', reason='',
            lower_depth=dict(fresh=True, sparse_count=2, sparse_min_bin_points=94, sparse_grace=True),
            scan_warns=dict(bad_ranges=3, scan_tf=1),
            settle_overdue=True, settle_elapsed_s=11.2,
        ))), 10.0)
        self.link.observe(wire.STATUS, dict(data=json.dumps(dict(
            base, seq=11, state='HELD', reason='obstacle', hold_count=1, auto_resume_count=0,
            trigger=dict(reason='obstacle', metric='brake_gap', actual=0.09, limit=0.11, stamp=101.),
        ))), 10.2)
        self.link.observe(wire.STATUS, dict(data=json.dumps(dict(
            base, seq=12, state='TRACKING', reason='', hold_count=1, auto_resume_count=1,
        ))), 12.5)
        warns = {(w['code'], w.get('cause', '')): w for w in self.link.report['warnings']}
        self.assertEqual(warns[('0723', 'sparse_cloud')]['count'], 2)
        self.assertEqual(warns[('0723', 'sparse_cloud')]['peak'], 94)
        self.assertEqual(warns[('0724', 'bad_ranges')]['count'], 3)
        self.assertEqual(warns[('0725', 'scan_tf')]['count'], 1)
        self.assertEqual(warns[('0877', '')]['count'], 1)
        self.assertAlmostEqual(warns[('0709', 'obstacle')]['peak'], 0.09)
        kinds = [e['kind'] for e in self.link.report.get('state_events', [])]
        self.assertEqual(kinds, ['hold', 'resume'])
        self.assertIn('duration_s', self.link.report['state_events'][0])
        self.assertNotIn('pnc_fault', self.link.report)
