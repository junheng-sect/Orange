"""Four-point scan mission with projected tags, synthetic telemetry and in-process services."""
from contextlib import ExitStack
import json
import math
from pathlib import Path
import subprocess
import threading
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import cv2
import numpy as np
import rospy
from barcode_reader_camera.msg import Barcode
from barcode_reader_camera.srv import DecodeBarcodesResponse
from geometry_msgs.msg import Point32
from nav_msgs.msg import Odometry
from ov13855_apriltag_vision.msg import TagCornerArray, TagCorners
from sensor_msgs.msg import CameraInfo
from std_msgs.msg import Header, String

from test_nav_tether_test3 import FourPointFlightFixture
from camera_scan_health import CAMERA_FRAME, FULL_SIZE, SERVICES, SMALL_SIZE
from drone_inspection.geometry import scan_target
from drone_navigation.core import rotation, rz
from mission_sdk import MissionAbort
from nav_tether_test4 import TetherScanMission


class ScanRig:
    def __init__(self, h, scenario, scope, options):
        self.h, self.scenario = h, scenario
        self.camera_time = -math.inf
        self.active = threading.Event()
        self.cancelled = threading.Event()
        self.release = threading.Event()
        self.pose_changed = threading.Condition()
        scope.callback(self.release.set)
        scope.enter_context(patch.object(rospy, 'Subscriber', return_value=Mock()))
        scope.enter_context(patch.object(rospy, 'Publisher', return_value=Mock()))
        scope.enter_context(patch.object(rospy, 'Timer', return_value=Mock()))
        scope.enter_context(patch.object(rospy, 'ServiceProxy', side_effect=self.proxy))
        scope.enter_context(patch('rosservice.get_service_list', return_value=(
            SERVICES[1:] if scenario == 'missing_decode' else SERVICES)))
        options['drone'].cfg['lever_body'] = [.04, 0., 0.]
        self.mission = TetherScanMission(save_frames='failed', **options)
        self.scanner = self.mission.scanner
        self.tracker = self.scanner.tracker
        self.vision = self.tracker.vision
        with ExitStack() as setup:
            self.mission.activate_scanner(setup)
            setup.pop_all()  # run_once will close the scanner after the mission.
        self.small_k = self.intrinsics(SMALL_SIZE)
        self.full_k = self.intrinsics(FULL_SIZE)

    @staticmethod
    def intrinsics(size):
        width, height = size
        return np.array([[width * .85, 0., width / 2], [0., width * .85, height / 2], [0., 0., 1.]])

    def proxy(self, name, _kind):
        return {SERVICES[0]: self.decode, SERVICES[1]: self.cancel, SERVICES[2]: self.set_session}[name]

    @staticmethod
    def set_session(*, save_dir, save_frames, log_attempts):
        assert save_frames == 'failed' and log_attempts
        return SimpleNamespace(success=True, session_dir=str(Path(save_dir) / 'session'), message='')

    def cancel(self):
        self.cancelled.set()
        self.release.set()

    def targets(self, batch_index):
        xyz = np.asarray(self.mission.route[batch_index][1])
        targets = {batch_index + 1: xyz + [0., -.09, .03]}
        if batch_index == 0 and self.scenario == 'filter':
            targets.update({21: [xyz[0], xyz[1] - .04, .60],
                            22: [xyz[0], xyz[1] - .04, 1.75],
                            23: xyz + [.07, -.04, .02],
                            24: xyz + [.07, .04, .02],
                            25: xyz + [4.5, -.04, .02]})
        if batch_index == 1:
            targets[1] = xyz + [0., -.12, 0.]   # an already attempted ID
        return targets

    def emit(self):
        h = self.h
        stamp = rospy.Time.now()
        if h.clock.t - self.camera_time < .10:
            return
        self.camera_time = h.clock.t
        header = Header(stamp=stamp, frame_id=CAMERA_FRAME)
        for size, k, update in ((SMALL_SIZE, self.small_k, self.vision.on_small_info),
                                (FULL_SIZE, self.full_k, self.vision.on_info)):
            width, height = size
            if size == SMALL_SIZE and self.scenario == 'bad_calibration':
                width -= 1
            update(CameraInfo(header=header, width=width, height=height, K=k.ravel().tolist(),
                              D=[0.] * 5, distortion_model='plumb_bob'))
        odom = Odometry(header=Header(stamp=stamp, frame_id='drone_odom'), child_frame_id='drone_nav_base')
        p, q = odom.pose.pose.position, odom.pose.pose.orientation
        p.x, p.y, p.z = h.position
        q.z, q.w = math.sin(h.yaw / 2), math.cos(h.yaw / 2)
        self.tracker.on_odom(odom)
        if (self.scenario == 'no_ground_corners'
                or (self.scenario == 'countdown_loss' and h.state.phase == 'COUNTDOWN')):
            return
        frame = TagCornerArray(header=header, family='tag36h11', width=1280, height=960)
        record = self.mission.journal.record or {}
        batches = record.get('batches', [])
        if batches and h.state.phase == 'ROUTE':
            if self.scenario == 'corners_lost':
                return
            axes = self.tracker.axes
            lever = self.tracker.cam_translation - self.tracker.lever
            body_map = h.r @ rz(h.yaw)
            camera = h.r @ h.position + h.translation + body_map @ lever
            view = body_map @ self.tracker.cam_rotation
            offset = scan_target(np.zeros(3), axes, self.tracker.layout['label'],
                                 self.mission.drone.reference, lever, self.tracker.yaw)[0]
            rot = cv2.Rodrigues(view.T @ axes)[0]
            size = self.tracker.layout['target_marker_size_m']
            points = size / 2 * np.array([[-1., -1., 0.], [1., -1., 0.], [1., 1., 0.], [-1., 1., 0.]])
            for tag, goal in self.targets(len(batches) - 1).items():
                center = view.T @ (goal - offset - camera)
                if center[2] <= .1:
                    continue
                pixels = cv2.projectPoints(points, rot, center, self.small_k, None)[0].reshape(4, 2)
                frame.tags.append(TagCorners(id=tag, corners=[Point32(x, y, 0.) for x, y in pixels]))
        self.vision.on_detections(frame)
        self.tracker.forward_pending(None)
        with self.pose_changed:
            self.pose_changed.notify_all()

    def decode(self):
        self.active.set()
        if self.scenario in ('timeout', 'car_shift', 'winch_fault', 'pilot_mode'):
            self.release.wait(5.)
            return DecodeBarcodesResponse(session_dir=self.scanner.session_dir, error='cancelled')
        key = self.vision.target[1]
        if self.scenario == 'decode_failures' and key in (1, 2):
            return DecodeBarcodesResponse(session_dir=self.scanner.session_dir,
                                          error='decode_fail' if key == 1 else 'no_tag')
        started = rospy.Time.now()

        def matching_pose():
            with self.vision.lock:
                return next((p for p in reversed(self.vision.forwarded) if p.header.stamp >= started), None)

        with self.pose_changed:
            pose = self.pose_changed.wait_for(matching_pose, timeout=.5)
        if pose is None:
            return DecodeBarcodesResponse(session_dir=self.scanner.session_dir, error='no_tag')
        p, q = pose.pose.position, pose.pose.orientation
        x = .09 if self.scenario == 'decode_failures' and key == 3 else -.02
        corners = np.array([[x, .04, 0.], [x + .04, .04, 0.], [x + .04, .08, 0.], [x, .08, 0.]])
        rot = cv2.Rodrigues(rotation([q.x, q.y, q.z, q.w]))[0]
        pixels = cv2.projectPoints(corners, rot, np.array([p.x, p.y, p.z]), self.full_k, None)[0]
        return DecodeBarcodesResponse(
            success=True, used_tag_roi=True, session_dir=self.scanner.session_dir, elapsed_s=.1,
            header=pose.header,
            codes=[Barcode(format='QRCode', code=f'QR-{key}', source='WARP-2d', corners=pixels.ravel().tolist())],
        )


class LandingRetryTests(FourPointFlightFixture, unittest.TestCase):
    def retry_flight(self, drift_count=1, scenario=''):
        def build(h, scope, options):
            scanner = Mock(session_dir='synthetic')
            scanner.record_setup.return_value = {}
            scanner.preflight_stream_problem.return_value = ''
            scanner.scan_waypoint.return_value = False
            if scenario == 'four_point':
                from nav_tether_test3 import TetherFourPointMission
                mission = TetherFourPointMission(**options)
            else:
                mission = TetherScanMission(scanner=scanner, **options)
            h.pauses = []
            original_publish = h.publish

            def publish():
                original_publish()
                h.state.st['gateway_status'].update(
                    stamp=rospy.Time.now().to_sec(), run_seq=7, land_session=len(h.prepare_calls), vertical_aborted=False,
                    land_disarm_requests=0, land_limit_reached=False, land_z_velocity_only=False)
            h.publish = publish

            def pause(**kwargs):
                h.pauses.append(kwargs)
                if scenario == 'reject':
                    return SimpleNamespace(success=False, message='denied')
                if scenario == 'no_ack':
                    h.never_touch = True  # Frozen descent feedback, no PAUSED acknowledgement.
                else:
                    h.land_state = 'PAUSED'
                return SimpleNamespace(success=True, message='hold')

            def proxy(name, kind):
                self.assertEqual(name, '/drone_nav/pause_landing')
                return pause

            scope.enter_context(patch.object(rospy, 'ServiceProxy', side_effect=proxy))
            original_check = options['drone']._check_srv

            def check(path):
                reply = original_check(path)
                if h.pauses and scenario == 'blocked' and len(path.poses) == 2:
                    reply.valid, reply.reason = False, 'occupied'
                return reply
            options['drone']._check_srv = check
            return mission

        def telemetry(h, backend, winch):
            if h.land_calls == 0 and len(h.client.goals) == 5 and h.client.get_state() == 3:
                # The first settled pose can differ from the commanded roof centre.
                h.position[0] = .015
                h.publish()
            if h.state.phase == 'LANDING' and h.land_state == 'DESCENDING' and h.land_calls <= drift_count:
                if h.clock.t - h.land_at < 1.6:
                    return
                h.position[0] = .0817
                if scenario == 'low':
                    h.position[2] = .19
                if scenario == 'press':
                    h.land_state = 'PRESSING'
                if scenario == 'takeover':
                    h.mode = 'POSCTL'
                h.publish()
            if h.land_state == 'PAUSED' and h.land_calls == 4 and h.runner.journal.flight.get('handover'):
                h.mode = 'POSCTL'
                h.publish()
            if h.land_state == 'PAUSED' and scenario == 'car_moved':
                backend.status['stopped'] = False
            if h.land_state == 'PAUSED' and scenario == 'pilot_after_pause':
                h.mode = 'POSCTL'
                h.publish()
            if h.land_state == 'PAUSED' and scenario == 'stale_session':
                h.state.st['gateway_status']['land_session'] += 1
            if h.land_state == 'PAUSED' and scenario == 'not_aligned' and len(h.client.goals) == 6:
                h.position[0] = -.045  # Inside roof tolerance, 60 mm away from the saved start.
                h.publish()

        return self.flight(mission_factory=build, extra_telemetry=telemetry,
                           reject_anchor=2 if scenario == 'retry_anchor_reject' else None)

    def test_plain_four_point_mission_uses_same_recovery(self):
        h, _, _, _, _, ok = self.retry_flight(1, 'four_point')
        self.assertTrue(ok, h.runner.journal.flight.get('reason'))
        self.assertEqual((h.takeoff_calls, h.land_calls, len(h.pauses)), (1, 2, 1))

    def test_return_to_same_start_and_recheck_before_each_descent(self):
        h, car, _, _, _, ok = self.retry_flight(3)
        journal = h.runner.journal
        self.assertTrue(ok, journal.flight.get('reason'))
        self.assertEqual(h.land_calls, 4)
        sessions = [p['land_session'] for p in h.pauses]
        self.assertEqual(sessions, list(range(sessions[0], sessions[0]+3)))
        self.assertEqual(h.runner.scanner.scan_waypoint.call_count, 4)
        self.assertAlmostEqual(journal.flight['landing_start_odom'][0], .015)
        self.assertEqual(h.takeoff_calls, 1)
        self.assertEqual([mode for _, mode in h.mode_calls], ['OFFBOARD'])
        retries = [e for e in journal.flight['state_events'] if e['kind'] == 'retry']
        self.assertEqual([e['retry'] for e in retries], [1, 2, 3])
        self.assertTrue(all(e['actual'] > e['limit'] == 80 and e['unit'] == 'mm' for e in retries))
        self.assertEqual(journal.flight['fault_summary']['retry_count'], 3)
        self.assertEqual([a['result'] for a in journal.flight['landing_attempts']], ['drift'] * 3 + ['landed'])
        anchors = journal.flight['landing_anchor']
        self.assertEqual(len(anchors), 4)
        for anchor in anchors:
            np.testing.assert_allclose(anchor['target_xy_odom'], h.runner.home[:2], atol=1e-12)
            self.assertEqual(anchor['run_seq'], 7)
        self.assertAlmostEqual(anchors[0]['applied_offset_m'], .015)
        for leg, entry, anchor in zip(journal.record['legs'][-3:], journal.flight['landing_attempts'][:3], anchors[1:]):
            np.testing.assert_allclose(leg['goal_odom'], journal.flight['landing_start_odom'])
            self.assertAlmostEqual(leg['goal_yaw_map_deg'], math.degrees(h.map_yaw + journal.flight['landing_start_yaw_rad']))
            self.assertEqual(anchor['yaw_odom'], journal.flight['landing_start_yaw_rad'])
            self.assertGreater(anchor['wall'], leg['end_wall'])
            self.assertGreaterEqual(entry['realigned_wall'] - anchor['wall'], 1. - 1e-9)
        self.assertAlmostEqual(journal.flight['landing_max_xy_error_m'], .0817)
        car.stop_and_verify.assert_not_called()

    def test_retry_anchor_rejection_does_not_redescend(self):
        h, _, _, _, _, ok = self.retry_flight(scenario='retry_anchor_reject')
        self.assertFalse(ok)
        self.assertIn('锚定车顶降落靶心失败：anchor denied', h.runner.journal.flight['reason'])
        self.assertEqual((h.land_calls, len(h.anchor_calls), len(h.pauses)), (1, 2, 1))

    def test_fourth_drift_aborts_without_fifth_descent(self):
        h, car, winch, _, _, ok = self.retry_flight(4)
        self.assertFalse(ok)
        self.assertEqual((h.land_calls, len(h.pauses)), (4, 4))
        self.assertIn('已用完 3 次', h.runner.journal.flight['handover']['reason'])
        summary = h.runner.journal.flight['fault_summary']
        self.assertEqual(summary['retry_count'], 3)
        self.assertEqual(summary['errors'], [])
        self.assertIn('POSCTL', summary['reason'])
        event, = [w for w in summary['warnings'] if w.get('metric') == 'retries_used']
        self.assertEqual((event['code'], event['actual']), ('0865', 3))
        self.assertIn('0846', {w['code'] for w in summary['warnings']})
        car.stop_and_verify.assert_called_once()
        winch.publish_permit.assert_called_once_with(False)

    def test_no_retry_after_takeover_or_failed_hold_or_unsafe_path(self):
        for scenario, reason, pauses in (
                ('low', '20 cm', 0), ('press', '80 mm', 0), ('takeover', '模式改变', 0),
                ('reject', '拒绝暂停', 1), ('no_ack', '未收到本次暂停', 1),
                ('car_moved', '未保持停车', 1), ('pilot_after_pause', '模式改变', 1),
                ('stale_session', '降落会话改变', 1),
                ('blocked', '整段路径检查拒绝', 1)):
            with self.subTest(scenario=scenario):
                h, car, winch, _, _, ok = self.retry_flight(scenario=scenario)
                self.assertFalse(ok)
                self.assertIn(reason, h.runner.journal.flight['reason'])
                self.assertEqual((h.land_calls, len(h.pauses)), (1, pauses))
                errors = h.runner.journal.flight['fault_summary']['errors']
                if scenario in ('low', 'no_ack', 'press'):
                    event, = [e for e in errors if e['code'] == {'low':'0859', 'no_ack':'0855', 'press':'0850'}[scenario]]
                    self.assertAlmostEqual(event['metrics'][0]['excess'], 1.7)
                    if scenario == 'low':
                        self.assertTrue(event['metrics'][1]['minimum'])
                        self.assertAlmostEqual(event['metrics'][1]['excess'], .01)
                    if scenario == 'no_ack':
                        self.assertEqual(event['metrics'][1]['metric'], 'pause_wait')
                    if scenario == 'press':
                        self.assertIn('PRESSING', event['first_message'])
                elif scenario == 'takeover':
                    self.assertFalse(any(e.get('node') == 'roof_landing' for e in errors))
                self.assertEqual(len(h.client.goals), 5)
                car.stop_and_verify.assert_called_once()
                winch.publish_permit.assert_called_once_with(False)

    def test_reaching_roof_but_missing_original_start_does_not_redescend(self):
        h, car, _, _, _, ok = self.retry_flight(scenario='not_aligned')
        self.assertFalse(ok)
        self.assertIn('未满足对准', h.runner.journal.flight['reason'])
        metrics = h.runner.journal.flight['roof_recovery_error']['metrics']
        reading = next(m for m in metrics if m['metric'] == 'start_xy')
        self.assertAlmostEqual(reading['excess'], .01)
        self.assertEqual((h.land_calls, len(h.pauses), len(h.client.goals)), (1, 1, 6))
        car.stop_and_verify.assert_called_once()


class BatchResultTests(unittest.TestCase):
    def test_camera_gap_and_truncated_batch_keep_results_without_warnings(self):
        from drone_inspection.shelf import ShelfScan, SCAN
        scanner = ShelfScan.__new__(ShelfScan)
        scanner.capture_waypoints = False
        scanner.points = [dict(name='mock', yaw_deg=0., xyz=[0., 0., 1.], hold_s=2.)]
        scanner.motion = Mock(record={'batches': []}, reference=(np.eye(3), np.zeros(3)))
        scanner.motion.s.pose.return_value = (np.zeros(3),)
        scanner.vision = Mock(lock=threading.RLock())
        scanner.vision.window.return_value = []
        scanner.attempted = set()
        scanner.report = Mock()
        with patch.object(rospy.Time, 'now', return_value=rospy.Time(5)), patch.object(rospy, 'logwarn') as warning:
            scanner.run(0)
            gap = scanner.motion.record['batches'][0]
            self.assertEqual(gap['status'], 'failed')
            self.assertIn('断流', gap['reason'])
            scanner.vision.window.return_value = [
                SimpleNamespace(header=Header(stamp=rospy.Time(i+1))) for i in range(SCAN['min_frames'])]
            def observe(frames, observations):
                observations.extend(dict(family='a', id=i) for i in range(SCAN['max_tags'] + 1))
                return {}
            scanner.observe = observe
            scanner.target = Mock(return_value=(np.zeros(3), np.zeros(3), 0., {}))
            scanner.precheck = Mock()
            with patch('drone_inspection.shelf.shortest_order', return_value=([], 0.)) as sort:
                scanner.run(0)
            batch = scanner.motion.record['batches'][1]
            self.assertEqual(len(sort.call_args[0][1]), SCAN['max_tags'])
            self.assertNotIn('warning', batch)
            self.assertEqual(batch['candidates'][-1]['status'], 'skipped')
            self.assertIn('上限', batch['candidates'][-1]['reason'])
            warning.assert_not_called()


class TetherScanTests(FourPointFlightFixture, unittest.TestCase):
    def scan_flight(self, scenario=''):
        def build(h, scope, options):
            h.scan_rig = ScanRig(h, scenario, scope, options)
            if scenario == 'filter':
                real_check = options['drone']._check_srv

                def reject_candidate(path):
                    response = real_check(path)
                    p = path.poses[-1].pose.position
                    goal = h.r @ np.array([p.x, p.y, p.z]) + h.translation
                    if np.linalg.norm(goal - h.scan_rig.targets(0)[23]) < 1e-4:
                        response.valid, response.reason = False, 'occupied test cell'
                    return response

                options['drone']._check_srv = reject_candidate
            return h.scan_rig.mission

        def telemetry(h, backend, winch):
            rig = h.scan_rig
            rig.emit()
            if not rig.active.is_set():
                return
            if scenario == 'car_shift':
                status = dict(backend.status)
                status['pose_xyyaw'] = [.06, 0., status['pose_xyyaw'][2]]
                backend._on_status(String(json.dumps(status)))
            elif scenario == 'winch_fault':
                winch.guard.side_effect = MissionAbort('绞盘故障')
            elif scenario == 'pilot_mode':
                h.mode = 'POSCTL'
                h.publish()

        return self.flight(mission_factory=build, extra_telemetry=telemetry)

    def test_four_batches_with_qr_and_return_via_last_observation(self):
        h, car, _, _, _, ok = self.scan_flight()
        journal = h.runner.journal
        self.assertTrue(ok, journal.flight.get('reason'))
        flight = json.loads(Path(journal.flight_path).read_text())
        record = json.loads(Path(journal.record_path).read_text())
        self.assertEqual(flight['test'], 'tether_test4')
        self.assertEqual(flight['goal_record'], Path(journal.record_path).name)
        self.assertEqual(flight['scan_save_frames'], 'failed')
        self.assertTrue(flight['barcode_session_dir'].endswith('/barcode/session'))
        self.assertEqual([b['order'] for b in record['batches']], [[1], [2], [3], [4]])
        self.assertEqual([s.get('qr') for s in record['scans']], ['QR-1', 'QR-2', 'QR-3', 'QR-4'])
        self.assertEqual(record['tag_counts'], dict(discovered=4, passed_precheck=4, arrived=4, read_ok=4))
        self.assertEqual([leg['direction'] for leg in record['legs'][-2:]], ['返回右下观察点', '车顶等高返航'])
        self.assertAlmostEqual(record['legs'][-1]['goal_map'][2], .95)
        self.assertGreaterEqual(flight['land_service_wall'] - record['legs'][-1]['end_wall'], 1.)
        self.assertGreaterEqual(flight['posctl_confirmed_wall'], flight['landed_wall'])
        car.stop_and_verify.assert_not_called()

    def test_ineligible_candidates_are_skipped_and_short_move_checks_segment(self):
        h, _, _, _, _, ok = self.scan_flight('filter')
        journal = h.runner.journal
        self.assertTrue(ok, journal.flight.get('reason'))
        batch = journal.record['batches'][0]
        rejected = {c['id']: c['reason'] for c in batch['candidates'] if c['status'] == 'skipped'}
        self.assertIn('车顶最小净空', rejected[21])
        self.assertIn('限高', rejected[22])
        self.assertEqual(rejected[23], 'occupied test cell')
        self.assertIn('clearance', rejected[25])
        self.assertEqual(set(batch['order']), {1, 24})
        self.assertTrue(any(len(path.poses) == 2 for path in h.checked))

    def test_decode_failures_and_qr_from_outside_paper_continue(self):
        h, _, _, _, _, ok = self.scan_flight('decode_failures')
        journal = h.runner.journal
        self.assertTrue(ok, journal.flight.get('reason'))
        scans = journal.record['scans']
        self.assertEqual([s['status'] for s in scans], ['failed', 'failed', 'failed', 'success'])
        self.assertEqual([s['reason'] for s in scans[:2]], ['decode_fail', 'no_tag'])
        self.assertIn('requested tag', scans[2]['reason'])

    def test_no_storage_quota_for_scan_without_frames(self):
        from mission_sdk.scanner import ShelfScannerSkill
        from camera_scan_health import SERVICES
        scanner = ShelfScannerSkill.__new__(ShelfScannerSkill)
        scanner.session_dir, scanner.save_frames = '/tmp/scan', 'off'
        scanner.tracker = SimpleNamespace(layout=dict(label=dict(width_meters=1., height_meters=1.,
            tag_offset_x_meters=0., tag_offset_y_meters=0.), target_marker_size_m=.1))
        scanner.drone = Mock()
        scanner.drone.service_call.return_value = SERVICES
        scanner._clock = Mock()
        scanner._clock.monotonic.return_value = 0.
        scanner._stream_problem = lambda: ''
        with patch('mission_sdk.scanner.shutil.disk_usage', return_value=SimpleNamespace(free=0)) as disk:
            scanner.verify_ground_ready(lambda: None, '/tmp')
            disk.assert_not_called()
            scanner.save_frames = 'failed'
            with self.assertRaisesRegex(MissionAbort, '空间不足'):
                scanner.verify_ground_ready(lambda: None, '/tmp')

    def test_ground_camera_and_service_checks_precede_arm_wait(self):
        for scenario, reason in (('bad_calibration', '标定'), ('missing_decode', '扫码服务未就绪'),
                                 ('no_ground_corners', '角点流未就绪')):
            with self.subTest(scenario=scenario):
                h, car, winch, _, _, ok = self.scan_flight(scenario)
                flight = h.runner.journal.flight
                self.assertFalse(ok)
                self.assertIn(reason, flight['reason'])
                self.assertNotIn('WAIT_ARM', [p['phase'] for p in flight['phases']])
                car.stop_and_verify.assert_called_once()
                winch.publish_permit.assert_called_once_with(False)

    def test_countdown_camera_loss_blocks_takeoff(self):
        h, car, winch, _, _, ok = self.scan_flight('countdown_loss')
        self.assertFalse(ok)
        flight = h.runner.journal.flight
        self.assertIn('COUNTDOWN', [p['phase'] for p in flight['phases']])
        self.assertIn('角点流未就绪或已断流', flight['reason'])
        self.assertEqual(h.takeoff_calls, 0)
        car.stop_and_verify.assert_called_once()
        winch.publish_permit.assert_called_once_with(False)

    def test_camera_drop_or_timeout_marks_result_without_aborting(self):
        for scenario, code in [('corners_lost', 'S16'), ('timeout', 'S20')]:
            with self.subTest(scenario=scenario):
                h, car, winch, _, _, ok = self.scan_flight(scenario)
                self.assertTrue(ok, h.runner.journal.flight.get('reason'))
                warnings = h.runner.journal.flight['warnings']
                if scenario == 'corners_lost':
                    self.assertNotIn(code, {e['source'] for e in warnings})
                else:
                    self.assertIn(('1030', code, 's'), {(e['code'], e['source'], e['unit']) for e in warnings})
                self.assertEqual(h.land_calls, 1)
                if scenario == 'timeout':
                    self.assertTrue(h.scan_rig.cancelled.wait(.5))
                    self.assertEqual(h.runner.journal.record['scans'][0]['status'], 'failed')
                else:
                    self.assertFalse(h.scan_rig.active.is_set())
                car.stop_and_verify.assert_not_called()

    def test_decode_timeout_and_runtime_guards_cancel_reader(self):
        for scenario, reason in (('car_shift', '偏移超过'),
                                 ('winch_fault', '绞盘故障'), ('pilot_mode', '模式改变')):
            with self.subTest(scenario=scenario):
                h, car, winch, _, _, ok = self.scan_flight(scenario)
                self.assertFalse(ok)
                journal = h.runner.journal
                self.assertIn(reason, journal.flight['reason'])
                self.assertEqual(journal.record['scans'][0]['status'], 'aborted')
                self.assertTrue(h.scan_rig.cancelled.wait(.5))
                self.assertEqual(h.land_calls, 0)
                car.stop_and_verify.assert_called_once()
                winch.publish_permit.assert_called_once_with(False)

    def test_dry_run_and_argument_limits(self):
        script = Path(__file__).resolve().parents[2] / 'nav_tether_test4.sh'
        command = [str(script), '--dry-run']
        result = subprocess.run(command + ['--hold', '15', '--scan-save-frames', 'all'],
                                text=True, capture_output=True, check=True)
        self.assertIn('存图=all', result.stdout)
        self.assertIn('右下 0.950 m', result.stdout)
        for args in (['--hold', '2.9'], ['--hold', '15.1'], ['--scan-save-frames', 'yes']):
            self.assertEqual(subprocess.run(command + args, capture_output=True).returncode, 2)
