"""Unit tests for resident car_motion M65Link: heartbeat stop, stop-only reconnect, STOP_UNCONFIRMED."""
import json
import math
import queue
import threading
import time
import unittest
from types import SimpleNamespace
from unittest.mock import Mock, patch

import numpy as np

from car_motion import scan_track, track
from orange_gates import LIMITS
from car_motion.lease_time import status_age
from car_motion.m65_core import (
    ANDROID_LOC, CUSTOM_PATH, DRIVER, FLOOR, GOAL, GRID, LOC, NAV, ODOM, PLAN, POSE, SCAN, STOP,
    M65Link, MotionError, TrackProgress, pose_msg, prepared_distance, rotate,
)


class _FakeSocket:
    def __init__(self, server):
        self.server = server
        self.inbox = queue.Queue()
        self.closed = False
        self.sent = []

    def send(self, raw):
        if self.closed or self.server.drop_next:
            raise OSError('simulated disconnect')
        frame = json.loads(raw)
        self.sent.append(frame)
        self.server.on_client_frame(self, frame)

    def recv(self):
        if self.closed:
            raise OSError('socket closed')
        try:
            item = self.inbox.get(timeout=0.05)
        except queue.Empty:
            raise TimeoutError('recv timeout')
        if item is None:
            raise OSError('simulated peer disconnect')
        return item

    def close(self):
        self.closed = True
        try:
            self.inbox.put_nowait(None)
        except Exception:
            pass


class _MockM65Server:
    def __init__(self, map_id='1792549441088'):
        self.map_id = map_id
        self.lock = threading.Lock()
        self.sockets = []
        self.goal_count = 0
        self.paths = []
        self.stop_count = 0
        self.advertised_per_conn = []
        self.drop_next = False
        self.online = True
        self.x = 1.0
        self.y = 1.0
        self.yaw = 0.0
        self.v = 0.0
        self.motor_enabled = 0
        self.nav_status = 0
        self.stamp = 100.0
        self.moving_goal = None
        self.stop_event = threading.Event()
        self.thread = threading.Thread(target=self._tick_loop, daemon=True)
        self.thread.start()

    def connect(self, url, timeout=1.0):
        with self.lock:
            if not self.online:
                raise OSError('M65 unreachable')
            sock = _FakeSocket(self)
            self.sockets.append(sock)
            self.advertised_per_conn.append([])
            self._push_static(sock)
            return sock

    def disconnect_all(self):
        with self.lock:
            for s in list(self.sockets):
                s.close()
            self.sockets.clear()

    def _push_static(self, sock):
        sock.inbox.put(json.dumps(dict(op='publish', topic=FLOOR, msg=dict(floorId=1, mapId=self.map_id))))
        sock.inbox.put(json.dumps(dict(op='publish', topic=LOC, msg=dict(data=3))))
        sock.inbox.put(json.dumps(dict(op='publish', topic=ANDROID_LOC, msg=dict(data=10))))
        w, h, res = 80, 80, 0.1
        grid_msg = dict(
            header=dict(frame_id='map'),
            info=dict(resolution=res, width=w, height=h,
                      origin=dict(position=dict(x=-2.0, y=-2.0, z=0.0), orientation=dict(x=0.0, y=0.0, z=0.0, w=1.0))),
            data=[0] * (w * h),
        )
        sock.inbox.put(json.dumps(dict(op='publish', topic=GRID, msg=grid_msg)))

    def on_client_frame(self, sock, frame):
        op = frame.get('op')
        if op == 'advertise':
            with self.lock:
                self.advertised_per_conn[-1].append(frame['topic'])
        elif op == 'call_service' and frame.get('service') == PLAN:
            s = frame['args']['start']['pose']['position']
            g = frame['args']['goal']['pose']['position']
            pts = []
            for u in np.linspace(0.0, 1.0, 6):
                pts.append(dict(
                    header=dict(frame_id='map'),
                    pose=dict(position=dict(x=s['x'] + u * (g['x'] - s['x']), y=s['y'] + u * (g['y'] - s['y']), z=0.0),
                              orientation=dict(x=0.0, y=0.0, z=0.0, w=1.0)),
                ))
            sock.inbox.put(json.dumps(dict(op='service_response', id=frame['id'], result=True, values=dict(path=pts))))
        elif op == 'publish' and frame.get('topic') in (GOAL, CUSTOM_PATH):
            with self.lock:
                topic, msg = frame['topic'], frame['msg']
                if topic == GOAL:
                    self.goal_count += 1
                    pos = msg['pose']['position']
                else:
                    self.paths.append(msg['poseEntrys'])
                    pos = msg['poseEntrys'][-1]['position']
                self.moving_goal = (pos['x'], pos['y'])
                self.nav_status = 1
                self.v = 0.25
                sock.inbox.put(json.dumps(dict(op='publish', topic=topic, msg=msg)))
                sock.inbox.put(json.dumps(dict(op='publish', topic=NAV, msg=dict(status=1, x=self.x, y=self.y, z=0.0))))
        elif op == 'publish' and frame.get('topic') == STOP:
            with self.lock:
                self.stop_count += 1
                self.moving_goal = None
                self.v = 0.0
                self.nav_status = 0
                sock.inbox.put(json.dumps(dict(op='publish', topic=NAV, msg=dict(status=0, x=self.x, y=self.y, z=0.0))))

    def _tick_loop(self):
        previous = time.monotonic()
        while not self.stop_event.wait(0.05):
            with self.lock:
                # Include scheduling and message encoding time in the simulated
                # clock. Otherwise healthy 20 Hz feedback accumulates artificial lag.
                now = time.monotonic()
                dt = now - previous
                previous = now
                self.stamp += dt
                if self.moving_goal is not None:
                    dx = self.moving_goal[0] - self.x
                    dy = self.moving_goal[1] - self.y
                    dist = math.hypot(dx, dy)
                    if dist <= 0.02:
                        self.x, self.y = self.moving_goal
                        self.moving_goal = None
                        self.v = 0.0
                        self.nav_status = 2
                        nav_msg = dict(status=2, x=self.x, y=self.y, z=0.0)
                        for s in list(self.sockets):
                            if not s.closed:
                                s.inbox.put(json.dumps(dict(op='publish', topic=NAV, msg=nav_msg)))
                    else:
                        step = min(dist, 0.25 * dt)
                        self.x += step * dx / dist
                        self.y += step * dy / dist
                        self.v = 0.25
                secs = int(self.stamp)
                nsecs = int((self.stamp - secs) * 1e9)
                hdr = dict(stamp=dict(secs=secs, nsecs=nsecs), frame_id='map')
                pose = dict(
                    header=hdr,
                    pose=dict(position=dict(x=self.x, y=self.y, z=0.0),
                              orientation=dict(x=0.0, y=0.0, z=math.sin(self.yaw / 2), w=math.cos(self.yaw / 2))),
                )
                odom = dict(
                    header=dict(stamp=dict(secs=secs, nsecs=nsecs), frame_id='odom'),
                    twist=dict(twist=dict(linear=dict(x=self.v, y=0.0, z=0.0), angular=dict(z=0.0))),
                )
                scan = dict(
                    header=dict(stamp=dict(secs=secs, nsecs=nsecs), frame_id='scan'),
                    angle_min=-math.pi, angle_increment=2 * math.pi / 120,
                    range_min=0.05, range_max=10.0,
                    ranges=[5.0] * 120,
                )
                driver = dict(MotorEnabled=self.motor_enabled)
                for s in list(self.sockets):
                    if s.closed:
                        continue
                    s.inbox.put(json.dumps(dict(op='publish', topic=POSE, msg=pose)))
                    s.inbox.put(json.dumps(dict(op='publish', topic=ODOM, msg=odom)))
                    s.inbox.put(json.dumps(dict(op='publish', topic=SCAN, msg=scan)))
                    s.inbox.put(json.dumps(dict(op='publish', topic=DRIVER, msg=driver)))

    def close(self):
        self.stop_event.set()
        self.disconnect_all()
        self.thread.join(timeout=1.0)


class ClearanceTests(unittest.TestCase):
    def test_boundary_and_swept_hit_survive_report(self):
        from car_motion.m65_core import CarClearanceStop, clearance
        from orange_gates.events import clearance_event
        empty = np.empty((0, 2))
        obs = np.array([[.3, .18]])
        for kind in ('boundary', 'scan'):
            end = 1.7 if kind == 'boundary' else 1.
            grid = (obs, .05, [-2., -2., 2., 2.])
            record = {}
            with self.assertRaises(CarClearanceStop) as stop:
                clearance(np.array([[0.,0.],[end,0.]]), grid, obs if kind == 'scan' else empty,
                          np.zeros(3), record)
            hit = record['clearance_hit']
            if kind == 'scan':
                self.assertEqual(record['grid_observation']['source'], 'grid')
            self.assertEqual(hit['source'], kind)
            event = clearance_event(stop.exception, 'ROUTE')
            row, = event['metrics']
            self.assertEqual(event['wall'], hit['wall'])
            self.assertTrue(row['minimum'])
            self.assertAlmostEqual(row['actual'], .3 if kind == 'boundary' else .18)
            self.assertAlmostEqual(row['excess'], hit['threshold_m'] - row['actual'])
            json.dumps(event, allow_nan=False)

    def test_static_unknown_and_occupied_only_record_distance(self):
        from car_motion.m65_core import clearance
        record = {}
        grid = (np.array([[-.13, .285], [-.13, .335]]), .05, [-2., -2., 2., 2.])
        clearance(np.array([[0., 0.], [1., 0.]]), grid, np.empty((0, 2)), np.zeros(3), record)
        self.assertNotIn('clearance_hit', record)
        hit = record['grid_observation']
        self.assertEqual(hit['hits'], 2)
        self.assertAlmostEqual(hit['min_dist_m'], .313, places=3)
        self.assertAlmostEqual(hit['threshold_m'], .561, places=3)


class ParkingLimitTests(unittest.TestCase):
    def test_scan_status_needs_fresh_source_and_receipt(self):
        self.assertAlmostEqual(status_age(dict(stamp=100.), 100.2, .1), .2)
        self.assertAlmostEqual(status_age(dict(stamp=100.), 100., .4), .4)
        for age in (.501, -.01):
            self.assertIsNone(status_age(dict(stamp=100.), 100., age))
        for stamp in (None, 0., True, float('nan'), float('inf'), '100', 99.49, 100.06):
            self.assertIsNone(status_age(dict(stamp=stamp), 100., .01))

    def test_raw_odom_parking_limits(self):
        for v, w, still in ((0., .039, True), (.01, -.05, True), (0., .05, True),
                            (0., .0501, False), (0., -.058, False), (.0101, 0., False)):
            with self.subTest(v=v, w=w):
                link = M65Link('ws://mock', 'test')
                now = time.monotonic()
                link.start = np.zeros(3)
                link.last_pose = now
                link.quiet = link.pose_since = now - 2.1
                link.observe(ODOM, dict(header=dict(stamp=dict(secs=1, nsecs=0)),
                                       twist=dict(twist=dict(linear=dict(x=v, y=0.), angular=dict(z=w)))), now)
                self.assertEqual(link.stopped(), still)
                self.assertEqual(bool(link.error), not still)


class TrackMotionTests(unittest.TestCase):
    """Feed the real preparation and execution loops synthetic map-frame telemetry."""

    def setUp(self):
        self.link = M65Link('ws://mock', track.MAP_ID, lap_backend='vendor')
        self.link.connected = True
        self.now = 100.
        self.published = []
        self.plans = []
        self.link._send = self.send
        self.link.latest.update({
            FLOOR: (self.now, dict(mapId=track.MAP_ID, floorId=track.FLOOR_ID)),
            LOC: (self.now, dict(data=3)),
        })
        grid = track.GRID
        info = dict(width=grid['width'], height=grid['height'], resolution=grid['resolution'],
                    origin=pose_msg([*grid['origin'], 0.])['pose'])
        self.map_msg = dict(header=dict(frame_id='map'), info=info, data=list(grid['data']))
        self.link.observe(GRID, self.map_msg, self.now)
        clock = patch('car_motion.m65_core.time')
        self.clock = clock.start()
        self.addCleanup(clock.stop)
        self.clock.monotonic.side_effect = lambda: self.now
        self.clock.time.side_effect = lambda: self.now
        self.clock.sleep.side_effect = lambda dt: self.frame(track.START)
        self.hold(track.START)

    def send(self, frame):
        if frame['op'] == 'call_service':
            self.assertEqual(frame['service'], PLAN)
            self.plans.append(frame)
            self.link.plan = {'path': [frame['args']['start'], frame['args']['goal']]}
            return
        if frame.get('topic') == CUSTOM_PATH and self.link.track_phase == 'track_lap':
            station = track.at_q if self.link.leg['name'] == 'QDAP' else track.at_start
            self.assertTrue(self.link.stopped_at(station))
        self.published.append(frame)
        self.link.observe(frame['topic'], frame['msg'], self.now)
        if frame['topic'] in (GOAL, CUSTOM_PATH):
            self.link.observe(NAV, dict(status=1), self.now)

    def frame(self, pose, v=0., w=0.):
        self.now += .2
        p = pose_msg(pose)
        p['header']['stamp'] = dict(secs=int(self.now), nsecs=int(self.now % 1 * 1e9))
        self.link.observe(POSE, p, self.now)
        odom = dict(header=p['header'], twist=dict(twist=dict(linear=dict(x=v, y=0.), angular=dict(z=w))))
        self.link.observe(ODOM, odom, self.now)
        self.link.observe(DRIVER, dict(MotorEnabled=0), self.now)
        self.link.latest[SCAN] = (self.now, getattr(self, 'laser', np.empty((0, 2))))

    def hold(self, pose):
        for _ in range(13):
            self.frame(pose)

    def prepare(self, mode):
        return self.link.prepare_route(mode, prepared_distance(mode), lambda: None)

    def run_route(self, mode, points, samples, parked=track.START):
        samples = iter(samples)

        def tick(_dt):
            item = next(samples, None)
            if item is not None:
                self.frame(*item)
            else:
                self.frame(parked)
                if not self.link.arrived:
                    self.link.observe(NAV, dict(status=2, x=parked[0], y=parked[1]), self.now)

        self.clock.sleep.side_effect = tick
        return self.link.navigate(prepared_distance(mode), lambda: None, prepared=(mode, points))

    def test_scan_route_approach_p1_and_transfer_once_to_p2(self):
        self.assertIs(scan_track.GRID, track.GRID)
        self.assertEqual(scan_track.BREAKS, (0, 30))
        self.assertAlmostEqual(scan_track.LENGTH, .90002722)
        self.assertFalse(scan_track.POINTS.flags.writeable)
        np.testing.assert_allclose(scan_track.START[:2], [1.32040234, .64473419])
        np.testing.assert_allclose(scan_track.END[:2], [.42046471, .65743327])
        np.testing.assert_allclose(np.degrees(scan_track.POINTS[:, 2]), 179.19154881)
        a, b = scan_track.START, scan_track.END
        path = self.prepare('scan_start')
        self.assertFalse(self.link.report['already_at_start'])
        self.assertEqual(self.link.report['track_id'], scan_track.TRACK_ID)
        self.run_route('scan_start', path, ((p, .1, .2) for p in np.linspace(track.START, a, 30)), a)
        self.assertEqual(self.published[0]['msg'], pose_msg(a))
        self.assertFalse(self.link.snapshot()['scan_complete'])
        path = self.prepare('scan_transfer')
        self.assertTrue(self.link.report['already_at_start'])
        np.testing.assert_array_equal(self.link.report['goal_map'], b)
        self.assertEqual(self.link.snapshot()['progress'], 0.)
        self.assertFalse(self.link.snapshot()['scan_complete'])
        np.testing.assert_array_equal(self.link.report['plan_xyyaw'], scan_track.POINTS)
        self.run_route('scan_transfer', path, ((p, .15) for p in scan_track.POINTS), b)
        self.assertEqual([m['topic'] for m in self.published], [GOAL, CUSTOM_PATH])
        entries = self.published[1]['msg']['poseEntrys']
        self.assertEqual(len(entries), 31)
        for e, p in zip(entries, scan_track.POINTS):
            self.assertEqual(e['orientation'], pose_msg(p)['pose']['orientation'])
            self.assertEqual((e['point_line_speed'], e['point_angular_speed']), (.15, .40))
        snap = self.link.snapshot()
        self.assertTrue(snap['scan_complete'] and snap['stopped'])
        self.assertFalse(snap['lap_complete'])
        self.assertEqual((snap['track_id'], snap['track_phase'], snap['segment'], snap['progress']),
                         (scan_track.TRACK_ID, 'scan_transfer', 'P1P2', 1.))
        self.frame(b + [.02999, 0., 0.])
        self.assertTrue(self.link.snapshot()['scan_complete'])
        self.frame(b + [.03001, 0., 0.])
        self.assertIn('静止阶段偏移', self.link.error)
        self.assertFalse(self.link.snapshot()['scan_complete'])

    def test_scan_vendor_stop_outside_five_cm_continues_without_correction(self):
        actual = np.array([1.25775, .63999, scan_track.START[2] - math.radians(.08)])
        path = self.prepare('scan_start')
        self.run_route('scan_start', path, ((p, .1, .2) for p in np.linspace(track.START, actual, 30)), actual)
        self.assertAlmostEqual(self.link.report['stop_error_m'], .06283, places=4)
        self.assertTrue(self.link.stopped())
        self.link.check_waiting_lap()
        self.assertFalse(self.link.error)
        np.testing.assert_array_equal(self.prepare('scan_transfer'), scan_track.POINTS[:, :2])
        self.assertEqual([msg['topic'] for msg in self.published], [GOAL])

    def test_scan_only_yaw_approach_and_no_reuse_of_lap_or_partial_arrival(self):
        a = scan_track.START
        start = a + [0., 0., -.4]
        self.hold(start)
        path = self.prepare('scan_start')
        self.run_route('scan_start', path, ((p, 0., .2) for p in np.linspace(start, a, 10)), a)
        self.assertFalse(self.plans)
        with self.assertRaisesRegex(MotionError, '长度不符'):
            self.link.prepare_route('scan_transfer', track.LENGTH, lambda: None)
        path = self.prepare('scan_transfer')
        with self.assertRaisesRegex(MotionError, '预检不匹配'):
            self.link.navigate(track.LENGTH, lambda: None, prepared=('track_lap', path))
        def partial():
            yield a, .02
            self.link.observe(NAV, dict(status=2, x=a[0], y=a[1]), self.now)
            self.assertFalse(self.link.error or self.link.arrived or self.link.snapshot()['scan_complete'])
            yield from ((pose, .1) for pose in scan_track.POINTS)
        self.run_route('scan_transfer', path, partial(), scan_track.END)
        self.assertIn('M21', {w['source'] for w in self.link.report['warnings']})

    def test_scan_waiting_blocks_dispatch_after_obstacle_or_heading_error(self):
        self.hold(scan_track.START)
        self.prepare('scan_start')
        self.assertTrue(self.link.report['already_at_start'])
        path = self.prepare('scan_transfer')
        self.link.latest[SCAN] = (self.now, np.array([[.8, 0.]]))
        self.link.check_waiting_lap()
        self.frame(scan_track.START)
        with self.assertRaisesRegex(MotionError, '激光障碍'):
            self.prepare('scan_transfer')
        self.assertFalse(self.published)
        for pose in (scan_track.START + [0., .12, 0.], scan_track.START + [0., 0., .6], scan_track.END):
            with self.assertRaises(MotionError):
                TrackProgress(path, True, scan_track).update(pose)

    def lap_samples(self, q_offset=(0., 0., 0.), p_offset=(0., 0., 0.), *, fault=None, braking_offset=None):
        for index, (points, offset) in enumerate(((track.POINTS[:70], q_offset), (track.POINTS[69:], p_offset))):
            expected = len(self.published)
            self.assertEqual(self.published[-1]['topic'], CUSTOM_PATH)
            self.assertFalse(self.link.snapshot()['lap_complete'])
            self.assertIsNone(self.link.parked)
            target = points[-1]
            park = target + offset
            # Approach the measured endpoint without reporting untravelled progress.
            for pose in points[:-3]:
                yield pose, .15, .20
            if index == 1 and braking_offset is not None:
                yield park + braking_offset, .017, 0.
            else:
                yield park, .06, .10
            self.link.observe(NAV, dict(status=2, x=target[0], y=target[1]), self.now)
            for _ in range(15):
                if len(self.published) != expected:
                    break
                yield park, 0., 0.
                if fault == 'obstacle':
                    xy = track.POINTS[110, :2] - park[:2]
                    self.laser = np.array([rotate(xy, -park[2])])
            if len(self.published) > expected and self.published[-1]['topic'] == GOAL:
                self.assertTrue(self.link.stopped())
                self.assertFalse(self.link.snapshot()['lap_complete'])
                self.assertIsNone(self.link.parked)
                if fault == 'stale':
                    self.link.observe(NAV, dict(status=2, x=target[0], y=target[1]), self.now)
                if fault == 'drift':
                    yield park + [.06, 0., 0.], .02, .1
                goal = self.link.leg['correction']['target']
                corrected = np.array([*goal[:2], target[2] + (.12 if fault == 'bad_yaw' else 0.)])
                for pose in np.linspace(park, corrected, 6):
                    yield pose, 0. if np.allclose(goal[:2], park[:2]) else .04, .20
                self.link.observe(NAV, dict(status=2, x=goal[0], y=goal[1]), self.now)
                for _ in range(15):
                    if len(self.published) > expected + 1:
                        break
                    yield corrected, 0., 0.
            if index == 0:
                self.assertEqual(self.published[-1]['topic'], CUSTOM_PATH)
                self.assertFalse(self.link.snapshot()['lap_complete'])
                self.assertAlmostEqual(self.link.route_progress.progress,
                                       self.link.route_progress.arc[69] / track.LENGTH)

    def test_noop_at_start_then_one_lap_with_tangents_and_verified_stop(self):
        self.prepare('track_start')
        self.assertTrue(self.link.report['already_at_start'])
        self.assertFalse(self.published or self.plans)
        self.assertFalse(self.link.snapshot()['lap_complete'])
        path = self.prepare('track_lap')
        np.testing.assert_allclose(self.link.report['plan_xyyaw'], track.POINTS)
        result = self.run_route('track_lap', path, self.lap_samples())
        self.assertTrue(track.at_start(result))
        self.assertEqual([m['topic'] for m in self.published], [CUSTOM_PATH, CUSTOM_PATH])
        for msg, points in zip(self.published, (track.POINTS[:70], track.POINTS[69:])):
            entries = msg['msg']['poseEntrys']
            self.assertEqual(len(entries), 70)
            for e, p in zip(entries, points):
                self.assertEqual(e['orientation'], pose_msg(p)['pose']['orientation'])
                self.assertEqual((e['point_line_speed'], e['point_angular_speed']), (.15, .40))
        snap = self.link.snapshot()
        self.assertTrue(snap['lap_complete'] and snap['stopped'])
        self.assertEqual((snap['track_id'], snap['track_phase'], snap['segment'], snap['progress']),
                         (track.TRACK_ID, 'track_lap', 'AP', 1.))
        self.assertGreaterEqual(self.now - self.link.quiet, 2.)

    def test_lap_landing_uses_confirmed_pose_instead_of_braking_sample(self):
        path = self.prepare('track_lap')
        samples = self.lap_samples(p_offset=(.006, 0., 0.), braking_offset=(-.0125, 0., -.025))
        parked = self.run_route('track_lap', path, samples)
        np.testing.assert_allclose(parked, track.START + [.006, 0., 0.])
        self.assertTrue(self.link.snapshot()['lap_complete'])
        # Only 3.2 mm from the stop, but 15.7 mm from the last braking sample.
        self.frame(parked + [.0032, 0., 0.])
        self.assertTrue(self.link.stopped())
        self.frame(parked + [0., 0., .015])
        self.assertTrue(self.link.snapshot()['lap_complete'])
        self.assertFalse(self.link.error)

    def test_lap_landing_drift_cannot_move_reference_or_requalify_in_place(self):
        path = self.prepare('track_lap')
        parked = self.run_route('track_lap', path, self.lap_samples(p_offset=(-.006, 0., 0.)))
        limit = LIMITS['car']['rest_pose_m']
        for dx in np.linspace(0., limit - .0001, 12):
            self.frame(parked + [dx, 0., 0.])
            self.assertTrue(self.link.stopped())
        outside = parked + [limit + .001, 0., 0.]
        self.assertTrue(track.at_start(outside))
        self.frame(outside)
        self.assertFalse(self.link.stopped())
        self.hold(outside)
        self.assertFalse(self.link.snapshot()['lap_complete'])
        self.frame(parked)
        self.assertFalse(self.link.stopped())
        self.hold(parked)
        self.assertTrue(self.link.snapshot()['lap_complete'])

    def test_lap_abort_can_verify_stop_away_from_landing_reference(self):
        path = self.prepare('track_lap')
        parked = self.run_route('track_lap', path, self.lap_samples())
        shifted = parked + [.03, 0., 0.]
        self.frame(shifted)
        self.assertFalse(self.link.stopped())
        self.clock.sleep.side_effect = lambda _: self.frame(shifted)
        self.assertTrue(self.link.stop_and_verify()[0])
        self.assertTrue(self.link.stopped())
        self.assertFalse(self.link.snapshot()['lap_complete'])
        self.link.reset_trip()
        self.assertIsNone(self.link.parked)

    def test_grid_pq_correction_and_final_only_parking(self):
        self.map_msg['header']['frame_id'] = ''
        self.link.observe(GRID, self.map_msg, self.now)
        path = self.prepare('track_lap')
        # Q needs only a heading correction, P falls short by 6 cm.
        delta = -.06 * np.array([math.cos(track.START[2]), math.sin(track.START[2]), 0.])
        self.run_route('track_lap', path, self.lap_samples((.016, .025, .22), delta))
        self.assertEqual([m['topic'] for m in self.published], [CUSTOM_PATH, GOAL, CUSTOM_PATH, GOAL])
        q, p = self.link.report['legs']
        self.assertEqual((q['name'], p['name']), ('PBCQ', 'QDAP'))
        self.assertFalse(q['correction']['move_xy'])
        self.assertTrue(p['correction']['move_xy'])
        np.testing.assert_allclose(q['correction']['target'][:2], track.Q[:2]+[.016, .025])
        np.testing.assert_allclose(p['correction']['target'][:2], track.START[:2])
        self.assertTrue(all(leg['path_echo'] and leg['correction']['goal_echo'] for leg in (q, p)))
        self.assertTrue(self.link.snapshot()['lap_complete'])

    def test_motion_timeout_is_a_measured_warning(self):
        with patch('car_motion.m65_core.LAP_TIMEOUT_S', .01):
            path = self.prepare('track_lap')
            self.run_route('track_lap', path, self.lap_samples((0., 0., .22)))
        event = next(e for e in self.link.report['warnings'] if e['metric'] == 'motion_elapsed')
        self.assertEqual((event['code'], event['source'], event['unit'], event['limit']), ('0817', 'M24', 's', .01))
        self.assertGreater(event['peak'], .01)

    def test_q_drift_retains_samples_and_rechecks_station_before_return(self):
        path = self.prepare('track_lap')
        self.run_route('track_lap', path, self.lap_samples((0., 0., .22), fault='drift'))
        self.assertTrue(self.link.snapshot()['lap_complete'])
        self.assertNotIn('M18', {event['source'] for event in self.link.report.get('warnings', [])})
        self.assertIn('stop_error_m', self.link.report)
        self.assertIn('stop_yaw_error_deg', self.link.report)
        self.assertTrue(self.link.report['samples'])

    def test_q_fault_never_releases_return_leg(self):
        for fault, reason in [('bad_yaw', '停车误差'), ('obstacle', '激光障碍')]:
            with self.subTest(fault=fault):
                self.link.reset_trip()
                self.published.clear()
                self.link.latest.pop(NAV, None)
                self.laser = np.empty((0, 2))
                self.hold(track.START)
                path = self.prepare('track_lap')
                with self.assertRaisesRegex(MotionError, reason):
                    self.run_route('track_lap', path, self.lap_samples((0., 0., .22), fault=fault))
                self.assertEqual([m['topic'] for m in self.published],
                                 [CUSTOM_PATH] if fault == 'obstacle' else [CUSTOM_PATH, GOAL])
                self.assertFalse(self.link.snapshot()['lap_complete'])

    def test_q_beyond_correction_radius_and_strict_tracking_limits(self):
        path = self.prepare('track_lap')
        for pose in [track.START + [-.11, 0., 0.], track.START + [0., 0., math.radians(31.)]]:
            with self.assertRaises(MotionError):
                TrackProgress(path, True).update(pose)
        with self.assertRaisesRegex(MotionError, '超过 8 cm'):
            self.run_route('track_lap', path, self.lap_samples((.081, 0., .1)))
        self.assertEqual([m['topic'] for m in self.published], [CUSTOM_PATH])

    def test_missing_echo_or_cancel_at_q_never_sends_return(self):
        for fault in ('path_echo', 'cancel'):
            with self.subTest(fault=fault):
                self.link.reset_trip()
                self.published.clear()
                self.hold(track.START)
                path = self.prepare('track_lap')
                count = 0

                def guard():
                    nonlocal count
                    if self.link.arrived and self.link.stopped_at(track.at_q):
                        if fault == 'path_echo':
                            self.link.leg.pop('path_echo', None)
                        else:
                            count += 1
                            if count == 2:  # Last check immediately before the second publish.
                                raise MotionError('cancel at Q')

                samples = self.lap_samples()
                self.clock.sleep.side_effect = lambda _: self.frame(*next(samples))
                with self.assertRaisesRegex(MotionError, '路径未收到一致回显|cancel at Q'):
                    self.link.navigate(track.LENGTH, guard, prepared=('track_lap', path))
                self.assertEqual([m['topic'] for m in self.published], [CUSTOM_PATH])
                self.assertFalse(self.link.snapshot()['lap_complete'])

    def test_bound_grid_accepts_only_known_empty_frame(self):
        msg = self.map_msg
        for frame in ('', 'map', '/map'):
            msg['header']['frame_id'] = frame
            track.check_grid(msg)
        for frame in ('/', 'odom', 'base_link', None):
            msg['header']['frame_id'] = frame
            with self.assertRaises(ValueError):
                track.check_grid(msg)
        msg['header'].clear()
        with self.assertRaises(ValueError):
            track.check_grid(msg)
        msg['header']['frame_id'] = ''
        msg['data'][0] = 0
        with self.assertRaises(ValueError):
            track.check_grid(msg)
        msg['data'][0] = track.GRID['data'][0]
        msg['info']['origin']['position']['z'] = .01
        with self.assertRaises(ValueError):
            track.check_grid(msg)

    def test_approach_absolute_goal_or_turn_only(self):
        for delta in ([.6, -.2, 1.], [0., 0., 1.]):
            with self.subTest(delta=delta):
                self.link.reset_trip()
                start = track.START + delta
                self.hold(start)
                path = self.prepare('track_start')
                self.assertFalse(self.link.report['already_at_start'])
                samples = ((p, .1 if delta[0] else 0., .2) for p in np.linspace(start, track.START, 30))
                self.run_route('track_start', path, samples)
                self.assertEqual(self.published[-1]['topic'], GOAL)
                self.assertEqual(self.published[-1]['msg'], pose_msg(track.START))
                self.assertFalse(self.link.snapshot()['lap_complete'])
        self.assertEqual(len(self.plans), 1)
        self.assertEqual(self.plans[0]['args']['goal'], pose_msg(track.START))

    def test_near_p_cannot_skip_the_lap_or_leave_the_corridor(self):
        position = TrackProgress(track.POINTS[:, :2], True)
        position.update(track.POINTS[-1])
        self.assertEqual(position.progress, 0.)
        self.assertEqual(position.segment, 'PB')
        for p in (track.POINTS[track.BREAKS[2]], track.START + [0., 0., .55], track.START + [-.13, 0., 0.]):
            with self.assertRaises(MotionError):
                position.update(p)
        seen = []
        for p in track.POINTS:
            previous = position.progress
            position.update(p)
            self.assertGreaterEqual(position.progress, previous)
            if not seen or position.segment != seen[-1]:
                seen.append(position.segment)
        self.assertEqual(seen, ['PB', 'BC', 'CQ', 'QD', 'DA', 'AP'])
        self.assertAlmostEqual(position.progress, 1.)

    def test_premature_arrival_waits_for_a_new_report_then_finishes(self):
        path = self.prepare('track_lap')
        def samples():
            yield track.START, .02
            self.link.observe(NAV, dict(status=2, x=track.Q[0], y=track.Q[1]), self.now)
            self.assertFalse(self.link.arrived or self.link.error or self.link.snapshot()['lap_complete'])
            self.assertEqual(len(self.published), 1)
            yield from self.lap_samples()
        self.run_route('track_lap', path, samples())
        self.assertTrue(self.link.snapshot()['lap_complete'])
        self.assertEqual(len(self.published), 2)
        self.assertIn('0125', {w['code'] for w in self.link.report['warnings']})
        warnings = [w for w in self.link.report['warnings'] if w['source']=='M21']
        self.assertEqual({item['metric'] for item in warnings}, {'arrival_distance', 'arrival_remaining'})
        for item in warnings:
            self.assertEqual((item['code'], item['source'], item['unit']), ('0863' if item['metric'] == 'arrival_distance' else '0864', 'M21', 'm'))
            self.assertEqual(item['limit'], LIMITS['car']['arrival_distance_m'])
            self.assertGreater(item['peak'], item['limit'])

    def test_stale_arrival_during_correction_does_not_latch_a_fault(self):
        path = self.prepare('track_lap')
        self.run_route('track_lap', path, self.lap_samples((0., 0., .22), fault='stale'))
        self.assertTrue(self.link.snapshot()['lap_complete'])
        self.assertFalse(self.link.error)
        event, = [w for w in self.link.report['warnings'] if w['source']=='M21']
        self.assertEqual((event['source'], event['metric']), ('M21', 'arrival_state'))

    def test_arrival_echo_is_scoped_to_point_goals_and_keeps_peak(self):
        self.hold(track.START + [.3, 0., 0.])
        self.prepare('track_start')
        link = self.link
        link.sent = link.active = True
        link.sent_at = link.motion_at = self.now
        link.route_progress.s = link.route_progress.length
        link.latest[POSE] = self.now, track.START.copy()
        for error in (.21, .12):
            link.observe(NAV, dict(status=2, x=link.goal[0]+error, y=link.goal[1]), self.now)
            self.assertFalse(link.arrived)
            self.assertFalse(link.error)
        row, = link.snapshot()['warnings']
        self.assertEqual((row['code'], row['source'], row['metric'], row['unit'], row['count']),
                         ('0865', 'M21', 'arrival_target', 'm', 2))
        self.assertAlmostEqual(row['peak'], .21)
        self.assertAlmostEqual(row['actual'], .12)
        self.assertEqual(row['limit'], LIMITS['car']['arrival_target_m'])
        link.observe(NAV, dict(status=2, x=link.goal[0], y=link.goal[1]), self.now)
        self.assertTrue(link.arrived)

    def test_static_grid_never_refuses_this_lease(self):
        node = self.make_node()
        self.link.require_pnc = Mock()
        req = SimpleNamespace(mode='track_lap', distance=track.LENGTH, lease_id='fixture#1')
        grid = self.link.latest[GRID][1]
        self.link.latest[GRID] = self.now, (track.POINTS[45:46, :2], grid[1], grid[2])
        reply = node._prepare_motion(req)
        self.assertTrue(reply.success, reply.message)
        report = json.loads(reply.report_json)
        self.assertNotIn('clearance_hit', report)
        self.assertAlmostEqual(report['grid_observation']['min_dist_m'], 0.)
        self.assertEqual(report['warnings'][0]['code'], '0729')
        req.distance = 0.
        self.assertFalse(node._prepare_motion(req).report_json)

    def test_waiting_lap_keeps_watching_far_bend_and_latches_errors(self):
        path = self.prepare('track_lap')
        self.link.check_waiting_lap()
        self.assertFalse(self.link.error)
        xy = path[45] - track.START[:2]
        a = track.START[2]
        laser = np.array([[math.cos(a), math.sin(a)], [-math.sin(a), math.cos(a)]]) @ xy
        self.link.latest[SCAN] = (self.now, laser[None])
        self.link.check_waiting_lap()
        self.assertIn('实时激光障碍', self.link.snapshot()['error'])
        self.assertEqual(self.link.snapshot()['waiting_clearance_hit']['source'], 'scan')
        self.frame(track.START)
        self.link.check_waiting_lap()
        with self.assertRaisesRegex(MotionError, '激光障碍'):
            self.prepare('track_lap')
        self.assertFalse(self.published)
        self.assertTrue(self.link.stop_and_verify()[0])
        self.assertFalse(self.link.snapshot()['track_phase'])
        self.assertIsNone(self.link.snapshot()['waiting_clearance_hit'])
        self.prepare('track_lap')
        self.link.latest[LOC] = (self.now, dict(data=1))
        self.link.check_waiting_lap()
        self.assertIn('定位未就绪', self.link.snapshot()['error'])

    def make_node(self):
        try:
            from car_motion.node import CarMotionNode
        except ModuleNotFoundError as exc:
            if exc.name not in ('rospy', 'actionlib'):
                raise
            self.skipTest('ROS adapter requires the Noetic test container')
        node = CarMotionNode.__new__(CarMotionNode)
        node.link = self.link
        node.op_lock, node.state_lock = threading.Lock(), threading.RLock()
        node.shutdown_event = threading.Event()
        node.default_hb_timeout, node.stop_timeout_s = .8, 4.
        node.lease_active, node.lease_id, node._abort_reason = False, '', ''
        node.publish_status = Mock()
        return node

    def test_heartbeat_during_status_snapshot_cannot_produce_negative_lease_age(self):
        node = self.make_node()
        self.link.require_pnc = Mock()
        self.hold(scan_track.START)
        snapshot = self.link.snapshot

        def heartbeat_during_snapshot():
            data = snapshot()
            self.now += .01
            node._on_heartbeat(SimpleNamespace(data=json.dumps(dict(lease_id='job#1', stamp=self.now))))
            self.now += .002
            return data

        with patch('car_motion.node.time', self.clock), patch('car_motion.node.rospy') as ros:
            ros.is_shutdown.return_value = False
            req = SimpleNamespace(mode='scan_start', distance=scan_track.LENGTH, lease_id='job#1')
            self.assertTrue(node._prepare_motion(req).success)
            with patch.object(self.link, 'snapshot', side_effect=heartbeat_during_snapshot):
                self.assertEqual(node._compute_status_dict()['lease_age_s'], .002)

    def test_scan_heartbeat_rejects_old_replayed_and_foreign_pulses(self):
        node = self.make_node()
        self.link.require_pnc = Mock()
        self.hold(scan_track.START)

        def pulse(stamp, lease_id='job#1'):
            node._on_heartbeat(SimpleNamespace(data=json.dumps(dict(lease_id=lease_id, stamp=stamp))))

        with patch('car_motion.node.time', self.clock), patch('car_motion.node.rospy') as ros:
            ros.is_shutdown.return_value = False
            req = SimpleNamespace(mode='scan_start', distance=scan_track.LENGTH, lease_id='job#1')
            self.assertTrue(node._prepare_motion(req).success)
            start = self.now
            for _ in range(3):
                self.frame(scan_track.START)
            for bad in (None, True, 'nan', float('nan'), start, start + .01, self.now + .06):
                pulse(bad)
            pulse(self.now, 'other#1')
            self.assertEqual(node.lease_last_at, start)
            pulse(start + .4)
            self.assertAlmostEqual(node.lease_last_at, start + .4)
            self.frame(scan_track.START)
            pulse(start + .4)
            pulse(start + .36)
            self.assertAlmostEqual(node.lease_last_at, start + .4)
            for _ in range(3):
                self.frame(scan_track.START)
            pulse(self.now)
            self.clock.sleep.side_effect = lambda _: self.frame(scan_track.START)
            node._watch_waiting_lap()
            self.assertFalse(node.lease_active)
            self.assertEqual([frame['topic'] for frame in self.published], [STOP])

    def test_scan_preview_expiry_exclusive_p1_p2_and_owner_release(self):
        node = self.make_node()
        self.link.require_pnc = Mock()  # Offline vendor replay exercises only lease sequencing.
        server = Mock()
        server.is_preempt_requested.return_value = False
        a, b = scan_track.START, scan_track.END
        self.hold(a)

        def prepare(mode, lease_id):
            return node._prepare_motion(SimpleNamespace(mode=mode, distance=scan_track.LENGTH, lease_id=lease_id))

        def pulse(lease_id):
            node._on_heartbeat(SimpleNamespace(data=json.dumps(dict(lease_id=lease_id, stamp=self.now))))
            node._watch_waiting_lap()

        def execute(lease_id):
            goal = SimpleNamespace(lease_id=lease_id, distance=scan_track.LENGTH, heartbeat_timeout_s=.5)
            node._run_action(goal, server, use_prepared=True)

        with patch('car_motion.node.time', self.clock), patch('car_motion.node.rospy') as ros:
            ros.is_shutdown.return_value = False
            self.assertFalse(prepare('scan_transfer', 'job#1').success)
            self.assertTrue(prepare('scan_start', 'job#1').success)
            self.assertTrue(node.lease_active)
            self.assertFalse(node._compute_status_dict()['allow_landing'])
            self.assertFalse(prepare('scan_start', 'other#1').success)
            self.assertFalse(prepare('scan_transfer', 'other#2').success)
            self.assertTrue(prepare('scan_transfer', 'job#2').success)
            self.assertIsNone(node.prepared_route)
            execute('job#2')
            server.set_aborted.assert_called_once()
            self.assertFalse(node._compute_status_dict()['allow_landing'])
            for seq in (2, 3):
                for _ in range(55):
                    self.frame(a)
                    pulse('job#%s' % seq)
                if seq == 3:
                    execute('job#3')  # Late dispatch after 10 s must not consume a new ticket.
                    self.assertEqual(server.set_aborted.call_count, 2)
                self.assertTrue(prepare('scan_transfer', 'job#%s' % (seq + 1)).success)
            self.assertFalse(prepare('scan_transfer', 'job#3').success)
            self.assertFalse(node._prepare_motion(SimpleNamespace(mode='track_lap', distance=track.LENGTH,
                                                                 lease_id='job#5')).success)
            self.assertFalse(self.published)
            samples = iter(scan_track.POINTS)

            def tick(_dt):
                p = next(samples, None)
                self.frame(b if p is None else p, 0. if p is None else .15)
                if p is None and not self.link.arrived:
                    self.link.observe(NAV, dict(status=2), self.now)
                pulse('job#4')

            self.clock.sleep.side_effect = tick
            execute('job#4')
            server.set_succeeded.assert_called_once()
            for _ in range(55):
                self.frame(b)
                pulse('job#4')
            status = node._compute_status_dict()
            self.assertTrue(status['allow_landing'] and status['lease_active'])
            self.assertEqual((status['state'], status['lease_id']), ('STOPPED', 'job#4'))
            self.assertFalse(prepare('scan_transfer', 'job#5').success)
            self.assertFalse(prepare('scan_release', 'job#3').success)
            self.assertFalse(prepare('scan_release', 'other#4').success)
            self.assertFalse(node._on_plan_check(SimpleNamespace()).success)
            with patch.object(node, 'lease_last_at', self.now - 1.):
                self.assertFalse(node._compute_status_dict()['allow_landing'])
                self.assertFalse(prepare('scan_release', 'job#4').success)
            self.assertTrue(prepare('scan_release', 'job#4').success)
            self.assertFalse(node.lease_active)
            self.assertFalse(self.link.snapshot()['track_phase'])
            self.assertFalse(prepare('scan_release', 'job#4').success)

    def test_waiting_lease_renewal_and_watchdog_with_noetic_adapter(self):
        node = self.make_node()

        self.link.require_pnc = Mock()

        def prepare(lease_id):
            return node._prepare_motion(SimpleNamespace(mode='track_lap', distance=track.LENGTH, lease_id=lease_id))

        def pulse(lease_id):
            node._on_heartbeat(SimpleNamespace(data=json.dumps(dict(lease_id=lease_id))))

        with patch('car_motion.node.time', self.clock):
            self.assertTrue(prepare('mission#1').success)
            for _ in range(55):  # Dispatch ticket expires while the operator is still deciding.
                self.frame(track.START)
                pulse('mission#1')
                node._watch_waiting_lap()
            self.assertTrue(prepare('mission#2').success)
            token = node.prepared_route
            for stale in ('other#3', 'mission#1', 'mission#2', 'mission', 'mission#bad'):
                self.assertFalse(prepare(stale).success)
                self.assertIs(node.prepared_route, token)
            server = Mock()
            node._run_action(SimpleNamespace(lease_id='mission#1'), server, use_prepared=True)
            server.set_aborted.assert_called_once()
            bad_goal = SimpleNamespace(lease_id='mission#2', distance=track.LENGTH, heartbeat_timeout_s=9.)
            node._run_action(bad_goal, server, use_prepared=True)
            self.assertEqual(server.set_aborted.call_count, 2)
            self.assertIs(node.prepared_route, token)
            for _ in range(5):
                self.frame(track.START)
                pulse('mission#1')
            pulse('mission#2')  # A late message cannot revive the lease.
            node._watch_waiting_lap()
            self.assertFalse(node.lease_active)
            self.assertIsNone(node.prepared_route)
            self.assertEqual([m['topic'] for m in self.published], [STOP])
            self.assertTrue(node.stop_confirmed)
            self.assertFalse(self.link.snapshot()['track_phase'])

    def test_map_heading_and_new_obstacle_block_dispatch(self):
        self.link.latest[FLOOR][1]['floorId'] = 'wrong'
        with self.assertRaisesRegex(MotionError, '楼层'):
            self.prepare('track_start')
        self.link.latest[FLOOR][1]['floorId'] = track.FLOOR_ID
        self.map_msg['data'][0] = 0
        self.link.observe(GRID, self.map_msg, self.now)
        with self.assertRaisesRegex(MotionError, '地图栅格'):
            self.prepare('track_lap')
        self.map_msg['data'][0] = track.GRID['data'][0]
        self.link.observe(GRID, self.map_msg, self.now)
        self.hold(track.START + [0., 0., .11])
        with self.assertRaisesRegex(MotionError, '起点'):
            self.prepare('track_lap')
        self.link.reset_trip()
        self.hold(track.START)
        path = self.prepare('track_lap')
        grid = self.link.latest[GRID][1]
        self.link.latest[GRID] = (self.now, (path[45:46], grid[1], grid[2]))
        self.link.check_waiting_lap()
        self.link.check_waiting_lap()
        self.assertFalse(self.link.error)
        self.assertIsNone(self.link.snapshot()['waiting_clearance_hit'])
        self.run_route('track_lap', path, self.lap_samples())
        self.assertTrue(self.link.snapshot()['lap_complete'])
        rows = [w for w in self.link.report['warnings'] if w.get('cause') == 'grid']
        self.assertEqual([(w['code'], w['count']) for w in rows], [('0729', 1), ('0707', 1)])
        self.assertEqual([m['topic'] for m in self.published], [CUSTOM_PATH, CUSTOM_PATH])


class CarMotionCoreTests(unittest.TestCase):
    def setUp(self):
        self.server = _MockM65Server()
        self.link = M65Link('ws://mock:9090', self.server.map_id, connect=self.server.connect)
        self.link.connect(timeout=0.5)
        # Wait for 2.0 s stationary window.
        deadline = time.monotonic() + 4.0
        while time.monotonic() < deadline and not self.link.snapshot()['stopped']:
            time.sleep(0.05)
        self.assertTrue(self.link.snapshot()['stopped'])

    def tearDown(self):
        self.link.close()
        self.server.close()

    def test_multi_trip_plan_and_navigate_reuse(self):
        p1 = self.link.navigate(0.6, lambda: None)
        self.assertAlmostEqual(p1[0], 1.6, places=2)
        self.assertEqual(self.server.goal_count, 1)

        # Second trip reuses same link without reconnecting.
        p2 = self.link.navigate(0.5, lambda: None)
        self.assertAlmostEqual(p2[0], 2.1, places=2)
        self.assertEqual(self.server.goal_count, 2)

    def test_two_prepared_modes_use_only_their_own_topics(self):
        for mode in ('path', 'goal'):
            points = self.link.prepare_route(mode, 1., lambda: None)
            self.assertTrue(self.link.snapshot()['stopped'])
            parked = self.link.navigate(1., lambda: None, prepared=(mode, points))
            np.testing.assert_allclose(parked[:2], [2. if mode == 'path' else 3., 1.])
            self.assertEqual(len(self.server.paths), 1)
            self.assertEqual(self.server.goal_count, int(mode == 'goal'))
        path = self.server.paths[0]
        self.assertEqual(len(path), 31)
        self.assertEqual({p['point_line_speed'] for p in path}, {.15})
        self.assertEqual({p['point_angular_speed'] for p in path}, {.40})
        np.testing.assert_allclose([p['position']['x'] for p in path], np.linspace(1., 2., 31))

    def test_heartbeat_abort_stops_and_disconnect_reconnect_never_replays_goal(self):
        started_moving = threading.Event()
        abort_now = threading.Event()

        def _guard():
            if self.link.sent and self.server.v > 0.05:
                started_moving.set()
            if abort_now.is_set():
                raise MotionError('simulated heartbeat timeout')

        # Trigger disconnect right when aborting so initial stop enters STOP_UNCONFIRMED.
        def _killer():
            started_moving.wait(3.0)
            time.sleep(0.1)
            self.server.online = False
            self.server.disconnect_all()
            abort_now.set()

        t = threading.Thread(target=_killer, daemon=True)
        t.start()
        with self.assertRaises(MotionError):
            self.link.navigate(1.2, _guard)
        t.join(timeout=1.0)

        self.assertEqual(self.server.goal_count, 1)
        ok, msg = self.link.stop_and_verify(timeout_s=0.6)
        self.assertFalse(ok)
        self.assertIn('停车未确认', msg)
        self.assertTrue(self.link.stop_unconfirmed)

        # Bring M65 back online -> stop-only recovery must send /navi_stop, confirm rest, and NEVER advertise/send GOAL.
        self.server.online = True
        self.assertTrue(self.link.recover_stop_once(timeout_s=4.0))
        self.assertFalse(self.link.stop_unconfirmed)
        self.assertEqual(self.server.goal_count, 1)
        self.assertGreaterEqual(self.server.stop_count, 1)
        self.assertNotIn(GOAL, self.server.advertised_per_conn[-1])
        self.assertIn(STOP, self.server.advertised_per_conn[-1])


if __name__ == '__main__':
    unittest.main()
