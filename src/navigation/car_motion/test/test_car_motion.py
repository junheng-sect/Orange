"""Unit tests for resident car_motion M65Link: heartbeat stop, stop-only reconnect, STOP_UNCONFIRMED."""
import json
import math
import queue
import threading
import time
import unittest

import numpy as np

from car_motion.m65_core import (
    ANDROID_LOC, CUSTOM_PATH, DRIVER, FLOOR, GOAL, GRID, LOC, NAV, ODOM, PLAN, POSE, SCAN, STOP,
    M65Link, MotionError,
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


class ParkingLimitTests(unittest.TestCase):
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
