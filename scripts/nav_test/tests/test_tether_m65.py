"""Deterministic vendor goal/plan, raw odometry, map and scan feedback without ROS or a car."""
import json
import math
from pathlib import Path
import sys
import unittest
from unittest.mock import Mock, patch

import numpy as np

NAV_DIR = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(NAV_DIR))
sys.path.insert(0, str(NAV_DIR.parents[1] / 'src/localization/car_bridge/src'))
import tether_m65 as m


class Clock:
    def __init__(self):
        self.t = 10.
        self.hook = lambda: None

    def monotonic(self):
        return self.t

    time = monotonic

    def sleep(self, dt):
        self.t += dt
        self.hook()


class Vendor:
    def __init__(self, clock, yaw=.7, stop_x=1., scenario='ok'):
        self.clock, self.yaw, self.stop_x, self.scenario = clock, yaw, stop_x, scenario
        self.frames = []
        self.dist = 0.
        self.goal_time = self.still_at = None
        self.initial = np.array([.37, -.21, yaw])
        self.trip = None

    def send(self, raw):
        frame = json.loads(raw)
        self.frames.append(frame)
        if frame['op'] == 'call_service':
            path = [frame['args']['start'], frame['args']['goal']]
            if self.scenario == 'detour_' + frame['id'].split('-')[-1]:
                offset = m.rotate([.30, .35], self.yaw)
                path.insert(1, m.pose_msg([*(self.initial[:2]+offset), self.yaw]))
            self.trip.plan = dict(path=path)
        if frame['op'] == 'publish' and frame['topic'] == m.GOAL:
            self.goal_time = self.clock.monotonic()

    def close(self):
        pass

    def sample(self):
        now = self.clock.monotonic()
        elapsed = None if self.goal_time is None else now-self.goal_time
        v = 0.
        if elapsed is not None and self.still_at is None:
            self.dist = min(self.stop_x, elapsed*.5)
            v = .5 if self.dist < self.stop_x else 0.
            if not v:
                self.still_at = now
            if self.scenario == 'disconnect' and elapsed > .5:
                self.trip.link_error = 'mock disconnect'
        stamp = dict(secs=int(now), nsecs=round((now-int(now))*1e9))
        p = m.pose_msg([*(self.initial[:2]+m.rotate([self.dist, 0], self.yaw)), self.yaw])
        p['header']['stamp'] = stamp
        self.trip.observe(m.POSE, p, now)
        self.trip.observe(m.DRIVER, dict(MotorEnabled=int(self.scenario == 'hand_push')), now)
        self.trip.observe(m.ODOM, dict(header=dict(stamp=stamp), twist=dict(twist=dict(
            linear=dict(x=v, y=0), angular=dict(z=0)))), now)
        self.trip.observe(m.SCAN, dict(header=dict(frame_id='scan', stamp=stamp), ranges=[5.]*360,
                          range_min=.05, range_max=10., angle_min=-math.pi, angle_increment=math.pi/180), now)
        if elapsed is not None:
            goal = self.trip.goal
            if elapsed < .10:
                self.trip.observe(m.NAV, dict(status=1), now)
            if elapsed < .1 or (self.dist >= self.trip.distance - .09 and self.scenario != 'old_only'):
                self.trip.observe(m.NAV, dict(status=2, x=goal[0], y=goal[1]), now)

    def open(self):
        with patch.object(m.threading.Thread, 'start'):
            self.trip = m.CarTrip('ws://mock', 7, lambda *a, **kw: self)
        trip = self.trip
        trip.observe(m.ANDROID_LOC, dict(data=10), self.clock.monotonic())
        # The real M65 latches a grid with no frame name, sometimes before the floor identity.
        grid = dict(header=dict(frame_id=''), info=dict(width=100, height=100, resolution=.1,
                    origin=m.pose_msg([-5., -5., 0.])['pose']), data=[0]*10000)
        trip.observe(m.GRID, grid, self.clock.monotonic())
        trip.observe(m.FLOOR, dict(mapId=7, floorId=1), self.clock.monotonic())
        self.clock.hook = self.sample
        self.sample()
        for _ in range(24):
            self.clock.sleep(.1)
        return trip


class CarTests(unittest.TestCase):
    def open(self, capture=True, **kw):
        clock = Clock()
        self.enter(patch.dict(sys.modules, websocket=Mock(WebSocketTimeoutException=TimeoutError)))
        self.enter(patch.object(m, 'time', clock))
        v = Vendor(clock, **kw)
        trip = v.open()
        if capture:
            trip.capture()
        return v, trip

    def enter(self, ctx):
        self.addCleanup(ctx.stop)
        return ctx.start()

    def test_raw_odom_parking_limits(self):
        for v, w, still in ((0., .039, True), (.01, -.05, True), (0., .05, True),
                            (0., .0501, False), (0., -.058, False), (.0101, 0., False)):
            with self.subTest(v=v, w=w):
                vendor, trip = self.open()
                vendor.clock.t += .02
                now = vendor.clock.t
                stamp = dict(secs=int(now), nsecs=round((now-int(now))*1e9))
                trip.observe(m.ODOM, dict(header=dict(stamp=stamp),
                                         twist=dict(twist=dict(linear=dict(x=v, y=0.), angular=dict(z=w)))), now)
                self.assertEqual(trip.stopped(), still)
                self.assertEqual(bool(trip.error), not still)

    def test_motor_lock_requires_fresh_known_drive_state(self):
        vendor, trip = self.open(capture=False)
        now = vendor.clock.t
        self.assertTrue(any(f['op'] == 'subscribe' and f['topic'] == m.DRIVER for f in vendor.frames))
        del trip.latest[m.DRIVER]
        with self.assertRaisesRegex(m.TripError, '电机锁反馈'):
            trip.capture()
        for msg, age in [({}, 0), ({'MotorEnabled': 2}, 0), ({'MotorEnabled': False}, 0),
                         ({'MotorEnabled': 0}, .51), ({'MotorEnabled': 1}, 0)]:
            with self.subTest(msg=msg, age=age):
                trip.observe(m.DRIVER, msg, now-age)
                with self.assertRaisesRegex(m.TripError, '预检不通过'):
                    trip.capture()
        trip.observe(m.DRIVER, {'MotorEnabled': 0}, now)
        trip.capture()

    def test_native_goal_heading_rollout_and_one_send(self):
        for yaw in (0., math.pi/2, -2.5):
            with self.subTest(yaw=yaw):
                vendor, trip = self.open(yaw=yaw, stop_x=.96)
                trip.navigate(lambda: None)
                self.assertGreaterEqual(vendor.clock.t-vendor.still_at, 2.)
                self.assertAlmostEqual(trip.report['peak_mps'], .5)
                self.assertAlmostEqual(trip.report['stop_error_m'], .04)
                self.assertGreater(trip.report['motion_to_rest_s'], 1.8)
                with self.assertRaises(m.TripError):
                    trip.navigate(lambda: None)
                frames = [f for f in vendor.frames if f['op'] == 'publish']
                self.assertEqual([f['topic'] for f in frames], [m.GOAL])
                self.assertEqual(set(frames[0]['msg']), {'header','pose'})
                self.assertEqual(frames[0]['msg']['header']['frame_id'], 'map')
                np.testing.assert_allclose(m.pose_xyyaw(frames[0]['msg']),
                    [vendor.initial[0]+math.cos(yaw), vendor.initial[1]+math.sin(yaw), yaw])

    def test_old_ack_even_after_active_is_insufficient(self):
        vendor, trip = self.open(scenario='old_only')
        trip.observe(m.NAV, dict(status=2, x=trip.goal[0], y=trip.goal[1]), vendor.clock.t)
        with self.assertRaisesRegex(m.TripError, '超时'):
            trip.navigate(lambda: None)
        self.assertFalse(trip.arrived)
        self.assertIsNone(trip.parked)

    def test_disconnect_then_reconnect_only_stops(self):
        vendor, trip = self.open(scenario='disconnect')
        with self.assertRaises(m.TripError):
            trip.navigate(lambda: None)
        # Independent stop-only socket gets no feedback from the mock.
        self.assertIn('停车未确认', trip.stop_and_verify())
        trip.link_error = ''
        with self.assertRaises(m.TripError):
            trip.navigate(lambda: None)
        self.assertEqual([f['topic'] for f in vendor.frames if f['op']=='publish'], [m.GOAL, m.STOP])

    def test_recovered_connection_can_confirm_stop_without_replaying_goal(self):
        v, trip = self.open()
        recovery_frames = []
        trip.link_error = 'connection closed'
        class StopOnly:
            def send(self, raw):
                recovery_frames.append(json.loads(raw))

            def recv(self):
                v.clock.sleep(.1)
                now = v.clock.t
                stamp = dict(secs=int(now), nsecs=round((now-int(now))*1e9))
                if round(now*10) % 2:
                    topic, msg = m.POSE, m.pose_msg(v.initial)
                    msg['header']['stamp'] = stamp
                else:
                    topic = m.ODOM
                    msg = dict(header=dict(stamp=stamp), twist=dict(twist=dict(
                        linear=dict(x=0., y=0.), angular=dict(z=0.))))
                return json.dumps(dict(op='publish', topic=topic, msg=msg))

            def close(self):
                pass
        v.clock.hook = lambda: None
        trip.connect = lambda *args, **kwargs: StopOnly()
        self.assertIn('重连后已发 /navi_stop，已复核停车', trip.stop_and_verify())
        self.assertEqual([f['topic'] for f in recovery_frames if f['op']=='publish'], [m.STOP])
        self.assertNotIn(m.GOAL, [f.get('topic') for f in recovery_frames])
        with self.assertRaises(m.TripError):
            trip.navigate(lambda: None)

    def test_stale_odometry_cannot_confirm_stop(self):
        v, trip = self.open()
        v.clock.hook = lambda: None
        self.assertIn('停车未确认', trip.stop_and_verify())
        self.assertFalse(trip.stopped())

    def test_detour_and_clearance(self):
        v, trip = self.open()
        a, b = trip.start, trip.goal
        for offset in (m.rotate([.4, .35], a[2]), m.rotate([-.12, 0.], a[2]), m.rotate([.10, .24], a[2])):
            pts = [m.pose_msg(a), m.pose_msg([*(a[:2]+offset), a[2]]), m.pose_msg(b)]
            with self.assertRaises(m.TripError):
                m.path_points(dict(path=pts), a, b)
        turn = m.pose_msg([*((a[:2]+b[:2])/2), a[2]+math.pi])
        with self.assertRaisesRegex(m.TripError, '规划姿态'):
            m.path_points(dict(path=[m.pose_msg(a), turn, m.pose_msg(b)]), a, b)
        obs = np.array([(a[:2]+b[:2])/2])
        grid = (obs, .05, [-5., -5., 5., 5.])
        rec = {}
        with self.assertRaisesRegex(m.TripError, '地图障碍或未知栅格.*净空不足'):
            m.clearance(np.array([a[:2], b[:2]]), grid, np.empty((0,2)), a, record=rec)
        self.assertEqual(rec['clearance_hit']['source'], 'grid')
        self.assertEqual(rec['clearance_hit']['hits'], 1)
        empty_grid = (np.empty((0, 2)), .05, [-5., -5., 5., 5.])
        scan_rec = {}
        with self.assertRaisesRegex(m.TripError, '实时激光障碍.*净空不足'):
            m.clearance(np.array([a[:2], b[:2]]), empty_grid, np.array([[0.30, 0.10]]), a, record=scan_rec)
        self.assertEqual(scan_rec['clearance_hit']['source'], 'scan')
        self.assertEqual(scan_rec['clearance_hit']['hits'], 1)
        self.assertAlmostEqual(scan_rec['clearance_hit']['nearest_car_forward_left_m'][0], 0.30, places=3)
        self.assertAlmostEqual(scan_rec['clearance_hit']['nearest_car_forward_left_m'][1], 0.10, places=3)

    def test_allows_m65_grid_kink_and_mild_corridor_arc(self):
        start = np.array([0.2094, 0.7057, math.radians(0.90)])
        goal = np.array(m.forward(start, 0.50))
        # Observed real M65 +X 0.50 m GlobalPlanner output with 2-cell initial -Y kink.
        raw_xy = [
            (0.20, 0.70), (0.20, 0.65), (0.20, 0.60), (0.20, 0.65), (0.20, 0.65),
            (0.25, 0.65), (0.25, 0.65), (0.30, 0.65), (0.30, 0.65), (0.35, 0.65),
            (0.35, 0.65), (0.40, 0.65), (0.40, 0.65), (0.45, 0.65), (0.45, 0.65),
            (0.50, 0.65), (0.50, 0.65), (0.55, 0.65), (0.55, 0.65), (0.60, 0.65),
            (0.60, 0.65), (0.65, 0.65), (0.65, 0.65), (0.70, 0.70),
        ]
        reply = dict(path=[dict(header=dict(frame_id='map'),
                                pose=dict(position=dict(x=x, y=y, z=0.),
                                          orientation=dict(x=0., y=0., z=0., w=1.)))
                           for x, y in raw_xy])
        rec = {}
        pts = m.path_points(reply, start, goal, rec)
        self.assertEqual(len(pts), len(raw_xy) + 2)
        self.assertGreater(rec['lateral_m'], 0.10)
        self.assertLessEqual(rec['lateral_m'], m.PLAN_LATERAL_LIMIT)
        # Runtime corridor allows mild arc/heading and still rejects wide detour or turnaround.
        m.check_corridor(start, np.array([0.45, 0.52, start[2] + math.radians(30)]), 0.50)
        with self.assertRaises(m.TripError):
            m.check_corridor(start, np.array([0.45, 0.40, start[2]]), 0.50)
        with self.assertRaises(m.TripError):
            m.check_corridor(start, np.array([0.45, 0.70, start[2] + math.radians(60)]), 0.50)

    def test_native_grid_metadata_and_occupancy(self):
        grid = dict(info=dict(resolution=.05, width=3, height=1,
                              origin=m.pose_msg([1., 2., 0.])['pose']), data=[-1, 0, 100])
        for frame in ('', 'map', '/map'):
            grid['header'] = dict(frame_id=frame)
            obstacles, _, _ = m.map_obstacles(grid)
            np.testing.assert_allclose(obstacles, [[1.025, 2.025], [1.125, 2.025]])
        for bad in (dict(header=dict(frame_id='odom')), dict(data=[0, 1]),
                    dict(data=[0, None, 0]), dict(data=[101, 0, -1])):
            with self.subTest(bad=bad), self.assertRaises(m.TripError):
                m.map_obstacles(dict(grid, **bad))

    def test_grid_requires_matching_floor_and_pose(self):
        vendor, trip = self.open(capture=False)
        now = vendor.clock.t
        del trip.latest[m.FLOOR]
        with self.assertRaisesRegex(m.TripError, '/current_floormap'):
            trip.capture()
        trip.observe(m.FLOOR, dict(mapId=8, floorId=1), now)
        with self.assertRaisesRegex(m.TripError, '标定 ID'):
            trip.capture()
        trip.observe(m.FLOOR, dict(mapId=7, floorId=1), now)
        with self.assertRaisesRegex(m.TripError, '地图切换'):
            trip.capture()
        pose = m.pose_msg(vendor.initial)
        pose['header'] = dict(frame_id='odom', stamp=dict(secs=int(now+1), nsecs=0))
        with self.assertRaisesRegex(m.TripError, '车姿不在'):
            trip.observe(m.POSE, pose, now+.1)
        self.assertEqual(trip.report['goal_attempts'], 0)

    def test_failed_navigation_and_manual_stop_latch(self):
        for topic, value in ((m.NAV, dict(status=3)), (m.TASK, dict(data=3)), (m.STOP, dict(data=5)),
                             (m.ANDROID_LOC, dict(data=9))):
            with self.subTest(topic=topic):
                v, trip = self.open()
                trip.sent = True
                trip.sent_at = v.clock.t
                trip.observe(topic, value, v.clock.t)
                with self.assertRaises(m.TripError):
                    trip.check()


if __name__ == '__main__':
    unittest.main()
