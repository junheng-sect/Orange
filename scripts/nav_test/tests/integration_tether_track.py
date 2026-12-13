#!/usr/bin/env python3
"""Isolated test6 lap and cancellation with synthetic M65 feedback and preview-only gateway.

Run under Noetic against a new, empty loopback roscore on a non-default port.
The simulated aircraft follows the previous preview, with no flight dynamics or hardware.
"""
from contextlib import contextmanager
import json
import math
import os
from pathlib import Path
import sys
import time
from types import SimpleNamespace
from unittest.mock import Mock, patch
from urllib.parse import urlsplit

import numpy as np
import rosgraph
import rospy
from geometry_msgs.msg import PoseStamped, TwistStamped
from mavros_msgs.msg import PositionTarget
from nav_msgs.msg import Odometry
from std_msgs.msg import String
from std_srvs.srv import Trigger
from traj_utils.srv import CheckTrajectory, CheckTrajectoryResponse

ROOT = Path(__file__).resolve().parents[3]
sys.path[:0] = [str(ROOT / 'scripts/nav_test'), str(ROOT / 'src/navigation/car_motion/test')]
from car_bridge.calib import pose_xyyaw, signature
from car_motion import orange_path, track
from car_motion.m65_core import DRIVER, FLOOR, GOAL, GRID, LOC, NAV, ODOM, POSE, SCAN, pose_msg, rotate, wrap
from car_motion.node import CarMotionNode
from drone_navigation.gateway import Gateway
from mission_sdk.car import CarMotionClient, CarSkill
from mission_sdk.roof_follow import RoofFollow
from mission_sdk.runtime import MissionAbort
from mission_sdk.tether_track import prepare_track, release_parked_lap
from orange_gates.events import ClearanceStop, WarnTracker, clearance_event
from test_car_motion import _MockM65Server


def wait(condition, timeout=5., guard=lambda: None):
    end = time.monotonic() + timeout
    while not condition():
        guard()
        if time.monotonic() >= end or rospy.is_shutdown():
            raise RuntimeError('fixture timeout at line %d' % condition.__code__.co_firstlineno)
        time.sleep(.015)


def publish(sock, topic, msg):
    sock.inbox.put(json.dumps(dict(op='publish', topic=topic, msg=msg)))


class TrackServer(_MockM65Server):
    """Follow the actual poseEntrys on the in-memory socket, including their tangent headings."""

    def __init__(self, map_id, route_spec=track):
        self.route_spec = route_spec
        self.sid = ''
        self.sequence = 0
        self.pnc_mode = os.environ.get('FIXTURE_PNC_MODE', 'full')
        self.scan_hit = False
        self.pending = None
        self.goal_pose = None
        super().__init__(map_id=map_id)

    def on_client_frame(self, sock, frame):
        if frame['op'] == 'publish':
            topic = frame['topic']
            if topic == orange_path.PATH:
                with self.lock:
                    entries = frame['msg']['poseEntrys']
                    self.sid = entries[0]['session_id']
                    assert self.sid and all(e['session_id'] == self.sid for e in entries)
                    self.pending = entries
                    publish(sock, topic, frame['msg'])
                return
            if topic == orange_path.HEARTBEAT:
                with self.lock:
                    assert frame['msg']['data'].split()[0] == self.sid
                    if self.pending:
                        self.goal_pose = None
                        self.paths.append(self.pending)
                        goal = self.pending[-1]['position']
                        self.moving_goal = goal['x'], goal['y']
                        self.pending = None
                return
            if topic == orange_path.STOP:
                self.pending, self.sid = None, ''
                return
            if self.route_spec is track:
                assert topic in (GOAL, '/navi_stop'), topic
            self.goal_pose = pose_xyyaw(frame['msg']) if topic == GOAL else None
        super().on_client_frame(sock, frame)

    def _push_static(self, sock):
        publish(sock, FLOOR, dict(floorId=self.route_spec.FLOOR_ID, mapId=self.map_id))
        publish(sock, LOC, dict(data=3))
        grid = self.route_spec.GRID
        origin = pose_msg([*grid['origin'], 0.])['pose']
        info = dict(width=grid['width'], height=grid['height'], resolution=grid['resolution'], origin=origin)
        publish(sock, GRID, dict(header=dict(frame_id=''), info=info, data=grid['data']))

    def _tick_loop(self):
        self.yaw = self.route_spec.START[2]
        self.x, self.y = self.route_spec.START[:2] - rotate([.24, 0.], self.yaw)
        self.omega = 0.
        route = None
        previous = time.monotonic()
        while not self.stop_event.wait(.04):
            with self.lock:
                now = time.monotonic()
                dt, previous = now - previous, now
                self.stamp += dt
                arrived = False
                if self.moving_goal is None:
                    self.omega = 0.
                    route = None
                else:
                    if route is None:
                        if self.goal_pose is None:
                            entries = self.paths[-1]
                            route = np.array([pose_xyyaw(dict(pose=e)) for e in entries])
                            route[:, 2] = np.unwrap(route[:, 2])
                            self.v = entries[0]['point_line_speed']
                        else:
                            target_yaw = self.yaw + wrap(self.goal_pose[2] - self.yaw)
                            route = np.array([[self.x, self.y, self.yaw], [*self.moving_goal, target_yaw]])
                            self.v = .15
                        arc = np.r_[0., np.linalg.norm(np.diff(route[:, :2], axis=0), axis=1).cumsum()]
                        spin = self.goal_pose is not None and arc[-1] < 1.e-6
                        if spin:
                            arc[-1] = abs(target_yaw - self.yaw)
                            self.v = 0.
                        distance = 0.
                    distance += (.30 if spin else self.v) * dt
                    self.x, self.y, yaw = [np.interp(distance, arc, col) for col in route.T]
                    self.omega = wrap(yaw - self.yaw) / dt
                    self.yaw = yaw
                    if distance >= arc[-1]:
                        self.v = self.omega = 0.
                        self.moving_goal, self.nav_status, arrived = None, 2, True
                stamp = dict(secs=int(self.stamp), nsecs=int(self.stamp % 1 * 1e9))
                pose = pose_msg((self.x, self.y, self.yaw))
                pose['header']['stamp'] = stamp
                odom = dict(header=dict(stamp=stamp, frame_id='odom'),
                            twist=dict(twist=dict(linear=dict(x=self.v, y=0.), angular=dict(z=self.omega))))
                scan = dict(header=dict(stamp=stamp, frame_id='scan'), angle_min=-math.pi,
                            angle_increment=math.pi / 60., range_min=.05, range_max=10., ranges=[5.] * 120)
                if self.scan_hit and self.moving_goal:
                    scan['ranges'][60] = .25
                for sock in self.sockets:
                    if sock.closed:
                        continue
                    publish(sock, POSE, pose)
                    publish(sock, ODOM, odom)
                    publish(sock, SCAN, scan)
                    publish(sock, DRIVER, dict(MotorEnabled=0))
                    if self.route_spec is track:
                        self.sequence += 1
                        phase = ('PENDING' if self.pending else 'TRACKING' if self.sid and self.moving_goal
                                 else 'ARRIVED' if self.sid else 'IDLE')
                        publish(sock, orange_path.STATUS, dict(data=json.dumps(dict(
                            seq=self.sequence, id=self.sid, drive=True, ready='', stopped=not self.moving_goal,
                            state=phase, laser_only=self.pnc_mode == 'laser', floor_ok=True, map_ok=True, walls_ok=True))))
                    if arrived and not self.sid:
                        publish(sock, NAV, dict(status=2, x=self.x, y=self.y, z=0.))


def call(_name, fn, **kwargs):
    return fn(**kwargs)


@contextmanager
def preview_aircraft(fake, car, initial, yaw, telemetry=None):
    """Preview-only gateway and synthetic telemetry shared by both fixed routes."""
    cfg = dict(max_vel=.5, max_acc=.5, bounds_min=[-3., -3., -.2], bounds_max=[3., 3., 2.5],
               vertical_test_guard=True)
    rospy.set_param('/drone_nav/config', cfg)
    rospy.set_param('~enable_output', False)
    with patch('drone_navigation.gateway.loop'):
        gateway = Gateway()
    assert not gateway.real and gateway.output is None
    status = {}
    state = SimpleNamespace(phase='ROUTE', odom=None, odom_at=0., preview=None,
                            get=lambda topic, key: status.get(key))
    drone = SimpleNamespace(cfg=cfg, s=state, reference=(np.eye(3), np.zeros(3)), warn=WarnTracker().record,
                            pose=lambda: (initial, yaw, 0.),
                            service_call=lambda name, fn, guard, **kwargs: fn(**kwargs))
    rospy.Subscriber('/drone_nav/gateway_status', String, lambda m: status.update(json.loads(m.data), _at=time.monotonic()))
    rospy.Subscriber('/drone_nav/setpoint_preview', PositionTarget, lambda m: setattr(state, 'preview', m))
    pos = rospy.Publisher('/car/pose', PoseStamped, queue_size=2)
    twist = rospy.Publisher('/car/twist', TwistStamped, queue_size=2)
    bridge = rospy.Publisher('/car/status', String, queue_size=1, latch=True)
    car_status = String(data=json.dumps(dict(valid=True, drone_map_ok=True, clock=dict(offset_s=0.),
                                             calibration=signature(car.site))))
    state.obstacle = False
    rospy.Service('/drone_nav/check_trajectory', CheckTrajectory,
                  lambda _: CheckTrajectoryResponse(valid=not state.obstacle, reason='fixture obstacle'))

    def tick(_):
        stamp = rospy.Time.now()
        p, v = PoseStamped(), TwistStamped()
        p.header.frame_id, v.header.frame_id = 'map', 'car_base'
        p.header.stamp = v.header.stamp = stamp
        with fake.lock:
            p.pose.position.x, p.pose.position.y = fake.x, fake.y
            p.pose.orientation.z, p.pose.orientation.w = math.sin(fake.yaw / 2), math.cos(fake.yaw / 2)
            v.twist.linear.x, v.twist.angular.z = fake.v, fake.omega
        pos.publish(p)
        twist.publish(v)
        bridge.publish(car_status)
        od = Odometry()
        od.header.stamp = stamp
        preview = state.preview
        if preview is None:
            od.pose.pose.position.x, od.pose.pose.position.y, od.pose.pose.position.z = initial
            a = yaw
        else:
            od.pose.pose.position = preview.position
            a = preview.yaw
            od.twist.twist.linear.x, od.twist.twist.linear.y = rotate([preview.velocity.x, preview.velocity.y], -a)
        od.pose.pose.orientation.z, od.pose.pose.orientation.w = math.sin(a / 2), math.cos(a / 2)
        state.odom, state.odom_at = od, time.monotonic()
        with gateway.lock:
            gateway.px, gateway.px_at = od, state.odom_at
            gateway.owners_ok = gateway.input_ok = True
            gateway.owners_at = gateway.input_at = state.odom_at
            if telemetry is not None:
                telemetry(gateway, state)
            gateway.tick()

    with gateway.lock:
        gateway.alignment.r, gateway.alignment.t = drone.reference
        if telemetry is None:
            gateway.prepared = gateway.was_offboard = True
            gateway.takeoff_state, gateway.hold_p, gateway.hold_yaw = 'DONE', initial, yaw
    timer = rospy.Timer(rospy.Duration(.02), tick)
    try:
        yield drone, gateway, status
    finally:
        timer.shutdown()
        timer.join(1.)


def simulate(fake, car):
    client = car.backend
    client.on_track_warning = WarnTracker().record
    wait(lambda: client.status and client.status['stopped'])
    start, report = prepare_track(car, 'track_start', call)
    assert not track.at_start(start) and not report['already_at_start']
    initial_lease = client.lease_id
    parked = client.navigate(lambda: None, distance=track.LENGTH, approach=True)
    assert track.at_start(parked) and not client.status['allow_landing']
    assert fake.goal_count == 1 and not fake.paths
    _, report = prepare_track(car, 'track_start', call)
    assert report['already_at_start'] and initial_lease != client.lease_id
    print('Approach stopped at P, second approach skipped', flush=True)

    home = np.r_[parked[:2] + rotate([.08, -.05], parked[2]), 0.]
    yaw = parked[2] + math.radians(3.)
    car.bind_drone_frame((np.eye(3), np.zeros(3)))
    car.capture_roof_offset(home, yaw, parked)
    with preview_aircraft(fake, car, home + [0., 0., .7], yaw) as (drone, gateway, status):
        state = drone.s
        for seq in (1, 2):
            previous = client.lease_id
            start, report = prepare_track(car, 'track_lap', call)
            assert client.lease_id != previous and track.at_start(start)
            np.testing.assert_allclose(report['plan_xyyaw'], track.POINTS)
            with gateway.lock:
                gateway.run_seq = seq
            wait(lambda: status.get('run_seq') == seq and status['state'] == 'READY' and state.preview)
            follow = RoofFollow(drone, car, .7)
            follow.track_heading = True
            follow.setup()
            segments = []
            try:
                wait(lambda: follow.twists and follow.poses and follow.status)
                follow.start(0., yaw, np.array([1., 0.]), follow.guard)
                wait(lambda: follow.clearance_ready.is_set() and gateway.running, guard=follow.guard)
                assert gateway.follow_profile == 'shaped-pva' and len(fake.paths) == 2 * (seq - 1)

                early_sent = False
                def guard():
                    nonlocal early_sent
                    follow.guard()
                    if gateway.fault:
                        raise AssertionError(gateway.fault)
                    if client.status.get('lap_leg') == 'PBCQ':
                        assert not client.status['allow_landing'] and not client.status['lap_complete']
                        if seq == 1 and not early_sent and fake.v > .01 and client.status.get('segment') == 'PB':
                            with fake.lock:
                                for sock in fake.sockets:
                                    if not sock.closed:
                                        publish(sock, NAV, dict(status=2, x=track.Q[0], y=track.Q[1]))
                            early_sent = True
                        if (seq == 2 and client.status['pnc']['state'] == 'ARRIVED'
                                and track.at_q(client.check()) and track.at_q([fake.x, fake.y, fake.yaw])):
                            state.obstacle = True
                    if fake.v > .01 and client.status['track_phase'] == 'track_lap':
                        segment = client.status['segment']
                        if not segments or segments[-1] != segment:
                            segments.append(segment)

                try:
                    parked = car.go_to(guard, distance=track.LENGTH)
                except MissionAbort as exc:
                    if seq != 2 or 'fixture obstacle' not in str(exc):
                        raise
                    event = follow.first_fault['error_event']
                    assert (event['code'], event['source']) == ('E04', 'F27'), event
                    follow.abort()
                    detail = car.stop_and_verify()
                    assert '已复核停车' in detail and fake.stop_count > 0 and fake.v == 0., detail
                    wait(lambda: gateway.fault and not gateway.running and np.linalg.norm(gateway.hold_v) < .001)
                    assert track.at_q([fake.x, fake.y, fake.yaw])
                    assert len(fake.paths) == 3 and fake.paths[0][0]['session_id'] != fake.paths[2][0]['session_id']
                    assert fake.goal_count == 1 and not client.status['lap_complete']
                    print('Repeated PBCQ, E04 during Q stop: both stopped, no return path', flush=True)
                    continue
                assert seq == 1 and segments == list(track.SEGMENTS), segments
                assert early_sent and client.report['path_backend'] == 'orange'
                print('OrangePNC echo + heartbeat, stale vendor arrival ignored', flush=True)
                assert track.at_start(parked) and client.landing_allowed() and fake.v == 0.
                follow.parked_yaw = parked[2] + car.roof_yaw_offset
                follow.parked = car.target_above(parked, 0., .7)
                wait(lambda: np.linalg.norm(follow.reference[1]) <= .01 and
                     np.linalg.norm(follow.reference[0] - follow.parked[:2]) <= .015, guard=guard)
                follow.finish(guard)
                assert not gateway.running and not gateway.fault
                rows = np.asarray(follow.samples)
                assert abs(rows[-1, 10] - yaw - math.tau) < .02
                assert [len(p) for p in fake.paths] == [70, 70] and fake.goal_count == 1
                assert [leg['name'] for leg in client.report['legs']] == ['PBCQ', 'QDAP']
                assert all(leg['path_echo'] and 'correction' not in leg for leg in client.report['legs'])
                assert len({leg['session'] for leg in client.report['legs']}) == 2
                assert not client.prepare_motion(mode='track_release', distance=track.LENGTH,
                                                 lease_id='another-trip').success
                release_parked_lap(car, call)
                wait(lambda: not client.status.get('track_phase'))
                with fake.lock:
                    fake.x -= .12
                wait(lambda: not client.stopped())
                wait(lambda: client.stopped())
                assert not client.status['error'] and not track.at_start(client.check())
                with fake.lock:
                    fake.x += .12
                wait(lambda: not client.stopped())
                wait(lambda: client.stopped() and track.at_start(client.check()))
                print('Full lap, segments=%s, preview samples=%d, max XY=%.3f m, yaw travel=%.2f deg' %
                      (segments, len(rows), rows[:, 12].max(), math.degrees(rows[-1, 10] - yaw)), flush=True)
            finally:
                follow.close()


def check_scan_stop(fake, car):
    """Inject a real scan hit into the adapter after dispatch, before station Q."""
    with fake.lock:
        fake.x, fake.y, fake.yaw = track.START
        fake.scan_hit = True
    client = car.backend
    # Do not reuse the latched Q stop while resetting only the synthetic pose to P.
    wait(lambda: client.status and not client.stopped())
    wait(lambda: client.stopped() and track.at_start(client.check()))
    prepare_track(car, 'track_lap', call)
    count = len(fake.paths)
    try:
        client.navigate(lambda: None, distance=track.LENGTH)
    except ClearanceStop as stop:
        event = clearance_event(stop, 'ROUTE')
        assert (event['code'], event['source']) == ('E10', 'M10')
        assert stop.confirmed and stop.report['hit']['source'] == 'scan'
        assert len(fake.paths) == count+1 and fake.v == 0. and fake.goal_count == 1
        print('E10/M10 on laser hit: stopped, no Q departure or vendor correction', flush=True)
    else:
        raise AssertionError('laser hit did not reach the action result')


def run_fixture(simulation, task, route_spec):
    uri = urlsplit(os.environ.get('ROS_MASTER_URI', ''))
    if uri.hostname != '127.0.0.1' or uri.port in (None, 11311):
        raise RuntimeError('use a private loopback roscore on a non-default port')
    if any(node != '/rosout' for group in rosgraph.Master('/track_fixture').getSystemState()
           for _, nodes in group for node in nodes):
        raise RuntimeError('fixture requires an empty master')
    rospy.init_node('track_fixture')
    fake = TrackServer(map_id=route_spec.MAP_ID, route_spec=route_spec)
    vehicle = CarMotionNode(url='ws://mock', map_id=route_spec.MAP_ID, connect=fake.connect)
    client = None
    try:
        wait(lambda: vehicle.link.snapshot()["stopped"] and vehicle.link.snapshot()["map_ok"])
        if route_spec is track:
            with patch('car_motion.orange_owner.Owner') as owner:
                owner.return_value.path.exists.return_value = False
                vehicle._register_pnc()
            vehicle.owner.start.return_value = orange_path.Session('a'*16, fake.pnc_mode)
            vehicle.owner.path.exists.return_value = True
            vehicle._ground_only = Mock()
            reply = rospy.ServiceProxy('/car_motion/pnc_' + fake.pnc_mode, Trigger)()
            vehicle._ground_only.assert_called_once_with(False)
            assert vehicle.link.pnc_status()['mode'] == fake.pnc_mode
            assert reply.success and not fake.paths and not fake.goal_count, reply.message
        client = CarMotionClient(task_id=task, expected_map_id=fake.map_id, prepared_motion=True)
        site = dict(drone_map='fixture', car_map_id=int(fake.map_id), height=.2,
                    map_car=np.eye(4), map_drone=np.eye(4), car_drone=np.eye(4))
        simulation(fake, CarSkill(client, site))
        if route_spec is track:
            wait(lambda: not vehicle.lease_active and not vehicle.link.track_phase)
            client.close()
            client = CarMotionClient(task_id=task, expected_map_id=fake.map_id, prepared_motion=True)
            check_scan_stop(fake, CarSkill(client, site))
            vehicle.owner.path.exists.return_value = False
            wait(lambda: not vehicle.lease_active and not vehicle.link.track_phase)
            reply = rospy.ServiceProxy('/car_motion/pnc_release', Trigger)()
            assert reply.success, reply.message
            vehicle.owner.release.assert_called_once()
            assert not vehicle.link.pnc_status()['ready']
            print('OrangePNC ground lifecycle mock: prepared and released without dispatch', flush=True)
    finally:
        if client:
            client.close()
        vehicle.shutdown()
        fake.close()
        # In rospy the publisher can be closed while an action status timer
        # is still in publish_status_async. Drain fixture-owned timers first.
        for server in (vehicle.action_server, vehicle.prepared_server):
            timer = server.action_server.status_timer
            if timer is not None:
                timer.shutdown()
                timer.join(1.)
                assert not timer.is_alive()
        rospy.signal_shutdown('fixture complete')


def main():
    run_fixture(simulate, 'tether_test6', track)


if __name__ == '__main__':
    main()
