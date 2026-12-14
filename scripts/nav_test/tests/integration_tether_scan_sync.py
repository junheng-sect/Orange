#!/usr/bin/env python3
"""Test7 transfer on an empty, isolated Noetic master, with no hardware output.

Real car_motion, flight gateway, transfer orchestration and ROS services. The
vehicle socket, FCU telemetry, planner terminal samples, grid and winch are
synthetic. No camera or physical flight/tether dynamics are exercised.
"""
import json
import math
import os
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest.mock import patch
from types import SimpleNamespace

import numpy as np
import rospy
from geometry_msgs.msg import PoseStamped
from mavros_msgs.msg import EstimatorStatus, ExtendedState, State
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger
from traj_utils.srv import CheckTrajectory

from integration_tether_track import call, preview_aircraft, run_fixture, wait
from car_motion import scan_track as route
from car_motion.m65_core import rotate
from drone_navigation.msg import NavigationCommand
from drone_navigation.ros_common import put, xyz
from drone_navigation.srv import ConfigureRun, SetRoofFollow
from mission_sdk.drone import DroneSkill
from mission_sdk.roof_follow import RoofFollow
from mission_sdk.runtime import MissionAbort, MissionContext
from orange_gates.events import WarnTracker
from mission_sdk.tether_scan_sync import TetherScanSyncMission, prepare_transfer, release_scan, run_car_only
from mission_sdk.tether_track import prepare_track
from nav_forward import yaw_of
from nav_tether_test3 import SHELF_YAW_DEG, UPPER_Z


ROOF_Z = .40
SHELF_YAW = math.radians(SHELF_YAW_DEG)


def telemetry(gateway, state):
    """The simulated FCU tracks the previous preview, clamped to the roof."""
    # The fixture uses identical drone_odom and PX4 frames. The production
    # anchor service checks freshness of both halves of this pair.
    gateway.odom = state.odom
    stamp = state.odom.header.stamp
    position = state.odom.pose.pose.position
    position.z = max(ROOF_Z, position.z)
    air = position.z > ROOF_Z + .001
    if gateway.land_state == 'DESCENDING' and not air:
        state.armed = False
    armed = getattr(state, 'armed', False)
    est = EstimatorStatus(attitude_status_flag=True, velocity_horiz_status_flag=True,
                          velocity_vert_status_flag=True, pos_horiz_rel_status_flag=True,
                          pos_vert_abs_status_flag=True)
    ext = ExtendedState(landed_state=(ExtendedState.LANDED_STATE_IN_AIR if air
                                      else ExtendedState.LANDED_STATE_ON_GROUND))
    est.header.stamp = ext.header.stamp = stamp
    gateway.on_est(est)
    gateway.on_ext(ext)
    gateway.vertical_permit(Bool(True))
    gateway.on_state(State(connected=True, armed=armed, mode='OFFBOARD' if armed and gateway.prepared else 'POSCTL'))


def trigger(name):
    reply = rospy.ServiceProxy('/drone_nav/' + name, Trigger)()
    assert reply.success, reply.message


def climb(gateway, state, status):
    wait(lambda: gateway.on_ground() and gateway.state and not gateway.state.armed)
    reply = rospy.ServiceProxy('/drone_nav/configure_scan_run', ConfigureRun)(
        takeoff_height=.70, vertical_test_land_vel=.10, vertical_test_guard=True,
        allow_short_goals=True, reset_aborted=True, map_id='fixture')
    assert reply.success, reply.message
    state.armed = True
    wait(lambda: gateway.state.armed and status.get('run_seq') == reply.run_seq)
    trigger('prepare_takeoff')
    wait(lambda: gateway.was_offboard and gateway.ready)
    trigger('takeoff')
    wait(lambda: status.get('takeoff') == 'DONE' and status['state'] == 'READY', timeout=7.)
    assert status['scan_run'] and not gateway.real and gateway.output is None
    return reply.run_seq


def planner_arrival(gateway, position, yaw, **_):
    """Exercise the normal EGO terminal → arrived/cancel → stationary hold callbacks."""
    goal = PoseStamped()
    goal.header.seq = gateway.cancel_count + 1
    goal.header.stamp = rospy.Time.now()
    command = NavigationCommand(generation=goal.header.seq, terminal=True, yaw=yaw)
    command.header.frame_id = 'drone_odom'
    command.header.stamp = rospy.Time.now()
    put(command.position, position)
    with gateway.lock:
        gateway.on_goal(goal)
        gateway.on_cmd(command)
    wait(lambda: gateway.running and gateway.terminal is not None)
    wait(lambda: np.linalg.norm(xyz(gateway.px.pose.pose.position) - position) < .001)
    with gateway.lock:
        gateway.on_arrived(None)
        gateway.on_cancel(None)
        assert gateway.scan_arrived and not gateway.running


def transfer_fixture(fake, car, preview, gateway, status, home, parked, seq, inject):
    state = preview.s
    state.st = dict(gateway_status=status)
    state.land_requested = False
    state.get = lambda topic, key='state': 'IDLE' if topic == 'executor_status' else status.get(key)
    state.pose = lambda: (xyz(state.odom.pose.pose.position), yaw_of(state.odom.pose.pose.orientation),
                          np.linalg.norm(xyz(state.odom.twist.twist.linear)))
    journal = SimpleNamespace(flight=dict(stages=[]), record={}, warnings=WarnTracker(), save=lambda: None)
    drone = DroneSkill(preview.cfg, state, None, None, journal=journal, real_output=False,
                       prepare=rospy.ServiceProxy('/drone_nav/prepare', Trigger))
    drone.reference, drone.scan_run_seq = preview.reference, seq
    drone.fly_to = lambda position, yaw, **kw: planner_arrival(gateway, position, yaw, **kw)
    # Start at the end of the left scan. Use the production handoff, rest,
    # route re-preparation, command stream, parked guard and abort hooks.
    mission = TetherScanSyncMission.__new__(TetherScanSyncMission)
    mission.drone, mission.car, mission.journal = drone, car, journal
    mission.grid = SimpleNamespace(guard=lambda: None,
                                   path=rospy.ServiceProxy('/drone_nav/check_trajectory', CheckTrajectory))
    mission.winch = SimpleNamespace(guard=lambda: None, publish_permit=lambda allow: gateway.vertical_permit(Bool(allow)))
    mission.scanner = SimpleNamespace(preflight_stream_problem=lambda _: '')
    mission.status = rospy.Publisher('/tether_test7/status', String, queue_size=1)
    mission.run_seq, mission.car0, mission.shelf_yaw = seq, parked, SHELF_YAW
    mission.pnc_mode = fake.pnc_mode
    mission.home = mission.home_map = home
    mission.prepared = mission.reserved = mission.at_start = True
    mission._recovering = mission.transferring = mission.right = mission.camera_ready = mission.roof_approach = False
    mission.carry, mission.stage, mission.published_at = None, '', 0.
    mission.follow = RoofFollow(drone, car, .70)
    mission.follow.track_heading, mission.follow.shelf_map_z = True, UPPER_Z
    mission.follow.setup()

    def guard(**_):
        mission._guard()
        if inject and mission.transferring and fake.v > .01:
            state.obstacle = True

    mission.ctx = MissionContext('tether_test7', drone, journal)
    mission.ctx.guard = guard
    wait(lambda: mission.follow.poses and mission.follow.twists and mission.follow.status)
    return mission


def simulate(fake, car):
    client = car.backend
    wait(lambda: client.status and client.status['stopped'])
    start, report = prepare_track(car, 'scan_start', call, route=route)
    assert not route.at_start(start) and not report['already_at_start']
    parked = client.navigate(lambda: None, distance=route.LENGTH, approach=True)
    assert route.at_start(parked) and not client.status['allow_landing']
    assert fake.goal_count == 1 and not fake.paths
    home = np.r_[parked[:2] + rotate([.08, -.05], parked[2]), ROOF_Z]
    yaw = parked[2]
    car.bind_drone_frame((np.eye(3), np.zeros(3)))
    car.capture_roof_offset(home, yaw, parked)
    follow_service = rospy.ServiceProxy('/drone_nav/set_roof_follow', SetRoofFollow)
    with preview_aircraft(fake, car, home, yaw, telemetry) as (preview, gateway, status):
        for inject in (False, True):
            if inject:
                # Reset only the synthetic pose after the first run released P2.
                with fake.lock:
                    fake.x, fake.y = parked[:2]
                preview.s.preview = None
                wait(lambda: not client.stopped())
                wait(lambda: client.stopped() and route.at_start(client.check()))
                _, report = prepare_track(car, 'scan_start', call, route=route)
                assert report['already_at_start'] and fake.goal_count == 1
            _, report = prepare_transfer(car, call, preview=True)
            np.testing.assert_array_equal(report['plan_xyyaw'], route.POINTS)
            token = client.lease_id
            wait(lambda: client.status['lease_id'] == token and client.status['state'] == 'READY')
            assert not client.status['allow_landing']
            seq = climb(gateway, preview.s, status)
            assert not follow_service(run_seq=seq, start=True, profile='shaped-pva').success
            mission = transfer_fixture(fake, car, preview, gateway, status, home, parked, seq, inject)
            try:
                planner_arrival(gateway, home + [0., .15, UPPER_Z - ROOF_Z], SHELF_YAW)
                try:
                    mission._transfer()
                except MissionAbort as exc:
                    if not inject or 'fixture obstacle' not in str(exc):
                        raise
                    mission._on_abort(str(exc))
                    result = mission.journal.flight
                    assert result['first_fault']['source'] == 'roof_follow'
                    assert '已复核停车' in result['car_abort_stop'] and fake.v == 0. and fake.stop_count
                    wait(lambda: gateway.vertical_aborted and not gateway.running and np.linalg.norm(gateway.hold_v) < .001)
                    assert len(fake.paths) == 2
                    assert fake.paths[0][0]['session_id'] != fake.paths[1][0]['session_id']
                    assert all(dict(a, session_id='') == dict(b, session_id='')
                               for a, b in zip(*fake.paths)) and len(fake.paths[1]) == 31
                    print('Obstacle during repeated transfer: gateway and M65 stopped; no new goal', flush=True)
                    continue
                assert not inject and route.at_end(car.check()) and client.landing_allowed()
                assert client.lease_id != token and client.status['lease_active']
                assert not client.prepare_motion(mode='scan_release', distance=route.LENGTH, lease_id=token).success
                assert not client.prepare_motion(mode='scan_start', distance=route.LENGTH, lease_id='other#1').success
                assert len(fake.paths) == 1 and len(fake.paths[0]) == 31
                assert client.report['path_backend'] == 'orange' and client.report['pnc_mode'] == fake.pnc_mode
                leg, = client.report['legs']
                assert leg['name'] == 'P1P2' and leg['path_echo'] and leg['pnc_state'] == 'ARRIVED'
                assert leg['heartbeat_count'] > 0 and client.status['scan_complete']
                rows = np.array(mission.follow.samples)
                np.testing.assert_allclose(rows[:, 9:11], SHELF_YAW, atol=1e-6)
                np.testing.assert_allclose(rows[:, 13] + ROOF_Z, UPPER_Z, atol=1e-6)
                assert rows[:, 12].max() < .20 and rows[:, 3].max() > .1
                goal = car.target_above(car.check(), ROOF_Z, .55)
                planner_arrival(gateway, goal, yaw)
                mission.drone.reprepare(guard=mission.ctx.guard)
                assert not follow_service(run_seq=seq, start=True, profile='shaped-pva').success
                land = rospy.ServiceProxy('/drone_nav/land', Trigger)
                assert not land().success
                mission.drone.anchor_hold(goal[:2], yaw, guard=mission.ctx.guard)
                assert gateway.hold_anchored and not land().success
                mission.drone.wait_settled(goal, .05, height_ref_z=goal[2], target_height=0.,
                                           yaw_ref=yaw, seconds=1., guard=mission.ctx.guard, stopped=False)
                mission._pre_land_check()
                trigger('land')
                mission.drone.s.land_requested = True
                wait(lambda: gateway.land_state == 'DONE' and gateway.on_ground(), timeout=9.)
                assert not gateway.state.armed and client.status['lease_active']
                release_scan(car, call)
                wait(lambda: not client.status['lease_active'] and not client.status['track_phase'])
                print('P1 → P2, planner/follow/planner, Z=%.2f, yaw=%.1f°, samples=%d, max XY=%.3f m, P2 released'
                      % (UPPER_Z, SHELF_YAW_DEG, len(rows), rows[:, 12].max()), flush=True)
            finally:
                mission.follow.close()
                mission.status.unregister()


def simulate_empty(fake, car):
    # The private master and the mock client already exist. Keep the real CLI
    # orchestration, lease, action, report and release, without opening another link.
    with TemporaryDirectory() as out, patch('rospy.init_node'), patch.object(
            type(car), 'from_base', return_value=car):
        assert run_car_only(SimpleNamespace(out=out, frames='fixture')) == 0
        report = json.loads((Path(out) / 'car_track.json').read_text())
        start, preview, transfer = report['stages']
        assert start['path_backend'] == 'vendor' and fake.goal_count == 1
        assert preview['preview_only'] and not transfer['preview_only']
        assert report['end'] == 'SUCCEEDED' and transfer['pnc_mode'] == fake.pnc_mode
        assert transfer['path_backend'] == 'orange' and transfer['path_echo']
        assert len(fake.paths) == 1 and len(fake.paths[0]) == 31
        assert transfer['legs'][0]['pnc_state'] == 'ARRIVED'
        print('Unloaded CLI P1 → P2, one OrangePNC path, stop and release confirmed', flush=True)


if __name__ == '__main__':
    if os.environ.get('FIXTURE_PNC_MODE') in ('car', 'car_lower'):
        run_fixture(simulate_empty, 'tether_test7_car', route)
    else:
        run_fixture(simulate, 'tether_test7', route)
