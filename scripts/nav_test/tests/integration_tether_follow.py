#!/usr/bin/env python3
"""Exercise the test5 cancellation chain with a private ROS master and an in-process M65."""
import argparse
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time
from types import SimpleNamespace
from unittest.mock import patch
from urllib.parse import urlsplit
import numpy as np
import rosbag
import rospy
from geometry_msgs.msg import PoseStamped, TwistStamped
from mavros_msgs.msg import RCIn
from nav_msgs.msg import Odometry
from std_msgs.msg import String
from traj_utils.srv import CheckTrajectory, CheckTrajectoryResponse
ROOT = Path(__file__).resolve().parents[3]
sys.path[:0] = [str(ROOT / 'scripts/nav_test'), str(ROOT / 'scripts/rc_record'),
                str(ROOT / 'src/navigation/car_motion/test')]
from car_bridge.calib import signature
from car_motion.node import CarMotionNode
from drone_navigation.gateway import Gateway
from mission_sdk.car import CarMotionClient, compute_target_above_car
from mission_sdk.drone import DroneSkill
from mission_sdk.roof_follow import RoofFollow
from mission_sdk.runtime import FlightJournal, MissionAbort
from mission_sdk.tether_sync import TetherSyncMission
from nav_square import STOP_REASON
from test_car_motion import _MockM65Server
from tether_m65 import TripError

def wait(test, timeout=5.0):
    end = time.monotonic() + timeout
    while not test():
        if time.monotonic() >= end or rospy.is_shutdown():
            raise RuntimeError('fixture timed out waiting for ' + str(test))
        time.sleep(0.015)

def check_failure(path, kind, fake, gateway):
    f = json.loads(Path(path).read_text())
    assert '已复核停车' in f['car_abort_stop'] and abs(fake.v) < 0.001, f
    assert not gateway.running and gateway.fault and (np.linalg.norm(gateway.hold_v) < 0.001)
    fault = f['first_fault']
    if kind == 'external':
        assert fault['source'] == 'gateway_cancel' and 'external_fixture' in fault['caller'], fault
        assert STOP_REASON in f['reason'], f['reason']
    else:
        assert fault['source'] == 'roof_follow' and fault['inputs']['odom_stamp'] > 0, fault
        assert f['reason'] == fault['reason'], (kind, f['reason'], fault)
        if kind == 'skew':
            assert abs(fault['inputs']['paired_twist_stamp'] - fault['inputs']['selected_pose_stamp']) > 0.12, fault
        if kind == 'timeout':
            assert fault['pending_clearance_s'] is not None, fault
        if kind == 'obstacle':
            assert 'fixture obstacle' in fault['last_clearance']['reason'], fault
    assert f['gateway_cancel_count'] >= 1
    print(kind, fault['source'], fault['reason'], f['car_abort_stop'], flush=True)

def verify_bag(folder, topics):
    with rosbag.Bag(str(next(folder.glob('*.bag')))) as bag:
        for topic in topics:
            times = [t.to_sec() for _, _, t in bag.read_messages(topics=[topic])]
            assert times and min(times) > 0, topic
            print(topic, len(times), round(min(times), 3), round(max(times), 3))
        previews = [m for _, m, _ in bag.read_messages(topics=['/drone_nav/setpoint_preview'])]
        assert {p.type_mask for p in previews} >= {2048, 2496}

def main(folder):
    uri = urlsplit(os.environ.get('ROS_MASTER_URI', ''))
    if uri.hostname != '127.0.0.1' or uri.port in (None, 11311):
        raise RuntimeError('use a new private roscore on a non-default loopback port')
    rospy.init_node('follow_fixture')
    if any((t not in ('/rosout', '/rosout_agg') for t, _ in rospy.get_published_topics())):
        raise RuntimeError('fixture requires an empty master')
    folder.mkdir(exist_ok=False)
    fake = _MockM65Server()
    vehicle = CarMotionNode(url='ws://mock', map_id=fake.map_id, connect=fake.connect)
    site = dict(drone_map='fixture', drone_map_ok=True, car_map_id=int(fake.map_id), height=0.45,
                map_car=np.eye(4), map_drone=np.eye(4))
    roof = SimpleNamespace(site=site, car_from_odom=np.eye(4), roof_offset=np.zeros(2),
                           target_above=lambda car, z, h: compute_target_above_car(np.eye(4), np.zeros(2), z, h, car))
    cfg = dict(max_vel=0.5, max_acc=0.5, bounds_min=[-20, -20, -1], bounds_max=[20, 20, 2], vertical_test_guard=True)
    rospy.set_param('/drone_nav/config', cfg)
    rospy.set_param('~enable_output', False)
    # Feed the same synthetic sensor snapshot before each real gateway tick.
    with patch('drone_navigation.gateway.loop'):
        gateway = Gateway()
    status = {}
    state = SimpleNamespace(phase='ROUTE', issue='', odom=None, odom_at=0.0, st={'gateway_status': status},
                            get=lambda topic, key='state': status.get(key) if topic == 'gateway_status' else None)
    guard_drone = DroneSkill(cfg, state, None, SimpleNamespace(), real_output=False)
    guard_drone.inputs_problem = lambda **_: ''
    drone = SimpleNamespace(s=state, cfg=cfg, reference=(np.eye(3), np.zeros(3)),
                            pose=lambda: (np.array([fake.x - 0.02, fake.y, 0.7]), 0.0, fake.v),
                            service_call=lambda _, proxy, guard, **kw: proxy(**kw))
    rospy.Subscriber('/drone_nav/gateway_status', String, lambda m: status.update(json.loads(m.data)), queue_size=1)
    pos = rospy.Publisher('/car/pose', PoseStamped, queue_size=2)
    twist = rospy.Publisher('/car/twist', TwistStamped, queue_size=2)
    bridge = rospy.Publisher('/car/status', String, queue_size=1, latch=True)
    car_status = String(data=json.dumps(dict(valid=True, drone_map_ok=True, clock={'offset_s': 0.0},
                                             calibration=signature(site))))
    injection = dict(kind='', since=0.0)

    def clearance(_):
        kind = injection['kind']
        if kind == 'timeout':
            time.sleep(0.45)
        return CheckTrajectoryResponse(valid=kind != 'obstacle', reason='fixture obstacle')
    rospy.Service('/drone_nav/check_trajectory', CheckTrajectory, clearance)

    ticks = 0

    def tick(_):
        nonlocal ticks
        ticks += 1
        stamp = rospy.Time.now()
        pose = PoseStamped()
        pose.header.stamp, pose.header.frame_id = (stamp, 'map')
        pose.pose.orientation.w = 1.0
        pose.pose.position.x, pose.pose.position.y = (fake.x, fake.y)
        if ticks % 3 == 1:
            pos.publish(pose)
        vel = TwistStamped()
        vel.header.frame_id = 'car_base'
        delay = min(0.2, 0.8 * (time.monotonic() - injection['since'])) if injection['kind'] == 'skew' else 0.0
        vel.header.stamp = stamp - rospy.Duration(delay)
        vel.twist.linear.x = fake.v
        if injection['kind'] != 'loss':
            twist.publish(vel)
        if ticks % 50 == 1:
            bridge.publish(car_status)
        od = Odometry()
        od.header.stamp = stamp
        od.pose.pose.orientation.w = 1.0
        od.pose.pose.position.x, od.pose.pose.position.y, od.pose.pose.position.z = (fake.x - 0.02, fake.y, 0.7)
        od.twist.twist.linear.x = fake.v
        state.odom, state.odom_at = (od, time.monotonic())
        with gateway.lock:
            gateway.px, gateway.px_at = (od, state.odom_at)
            gateway.owners_ok = gateway.input_ok = True
            gateway.owners_at = gateway.input_at = state.odom_at
            gateway.tick()
    timer = rospy.Timer(rospy.Duration(0.02), tick)
    topics = ['/car/twist', '/drone_nav/roof_follow_command', '/drone_nav/cancel',
              '/drone_nav/setpoint_preview', '/drone_nav/gateway_status', '/car_motion/status']
    rospy.set_param('/rc_bag_recorder', dict(topics=topics, bag_directory=str(folder),
                                            release_tail_s=0.0, bag_prefix='follow'))
    recording = []
    rospy.Subscriber('/rc_record/bag_path', String, lambda msg: recording.append(msg.data))
    recorder = subprocess.Popen([sys.executable, str(ROOT / 'scripts/rc_record/bag_recorder_node.py')])
    rc = rospy.Publisher('/mavros/rc/in', RCIn, queue_size=10)

    def switch(high):
        for _ in range(5):
            rc.publish(RCIn(channels=[1000] * 5 + [1900 if high else 1000] + [1000] * 2))
            time.sleep(0.025)
    client = None
    try:
        wait(lambda: vehicle.link.snapshot()['stopped'] and rc.get_num_connections() > 0)
        switch(False)
        switch(True)
        wait(lambda: recording and recording[-1].startswith('OPEN '))
        client = CarMotionClient(task_id='fixture', expected_map_id=fake.map_id, prepared_motion=True)
        for index, kind in enumerate(('loss', 'skew', 'obstacle', 'timeout', 'external', 'path', 'goal'), 1):
            injection['kind'] = ''
            with gateway.lock:
                gateway.run_seq = index
                gateway.prepared = True
                gateway.was_offboard = True
                gateway.takeoff_state = 'DONE'
                gateway.fault = ''
                gateway.first_cancel = None
                gateway.first_follow_cancel = None
                gateway.cancel_count = 0
                gateway.alignment.r, gateway.alignment.t = (np.eye(3), np.zeros(3))
            wait(lambda: status.get('run_seq') == index and status.get('state') == 'READY')
            follow = RoofFollow(drone, roof, 0.7, 'shaped-pva')
            guard_drone.on_gateway_stop = follow.guard_cancel
            follow.setup()
            journal = FlightJournal()
            journal.create(str(folder / kind), 'tether_test5', 'fixture', False)
            mission = TetherSyncMission.__new__(TetherSyncMission)
            mission.follow, mission.drone, mission.journal = (follow, drone, journal)
            mission.car, mission.winch = (client, SimpleNamespace(publish_permit=lambda allowed: None))
            proc = []
            try:
                time.sleep(0.35)
                mode = 'goal' if kind == 'goal' else 'path'
                # Each case starts only after the simulated M65 again satisfies its
                # normal two-second rest requirement. Preparation sends no motion.
                def parked_and_prepared():
                    if not vehicle.link.snapshot()['stopped']:
                        return False
                    reply = client.prepare_motion(mode=mode, distance=1.0, lease_id=client.lease_id)
                    if not reply.success and reply.message not in ('起始车姿及 /raw_odom 尚未连续停稳 2 s', '小车运动控制器正忙'):
                        raise AssertionError(reply.message)
                    return reply.success
                wait(parked_and_prepared, timeout=10.)
                follow.start(0.0, 0.0, np.array([1.0, 0.0]), follow.guard)
                wait(lambda: follow.clearance_ready.is_set() and gateway.running)
                if kind in ('path', 'goal'):
                    try:
                        parked = client.navigate(follow.guard, distance=1.0)
                    except (MissionAbort, TripError) as err:
                        journal.flight.update(end='ABORTED', end_ros=rospy.Time.now().to_sec(), reason=str(err))
                        mission._abort(str(err))
                        journal.save()
                        raise
                    follow.parked = roof.target_above(parked, 0.0, 0.7)
                    wait(lambda: np.linalg.norm(follow.reference[1]) <= 0.01 and
                         np.linalg.norm(follow.reference[0] - follow.parked[:2]) <= 0.015)
                    follow.finish(follow.guard)
                    assert gateway.follow_profile == follow.profile and (not gateway.running)
                    assert not gateway.fault
                    client.landing_allowed()
                    journal.flight.update(end='PARKED_HOLD', car_mode=mode,
                                          gateway_follow_profile=gateway.follow_profile)
                    mission._record_follow()
                    journal.save()
                    print(kind, 'parked and transferred to stationary roof hold', flush=True)
                    continue

                def guard():
                    guard_drone.guard()
                    follow.guard()
                    if fake.v > 0.01 and (not injection['kind']):
                        injection.update(kind=kind, since=time.monotonic())
                        if kind == 'external':
                            command = ['rostopic', 'pub', '-1', '/drone_nav/cancel', 'std_msgs/Empty',
                                       '{}', '__name:=external_fixture']
                            proc.append(subprocess.Popen(command, stdout=subprocess.DEVNULL))
                try:
                    client.navigate(guard, distance=1.0)
                except MissionAbort as err:
                    journal.flight.update(end='ABORTED', end_ros=rospy.Time.now().to_sec(), reason=str(err))
                    mission._abort(str(err))
                    journal.save()
                else:
                    raise AssertionError('injection did not stop motion')
                check_failure(journal.flight_path, kind, fake, gateway)
            finally:
                follow.close()
                for child in proc:
                    child.wait(timeout=5)
        switch(False)
        wait(lambda: recording and recording[-1].startswith('CLOSED '))
        verify_bag(folder, topics)
    finally:
        if client:
            client.close()
        timer.shutdown()
        timer.join(1.)
        recorder.send_signal(signal.SIGINT)
        recorder.wait(timeout=8)
        vehicle.shutdown()
        fake.close()
        rospy.signal_shutdown('fixture complete')
if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path)
    main(parser.parse_args().output)
