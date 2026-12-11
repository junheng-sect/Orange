#!/usr/bin/env python3
"""Replay a ROS 1 sensor bag against a fresh FAST-LIO node on an isolated master."""

import argparse
from collections import Counter
import json
from pathlib import Path
import tempfile
from threading import Condition
import time

import rosbag
import rospy
from fast_lio.msg import DegeneracyStatus
from livox_ros_driver2.msg import CustomMsg
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, PointCloud2
from std_msgs.msg import UInt64MultiArray

from fastlio_timing import FRAME_FIELDS

ODOM = '/Odometry'
DIAGNOSTIC = '/fastlio/degeneracy'
FRAME_TIMING = '/fastlio/frame_timing'
OUTCOMES = ('published', 'first_scan', 'no_undistorted_points', 'map_init', 'too_few_points')
FRAME_ID, PID, LIDAR_STAMP, ODOM_STAMP, OUTCOME = (
    FRAME_FIELDS.index(name)
    for name in ('scan_id', 'pid', 'lidar_stamp_ns', 'odom_stamp_ns', 'outcome')
)


class Replay:
    def __init__(self, lidar_topic, imu_topic, lidar_type, max_inflight, timeout, diagnostic):
        self.lidar_topic = lidar_topic
        self.imu_topic = imu_topic
        self.max_inflight = max_inflight
        self.timeout = timeout
        self.condition = Condition()
        self.lidar_stamps = []
        self.timing = []
        self.error = None
        self.output = {ODOM: []}
        if diagnostic:
            self.output[DIAGNOSTIC] = []
        # Synchronous TCPROS writers avoid dropping sensor messages in a publisher queue.
        self.publishers = {
            lidar_topic: rospy.Publisher(lidar_topic, lidar_type, tcp_nodelay=True, queue_size=None),
            imu_topic: rospy.Publisher(imu_topic, Imu, tcp_nodelay=True, queue_size=None),
        }
        self.subscribers = [
            rospy.Subscriber(FRAME_TIMING, UInt64MultiArray, self.on_timing, tcp_nodelay=True),
            rospy.Subscriber(ODOM, Odometry, self.on_output, callback_args=ODOM, tcp_nodelay=True),
        ]
        if diagnostic:
            self.subscribers.append(rospy.Subscriber(
                DIAGNOSTIC, DegeneracyStatus, self.on_output, callback_args=DIAGNOSTIC,
                tcp_nodelay=True))

    def on_timing(self, message):
        with self.condition:
            fields = message.data
            index = len(self.timing)
            if len(fields) != len(FRAME_FIELDS):
                self.error = 'Unsupported FAST-LIO frame timing schema'
            elif (index >= len(self.lidar_stamps) or fields[FRAME_ID] != index + 1
                    or fields[LIDAR_STAMP] != self.lidar_stamps[index]
                    or fields[OUTCOME] >= len(OUTCOMES)
                    or (index and fields[PID] != self.timing[0][PID])):
                self.error = f'Unexpected frame acknowledgement at input scan {index + 1}'
            else:
                self.timing.append(fields)
            self.condition.notify_all()

    def on_output(self, message, topic):
        with self.condition:
            self.output[topic].append(message)
            self.condition.notify_all()

    def wait_for(self, ready, stage):
        deadline = time.monotonic() + self.timeout
        with self.condition:
            while True:
                if self.error or rospy.is_shutdown():
                    raise RuntimeError(self.error or 'ROS shut down')
                if ready():
                    return
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    received = {topic: len(msgs) for topic, msgs in self.output.items()}
                    raise TimeoutError(
                        f'{stage}: sent {len(self.lidar_stamps)} scans, acknowledged '
                        f'{len(self.timing)}, received {received}. Check node logs and IMU coverage.')
                self.condition.wait(timeout=min(0.1, remaining))

    def run(self, bag):
        self.wait_for(
            lambda: all(endpoint.get_num_connections() == 1
                        for endpoint in [*self.publishers.values(), *self.subscribers]),
            'Waiting for exactly one fresh FAST-LIO peer per topic (enable frame_timing)')
        last_seen = {}
        imu_count = 0
        for topic, message, _ in bag.read_messages(topics=list(self.publishers)):
            stamp = message.header.stamp.to_nsec()
            if not stamp or stamp < last_seen.get(topic, 0):
                raise ValueError(f'Zero or backwards sensor timestamp on {topic}: {stamp}')
            last_seen[topic] = stamp
            if topic == self.lidar_topic:
                self.wait_for(
                    lambda: len(self.lidar_stamps) - len(self.timing) < self.max_inflight,
                    'Waiting for room in the scan window')
                with self.condition:
                    self.lidar_stamps.append(stamp)
            else:
                imu_count += 1
            self.publishers[topic].publish(message)

        self.wait_for(lambda: len(self.timing) == len(self.lidar_stamps), 'Draining scan window')
        expected = [row[ODOM_STAMP] for row in self.timing if row[OUTCOME] == 0]
        self.wait_for(
            lambda: all(len(messages) >= len(expected) for messages in self.output.values()),
            'Draining output topics')
        if not expected or not imu_count:
            raise RuntimeError('Input did not produce any FAST-LIO odometry')
        with self.condition:
            for topic, messages in self.output.items():
                stamps = [msg.header.stamp.to_nsec() for msg in messages]
                if stamps != expected:
                    raise RuntimeError(f'{topic} does not match published scan timestamps')
            if self.error:
                raise RuntimeError(self.error)
        return imu_count

    def save(self, output_path, source, imu_count, elapsed):
        counts = Counter(OUTCOMES[row[OUTCOME]] for row in self.timing)
        skipped = [
            {'scan': row[FRAME_ID], 'lidar_stamp_ns': row[LIDAR_STAMP],
             'outcome': OUTCOMES[row[OUTCOME]]}
            for row in self.timing if row[OUTCOME] != 0
        ]
        audit = {
            'input_bag': str(source),
            'input_lidar': len(self.lidar_stamps),
            'input_imu': imu_count,
            'acknowledged_lidar': len(self.timing),
            'unaccounted_lidar': len(self.lidar_stamps) - len(self.timing),
            'max_inflight': self.max_inflight,
            'outcomes': dict(counts),
            'skipped_scans': skipped,
            'output_messages': {topic: len(messages) for topic, messages in self.output.items()},
            'invalid_diagnostics': (
                sum(not msg.valid for msg in self.output[DIAGNOSTIC])
                if DIAGNOSTIC in self.output else None),
            'elapsed_seconds': round(elapsed, 3),
        }
        audit_path = output_path.with_suffix('.json')
        with tempfile.TemporaryDirectory(prefix='.lio-replay-', dir=output_path.parent) as staging:
            staged_bag = Path(staging) / output_path.name
            staged_audit = Path(staging) / audit_path.name
            with rosbag.Bag(str(staged_bag), 'w') as bag:
                for topic, messages in self.output.items():
                    for message in messages:
                        bag.write(topic, message, message.header.stamp)
            staged_audit.write_text(json.dumps(audit, indent=2) + '\n')
            if output_path.exists() or audit_path.exists():
                raise FileExistsError('Output bag or audit already exists')
            staged_bag.rename(output_path)
            staged_audit.rename(audit_path)
        print(json.dumps(audit, indent=2), flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('input', type=Path)
    parser.add_argument('output', type=Path)
    parser.add_argument('--lidar-topic', default='/livox/lidar')
    parser.add_argument('--imu-topic', default='/livox/imu')
    parser.add_argument('--max-inflight', type=int, default=5)
    parser.add_argument('--timeout', type=float, default=30.0)
    parser.add_argument('--odom-only', action='store_true', help='For a run with degeneracy/enable=false')
    args = parser.parse_args(rospy.myargv()[1:])
    if args.max_inflight < 1 or args.timeout <= 0 or args.lidar_topic == args.imu_topic:
        parser.error('Use positive flow-control limits and distinct input topics')
    if args.output.suffix != '.bag' or args.output.resolve() == args.input.resolve():
        parser.error('Specify a fresh .bag output file')
    if args.output.exists() or args.output.with_suffix('.json').exists():
        parser.error('Output bag or audit already exists')
    try:
        with rosbag.Bag(str(args.input)) as bag:
            metadata = bag.get_type_and_topic_info().topics
            lidar_types = {CustomMsg._type: CustomMsg, PointCloud2._type: PointCloud2}
            lidar = metadata.get(args.lidar_topic)
            imu = metadata.get(args.imu_topic)
            if not lidar or lidar.msg_type not in lidar_types or not imu or imu.msg_type != Imu._type:
                raise ValueError('Input must contain a supported lidar topic and sensor_msgs/Imu')
            args.output.parent.mkdir(parents=True, exist_ok=True)
            rospy.init_node('fastlio_degeneracy_replay', anonymous=True)
            replay = Replay(args.lidar_topic, args.imu_topic, lidar_types[lidar.msg_type],
                            args.max_inflight, args.timeout, not args.odom_only)
            start = time.monotonic()
            imu_count = replay.run(bag)
            if (len(replay.lidar_stamps), imu_count) != (lidar.message_count, imu.message_count):
                raise RuntimeError('Streamed sensor message counts differ from the bag index')
            replay.save(args.output, args.input, imu_count, time.monotonic() - start)
    except (OSError, ValueError, RuntimeError, rosbag.ROSBagException) as exc:
        parser.exit(1, f'Replay failed: {exc}\n')


if __name__ == '__main__':
    main()
