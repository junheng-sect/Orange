#!/usr/bin/env python3
"""将常驻车桥的本地话题转换到联合地图，保留板端接收戳。"""
import argparse
import json
import threading
import time
from math import radians, sin, cos
from pathlib import Path
import numpy as np
import yaml
from math_util import rotation, rz, yaw, finite, xyz

FRAMES = Path(__file__).resolve().parents[2]/'src/localization/car_bridge/config/map_frame_indoor_fly.yaml'


def extrinsic(cfg):
    return finite([cfg[k] for k in 'xyz']), radians(cfg['yaw_deg'])


def quaternion(a):
    return Quaternion(0., 0., sin(a/2), cos(a/2))


def transform(parent, child, p, a, t):
    return TransformStamped(Header(stamp=t, frame_id=parent), child, Transform(Vector3(*p), quaternion(a)))


class Bridge:
    def __init__(self, cfg):
        self.height = cfg['car_base_height']
        self.offset, self.delta = extrinsic(cfg['map_from_car_map'])
        self.static = tf2_ros.StaticTransformBroadcaster()
        self.dynamic = tf2_ros.TransformBroadcaster()
        self.static.sendTransform([transform('map', child, *extrinsic(cfg['map_from_'+child]), rospy.Time.now())
                                   for child in ('drone_map', 'car_map')])
        self.pose = rospy.Publisher('/car/pose', PoseStamped, queue_size=2)
        self.odom = rospy.Publisher('/car/odom', Odometry, queue_size=2)
        self.score = rospy.Publisher('/car/loc_score', Float32, queue_size=1, latch=True)
        self.latest = self.state = self.health = None
        self.cfg = cfg
        self.status = rospy.Publisher('/car/status', String, queue_size=1)
        self.lock = threading.Lock()
        self.closing = False
        rospy.on_shutdown(self.close)
        self.subs = [rospy.Subscriber('/ugv/'+k, kind, self.receive, k, queue_size=1)
                     for k, kind in [('status', UGVStatus), ('state', String), ('pose', PoseStamped),
                                     ('odom', Odometry), ('loc_score', Float32)]]
        self.timer = rospy.Timer(rospy.Duration(.5), self.report)

    def close(self):
        # rospy 会在用户 shutdown 钩子之后注销发布者。等正在处理的帧写完后再放行。
        with self.lock:
            self.closing = True

    def online(self):
        return (self.health is not None and time.monotonic()-self.health_at <= STALE
                and self.health.ws_connected and self.health.pose_fresh)

    def report(self, event=None):
        with self.lock:
            if not self.closing:
                self.publish_status()

    def publish_status(self):
        online = self.online()
        if not online:
            self.latest = self.state = None
        map_id = self.health.map_id if online else None
        matches = bool(map_id and map_id == str(self.cfg['car_map_id']))
        valid = matches and self.health.location_ok and self.latest is not None
        state = self.state if self.state and time.monotonic()-self.state_at <= STALE else None
        self.status.publish(json.dumps(dict(online=online, valid=valid, map_ok=matches,
            map_id=int(map_id) if map_id and map_id.isdecimal() else map_id,
            drone_map=self.cfg['drone_map'], drone_map_ok=matches,
            car_base_height=self.height, ugv_state=state)))

    def receive(self, msg, key):
        with self.lock:
            if self.closing:
                return
            if key == 'status':
                if self.health and self.health.connection_gen != msg.connection_gen:
                    self.latest = self.state = None
                self.health, self.health_at = msg, time.monotonic()
                if not self.online():
                    self.publish_status()
                return
            if not self.online():
                return
            if key == 'state':
                self.state, self.state_at = msg.data, time.monotonic()
            elif key == 'loc_score':
                if np.isfinite(msg.data):
                    self.score.publish(msg)
            else:
                try:
                    self.transform(msg, key)
                except ValueError as exc:
                    self.latest = None
                    rospy.logwarn_throttle(LIMITS['warnings']['print_interval_s'], str(exc))

    def transform(self, msg, key):
        stamp = msg.header.stamp
        header = Header(stamp=stamp, frame_id='map')
        if key == 'pose':
            p = msg.pose.position
            local = finite([p.x, p.y, self.height])
            a = yaw(rotation(msg.pose.orientation))
            self.dynamic.sendTransform(transform('car_map', 'car_base', local, a, stamp))
            pos = self.offset + rz(self.delta) @ local
            self.latest = Pose(Point(*pos), quaternion(a+self.delta))
            self.pose_at = stamp
            self.pose.publish(PoseStamped(header, self.latest))
        elif self.latest is not None and abs((stamp-self.pose_at).to_sec()) <= LIMITS['localization']['odom_timeout_s']:
            r = rotation(self.latest.orientation)
            od = Odometry(header=header, child_frame_id='map')
            od.pose.pose = self.latest
            for k in ('linear', 'angular'):
                v = r @ xyz(getattr(msg.twist.twist, k))
                setattr(od.twist.twist, k, Vector3(*v))
            self.odom.publish(od)


if __name__ == '__main__':
    import rospy, tf2_ros
    from geometry_msgs.msg import PoseStamped, Pose, Point, Quaternion, Vector3, Transform, TransformStamped
    from nav_msgs.msg import Odometry
    from std_msgs.msg import Header, Float32, String
    from ugv_bridge.msg import UGVStatus
    from orange_gates import LIMITS
    STALE = LIMITS['bridge']['stale_s']
    parser = argparse.ArgumentParser()
    parser.add_argument('--frames', type=Path, default=FRAMES)
    rospy.init_node('car_bridge_simple')
    args = parser.parse_args(rospy.myargv()[1:])
    Bridge(yaml.safe_load(args.frames.read_text()))
    rospy.spin()
