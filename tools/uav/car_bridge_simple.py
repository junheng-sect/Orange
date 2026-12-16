#!/usr/bin/env python3
"""只订阅 M65 位姿、里程计和匹配度，统一使用板端接收时刻。"""
import argparse
import json
import os
from math import radians, sin, cos
from pathlib import Path
import numpy as np
import yaml
from math_util import rotation, rz, yaw, finite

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
        self.latest = None
        self.cfg, self.aux = cfg, {}
        self.status = rospy.Publisher('/car/status', String, queue_size=1)
        self.reported = 0.

    def receive(self, packet):
        if packet.get('op') != 'publish':
            return
        msg, topic, now = packet['msg'], packet['topic'], rospy.Time.now()
        header = Header(stamp=now, frame_id='map')
        if topic in ('/current_floormap', '/location_status', '/androidmsg_locationstatus', '/ugv/state'):
            self.aux[topic] = (time.monotonic(), msg)
            return
        if topic == '/ugv/pose':
            p, q = msg['pose']['position'], msg['pose']['orientation']
            local = finite([p['x'], p['y'], self.height])
            a = yaw(rotation([q[k] for k in 'xyzw']))
            self.dynamic.sendTransform(transform('car_map', 'car_base', local, a, now))
            pos = self.offset + rz(self.delta) @ local
            self.latest = Pose(Point(*pos), quaternion(a+self.delta))
            self.pose.publish(PoseStamped(header, self.latest))
            at = time.monotonic()
            if at - self.reported >= .5:
                self.reported = at
                def aux(key, fresh=False):
                    t, value = self.aux.get(key, (0, {}))
                    return value if not fresh or at-t <= CAR_STALE_S else {}
                floor = aux('/current_floormap')
                matches = str(floor.get('mapId')) == str(self.cfg['car_map_id'])
                valid = matches and location_ok(aux('/location_status'), aux('/androidmsg_locationstatus'))
                self.status.publish(json.dumps(dict(online=True, valid=valid, map_ok=matches,
                    map_id=floor.get('mapId'), drone_map=self.cfg['drone_map'], drone_map_ok=matches,
                    car_base_height=self.height, ugv_state=aux('/ugv/state', True).get('data'))))
        elif topic == '/ugv/odom' and self.latest is not None:
            raw = msg['twist']['twist']
            r = rotation(self.latest.orientation)
            od = Odometry(header=header, child_frame_id='map')
            od.pose.pose = self.latest
            for k in ('linear', 'angular'):
                v = r @ finite([raw[k][axis] for axis in 'xyz'])
                setattr(od.twist.twist, k, Vector3(*v))
            self.odom.publish(od)
        elif topic == '/ugv/loc_score' and np.isfinite(msg['data']):
            self.score.publish(float(msg['data']))

    def run(self, endpoint):
        host = endpoint.split('://')[-1].rstrip('/')
        url = 'ws://' + host + ('' if ':' in host else ':9090')
        while not rospy.is_shutdown():
            try:
                sock = websocket.create_connection(url, timeout=5)
                self.latest = None
                self.aux.clear()
                try:
                    for name, typ in (('pose', 'geometry_msgs/PoseStamped'), ('odom', 'nav_msgs/Odometry'),
                                      ('loc_score', 'std_msgs/Float32')):
                        sock.send(json.dumps(dict(op='subscribe', topic='/ugv/'+name, type=typ, queue_length=1)))
                    for topic in ('/current_floormap', '/location_status', '/androidmsg_locationstatus', '/ugv/state'):
                        sock.send(json.dumps(dict(op='subscribe', topic=topic, queue_length=1)))
                    while not rospy.is_shutdown():
                        frame = sock.recv()
                        if not frame:
                            break
                        try:
                            self.receive(json.loads(frame))
                        except (KeyError, TypeError, ValueError) as exc:
                            rospy.logwarn_throttle(2., str(exc))
                finally:
                    sock.close()
            except (OSError, websocket.WebSocketException) as exc:
                rospy.logwarn_throttle(2., str(exc))
            rospy.sleep(1.)


if __name__ == '__main__':
    import rospy, tf2_ros, websocket
    from geometry_msgs.msg import PoseStamped, Pose, Point, Quaternion, Vector3, Transform, TransformStamped
    from nav_msgs.msg import Odometry
    import time
    from car_bridge.node import location_ok, CAR_STALE_S
    from std_msgs.msg import Header, Float32, String
    parser = argparse.ArgumentParser()
    parser.add_argument('--frames', type=Path, default=FRAMES)
    parser.add_argument('--host', default=os.getenv('CAR_HOST') or os.getenv('CAR_ROSBRIDGE_URL') or 'spirit.local')
    rospy.init_node('car_bridge_simple')
    args = parser.parse_args(rospy.myargv()[1:])
    Bridge(yaml.safe_load(args.frames.read_text())).run(args.host)
