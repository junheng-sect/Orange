#!/usr/bin/env python3
"""Run the real session supervisor on an isolated rostest master with synthetic publishers."""

import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import threading
import unittest

import rosbag
import rosgraph
import rospkg
import rospy
import rostest
from geometry_msgs.msg import PoseStamped, TransformStamped
from nav_msgs.msg import Odometry
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage
from tether_winch_control.msg import WinchStatus
from car_bridge import calib
from test_transport import wait_for


class AttachTest(unittest.TestCase):
    def test_attach_record_and_release(self):
        pkg = Path(rospkg.RosPack().get_path('tether_winch_control'))
        root = pkg.parents[2]
        site = calib.load(root / 'src/localization/car_bridge/config/map_frame_indoor_fly.yaml')
        name = site['drone_map']
        topic_types = {
            '/fastlio/odom_world': Odometry,
            '/drone_reloc/pose': PoseStamped,
            '/car/pose': PoseStamped,
            '/drone_reloc/status': String,
            '/car/status': String,
            '/tf_static': TFMessage,
        }
        pubs = {
            k: rospy.Publisher(k, v, queue_size=2, latch=k == '/tf_static')
            for k, v in topic_types.items()
        }
        edges = []
        for child in ('drone_map', 'car_map'):
            edge = TransformStamped()
            edge.header.frame_id = 'map'
            edge.child_frame_id = child
            edge.transform.rotation.w = 1.0
            edges.append(edge)
        pubs['/tf_static'].publish(TFMessage(transforms=edges))
        stop = threading.Event()
        self.map_name = 'wrong'

        def publish():
            while not stop.wait(0.05):
                stamp = rospy.Time.now()
                odom = Odometry()
                odom.header.stamp = stamp
                pubs['/fastlio/odom_world'].publish(odom)
                for side, frame in (('/car', 'map'), ('/drone_reloc', 'drone_map')):
                    pose = PoseStamped()
                    pose.header.stamp = stamp
                    pose.header.frame_id = frame
                    pose.pose.position.z = 0.2 if side == '/car' else 0.5
                    pose.pose.orientation.w = 1.0
                    pubs[side + '/pose'].publish(pose)
                pubs['/drone_reloc/status'].publish(
                    String(
                        json.dumps(
                            dict(valid=True, state='LOCALIZED', map=self.map_name, stamp=stamp.to_sec())
                        )
                    )
                )
                pubs['/car/status'].publish(
                    String(
                        json.dumps(
                            dict(
                                valid=True,
                                online=True,
                                map_ok=True,
                                drone_map_ok=True,
                                map_id=site['car_map_id'],
                                drone_map=name,
                                calibration=calib.signature(site),
                                stamp=stamp.to_sec(),
                            )
                        )
                    )
                )

        thread = threading.Thread(target=publish, daemon=True)
        thread.start()
        self.mode = None
        sub = rospy.Subscriber(
            '/tether_winch_control/status', WinchStatus, lambda m: setattr(self, 'mode', m)
        )
        try:
            with tempfile.TemporaryDirectory() as tmp:
                test_map = Path(tmp) / name
                test_map.mkdir()
                cmd = [
                    sys.executable,
                    '-u',
                    str(root / 'scripts/tether_car_session.py'),
                    '--attach',
                    '--mock',
                    '--map',
                    str(test_map),
                ]
                env = dict(os.environ, HOME=tmp)
                bad = subprocess.run(
                    cmd, env=env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, timeout=10
                )
                self.assertNotEqual(bad.returncode, 0)
                self.assertIn('重定位地图不匹配', bad.stdout.decode())
                self.map_name = name
                log = Path(tmp) / 'session.log'
                with log.open('w') as stream:
                    child = subprocess.Popen(cmd, env=env, stdout=stream, stderr=subprocess.STDOUT)
                try:
                    wait_for(
                        lambda: child.poll() is not None or self.mode and self.mode.mode == 'LOW', 12
                    )
                    self.assertIsNone(child.poll(), log.read_text())
                    self.assertEqual(self.mode.transport, 'mock')
                    self.assertEqual(self.mode.target_duty, 0)
                    config = rospy.get_param('/tether_winch_control/controller')
                    self.assertEqual([config[k] for k in ('low_duty', 'mid_duty', 'high_duty', 'fallback_duty')],
                                     [0, 130, 140, 0])
                    wait_for(lambda: bool(list(Path(tmp).rglob('*.bag.active'))), 5)
                    master = rosgraph.Master('/attach_session_test')
                    wait_for(
                        lambda: any(
                            t == '/tether_winch_control/endpoints' and owners
                            for t, owners in master.getSystemState()[1]
                        ),
                        5,
                    )
                    rospy.sleep(0.2)
                    self.map_name = 'changed'
                    wait_for(lambda: self.mode.mode == 'FAULT', 3)
                    rospy.sleep(0.4)
                finally:
                    child.send_signal(signal.SIGTERM)
                    child.wait(timeout=15)
                self.assertEqual(child.returncode, 0, log.read_text())
                bags = list(Path(tmp).rglob('*.bag'))
                self.assertEqual(len(bags), 1)
                with rosbag.Bag(str(bags[0])) as bag:
                    topics = bag.get_type_and_topic_info().topics
                    for key in (
                        *topic_types,
                        '/tether_winch_control/endpoints',
                        '/tether_winch_control/status',
                    ):
                        self.assertIn(key, topics)
                    self.assertIn(
                        'FAULT',
                        [m.mode for _, m, _ in bag.read_messages('/tether_winch_control/status')],
                    )
                self.assertGreater(
                    rospy.wait_for_message(
                        '/fastlio/odom_world', Odometry, timeout=1
                    ).header.stamp.to_sec(),
                    0,
                )
                self.assertNotIn('/tether_winch_control/status', dict(rospy.get_published_topics('/')))
        finally:
            stop.set()
            thread.join(1)
            sub.unregister()


if __name__ == '__main__':
    rospy.init_node('attach_test')
    rostest.rosrun('tether_winch_control', 'attach_session', AttachTest)
