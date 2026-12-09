#!/usr/bin/env python3
import json
import os
import time
from pathlib import Path
import threading
import unittest

import rosnode
import rospy
import rostest
from geometry_msgs.msg import PoseArray, PoseStamped, TransformStamped
from std_msgs.msg import String
from std_srvs.srv import SetBool
from tf2_msgs.msg import TFMessage
from tether_winch_control.msg import WinchStatus
from test_transport import Server, wait_for
from tether_winch_control.ownership import Authority


class Integration(unittest.TestCase):
    def test_tcp_and_endpoints(self):
        server = Server(18081)
        stop = threading.Event()
        self.mode = None
        self.pair = None
        self.car = True
        self.speed = 0.0
        self.map_ok = True
        car = rospy.Publisher('/car/pose', PoseStamped, queue_size=2)
        drone = rospy.Publisher('/drone_reloc/pose', PoseStamped, queue_size=2)
        cs = rospy.Publisher('/car/status', String, queue_size=2)
        ds = rospy.Publisher('/drone_reloc/status', String, queue_size=2)
        tf = rospy.Publisher('/tf_static', TFMessage, latch=True, queue_size=1)
        subs = [
            rospy.Subscriber(
                '/tether_winch_control/status', WinchStatus, lambda m: setattr(self, 'mode', m)
            ),
            rospy.Subscriber(
                '/tether_winch_control/endpoints', PoseArray, lambda m: setattr(self, 'pair', m)
            ),
        ]
        edges = []
        for name in ('car_map', 'drone_map'):
            edge = TransformStamped()
            edge.header.frame_id = 'map'
            edge.child_frame_id = name
            edge.transform.rotation.w = 1.0
            edges.append(edge)
        tf.publish(TFMessage(transforms=edges))

        def emit():
            x = -2.0
            while not stop.wait(0.05):
                stamp = rospy.Time.now()
                cs.publish(
                    String(
                        json.dumps(
                            dict(
                                stamp=stamp.to_sec(),
                                valid=True,
                                online=True,
                                map_ok=self.map_ok,
                                drone_map_ok=True,
                                drone_map='indoor',
                                map_id=42,
                            )
                        )
                    )
                )
                ds.publish(
                    String(
                        json.dumps(
                            dict(stamp=stamp.to_sec(), state='LOCALIZED', valid=True, map='indoor')
                        )
                    )
                )
                x += self.speed * 0.05
                for pub, pos, height, frame in [(drone, 0.0, 0.50, 'drone_map'), (car, x, 0.20, 'map')]:
                    if pub is car and not self.car:
                        continue
                    m = PoseStamped()
                    m.header.frame_id = frame
                    m.header.stamp = stamp
                    m.pose.position.x = pos
                    m.pose.position.z = height
                    m.pose.orientation.w = 1.0
                    pub.publish(m)

        thread = threading.Thread(target=emit, daemon=True)
        thread.start()
        try:
            wait_for(lambda: self.mode and self.mode.mode == 'LOW', 12)
            self.assertEqual(self.mode.header.frame_id, 'map')
            self.assertEqual(self.mode._connection_header.get('anchor_mode'), 'car')
            wait_for(lambda: self.pair is not None and b'DUTY=0#' in server.messages)
            self.assertAlmostEqual(self.pair.poses[0].position.z, 0.23)
            self.assertAlmostEqual(self.pair.poses[1].position.z, 0.50)
            self.speed = 0.09
            wait_for(lambda: self.mode.mode == 'MID' and server.messages[-1] == b'DUTY=130#')
            self.speed = 0.3
            wait_for(lambda: b'DUTY=140#' in server.messages and self.mode.mode == 'HIGH')
            self.car = False
            wait_for(lambda: self.mode.mode == 'FAULT', 1.5)
            wait_for(lambda: server.messages[-1] == b'DUTY=0#')
            self.speed = 0.0
            self.car = True
            wait_for(lambda: self.mode.input_valid)
            self.assertEqual(self.mode.mode, 'FAULT')
            enable = rospy.ServiceProxy('/tether_winch_control/set_enabled', SetBool)
            self.assertTrue(enable(True).success)
            self.map_ok = False
            wait_for(lambda: self.mode.mode == 'FAULT')
            self.map_ok = True
            wait_for(lambda: self.mode.input_valid)
            self.assertTrue(enable(True).success)
            self.speed = 0.3
            wait_for(lambda: self.mode.mode == 'HIGH' and server.messages[-1] == b'DUTY=140#')
            server.close()
            wait_for(lambda: self.mode.mode == 'FAULT' and self.mode.communication_error, 4)
            server = Server(18081)
            wait_for(lambda: server.messages and not self.mode.communication_error, 5)
            self.assertEqual(server.messages[-1], b'DUTY=0#')
            self.assertEqual(self.mode.mode, 'FAULT')
            self.assertTrue(enable(True).success)
            wait_for(lambda: self.mode.mode == 'HIGH' and server.messages[-1] == b'DUTY=140#')
            # Only exercise ownership on the private test endpoint and directory.
            assert Path(os.environ['ORANGE_WINCH_STATE_DIR']).parent == Path('/tmp')
            owner = Authority()
            token = 'a' * 64
            rev = owner.read()['revision']
            granted = owner.command('take', token, rev)
            wait_for(lambda: self.mode.mode == 'MANUAL' and not self.mode.enabled)
            before = len(server.messages)
            self.map_ok = False
            wait_for(lambda: not self.mode.input_valid)
            failed = owner.command('restore', token, granted['revision'])
            self.assertEqual(failed['mode'], 'manual')
            self.assertFalse(enable(True).success)
            time.sleep(1.15)
            self.assertEqual(len(server.messages), before)
            self.speed = 0.
            self.map_ok = True
            wait_for(lambda: self.mode.input_valid)
            self.assertEqual(owner.command('restore', token, failed['revision'])['mode'], 'auto')
            wait_for(lambda: self.mode.enabled and self.mode.mode == 'LOW')
            self.assertEqual(server.messages[before], b'DUTY=0#')
            self.speed = .30
            wait_for(lambda: self.mode.mode == 'HIGH' and server.messages[-1] == b'DUTY=140#')
            rosnode.kill_nodes(['/tether_winch_control'])
            wait_for(lambda: server.messages[-1] == b'DUTY=0#')
        finally:
            stop.set()
            thread.join(1)
            for sub in subs:
                sub.unregister()
            server.close()


if __name__ == '__main__':
    rospy.init_node('integration_car_tcp')
    rostest.rosrun('tether_winch_control', 'tcp_car_node', Integration)
