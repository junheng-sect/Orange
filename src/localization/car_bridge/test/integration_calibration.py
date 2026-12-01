#!/usr/bin/env python3
"""Exercise the installed CLI against two independent, stationary synthetic streams."""

import asyncio
import json
from pathlib import Path
import socket
import subprocess
import tempfile
import threading
import unittest

from autobahn.asyncio.websocket import WebSocketServerFactory, WebSocketServerProtocol
import rospkg
import rospy
import rostest
import txaio
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import String
import yaml


class CalibrationCLI(unittest.TestCase):
    def test_preview_write_and_failed_window(self):
        loop = asyncio.new_event_loop()
        asyncio.set_event_loop(loop)
        txaio.config.loop = loop
        clients = set()

        class Peer(WebSocketServerProtocol):
            def onOpen(self):
                self.topics = set()
                clients.add(self)

            def onMessage(self, payload, is_binary):
                msg = json.loads(payload)
                if msg['op'] == 'subscribe':
                    self.topics.add(msg['topic'])

            def onClose(self, *args):
                clients.discard(self)

        sock = socket.socket()
        sock.bind(('127.0.0.1', 0))
        port = sock.getsockname()[1]
        factory = WebSocketServerFactory('ws://127.0.0.1:%d' % port, loop=loop)
        factory.protocol = Peer
        server = loop.run_until_complete(loop.create_server(factory, sock=sock))
        thread = threading.Thread(target=loop.run_forever, daemon=True)
        thread.start()
        dp = rospy.Publisher('/drone_reloc/pose', PoseStamped, queue_size=4)
        ds = rospy.Publisher('/drone_reloc/status', String, queue_size=4)
        self.moving = False
        stop = threading.Event()

        def publish():
            i = 0
            while not stop.wait(0.05):
                i += 1
                stamp = rospy.Time.now()
                pos = PoseStamped()
                pos.header.stamp = stamp
                pos.header.frame_id = 'drone_map'
                pos.pose.position.x = 3.0
                pos.pose.position.y = -1.0
                pos.pose.position.z = 0.6
                pos.pose.orientation.w = 1.0
                dp.publish(pos)
                ds.publish(
                    String(
                        json.dumps(
                            dict(stamp=stamp.to_sec(), state='LOCALIZED', valid=True, map='fixture')
                        )
                    )
                )
                msgs = {
                    '/current_floormap': {'mapId': 777},
                    '/location_status': {'data': 3},
                    '/tracked_pose': {
                        'header': {
                            'stamp': {'secs': stamp.secs, 'nsecs': stamp.nsecs},
                            'frame_id': 'map',
                        },
                        'pose': {
                            'position': {
                                'x': 1.0 + (0.1 * (i % 2) if self.moving else 0),
                                'y': 2.0,
                                'z': 0,
                            },
                            'orientation': {'x': 0, 'y': 0, 'z': 0, 'w': 1},
                        },
                    },
                }

                def send(batch):
                    for peer in tuple(clients):
                        for topic, msg in batch.items():
                            if topic in peer.topics:
                                peer.sendMessage(
                                    json.dumps(dict(op='publish', topic=topic, msg=msg)).encode()
                                )

                loop.call_soon_threadsafe(send, msgs)

        emitter = threading.Thread(target=publish, daemon=True)
        emitter.start()
        try:
            with tempfile.TemporaryDirectory() as tmp:
                site = Path(tmp) / 'frames.yaml'
                pkg = Path(rospkg.RosPack().get_path('car_bridge'))
                data = yaml.safe_load((pkg / 'config/map_frame_indoor_fly.yaml').read_text())
                data.update(drone_map='fixture', car_map_id=None, map_from_car_map=None)
                site.write_text(yaml.safe_dump(data))
                original = site.read_bytes()
                cmd = [
                    'rosrun',
                    'car_bridge',
                    'calibrate_car_map',
                    '--frames',
                    str(site),
                    '--car',
                    '127.0.0.1:%d' % port,
                    '--timeout',
                    '5',
                ]

                def call(write=False):
                    return subprocess.run(
                        cmd + (['--write'] if write else []), capture_output=True, timeout=10
                    )

                preview = call()
                self.assertEqual(preview.returncode, 0, preview.stderr)
                self.assertEqual(site.read_bytes(), original)
                saved = call(True)
                self.assertEqual(saved.returncode, 0, saved.stderr)
                result = yaml.safe_load(site.read_text())
                self.assertEqual(result['car_map_id'], 777)
                self.assertEqual(result['map_from_car_map'], dict(x=2.0, y=-3.0, z=0.0, yaw_deg=0.0))
                original = site.read_bytes()
                self.moving = True
                bad = call(True)
                self.assertNotEqual(bad.returncode, 0)
                self.assertIn('静止窗口抖动过大', bad.stderr.decode())
                self.assertEqual(original, site.read_bytes())
        finally:
            stop.set()
            emitter.join(1)
            loop.call_soon_threadsafe(loop.stop)
            thread.join(2)
            server.close()
            loop.run_until_complete(server.wait_closed())
            loop.close()


if __name__ == '__main__':
    rospy.init_node('calibration_cli_test')
    rostest.rosrun('car_bridge', 'calibration_cli', CalibrationCLI)
