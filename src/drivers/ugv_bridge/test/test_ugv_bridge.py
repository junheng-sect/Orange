"""Pure protocol, lease, arrival and local session tests. No Master or vehicle."""
import json
import math
from pathlib import Path
import subprocess
import sys
import tempfile
import threading
import time
import unittest
from types import SimpleNamespace as NS
from unittest.mock import Mock, patch
import yaml

ROOT = Path(__file__).resolve().parents[4]
sys.path.extend(str(ROOT/k) for k in ['src/drivers/ugv_bridge/src', 'src/navigation/orange_gates/src',
                                      'tools/uav', 'tools/uav/missions'])
from ugv_bridge.protocol import Protocol, TOPICS, COMMANDS, endpoint, numeric_id
from ugv_bridge.management import Manager, SETUP, node_script
from ugv_bridge.ros_client import Arrival, UGVRosClient, check_status, STALE, FRESH, RoofObstacle, roof_result
from orange_gates import DIGEST, LIMITS
from test7_recording import recording_open


class Link(unittest.TestCase):
    def setUp(self):
        self.now = 0.
        self.out = Mock()
        self.p = Protocol('spirit.local', STALE, self.out, Mock(), Mock(),
                          stamp=lambda: int(100*self.now), clock=lambda: self.now)
        self.ws = Mock()

    def emit(self, topic, **msg):
        self.p.receive(self.ws, dict(op='publish', topic=topic, msg=msg))

    def test_offline(self):
        fields, lock = self.p.snapshot()
        self.assertFalse(fields['ws_connected'] or fields['ugv_alive'] or lock)
        self.assertTrue(math.isnan(fields['pose_age_s']))
        for topic in COMMANDS:
            with self.assertRaises(RuntimeError):
                self.p.command(topic, {}, 1)
        with self.assertRaises(RuntimeError):
            self.p.call('/publish_map', {}, 1)
        self.assertFalse(self.p.outgoing)

    def test_subscribe_before_ugv_start_and_after_reconnect(self):
        # 车桥常驻，M65 的 /ugv 发布者要等底座启动才出现。
        types = {'/ugv/pose': 'geometry_msgs/PoseStamped', '/ugv/odom': 'nav_msgs/Odometry',
                 '/ugv/state': 'std_msgs/String', '/ugv/loc_score': 'std_msgs/Float32',
                 '/ugv/roof_state': 'std_msgs/String', '/ugv/mn_roof_state': 'std_msgs/String',
                 '/ugv/mn_pace_state': 'std_msgs/String'}
        for ws in (self.ws, Mock()):
            self.p.connect(ws)
            packets = [json.loads(call.args[0]) for call in ws.send.call_args_list]
            subscriptions = {m['topic']: m.get('type') for m in packets
                             if m['op']=='subscribe' and m['topic'].startswith('/ugv/')}
            self.assertEqual(subscriptions, types)
            self.assertNotIn('/ugv/roof_state', self.p.latest)
            self.p.receive(ws, dict(op='publish', topic='/ugv/roof_state', msg=dict(data='v1 0 READY')))
            self.out.assert_called_with('/ugv/roof_state', dict(data='v1 0 READY'))
            self.assertFalse(self.p.snapshot()[0]['ugv_alive'])
            self.p.disconnect(ws)
            self.out.reset_mock()

    def test_telemetry(self):
        self.p.connect(self.ws)
        setup = [json.loads(c.args[0]) for c in self.ws.send.call_args_list]
        self.assertEqual({m['topic']:m['type'] for m in setup if m['op']=='advertise'}, COMMANDS)
        self.assertEqual({m['topic'] for m in setup if m.get('queue_length')==1}, set(TOPICS))
        self.emit('/current_floormap', mapId=12, floorId=5, mapName='车图')
        self.emit('/androidmsg_mapstatus', data=60)
        self.emit('/location_status', data=13)
        self.emit('/driver_info', MotorEnabled=0)
        f, lock = self.p.snapshot()
        self.assertTrue(f['ws_connected'] and f['location_ok'])
        self.assertFalse(f['ugv_alive'] or lock)
        self.assertEqual((f['map_id'], f['floor_id'], f['map_status']), ('12','5',60))
        self.emit('/androidmsg_locationstatus', data=9)
        self.assertFalse(self.p.snapshot()[0]['location_ok'])
        self.emit('/androidmsg_locationstatus', data=10)
        self.emit('/ugv/loc_score', data=float('nan'))
        self.out.assert_not_called()
        for topic in ('/ugv/pose','/ugv/odom','/ugv/state','/ugv/loc_score'):
            self.emit(topic, data=.8)
        self.assertEqual(self.out.call_count, 4)
        self.p.trust_driver = True
        f, lock = self.p.snapshot()
        self.assertTrue(f['ugv_alive'] and f['pose_fresh'] and f['odom_fresh'] and not f['why'])
        self.assertEqual(lock, 1)
        self.now += STALE+.01
        f, lock = self.p.snapshot()
        self.assertFalse(f['ugv_alive'] or f['pose_fresh'] or f['odom_fresh'] or lock)

    def test_disconnect_and_stop(self):
        p = self.p
        p.connect(self.ws)
        self.emit('/ugv/state', data='IDLE')
        self.emit('/location_status', data=3)
        self.emit('/current_floormap', mapId=12)
        gen = p.gen
        with self.assertRaises(RuntimeError):
            p.command('/ugv/path', {}, 1000)  # 未来时间戳
        self.now = .1
        p.command('/ugv/path', {}, 1)
        self.now = 1.
        p.command('/ugv/stop', {})
        self.assertEqual([k for k, _ in p.outgoing], ['/ugv/stop'])
        with self.assertRaises(RuntimeError):
            p.command('/ugv/goal', {}, 1)
        p.disconnect(self.ws)
        f, lock = p.snapshot()
        self.assertEqual(f['connection_gen'], (gen+1) % 2**32)
        self.assertFalse(f['ws_connected'] or f['location_ok'] or f['map_id'] or p.outgoing)
        new = Mock()
        p.connect(new)
        self.emit('/ugv/state', data='MOVING')  # 旧连接
        self.assertFalse(p.snapshot()[0]['ugv_alive'])
        self.assertFalse(any(json.loads(c.args[0])['op']=='publish' for c in new.send.call_args_list))

    def test_rpc_and_stop_priority(self):
        p = self.p
        p.connect(self.ws)
        p.outgoing.append(('expired', ''))
        packets = []
        def write(raw):
            packet = json.loads(raw)
            packets.append(packet)
            if packet['op'] == 'call_service':
                p.receive(self.ws, dict(op='service_response', id=packet['id'], result=True, values={'x':1}))
        self.ws.send.side_effect = write
        p.command('/ugv/stop', {})
        writer = threading.Thread(target=p.write_loop, args=(self.ws,), daemon=True)
        writer.start()
        try:
            self.assertEqual(p.call('/publish_map', {}, 2), dict(x=1))
            self.assertEqual(packets[0]['topic'], '/ugv/stop')
            self.assertEqual(packets[1]['service'], '/publish_map')
        finally:
            p.disconnect(self.ws)
            writer.join(1.)
        self.assertFalse(writer.is_alive())

    def test_rpc_disconnect(self):
        p = self.p
        p.connect(self.ws)
        with self.assertRaises(TimeoutError):
            p.call('/publish_map', {}, 0)
        with self.assertRaises(RuntimeError):
            threading.Timer(.1, p.disconnect, args=(self.ws,)).start()
            p.call('/publish_map', {}, 2)
        self.assertFalse(p.pending or p.outgoing)

    def test_reconnect_after_shutdown_error(self):
        # 首次订阅失败及正常收帧后断线都要释放套接字，关闭异常不应中止下一轮。
        for handshake in (True, False):
            p = Protocol('mock', STALE, Mock(), Mock(), Mock())
            first, second = Mock(), Mock()
            if handshake:
                first.send.side_effect = OSError('setup')
            first.recv_data.side_effect = OSError('read')
            first.shutdown.side_effect = OSError('close') if handshake else AttributeError('sock')
            def close_during_read(**kwargs):
                p.close()
                raise EOFError()
            second.recv_data.side_effect = close_during_read
            ws = Mock()
            ws.create_connection.side_effect = [first, second]
            with patch.dict(sys.modules, websocket=ws), patch.object(p.quit, 'wait', side_effect=[False, True]):
                p.run()
            self.assertEqual(ws.create_connection.call_count, 2)
            first.shutdown.assert_called_once_with()
            second.shutdown.assert_called_once_with()
            self.assertIsNone(p.ws)

    def test_writer_and_reader_disconnect_once(self):
        p = self.p
        p.connect(self.ws)
        gen = p.gen
        self.ws.send.side_effect = OSError('write')
        # 发送线程关闭套接字时，接收循环也进入 finally。
        self.ws.shutdown.side_effect = lambda: p.disconnect(self.ws)
        p.command('/ugv/stop', {})
        p.write_loop(self.ws)
        p.close()
        self.ws.shutdown.assert_called_once_with()
        self.assertEqual(p.gen, (gen+1) % 2**32)
        self.assertFalse(p.snapshot()[0]['ws_connected'])

    def test_mn_managed_profiles(self):
        from ugv_bridge.pace import decode_pace
        for code in ('c1','c2','c3','c4','v4','d05c3','d05c3t','d06'):
            script = node_script('start_mn_'+code,'a'*32)
            self.assertIn('--mn-'+code+' ', script)
            receipt = f'pace2-{code} {DIGEST} 0 42 7 MOVING'
            self.assertIsNotNone(decode_pace(receipt, DIGEST, code))
            self.assertIsNone(decode_pace(receipt, DIGEST))
            self.assertIsNone(decode_pace('pace1 '+DIGEST+' 0 42 7 MOVING', DIGEST, code))
        for op in ('start_mn_c5', 'start_mn_c4 other', 'start_mn_C4', 'start_mn_v0',
                   'start_mn_d05', 'start_mn_d05c4', 'start_mn_d05c3 --other'):
            with self.assertRaises(ValueError):
                node_script(op, 'a'*32)
        for op in ('start_mn_c4','start_mn_d05c3','start_mn_d05c3t'):
            with self.assertRaises(ValueError):
                node_script(op)

    def test_management(self):
        script = node_script('start')
        self.assertIn(f"_mn_obstacle_frames:={LIMITS['ugv']['mn_obstacle_frames']}", script)
        self.assertIn('_mn_thresholds_sha256:='+DIGEST, script)
        link = Mock()
        link.snapshot.return_value = ({'ugv_alive':False}, 0)
        link.call.return_value = dict(status=0, data='UGV_OK')
        m = Manager(link)
        for op, owner in [('install', 'a'*32), ('stop', ';'), ('start', '')]:
            with self.assertRaises(ValueError):
                m.manage(op, owner)
        link.call.assert_not_called()
        for op in ('start', 'stop'):
            m.manage(op, 'a'*32)
            self.assertEqual(link.call.call_args.args[0], '/robot_ssh')
            subprocess.run(['bash','-n'], input=node_script(op,'a'*32), text=True, check=True)
        self.assertIn('cat owner', link.call.call_args.args[1]['instruction'])
        link.snapshot.return_value = ({'ugv_alive':True}, 0)
        for op in ('start','start_mn_d05c3','start_mn_d05c3t'):
            with self.assertRaises(RuntimeError):
                m.manage(op, 'b'*32)

    def test_start_failure_releases_lock_and_reports_log(self):
        with tempfile.TemporaryDirectory() as home:
            root = Path(home)/'.local/share/ugv'
            binary = root/'build/devel/lib/ugv/ugv'
            binary.parent.mkdir(parents=True)
            binary.write_text('#!/bin/bash\n[[ ! -e /proc/$$/fd/9 ]] || echo inherited-lock\necho startup-failed\nexit 1\n')
            binary.chmod(0o700)
            script = SETUP + 'source() { :; }\nrosparam() { :; }\n' + node_script('start', 'a'*32)
            result = subprocess.run(['bash', '-c', script], env=dict(HOME=home, PATH='/usr/bin:/bin'),
                                    capture_output=True, text=True, timeout=5)
            self.assertNotEqual(result.returncode, 0)
            self.assertEqual(result.stdout.strip(), 'startup-failed')
            self.assertFalse((root/'owner').exists())

    def test_ids(self):
        self.assertEqual(endpoint('m65'), 'ws://m65:9090')
        self.assertEqual(endpoint('ws://m65:9001'), 'ws://m65:9001')
        self.assertEqual(numeric_id('1792549441088'), 1792549441088)
        for x in ('', None, '1.2', '0', True):
            with self.assertRaises(ValueError):
                numeric_id(x)


class MultiAddress(unittest.TestCase):
    def setUp(self):
        self.p = Protocol('a, ws://b:9090, a:9090', STALE, Mock(), Mock(), Mock())
        self.addCleanup(self.p.close)

    def test_urls_and_failures(self):
        self.assertEqual(self.p.urls, ('ws://a:9090', 'ws://b:9090'))
        for hosts in ('a,', ',b', 'a,wrong host', 'a,http://b', 'ws://:x@b', 'a,b:0'):
            with self.subTest(hosts=hosts), self.assertRaises(ValueError):
                Protocol(hosts, STALE, Mock(), Mock(), Mock())
        fail = Mock(side_effect=OSError('unreachable'))
        with self.assertRaises(ConnectionError):
            self.p._dial(fail)
        self.assertEqual(fail.call_count, 2)
        self.assertFalse(self.p.snapshot()[0]['ws_connected'])

    def test_late_handshake_cannot_replace_next_connection(self):
        p = self.p
        slow, first, second = Mock(), Mock(), Mock()
        started, release, closed = threading.Event(), threading.Event(), threading.Event()
        slow.shutdown.side_effect = closed.set
        self.addCleanup(release.set)

        def dial(url, **kwargs):
            if url == p.urls[0]:
                started.set()
                release.wait(3)
                return slow
            if not started.wait(1):
                raise TimeoutError()
            return first

        url, ws = p._dial(dial)
        self.assertEqual(url, p.urls[1])
        self.assertIs(ws, first)
        self.assertFalse(closed.is_set())
        p.connect(ws)
        p.receive(ws, dict(op='publish', topic='/current_floormap', msg=dict(mapId=42, floorId=1)))
        p.command('/ugv/stop', {})
        gen = p.gen
        p.disconnect(ws)

        def redial(url, **kwargs):
            if url == p.urls[1]:
                raise OSError('offline')
            return second

        url, ws = p._dial(redial)
        self.assertEqual(url, p.urls[0])
        p.connect(ws)
        release.set()
        self.assertTrue(closed.wait(1))
        slow.shutdown.assert_called_once_with()
        slow.send.assert_not_called()
        self.assertIs(p.ws, second)
        self.assertNotEqual(gen, p.gen)
        self.assertFalse(p.outgoing or p.snapshot()[0]['map_id'])
        self.assertFalse(any(json.loads(c.args[0])['op'] == 'publish' for c in second.send.call_args_list))

    def test_close_during_handshake(self):
        p = self.p
        waiting = threading.Barrier(3)
        release = threading.Event()
        sockets = {url: Mock() for url in p.urls}
        closed = {url: threading.Event() for url in p.urls}
        self.addCleanup(release.set)
        for url, ws in sockets.items():
            ws.shutdown.side_effect = closed[url].set

        def dial(url, **kwargs):
            waiting.wait(2)
            release.wait(3)
            return sockets[url]

        module = Mock()
        module.create_connection.side_effect = dial
        with patch.dict(sys.modules, websocket=module):
            worker = threading.Thread(target=p.run, daemon=True)
            worker.start()
            waiting.wait(2)
            p.close()
            worker.join(1)
            self.assertFalse(worker.is_alive())
        release.set()
        for url, ws in sockets.items():
            self.assertTrue(closed[url].wait(1))
            ws.send.assert_not_called()
            ws.shutdown.assert_called_once_with()


class D05C3(unittest.TestCase):
    def setUp(self):
        self.now = 10.
        self.route = dict(map_id='1', floor_id='2', imported=True, terminal_aisle='D05S2C3', stations=[])
        self.pace = NS(mode='d05s2c3', car_profile='d05c3', motion=False, timing=False)
        modules = {name:Mock() for name in ('rospy','geometry_msgs.msg','nav_msgs.msg','std_msgs.msg','ugv_bridge.msg')}
        modules['rospy'].Publisher.side_effect = lambda *a, **k: Mock()
        modules['rospy'].Time.now.return_value = NS(to_nsec=lambda: 11)
        modules['nav_msgs.msg'].Path.side_effect = lambda: NS(header=NS(), poses=[])
        for p in (patch.dict(sys.modules, modules), patch('ugv_bridge.ros_client.time.monotonic', lambda: self.now)):
            p.start()
            self.addCleanup(p.stop)
        self.c = UGVRosClient(self.route, {}, mn_obstacles=True, pace=self.pace)
        self.c.connected = Mock(return_value=True)
        self.sample(0, 'READY')

    def sample(self, token, stage):
        self.c.receive(NS(ws_connected=True, ugv_alive=True, connection_gen=4, location_ok=True,
                          pose_fresh=True, odom_fresh=True, map_id='1', floor_id='2'), 'status')
        self.c.receive(NS(data='IDLE' if stage=='READY' else stage), 'state')
        self.c.receive(NS(data=f'mn1 {token} {stage} 3 {DIGEST} 0 0 100'), 'roof_state')
        self.c.receive(NS(), 'pose')
        self.c.receive(NS(twist=NS(twist=NS(linear=NS(x=0.), angular=NS(z=0.)))), 'odom')

    def pace_sample(self, token, seq=1, profile='d05c3', stamp=None):
        data = f'pace2-{profile} {DIGEST} {token} {stamp or seq} {seq} MOVING'
        self.c.receive(NS(data=data), 'pace_receipt')

    def test_only_signed_d05_with_ordinary_two_pose_path(self):
        for key, value in (('terminal_aisle','D05'), ('imported',False), ('home_profile','d06')):
            with self.subTest(key=key), self.assertRaises(ValueError):
                UGVRosClient(dict(self.route, **{key:value}), {}, mn_obstacles=True, pace=self.pace)
        for key, value in (('car_profile','c3'), ('motion',True), ('timing',True)):
            with self.subTest(key=key), self.assertRaises(ValueError):
                UGVRosClient(self.route, {}, mn_obstacles=True, pace=NS(**dict(vars(self.pace), **{key:value})))
        self.assertNotIn('mn_transfer_path', self.c.pub)
        with self.assertRaisesRegex(RuntimeError, '回执缺失'):
            self.c.check_ready()
        self.pace_sample(0)
        self.c.check_ready()
        with self.assertRaisesRegex(RuntimeError, '车轨格式'):
            self.c.send_path([(0,0,0)]*3)
        self.c.send_path([(0,0,0),(1,0,0)])
        self.c.pub['mn_roof_path'].publish.assert_called_once()
        self.assertIsNone(self.c.arrival.window)
        self.sample(11,'MOVING')
        self.assertIsNone(self.c.check_ride())
        self.pace_sample(11,2)
        self.assertEqual(self.c.check_ride(),'MOVING')
        self.sample(11,'ARRIVED')
        self.assertFalse(self.c.wait_arrived(0))
        self.pace_sample(0,3)
        with self.assertRaisesRegex(RuntimeError, '车令号'):
            self.c.check_ride()

    def test_wrong_process_or_wrong_token_blocks_departure(self):
        self.pace_sample(8)
        with self.assertRaisesRegex(RuntimeError, '车令号'):
            self.c.check_ready()
        self.pace_sample(0,2,'c3')
        self.pace_sample(0,3)
        with self.assertRaisesRegex(RuntimeError,'档位'):
            self.c.send_path([(0,0,0),(1,0,0)])
        self.c.pub['mn_roof_path'].publish.assert_not_called()

    def test_prior_token_does_not_release_or_cover_next_leg(self):
        self.c.previous_token, self.c.roof_token, self.c.sent_at = 10, 11, self.now
        self.pace_sample(11)
        self.c.previous_token, self.c.roof_token = 11, 12
        self.sample(12,'ARRIVED')
        self.assertIsNone(self.c.check_ride())
        self.now += FRESH+.01
        self.sample(12,'ARRIVED')
        self.pace_sample(11,2)
        with self.assertRaisesRegex(RuntimeError,'车令号'):
            self.c.check_ride()

    def test_stamp_reuse_does_not_refresh_or_allow_restarts(self):
        self.pace_sample(0,2)
        self.now += FRESH+.01
        self.sample(0,'READY')
        self.pace_sample(0,3,stamp=2)
        with self.assertRaisesRegex(RuntimeError, '过期'):
            self.c.check_ready()
        self.pace_sample(0,1)
        with self.assertRaisesRegex(RuntimeError, '倒退'):
            self.c.check_ready()

    def timed(self):
        import rospy
        rospy.get_time.side_effect = lambda: self.now
        pace = NS(mode='d05s2c3t', car_profile='d05c3t', motion=False, timing=False, shadow=False)
        track = dict(self.route, terminal_aisle='D05S2C3T')
        with self.assertRaises(ValueError):
            UGVRosClient(track, {}, mn_obstacles=True, pace=self.pace)
        self.c = UGVRosClient(track, {}, mn_obstacles=True, pace=pace)
        self.c.connected = Mock(return_value=True)
        self.sample(0, 'READY')
        self.pace_sample(0, profile='d05c3t')
        # 车辆首两条地面车令的路径由任务层测试，这里模拟第一个空中车段。
        self.c._check_roof_leg = Mock(return_value=True)
        self.c.send_path([(0.,0.,0.),(1.,0.,0.)])
        self.assertEqual(self.c.arrival.car_token, 11)
        self.pace_sample(11, 2, profile='d05c3t')
        return self.c

    def wheel(self, speed=0., yaw=0., delay=0.):
        msg = NS(header=NS(stamp=NS(to_nsec=lambda: round((self.now-delay)*1e9))),
                 twist=NS(twist=NS(linear=NS(x=speed),angular=NS(z=yaw))))
        self.c.receive(msg, 'odom')

    def arrived(self, c):
        self.sample(11, 'MOVING')
        self.now += .1
        c.receive(NS(data=f'mn1 11 ARRIVED 3 {DIGEST} 0 0 102'), 'roof_state')
        c.receive(NS(data='ARRIVED'), 'state')
        c.receive(NS(data=f'pace2-d05c3t {DIGEST} 11 3 3 ARRIVED'), 'pace_receipt')

    def test_timed_receipt_requires_new_wheel_pose_and_station(self):
        c = self.timed()
        self.arrived(c)
        self.assertFalse(c.wait_arrived(0))
        self.wheel(delay=.1)
        self.assertIsNone(c.arrival.odom_ns)
        self.wheel()
        self.assertFalse(c.wait_arrived(0))
        c.arrival.station_ok = True  # StationCar 独立核验第一帧新鲜站位
        c.receive(NS(), 'pose')
        self.assertTrue(c.wait_arrived(0))
        self.now += .1
        self.wheel(speed=.011)
        self.wheel()
        with self.assertRaisesRegex(RuntimeError, '重新移动'):
            c.check_ride()

    def test_timed_ignores_wrong_or_absent_movement(self):
        c = self.timed()
        self.sample(9, 'MOVING')
        c.receive(NS(data=f'mn1 11 ARRIVED 3 {DIGEST} 0 0 100'), 'roof_state')
        with self.assertRaisesRegex(RuntimeError, '同号行进'):
            c.check_ride()

    def test_timed_waits_for_matching_actual_profile_phase(self):
        c = self.timed()
        self.sample(11, 'MOVING')
        self.now += .1
        c.receive(NS(data='ARRIVED'), 'state')
        c.receive(NS(data=f'mn1 11 ARRIVED 3 {DIGEST} 0 0 103'), 'roof_state')
        self.wheel()
        c.arrival.station_ok = True
        c.receive(NS(), 'pose')
        self.assertFalse(c.wait_arrived(0))
        c.receive(NS(data=f'pace2-d05c3t {DIGEST} 11 3 3 ARRIVED'), 'pace_receipt')
        self.assertTrue(c.wait_arrived(0))
        self.now += FRESH+.01
        c.receive(NS(data=f'pace2-d05c3t {DIGEST} 11 4 4 ARRIVED'), 'pace_receipt')
        with self.assertRaisesRegex(RuntimeError, '过期'):
            c._check_c3(self.now)


class Feedback(unittest.TestCase):
    def test_mn_receipts_are_exclusive_and_require_counter_evidence(self):
        def parse(state, fields, token=9):
            return roof_result(f'mn1 9 {state} 3 {DIGEST} {fields}', token, mn_obstacles=True)
        self.assertEqual(parse('MOVING','1 12 12'),'MOVING')
        self.assertEqual(parse('MOVING','2 12 14'),'MOVING')
        self.assertEqual(parse('ARRIVED','0 0 15'),'ARRIVED')
        self.assertIsNone(parse('OBSTACLE','3 12 16',10))
        with self.assertRaisesRegex(RoofObstacle,'3/3.*12 至 16 ns'):
            parse('OBSTACLE','3 12 16')
        for state, fields in [('OBSTACLE','2 12 14'),('MOVING','3 12 16'),('ARRIVED','0 0 0'),
                              ('MOVING','2 12 12'),('ARRIVED','0 1 2'),('MOVING','1 0 3'),
                              ('MOVING','1 12 11'),('MOVING','1 -1 14')]:
            with self.subTest(state=state, fields=fields), self.assertRaises(RuntimeError):
                parse(state,fields)
        with self.assertRaises(RuntimeError):
            roof_result(f'mn1 9 ARRIVED 3 {DIGEST} 0 0 100', 9)
        with self.assertRaises(RuntimeError):
            roof_result('v1 9 ARRIVED', 9, mn_obstacles=True)

    def setUp(self):
        self.pnc = yaml.safe_load((ROOT/'tools/ugv/pnc.yaml').read_text())
        self.a = Arrival(self.pnc)
        self.pose = NS(pose=NS(position=NS(x=0., y=0., z=0.), orientation=NS(x=0.,y=0.,z=0.,w=1.)))
        self.twist = NS(linear=NS(x=0.), angular=NS(z=0.))

    def sample(self, t):
        self.a.on_state('ARRIVED')
        self.a.update(t, 'ARRIVED', self.pose, self.twist)

    def test_previous_arrival_and_stationary_home(self):
        for home in (None, (0.,1.,0.), (0.,0.,1.), (0.,0.,0.)):
            self.a.reset(home)
            for i in range(11):
                self.sample(i*.1)
            self.assertEqual(self.a.done, home == (0.,0.,0.))

    def test_motion_and_gap(self):
        self.a.on_state('MOVING')
        self.sample(0.)
        self.sample(2.)
        self.assertFalse(self.a.done)
        self.twist.linear.x = .2
        self.sample(2.1)
        self.twist.linear.x = 0.
        for i in range(10):
            self.sample(2.2+i*.1)
        self.assertFalse(self.a.done)
        self.sample(3.3)
        self.assertTrue(self.a.done)
        self.a.on_state('IDLE')
        self.assertFalse(self.a.done)

    def test_client_disconnect_permanent(self):
        for changes in (dict(ws_connected=False),dict(ugv_alive=False),dict(connection_gen=2),{}):
            c = UGVRosClient.__new__(UGVRosClient)
            c.cv, c.at, c.dead, c.status = threading.Condition(), {}, False, None
            data = dict(ws_connected=True, ugv_alive=True, connection_gen=1)
            c.receive(NS(**data), 'status')
            self.assertFalse(c._closed)
            if not changes:
                c.at['status'] = time.monotonic()-STALE-1
            c.receive(NS(**dict(data, **changes)), 'status')
            c.receive(NS(**data), 'status')
            self.assertTrue(c._closed)
            self.assertFalse(c.wait_arrived(0))

    def test_entry_waits_for_all_recorder_subscriptions(self):
        c = UGVRosClient.__new__(UGVRosClient)
        c.roof = False
        c.dead, c.status = False, NS(pose_fresh=True, odom_fresh=True)
        c.state, c.pose, c.odom = 'IDLE', self.pose, self.twist
        c.subs, c.pub = [], {topic: Mock() for topic in ('goal', 'path', 'stop')}
        c.check_ready = Mock()
        rows = [[0, peer, 'o', 'TCPROS', '/ugv/'+topic, True]
                for peer in ('/ugv_bridge', '/rc_bag_recorder') for topic in c.pub]
        with patch.dict(sys.modules, rospy=NS(is_shutdown=lambda: False, get_node_uri=lambda: '',
                                               get_name=lambda: '/test')), \
                patch('ugv_bridge.ros_client.ServerProxy') as api, \
                patch('ugv_bridge.ros_client.time.sleep') as sleep:
            info = api.return_value.__enter__.return_value.getBusInfo
            info.side_effect = [(1, '', rows[:-1]), (1, '', rows)]
            with c:
                sleep.assert_called_once()
                c.check_ready.assert_called_once_with()
            info.side_effect = [(1, '', rows[:3])]
            with patch('ugv_bridge.ros_client.time.monotonic', side_effect=[0., 0., math.inf]):
                with self.assertRaisesRegex(RuntimeError, '录包器'):
                    c.__enter__()
            for pub in c.pub.values():
                pub.publish.assert_not_called()
                self.assertEqual(pub.unregister.call_count, 2)

    def test_map_and_record_gate(self):
        status = NS(ws_connected=True, location_ok=True, map_id='1', floor_id='2')
        check_status(status, 1, 2)
        for override in [dict(map_id='3'), dict(floor_id='4'), dict(location_ok=False), dict(ws_connected=False)]:
            with self.assertRaises(RuntimeError):
                check_status(NS(**dict(vars(status), **override)), 1, 2)
        session = dict(bag_dir='/trip', bag_prefix='uav_test7', recording=True, active_bag_path='/trip/one.bag')
        rec = 'state=REC bags=1 last=/trip/one.bag rc_valid=True healthy=True'
        expected = ('/trip', 'uav_test7')
        self.assertTrue(recording_open(session, rec, expected))
        self.assertFalse(recording_open(session, rec.replace('one','old'), expected))
        self.assertFalse(recording_open(session, rec.replace('REC','IDLE'), expected))
        with self.assertRaises(RuntimeError):
            recording_open(session, rec.replace('healthy=True','healthy=False'), expected)
        with self.assertRaises(RuntimeError):
            recording_open(session, rec, ('/other','uav_test7'))
