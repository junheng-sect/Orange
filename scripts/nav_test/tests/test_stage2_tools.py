"""Unit tests for Stage 2 tools: fusion --no-mavros preflight, prewind attach helper, and M65 disconnect boundary probe."""
import base64
import fcntl
import hashlib
import json
import math
import os
from pathlib import Path
import socket
import struct
import subprocess
import sys
import tempfile
import threading
import time
from types import SimpleNamespace
import unittest
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[3]
SCRIPTS = ROOT / 'scripts'
NT = SCRIPTS / 'nav_test'
for _p in (SCRIPTS, NT, ROOT / 'src/navigation/car_motion/src', ROOT / 'src/localization/car_bridge/src'):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

import preflight_probe  # noqa: E402
import probe_m65_disconnect_boundary as probe  # noqa: E402
import tether_base_client as base  # noqa: E402

WS_GUID = '258EAFA5-E914-47DA-95CA-C5AB0DC85B11'


def _ws_send(conn, text):
    data = text.encode('utf-8')
    n = len(data)
    if n < 126:
        hdr = bytes([0x81, n])
    elif n < 65536:
        hdr = bytes([0x81, 126]) + struct.pack('!H', n)
    else:
        hdr = bytes([0x81, 127]) + struct.pack('!Q', n)
    conn.sendall(hdr + data)


def _ws_recv(conn):
    def _exact(k):
        buf = bytearray()
        while len(buf) < k:
            chunk = conn.recv(k - len(buf))
            if not chunk:
                return None
            buf.extend(chunk)
        return bytes(buf)

    h = _exact(2)
    if h is None:
        return None
    op = h[0] & 0x0F
    masked = bool(h[1] & 0x80)
    length = h[1] & 0x7F
    if length == 126:
        ext = _exact(2)
        if ext is None:
            return None
        length = struct.unpack('!H', ext)[0]
    elif length == 127:
        ext = _exact(8)
        if ext is None:
            return None
        length = struct.unpack('!Q', ext)[0]
    mask = _exact(4) if masked else b''
    payload = _exact(length)
    if payload is None:
        return None
    if masked:
        payload = bytes(b ^ mask[i % 4] for i, b in enumerate(payload))
    if op == 0x8:
        return None
    if op == 0x9:
        conn.sendall(bytes([0x8A, len(payload)]) + payload)
        return ''
    return payload.decode('utf-8', errors='replace')


class BehaviorMockM65Server:
    """Minimal multi-client RFC6455 rosbridge server simulating configurable M65 disconnect behaviors."""

    def __init__(self, map_id='map-stage2', behavior='continue_to_goal'):
        self.map_id = map_id
        self.behavior = behavior  # 'continue_to_goal' | 'auto_stop_on_disconnect' | 'overshoot_forever'
        self.lock = threading.Lock()
        self.stop_evt = threading.Event()
        self.clients = {}  # cid -> (conn, send_lock)
        self.next_cid = 1
        self.goal_sender_cid = None
        self.goal_x = None
        self.goal_count = 0
        self.stop_count = 0
        self.x = 0.0
        self.vx = 0.0
        self.nav_status = 0
        self.start_mono = time.monotonic()

        self.sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.sock.bind(('127.0.0.1', 0))
        self.port = self.sock.getsockname()[1]
        self.sock.listen(8)
        self.sock.settimeout(0.2)

        self.accept_t = threading.Thread(target=self._accept_loop, daemon=True)
        self.sim_t = threading.Thread(target=self._sim_loop, daemon=True)
        self.accept_t.start()
        self.sim_t.start()

    @property
    def url(self):
        return 'ws://127.0.0.1:%d' % self.port

    def close(self):
        self.stop_evt.set()
        try:
            self.sock.close()
        except OSError:
            pass
        with self.lock:
            conns = [c for c, _ in self.clients.values()]
            self.clients.clear()
        for c in conns:
            try:
                c.close()
            except OSError:
                pass
        self.accept_t.join(timeout=1.0)
        self.sim_t.join(timeout=1.0)

    def _accept_loop(self):
        while not self.stop_evt.is_set():
            try:
                conn, _ = self.sock.accept()
            except socket.timeout:
                continue
            except OSError:
                break
            threading.Thread(target=self._handle_client, args=(conn,), daemon=True).start()

    def _handle_client(self, conn):
        cid = None
        try:
            conn.settimeout(2.0)
            req = b''
            while b'\r\n\r\n' not in req:
                chunk = conn.recv(4096)
                if not chunk:
                    return
                req += chunk
            key = ''
            for line in req.decode('utf-8', errors='replace').splitlines():
                if line.lower().startswith('sec-websocket-key:'):
                    key = line.split(':', 1)[1].strip()
            accept = base64.b64encode(hashlib.sha1((key + WS_GUID).encode('ascii')).digest()).decode('ascii')
            conn.sendall((
                'HTTP/1.1 101 Switching Protocols\r\n'
                'Upgrade: websocket\r\n'
                'Connection: Upgrade\r\n'
                'Sec-WebSocket-Accept: %s\r\n\r\n' % accept
            ).encode('ascii'))
            conn.settimeout(0.2)
            slock = threading.Lock()
            with self.lock:
                cid = self.next_cid
                self.next_cid += 1
                self.clients[cid] = (conn, slock)
            while not self.stop_evt.is_set():
                try:
                    text = _ws_recv(conn)
                except socket.timeout:
                    continue
                if text is None:
                    break
                if not text:
                    continue
                try:
                    msg = json.loads(text)
                except ValueError:
                    continue
                self._on_msg(cid, conn, slock, msg)
        except OSError:
            pass
        finally:
            with self.lock:
                if cid is not None:
                    self.clients.pop(cid, None)
                    if self.behavior == 'auto_stop_on_disconnect' and cid == self.goal_sender_cid:
                        # Simulate firmware stopping cleanly on sender disconnect.
                        self.goal_x = None
                        self.vx = 0.0
                        self.nav_status = 2
            try:
                conn.close()
            except OSError:
                pass

    def _send_to(self, conn, slock, payload):
        with slock:
            _ws_send(conn, json.dumps(payload))

    def _on_msg(self, cid, conn, slock, msg):
        op = msg.get('op')
        if op == 'call_service' and msg.get('service') == '/get_plan_movebase':
            args = msg.get('args', {})
            sx = args['start']['pose']['position']['x']
            sy = args['start']['pose']['position']['y']
            gx = args['goal']['pose']['position']['x']
            gy = args['goal']['pose']['position']['y']
            poses = []
            for k in range(6):
                f = k / 5.0
                poses.append(dict(
                    header=dict(frame_id='map'),
                    pose=dict(position=dict(x=sx + f * (gx - sx), y=sy + f * (gy - sy), z=0.0),
                              orientation=dict(x=0.0, y=0.0, z=0.0, w=1.0)),
                ))
            self._send_to(conn, slock, dict(
                op='service_response', id=msg.get('id'), service='/get_plan_movebase',
                result=True, values=dict(path=poses),
            ))
        elif op == 'publish':
            topic = msg.get('topic')
            body = msg.get('msg', {})
            if topic == '/move_base_simple/goal':
                with self.lock:
                    self.goal_count += 1
                    self.goal_sender_cid = cid
                    self.goal_x = float(body['pose']['position']['x'])
                    self.nav_status = 1
            elif topic == '/navi_stop':
                with self.lock:
                    self.stop_count += 1
                    self.goal_x = None
                    self.vx = 0.0
                    self.nav_status = 2

    def _broadcast(self, topic, body):
        frame = json.dumps(dict(op='publish', topic=topic, msg=body))
        with self.lock:
            items = list(self.clients.items())
        for cid, (conn, slock) in items:
            try:
                with slock:
                    _ws_send(conn, frame)
            except OSError:
                pass

    def _sim_loop(self):
        step = 0
        grid_data = [0] * (80 * 80)
        ranges = [6.0] * 180
        while not self.stop_evt.is_set():
            dt = 0.05
            with self.lock:
                if self.goal_x is not None:
                    if self.behavior == 'overshoot_forever':
                        self.vx = 0.35
                        self.x += self.vx * dt
                        self.nav_status = 1
                    else:
                        err = self.goal_x - self.x
                        if abs(err) <= 0.015:
                            self.x = self.goal_x
                            self.vx = 0.0
                            self.goal_x = None
                            self.nav_status = 2
                        else:
                            self.vx = math.copysign(min(0.28, abs(err) / dt), err)
                            self.x += self.vx * dt
                            self.nav_status = 1
                else:
                    self.vx = 0.0
                x, vx, nav_status = self.x, self.vx, self.nav_status

            t = 200.0 + (time.monotonic() - self.start_mono)
            stamp = dict(secs=int(t), nsecs=int((t - int(t)) * 1e9))
            self._broadcast('/tracked_pose', dict(
                header=dict(stamp=stamp, frame_id='map'),
                pose=dict(position=dict(x=x, y=0.0, z=0.0), orientation=dict(x=0.0, y=0.0, z=0.0, w=1.0)),
            ))
            self._broadcast('/raw_odom', dict(
                header=dict(stamp=stamp, frame_id='odom'),
                twist=dict(twist=dict(linear=dict(x=vx, y=0.0, z=0.0), angular=dict(x=0.0, y=0.0, z=0.0))),
            ))
            self._broadcast('/navigation_status', dict(status=nav_status, x=x, y=0.0, z=0.0))
            if step % 4 == 0:
                self._broadcast('/location_status', dict(data=3))
                self._broadcast('/androidmsg_locationstatus', dict(data=10))
                self._broadcast('/current_floormap', dict(mapId=self.map_id))
                self._broadcast('/driver_info', dict(MotorEnabled=0))
                self._broadcast('/scan', dict(
                    header=dict(stamp=stamp, frame_id='scan'),
                    angle_min=-math.pi, angle_max=math.pi, angle_increment=2.0 * math.pi / len(ranges),
                    range_min=0.05, range_max=10.0, ranges=ranges,
                ))
            if step % 10 == 0:
                self._broadcast('/map', dict(
                    header=dict(stamp=stamp, frame_id='map'),
                    info=dict(resolution=0.05, width=80, height=80,
                              origin=dict(position=dict(x=-2.0, y=-2.0, z=0.0),
                                          orientation=dict(x=0.0, y=0.0, z=0.0, w=1.0))),
                    data=grid_data,
                ))
            step += 1
            time.sleep(dt)


class Stage2ToolsTests(unittest.TestCase):
    def test_shell_scripts_syntax_and_no_mavros_help(self):
        for rel in ('scripts/fusion.sh', 'scripts/tether_fixed_test.sh', 'scripts/nav_test_indoor_takeoff_land.sh'):
            res = subprocess.run(['bash', '-n', str(ROOT / rel)], capture_output=True, text=True)
            self.assertEqual(res.returncode, 0, res.stderr)
        fusion_text = (ROOT / 'scripts/fusion.sh').read_text(encoding='utf-8')
        self.assertIn('--no-mavros)', fusion_text)
        self.assertIn('send_to_mavros:="$SEND_TO_MAVROS"', fusion_text)

    def test_preflight_probe_fusion_no_mavros_skips_fcu_and_protocol(self):
        args = SimpleNamespace(
            ev_mode='odom',
            roscore_unit='mid360s-roscore',
            mavros_unit='mid360s-mavros',
            mavros_pid='',
            roscore_active=True,
            no_mavros=True,
            receipt=None,
            winch=False,
            winch_high_duty=None,
            nodes=['/livox_lidar_publisher2', '/laserMapping', '/gravity_bridge'],
        )
        with patch('rospkg.RosPack') as rp, \
                patch.object(preflight_probe, 'system_state', return_value=(object(), {'/rosout'}, set())), \
                patch.object(preflight_probe, 'param', return_value=False) as pget, \
                patch.object(preflight_probe, 'fcu_connected', side_effect=AssertionError('must not probe FCU')):
            rp.return_value.get_path.return_value = '/tmp'
            preflight_probe.fusion(args)
            # Only /use_sim_time should be queried, never /mavros/fcu_protocol.
            queried = [c.args[1] for c in pget.call_args_list]
            self.assertEqual(queried, ['/use_sim_time'])

    def test_prewind_only_helper_switches_session_and_triggers_fixed_prewind(self):
        args = SimpleNamespace(
            out='', prefix='tether_fixed', prewind_duty=220, prewind_duration=2.5,
            prewind_settle=0.5, skip_prewind=False, check_car_stopped=False,
            no_recorder_session=True, watch=False, timeout=5.0,
        )
        with patch.object(base.rospy, 'init_node'), \
                patch.object(base, 'trigger_winch_prewind',
                             return_value=dict(message='ok', writes_sent=5)) as pw:
            self.assertEqual(base.cmd_prewind_only(args), 0)
            pw.assert_called_once_with(
                duty=220, duration_sec=2.5, settle_sec=0.5, check_car_stopped=False, timeout_s=15.0
            )

    def test_handfly_prewind_respects_trip_lock_before_side_effects(self):
        with tempfile.TemporaryDirectory() as tmp, open('/tmp/mid360s-nav-test-%d.lock' % os.getuid(), 'a') as lease, \
                patch.object(base, 'cmd_prewind_only', return_value=0) as helper:
            fcntl.flock(lease, fcntl.LOCK_EX | fcntl.LOCK_NB)
            out = Path(tmp) / 'competing'
            self.assertNotEqual(base.main(['prewind', '--out', str(out)]), 0)
            self.assertNotEqual(base.main(['prewind', '--out', str(out), '--skip-prewind']), 0)
            self.assertNotEqual(base.main(['prewind', '--no-recorder-session']), 0)
            helper.assert_not_called()
            self.assertFalse(out.exists())
            self.assertEqual(base.main(['prewind', '--skip-prewind', '--no-recorder-session', '--watch']), 0)
            helper.assert_called_once()

    def test_attach_show_config_cannot_dispatch(self):
        with tempfile.TemporaryDirectory() as tmp:
            out = Path(tmp) / 'never-created'
            res = subprocess.run([str(SCRIPTS / 'nav_test_indoor_takeoff_land.sh'), '--attach-base',
                                  '--show-dll-config', '--out', str(out)], capture_output=True, text=True, timeout=3)
            self.assertEqual(res.returncode, 2)
            self.assertIn('--show-dll-config', res.stderr)
            self.assertFalse(out.exists())

    def test_stage2_runner_preserves_existing_output(self):
        with tempfile.TemporaryDirectory() as tmp:
            marker = Path(tmp) / 'old.bag'
            marker.write_bytes(b'keep')
            res = subprocess.run(['bash', str(NT / 'tests/run_stage2_isolated.sh'), tmp],
                                 capture_output=True, text=True, timeout=5)
            self.assertNotEqual(res.returncode, 0)
            self.assertIn('已有内容不会清理', res.stderr)
            self.assertEqual(marker.read_bytes(), b'keep')

    def test_m65_bad_observer_never_dispatches(self):
        srv = BehaviorMockM65Server()
        self.addCleanup(srv.close)
        with patch.object(probe, 'observation', side_effect=probe.MotionError('observer unavailable')):
            with self.assertRaisesRegex(probe.MotionError, 'observer unavailable'):
                probe.run_probe(srv.url, srv.map_id, .4, confirm_real_car=True)
        self.assertEqual((srv.goal_count, srv.stop_count), (0, 0))

    def test_m65_odom_loss_after_disconnect_cannot_report_rest(self):
        srv = BehaviorMockM65Server()
        self.addCleanup(srv.close)
        broadcast = srv._broadcast

        def lose_odom(topic, msg):
            if topic == '/raw_odom' and srv.goal_sender_cid and srv.goal_sender_cid not in srv.clients:
                return
            return broadcast(topic, msg)

        with patch.object(srv, '_broadcast', side_effect=lose_odom), \
                patch.object(probe.M65Link, 'stop_and_verify', return_value=(False, '无新反馈')) as stop:
            rep = probe.run_probe(srv.url, srv.map_id, .6, confirm_real_car=True, rest_s=.3)
        stop.assert_called_once()
        self.assertEqual(rep['verdict'], 'STOP_UNCONFIRMED')
        self.assertFalse(rep['emergency_stopped'])
        self.assertIn('/raw_odom', rep['emergency_reason'])

    def test_m65_no_start_without_stop_confirmation_is_not_a_verdict_of_rest(self):
        srv = BehaviorMockM65Server()
        self.addCleanup(srv.close)
        with patch.object(probe.M65Link, '_send', autospec=True, side_effect=self._drop_probe_goal(probe.M65Link._send)), \
                patch.object(probe.M65Link, 'stop_and_verify', return_value=(False, 'no stop ack')) as stop:
            rep = probe.run_probe(srv.url, srv.map_id, .4, confirm_real_car=True, motion_start_timeout_s=.1)
        stop.assert_called_once()
        self.assertEqual(rep['verdict'], 'STOP_UNCONFIRMED')
        self.assertFalse(rep['emergency_stop_confirmed'])

    @staticmethod
    def _drop_probe_goal(send):
        def filtered(link, frame):
            if frame.get('op') != 'publish' or frame.get('topic') != probe.GOAL:
                return send(link, frame)
        return filtered

    def test_m65_sigterm_to_probe_pid_stops_mock_car_before_exit(self):
        srv = BehaviorMockM65Server()
        self.addCleanup(srv.close)
        with tempfile.TemporaryDirectory() as tmp:
            out = Path(tmp) / 'report.json'
            cmd = [sys.executable, '-uB', str(NT / 'probe_m65_disconnect_boundary.py'), '--car', srv.url,
                   '--map-id', srv.map_id, '--confirm-real-car', '--distance', '.6', '--out', str(out)]
            with subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT) as proc:
                try:
                    deadline = time.monotonic() + 8.
                    while not srv.goal_count and proc.poll() is None and time.monotonic() < deadline:
                        time.sleep(.01)
                    self.assertEqual(srv.goal_count, 1)
                    proc.terminate()
                    output, _ = proc.communicate(timeout=12)
                finally:
                    if proc.poll() is None:
                        proc.kill()
            self.assertGreater(proc.returncode, 0, output)
            rep = json.loads(out.read_text())
            self.assertEqual(rep['verdict'], 'EMERGENCY_STOPPED')
            self.assertIn('SIGTERM', rep['emergency_reason'])
            self.assertTrue(rep['emergency_stop_confirmed'])
            self.assertGreaterEqual(srv.stop_count, 1)
            self.assertEqual(srv.vx, 0.)

    def test_m65_probe_distance_bounds(self):
        self.assertEqual(probe.validate_probe_distance(0.40), 0.40)
        with self.assertRaises(ValueError):
            probe.validate_probe_distance(0.10)
        with self.assertRaises(ValueError):
            probe.validate_probe_distance(1.00)

    def test_m65_probe_dry_run_sends_zero_goals(self):
        srv = BehaviorMockM65Server(behavior='continue_to_goal')
        try:
            rep = probe.run_probe(srv.url, srv.map_id, 0.40, confirm_real_car=False, rest_s=0.4)
            self.assertEqual(rep['verdict'], 'DRY_RUN_PASSED')
            self.assertEqual(srv.goal_count, 0)
        finally:
            srv.close()

    def test_m65_probe_detects_continued_to_goal(self):
        srv = BehaviorMockM65Server(behavior='continue_to_goal')
        try:
            rep = probe.run_probe(srv.url, srv.map_id, 0.40, confirm_real_car=True,
                                  observe_timeout_s=8.0, rest_s=0.5)
            self.assertEqual(rep['verdict'], 'CONTINUED_TO_GOAL')
            self.assertFalse(rep['emergency_stopped'])
            self.assertEqual(srv.stop_count, 0)
            self.assertLessEqual(rep['final_goal_error_m'], 0.05)
        finally:
            srv.close()

    def test_m65_probe_detects_auto_stop_on_disconnect(self):
        srv = BehaviorMockM65Server(behavior='auto_stop_on_disconnect')
        try:
            rep = probe.run_probe(srv.url, srv.map_id, 0.45, confirm_real_car=True,
                                  observe_timeout_s=8.0, rest_s=0.5)
            self.assertEqual(rep['verdict'], 'AUTO_STOPPED_ON_DISCONNECT')
            self.assertFalse(rep['emergency_stopped'])
            self.assertEqual(srv.stop_count, 0)
            self.assertGreater(rep['final_goal_error_m'], 0.15)
        finally:
            srv.close()

    def test_m65_probe_triggers_emergency_stop_on_overshoot(self):
        srv = BehaviorMockM65Server(behavior='overshoot_forever')
        try:
            rep = probe.run_probe(srv.url, srv.map_id, 0.35, confirm_real_car=True,
                                  observe_timeout_s=8.0, rest_s=0.5, max_overshoot_m=0.10)
            self.assertEqual(rep['verdict'], 'EMERGENCY_STOPPED')
            self.assertTrue(rep['emergency_stopped'])
            self.assertGreaterEqual(srv.stop_count, 1)
        finally:
            srv.close()


if __name__ == '__main__':
    unittest.main()
