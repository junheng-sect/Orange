#!/usr/bin/env python3
"""Stage-1 isolated loopback end-to-end acceptance suite:
  1. Same-base two consecutive runs with different parameters + non-truncating CH6/M65 bag pairing.
  2. Scenario A: SIGKILL mission process mid-follow -> gateway holds 50 Hz setpoint stream,
     car_motion heartbeat-timeout stops & confirms STOPPED, base units zero exit, ground configure_run recovers.
  3. Scenario B: SIGKILL & restart ego_planner mid-hover -> /mavros/setpoint_raw/local max gap < 0.10 s,
     /drone_nav/odom & input_status uninterrupted, winch/gateway/car_motion/recorder zero exit.
  4. Scenario C: M65 rosbridge disconnect during abort stop -> STOP_UNCONFIRMED (allow_landing=False)
     blocks landing; reconnect sends /navi_stop only with zero goal replay and confirms STOPPED.
"""
import base64
import hashlib
import json
import math
import os
from pathlib import Path
import signal
import socket
import struct
import subprocess
import sys
import threading
import time
import yaml

import numpy as np
import rosbag
import rospy
import tf2_ros
from geometry_msgs.msg import PoseStamped, TransformStamped, TwistStamped, Vector3Stamped
from mavros_msgs.msg import EstimatorStatus, ExtendedState, ParamValue, PositionTarget, RCIn, State
from mavros_msgs.srv import CommandBool, CommandBoolResponse, ParamGet, ParamGetResponse, SetMode, SetModeResponse
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import Bool, String

ROOT = Path(__file__).resolve().parents[3]
SCRIPTS = ROOT / 'scripts'
NT_DIR = SCRIPTS / 'nav_test'
sys.path.insert(0, str(SCRIPTS))
sys.path.insert(0, str(NT_DIR))
sys.path.insert(0, str(ROOT / 'src/drivers/tether_winch_control/test'))

import stack_ctl  # noqa: E402
from car_bag_recorder import CarBagWatcher  # noqa: E402
from test_transport import Server as WinchTcpServer  # noqa: E402
from tether_base_client import (  # noqa: E402
    configure_gateway_run,
    switch_recorder_session,
    trigger_winch_prewind,
    verify_reloc_ready,
)
from vertical_profile import MAP  # noqa: E402
from drone_relocalization.cache import cache_key
from drone_relocalization.settings import load as load_reloc_config


# ------------------------------------------------------------------ Minimal RFC6455 Mock M65 Rosbridge Server ---

WS_GUID = '258EAFA5-E914-47DA-95CA-C5AB0DC85B11'


def _ws_send_text(sock, text):
    payload = text.encode('utf-8')
    n = len(payload)
    if n < 126:
        header = bytes([0x81, n])
    elif n < 65536:
        header = struct.pack('!BBH', 0x81, 126, n)
    else:
        header = struct.pack('!BBQ', 0x81, 127, n)
    sock.sendall(header + payload)


def _recv_exact(sock, n):
    buf = bytearray()
    while len(buf) < n:
        chunk = sock.recv(n - len(buf))
        if not chunk:
            raise ConnectionError('eof')
        buf.extend(chunk)
    return bytes(buf)


def _ws_recv_text(sock):
    while True:
        b1, b2 = _recv_exact(sock, 2)
        opcode = b1 & 0x0F
        masked = (b2 & 0x80) != 0
        length = b2 & 0x7F
        if length == 126:
            length = struct.unpack('!H', _recv_exact(sock, 2))[0]
        elif length == 127:
            length = struct.unpack('!Q', _recv_exact(sock, 8))[0]
        mask = _recv_exact(sock, 4) if masked else b''
        data = bytearray(_recv_exact(sock, length))
        if masked:
            for i in range(length):
                data[i] ^= mask[i & 3]
        if opcode == 0x8:  # close
            raise ConnectionError('ws close')
        if opcode == 0x9:  # ping
            sock.sendall(bytes([0x8A, 0]))
            continue
        if opcode in (0x1, 0x2):
            return data.decode('utf-8')


class RealWsMockM65:
    """Real TCP RFC6455 WebSocket rosbridge mock for M65 so car_motion_node exercises real sockets."""

    def __init__(self, map_id='1792549441088'):
        self.map_id = str(map_id)
        self.lock = threading.Lock()
        self.clients = []  # list of (sock, send_lock)
        self.accept_enabled = True
        self.goal_count = 0
        self.stop_count = 0
        self.advertised_per_conn = []
        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.v = 0.0
        self.moving_goal = None
        self.speed_mps = 0.35
        self.start_mono = time.monotonic()
        self.stamp = 200.0
        self.stop_event = threading.Event()

        self.srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.srv.bind(('127.0.0.1', 0))
        self.port = self.srv.getsockname()[1]
        self.srv.listen(8)
        self.srv.settimeout(0.1)

        self._accept_thread = threading.Thread(target=self._accept_loop, daemon=True)
        self._tick_thread = threading.Thread(target=self._tick_loop, daemon=True)
        self._accept_thread.start()
        self._tick_thread.start()

    @property
    def endpoint(self):
        return '127.0.0.1:%d' % self.port

    def cut_link(self, reject_new=True):
        with self.lock:
            self.accept_enabled = not reject_new
            clients = list(self.clients)
            self.clients.clear()
        for sock, _ in clients:
            try:
                sock.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass
            try:
                sock.close()
            except OSError:
                pass

    def restore_link(self):
        with self.lock:
            self.accept_enabled = True

    def _accept_loop(self):
        while not self.stop_event.is_set():
            try:
                conn, _ = self.srv.accept()
            except socket.timeout:
                continue
            except OSError:
                break
            with self.lock:
                allow = self.accept_enabled
            if not allow:
                conn.close()
                continue
            threading.Thread(target=self._handle_client, args=(conn,), daemon=True).start()

    def _safe_send(self, sock, send_lock, frame_dict):
        raw = json.dumps(frame_dict)
        with send_lock:
            _ws_send_text(sock, raw)

    def _handle_client(self, sock):
        sock.settimeout(2.0)
        try:
            req = b''
            while b'\r\n\r\n' not in req:
                chunk = sock.recv(4096)
                if not chunk:
                    sock.close()
                    return
                req += chunk
            key = ''
            for line in req.decode('latin-1').split('\r\n'):
                if line.lower().startswith('sec-websocket-key:'):
                    key = line.split(':', 1)[1].strip()
                    break
            accept = base64.b64encode(hashlib.sha1((key + WS_GUID).encode('ascii')).digest()).decode('ascii')
            resp = (
                'HTTP/1.1 101 Switching Protocols\r\n'
                'Upgrade: websocket\r\n'
                'Connection: Upgrade\r\n'
                'Sec-WebSocket-Accept: %s\r\n\r\n' % accept
            )
            sock.sendall(resp.encode('ascii'))
            sock.settimeout(None)
            send_lock = threading.Lock()
            with self.lock:
                if not self.accept_enabled:
                    sock.close()
                    return
                self.clients.append((sock, send_lock))
                conn_adv = []
                self.advertised_per_conn.append(conn_adv)
            self._push_static(sock, send_lock)

            while not self.stop_event.is_set():
                text = _ws_recv_text(sock)
                frame = json.loads(text)
                op = frame.get('op')
                if op == 'advertise':
                    with self.lock:
                        conn_adv.append(frame.get('topic'))
                elif op == 'call_service' and frame.get('service') == '/get_plan_movebase':
                    s = frame['args']['start']['pose']['position']
                    g = frame['args']['goal']['pose']['position']
                    pts = []
                    for u in np.linspace(0.0, 1.0, 6):
                        pts.append(dict(
                            header=dict(frame_id='map'),
                            pose=dict(
                                position=dict(x=s['x'] + u * (g['x'] - s['x']), y=s['y'] + u * (g['y'] - s['y']), z=0.0),
                                orientation=dict(x=0.0, y=0.0, z=0.0, w=1.0),
                            ),
                        ))
                    self._safe_send(sock, send_lock, dict(
                        op='service_response', id=frame['id'], result=True, values=dict(path=pts),
                    ))
                elif op == 'publish' and frame.get('topic') == '/move_base_simple/goal':
                    with self.lock:
                        self.goal_count += 1
                        pos = frame['msg']['pose']['position']
                        self.moving_goal = (float(pos['x']), float(pos['y']))
                        self.v = self.speed_mps
                    self._safe_send(sock, send_lock, dict(op='publish', topic='/move_base_simple/goal', msg=frame['msg']))
                    self._safe_send(sock, send_lock, dict(
                        op='publish', topic='/navigation_status', msg=dict(status=1, x=self.x, y=self.y, z=0.0),
                    ))
                elif op == 'publish' and frame.get('topic') == '/navi_stop':
                    with self.lock:
                        self.stop_count += 1
                        self.moving_goal = None
                        self.v = 0.0
                    self._safe_send(sock, send_lock, dict(
                        op='publish', topic='/navigation_status', msg=dict(status=0, x=self.x, y=self.y, z=0.0),
                    ))
        except Exception:
            pass
        finally:
            with self.lock:
                self.clients = [(s, lk) for (s, lk) in self.clients if s is not sock]
            try:
                sock.close()
            except OSError:
                pass

    def _push_static(self, sock, send_lock):
        self._safe_send(sock, send_lock, dict(op='publish', topic='/current_floormap',
                                              msg=dict(floorId=1, mapId=self.map_id)))
        self._safe_send(sock, send_lock, dict(op='publish', topic='/location_status', msg=dict(data=3)))
        self._safe_send(sock, send_lock, dict(op='publish', topic='/androidmsg_locationstatus', msg=dict(data=10)))
        w, h, res = 120, 120, 0.1
        grid = dict(
            header=dict(frame_id='map'),
            info=dict(
                resolution=res, width=w, height=h,
                origin=dict(position=dict(x=-4.0, y=-4.0, z=0.0), orientation=dict(x=0.0, y=0.0, z=0.0, w=1.0)),
            ),
            data=[0] * (w * h),
        )
        self._safe_send(sock, send_lock, dict(op='publish', topic='/map', msg=grid))

    def _tick_loop(self):
        dt = 0.05
        while not self.stop_event.wait(dt):
            arrived_msg = None
            with self.lock:
                self.stamp = 200.0 + (time.monotonic() - self.start_mono)
                if self.moving_goal is not None:
                    dx = self.moving_goal[0] - self.x
                    dy = self.moving_goal[1] - self.y
                    dist = math.hypot(dx, dy)
                    if dist <= 0.015:
                        self.x, self.y = self.moving_goal
                        self.moving_goal = None
                        self.v = 0.0
                        arrived_msg = dict(status=2, x=self.x, y=self.y, z=0.0)
                    else:
                        step = min(dist, self.speed_mps * dt)
                        self.x += step * dx / dist
                        self.y += step * dy / dist
                        self.v = self.speed_mps
                secs = int(self.stamp)
                nsecs = int((self.stamp - secs) * 1e9)
                pose = dict(
                    header=dict(stamp=dict(secs=secs, nsecs=nsecs), frame_id='map'),
                    pose=dict(
                        position=dict(x=self.x, y=self.y, z=0.0),
                        orientation=dict(x=0.0, y=0.0, z=math.sin(self.yaw / 2), w=math.cos(self.yaw / 2)),
                    ),
                )
                odom = dict(
                    header=dict(stamp=dict(secs=secs, nsecs=nsecs), frame_id='odom'),
                    twist=dict(twist=dict(linear=dict(x=self.v, y=0.0, z=0.0), angular=dict(z=0.0))),
                )
                scan = dict(
                    header=dict(stamp=dict(secs=secs, nsecs=nsecs), frame_id='scan'),
                    angle_min=-math.pi, angle_increment=2 * math.pi / 120,
                    range_min=0.05, range_max=10.0, ranges=[5.0] * 120,
                )
                driver = dict(MotorEnabled=0)
                clients = list(self.clients)
            for sock, lk in clients:
                try:
                    if arrived_msg is not None:
                        self._safe_send(sock, lk, dict(op='publish', topic='/navigation_status', msg=arrived_msg))
                    self._safe_send(sock, lk, dict(op='publish', topic='/tracked_pose', msg=pose))
                    self._safe_send(sock, lk, dict(op='publish', topic='/raw_odom', msg=odom))
                    self._safe_send(sock, lk, dict(op='publish', topic='/scan', msg=scan))
                    self._safe_send(sock, lk, dict(op='publish', topic='/driver_info', msg=driver))
                except Exception:
                    pass

    def close(self):
        self.stop_event.set()
        self.cut_link(reject_new=True)
        try:
            self.srv.close()
        except OSError:
            pass


# ------------------------------------------------------------------ Mock Car Bag Recorder Factory (Pairing) ---

class _MockCarBagBackend:
    def __init__(self, bag_name):
        self.bag_name = bag_name

    def start(self, state_path, out_dir=None):
        Path(state_path).write_text(json.dumps(dict(bag_name=self.bag_name)), encoding='utf-8')
        return dict(car_host='127.0.0.1', pid=4242, start_clock_offset_s=0.0)

    def stop(self, state_path, out_dir=None, meta_name=None):
        out_dir = Path(out_dir)
        out_dir.mkdir(parents=True, exist_ok=True)
        bag_file = out_dir / self.bag_name
        with rosbag.Bag(str(bag_file), mode='w') as bag:
            bag.write('/car_bag_marker', String(data=self.bag_name), t=rospy.Time.from_sec(1.0))
        meta = dict(
            local_bag=str(bag_file),
            size_bytes=bag_file.stat().st_size,
            pulled=True,
            sha256=hashlib.sha256(bag_file.read_bytes()).hexdigest(),
            duration_s=1.0,
            remote_cleaned=True,
        )
        (out_dir / (meta_name or (self.bag_name + '_meta.json'))).write_text(
            json.dumps(meta, ensure_ascii=False), encoding='utf-8'
        )
        Path(state_path).unlink(missing_ok=True)
        return meta


# ------------------------------------------------------------------ Mock PX4 + FAST-LIO + Reloc + CarBridge ---

def _make_boundary_points():
    # Six-sided bounding box around the full multi-run flight corridor.
    axes = np.arange(-4.5, 4.501, 0.18)
    height = np.arange(-0.5, 3.001, 0.18)
    pts = []
    for x in axes:
        for y in axes:
            pts.append((x, y, -0.5))
            pts.append((x, y, 3.0))
    for u in axes:
        for z in height:
            pts.append((-4.5, u, z))
            pts.append((4.5, u, z))
            pts.append((u, -4.5, z))
            pts.append((u, 4.5, z))
    return np.asarray(pts, dtype=np.float32)


def _pack_cloud(points, stamp):
    arr = np.asarray(points, dtype=np.float32)
    msg = PointCloud2()
    msg.header.stamp = stamp
    msg.header.frame_id = 'camera_init'
    msg.height = 1
    msg.width = len(arr)
    msg.fields = [
        PointField('x', 0, PointField.FLOAT32, 1),
        PointField('y', 4, PointField.FLOAT32, 1),
        PointField('z', 8, PointField.FLOAT32, 1),
    ]
    msg.is_bigendian = False
    msg.point_step = 12
    msg.row_step = 12 * len(arr)
    msg.data = arr.tobytes()
    msg.is_dense = True
    return msg


class SimWorld:
    """Closed-loop mock PX4 + FAST-LIO + Reloc + CarBridge + Setpoint interval monitor."""

    def __init__(self, m65, map_dir, map_key='stage1-test-key'):
        self.m65 = m65
        self.map_dir = str(map_dir)
        self.map_name = os.path.basename(os.path.normpath(self.map_dir))
        self.map_key = map_key
        self.lock = threading.Lock()
        self.stop_event = threading.Event()

        self.pos = np.array([0.0, 0.0, 0.0], dtype=float)
        self.vel = np.array([0.0, 0.0, 0.0], dtype=float)
        self.yaw = 0.0
        self.ground_z = 0.0
        self.connected = True
        self.armed = False
        self.mode = 'POSCTL'
        self.landed = ExtendedState.LANDED_STATE_ON_GROUND
        self.ch6_high = False
        self.last_sp_wall = None
        self.sp_intervals = []
        self.sp_monitoring = False
        self.sp_count = 0
        self.permits = []
        self.land_requests = 0
        self.gateway_status = {}
        self.car_motion_status = {}
        self.winch_status = None
        self.nav_odom_count = 0
        self.nav_input_status = {}

        self.cloud_points = _make_boundary_points()
        self.cloud_rng = np.random.RandomState(42)
        self.static_br = tf2_ros.StaticTransformBroadcaster()
        self.tf_br = tf2_ros.TransformBroadcaster()

        self.pub_lio = rospy.Publisher('/fastlio/odom_world', Odometry, queue_size=5)
        self.pub_vel = rospy.Publisher('/fastlio/velocity', Vector3Stamped, queue_size=5)
        self.pub_cloud = rospy.Publisher('/cloud_registered', PointCloud2, queue_size=1)
        self.pub_state = rospy.Publisher('/mavros/state', State, queue_size=5)
        self.pub_ext = rospy.Publisher('/mavros/extended_state', ExtendedState, queue_size=5)
        self.pub_est = rospy.Publisher('/mavros/estimator_status', EstimatorStatus, queue_size=5)
        self.pub_px_odom = rospy.Publisher('/mavros/local_position/odom', Odometry, queue_size=5)
        self.pub_px_vel = rospy.Publisher('/mavros/local_position/velocity_local', TwistStamped, queue_size=5)
        self.pub_rc = rospy.Publisher('/mavros/rc/in', RCIn, queue_size=5)
        self.pub_reloc_status = rospy.Publisher('/drone_reloc/status', String, queue_size=2, latch=True)
        self.pub_reloc_result = rospy.Publisher('/drone_reloc/result', String, queue_size=2, latch=True)
        self.pub_reloc_pose = rospy.Publisher('/drone_reloc/pose', PoseStamped, queue_size=5)
        self.pub_car_status = rospy.Publisher('/car/status', String, queue_size=2, latch=True)
        self.pub_car_pose = rospy.Publisher('/car/pose', PoseStamped, queue_size=5)

        self.srv_mode = rospy.Service('/mavros/set_mode', SetMode, self._on_set_mode)
        self.srv_arm = rospy.Service('/mavros/cmd/arming', CommandBool, self._on_arming)
        self.srv_param = rospy.Service('/mavros/param/get', ParamGet, self._on_param_get)

        self.sub_sp = rospy.Subscriber('/mavros/setpoint_raw/local', PositionTarget, self._on_setpoint, queue_size=20)
        self.sub_gw = rospy.Subscriber('/drone_nav/gateway_status', String, self._on_gw, queue_size=5)
        self.sub_cm = rospy.Subscriber('/car_motion/status', String, self._on_cm, queue_size=5)
        self.sub_permit = rospy.Subscriber('/drone_nav/vertical_test_permit', Bool, self._on_permit, queue_size=20)
        self.sub_nav_odom = rospy.Subscriber('/drone_nav/odom', Odometry, self._on_nav_odom, queue_size=5)
        self.sub_nav_in = rospy.Subscriber('/drone_nav/input_status', String, self._on_nav_in, queue_size=5)

        from tether_winch_control.msg import WinchStatus
        self.sub_winch = rospy.Subscriber('/tether_winch_control/status', WinchStatus, self._on_winch, queue_size=5)

        self._publish_static_tfs()
        self.pub_reloc_result.publish(String(data=json.dumps(dict(
            schema_version=2, ok=True, confirmed=True, map=self.map_dir, map_key=self.map_key, stamp=time.time(),
            transform=dict(q_xyzw=[0.0, 0.0, 0.0, 1.0], translation=[0.0, 0.0, 0.0]),
        ))))
        self.last_lio_stamp = None
        self.thread = threading.Thread(target=self._loop, daemon=True)
        self.cloud_thread = threading.Thread(target=self._cloud_loop, daemon=True)
        self.thread.start()
        self.cloud_thread.start()

    def _publish_static_tfs(self):
        now = rospy.Time.now()
        tfs = []
        for parent, child in (
            ('map', 'car_map'),
            ('map', 'drone_map'),
            ('drone_odom', 'camera_init'),
            ('camera_init', 'body'),
        ):
            t = TransformStamped()
            t.header.stamp = now
            t.header.frame_id = parent
            t.child_frame_id = child
            t.transform.rotation.w = 1.0
            tfs.append(t)
        self.static_br.sendTransform(tfs)

    def start_sp_monitor(self):
        with self.lock:
            self.sp_intervals = []
            self.last_sp_wall = None
            self.sp_monitoring = True

    def stop_sp_monitor(self):
        with self.lock:
            self.sp_monitoring = False
            intervals = list(self.sp_intervals)
        return max(intervals) if intervals else math.inf, len(intervals)

    def _on_set_mode(self, req):
        with self.lock:
            self.mode = req.custom_mode
        return SetModeResponse(mode_sent=True)

    def _on_arming(self, req):
        with self.lock:
            if not req.value and self.landed == ExtendedState.LANDED_STATE_ON_GROUND:
                self.armed = False
                return CommandBoolResponse(success=True, result=0)
            return CommandBoolResponse(success=False, result=1)

    def _on_param_get(self, req):
        return ParamGetResponse(success=(req.param_id == 'MPC_TKO_RAMP_T'), value=ParamValue(real=1.0))

    def _on_gw(self, msg):
        try:
            data = json.loads(msg.data)
        except ValueError:
            return
        with self.lock:
            if data.get('land') in ('DESCENDING', 'PRESSING', 'TOUCHED') and self.gateway_status.get('land') != data.get('land'):
                if data.get('land') == 'DESCENDING':
                    self.land_requests += 1
            self.gateway_status = data

    def _on_cm(self, msg):
        try:
            data = json.loads(msg.data)
        except ValueError:
            return
        with self.lock:
            self.car_motion_status = data

    def _on_permit(self, msg):
        with self.lock:
            self.permits.append(bool(msg.data))

    def _on_nav_odom(self, _msg):
        with self.lock:
            self.nav_odom_count += 1

    def _on_nav_in(self, msg):
        try:
            data = json.loads(msg.data)
        except ValueError:
            return
        with self.lock:
            self.nav_input_status = data

    def _on_winch(self, msg):
        with self.lock:
            self.winch_status = msg

    def _on_setpoint(self, msg):
        now = time.monotonic()
        with self.lock:
            self.sp_count += 1
            if self.sp_monitoring:
                if self.last_sp_wall is not None:
                    self.sp_intervals.append(now - self.last_sp_wall)
                self.last_sp_wall = now
            if not (self.armed and self.mode == 'OFFBOARD'):
                return
            dt = 0.02
            target = np.array([msg.position.x, msg.position.y, msg.position.z], dtype=float)
            ignore_pz = bool(msg.type_mask & PositionTarget.IGNORE_PZ)
            if ignore_pz:
                self.vel[2] = float(msg.velocity.z)
                self.pos[2] = max(self.ground_z, self.pos[2] + self.vel[2] * dt)
            else:
                dz = target[2] - self.pos[2]
                vz = max(-0.8, min(0.8, 3.0 * dz + float(msg.velocity.z) * 0.5))
                if target[2] <= self.ground_z - 0.05 and self.pos[2] <= self.ground_z + 0.01:
                    self.pos[2] = self.ground_z
                    self.vel[2] = 0.0
                else:
                    self.vel[2] = vz
                    self.pos[2] = max(self.ground_z, self.pos[2] + vz * dt)
            # Horizontal tracking
            for axis in (0, 1):
                err = target[axis] - self.pos[axis]
                v_cmd = max(-0.8, min(0.8, 3.5 * err + float(msg.velocity.x if axis == 0 else msg.velocity.y) * 0.5))
                self.vel[axis] = v_cmd
                self.pos[axis] += v_cmd * dt
            self.yaw = float(msg.yaw)
            if self.pos[2] > self.ground_z + 0.06:
                self.landed = ExtendedState.LANDED_STATE_IN_AIR
            elif self.pos[2] <= self.ground_z + 0.015 and self.vel[2] <= 0.01:
                self.pos[2] = self.ground_z
                self.vel[:] = 0.0
                self.landed = ExtendedState.LANDED_STATE_ON_GROUND

    def smooth_move_to(self, target_xyz, speed=0.8):
        """Smoothly move simulated vehicle without triggering nav_inputs jump detector."""
        target = np.asarray(target_xyz, dtype=float)
        while True:
            with self.lock:
                diff = target - self.pos
                dist = float(np.linalg.norm(diff))
                if dist <= 0.01:
                    self.pos[:] = target
                    self.vel[:] = 0.0
                    break
                step = min(dist, speed * 0.02)
                self.vel[:] = (diff / dist) * (step / 0.02)
                self.pos[:] += (diff / dist) * step
            time.sleep(0.02)

    def force_pilot_land_and_disarm(self):
        with self.lock:
            self.mode = 'POSCTL'
            xy = self.pos[:2].copy()
        self.smooth_move_to([xy[0], xy[1], self.ground_z], speed=0.8)
        with self.lock:
            self.vel[:] = 0.0
            self.landed = ExtendedState.LANDED_STATE_ON_GROUND
            self.armed = False

    def _loop(self):
        tick = 0
        while not self.stop_event.wait(0.02):
            if rospy.is_shutdown():
                return
            tick += 1
            stamp = rospy.Time.now()
            with self.lock:
                pos = self.pos.copy()
                vel = self.vel.copy()
                yaw = self.yaw
                connected, armed, mode, landed = self.connected, self.armed, self.mode, self.landed
                ch6 = 2000 if self.ch6_high else 1000
            with self.m65.lock:
                cx, cy, cyaw = self.m65.x, self.m65.y, self.m65.yaw

            qz, qw = math.sin(yaw / 2.0), math.cos(yaw / 2.0)

            # LIO odom + velocity (50 Hz)
            lio = Odometry()
            lio.header.stamp = stamp
            lio.header.frame_id = 'drone_odom'
            lio.child_frame_id = 'drone_base'
            lio.pose.pose.position.x, lio.pose.pose.position.y, lio.pose.pose.position.z = pos
            lio.pose.pose.orientation.z, lio.pose.pose.orientation.w = qz, qw
            self.pub_lio.publish(lio)
            with self.lock:
                self.last_lio_stamp = stamp

            vmsg = Vector3Stamped()
            vmsg.header.stamp = stamp
            vmsg.header.frame_id = 'camera_init'
            vmsg.vector.x, vmsg.vector.y, vmsg.vector.z = vel
            self.pub_vel.publish(vmsg)

            # PX4 local odom + vel (50 Hz)
            px = Odometry()
            px.header.stamp = stamp
            px.header.frame_id = 'px4_map'
            px.child_frame_id = 'drone_base'
            px.pose.pose.position.x, px.pose.pose.position.y, px.pose.pose.position.z = pos
            px.pose.pose.orientation.z, px.pose.pose.orientation.w = qz, qw
            # Body-frame linear velocity for PX4
            c, s = math.cos(yaw), math.sin(yaw)
            px.twist.twist.linear.x = c * vel[0] + s * vel[1]
            px.twist.twist.linear.y = -s * vel[0] + c * vel[1]
            px.twist.twist.linear.z = vel[2]
            self.pub_px_odom.publish(px)

            tw = TwistStamped()
            tw.header.stamp = stamp
            tw.header.frame_id = 'px4_map'
            tw.twist.linear.x, tw.twist.linear.y, tw.twist.linear.z = vel
            self.pub_px_vel.publish(tw)

            # Dynamic TF drone_map -> drone_odom (identity)
            tf_m = TransformStamped()
            tf_m.header.stamp = stamp
            tf_m.header.frame_id = 'drone_map'
            tf_m.child_frame_id = 'drone_odom'
            tf_m.transform.rotation.w = 1.0
            self.tf_br.sendTransform(tf_m)

            # 25 Hz reloc/car poses so winch_car (window=0.4s, min_samples=4) never starves under container load
            if tick % 2 == 0:
                rp = PoseStamped()
                rp.header.stamp = stamp
                rp.header.frame_id = 'drone_map'
                rp.pose.position.x, rp.pose.position.y, rp.pose.position.z = pos
                rp.pose.orientation.z, rp.pose.orientation.w = qz, qw
                self.pub_reloc_pose.publish(rp)

                cp = PoseStamped()
                cp.header.stamp = stamp
                cp.header.frame_id = 'map'
                cp.pose.position.x, cp.pose.position.y, cp.pose.position.z = cx, cy, 0.20
                cp.pose.orientation.z, cp.pose.orientation.w = math.sin(cyaw / 2.0), math.cos(cyaw / 2.0)
                self.pub_car_pose.publish(cp)

            # 10 Hz streams
            if tick % 5 == 0:
                st = State()
                st.header.stamp = stamp
                st.connected = connected
                st.armed = armed
                st.mode = mode
                self.pub_state.publish(st)

                ext = ExtendedState()
                ext.header.stamp = stamp
                ext.landed_state = landed
                self.pub_ext.publish(ext)

                est = EstimatorStatus()
                est.header.stamp = stamp
                est.attitude_status_flag = True
                est.velocity_horiz_status_flag = True
                est.velocity_vert_status_flag = True
                est.pos_horiz_rel_status_flag = True
                est.pos_horiz_abs_status_flag = True
                est.pos_vert_abs_status_flag = True
                est.pos_vert_agl_status_flag = True
                est.const_pos_mode_status_flag = False
                self.pub_est.publish(est)

                rc = RCIn()
                rc.header.stamp = stamp
                rc.channels = [1500, 1500, 1500, 1500, 1500, ch6, 1500, 1500]
                self.pub_rc.publish(rc)

            if tick % 25 == 0:
                self.pub_reloc_status.publish(String(data=json.dumps(dict(
                    schema_version=2, stamp=stamp.to_sec(), state='LOCALIZED', valid=True,
                    why='', attempts=1, confirmations=2, tracking=True,
                    map=self.map_name, map_path=self.map_dir, map_key=self.map_key,
                ))))
                self.pub_car_status.publish(String(data=json.dumps(dict(
                    schema_version=1, online=True, age_s=0.05, map_id=self.m65.map_id,
                    map_name='mock', map_ok=True, score=0.95, valid=True, why='',
                    stamp=stamp.to_sec(), drone_map=self.map_name, drone_map_ok=True, car_base_height=0.20,
                ))))

    def _cloud_loop(self):
        last_sent = None
        while not self.stop_event.wait(0.10):
            if rospy.is_shutdown():
                return
            with self.lock:
                stamp = self.last_lio_stamp
            if stamp is None or stamp == last_sent:
                continue
            last_sent = stamp
            jittered = self.cloud_points + self.cloud_rng.uniform(-0.07, 0.07, self.cloud_points.shape).astype(np.float32)
            self.pub_cloud.publish(_pack_cloud(jittered, stamp))

    def close(self):
        self.stop_event.set()
        self.thread.join(timeout=1.0)
        self.cloud_thread.join(timeout=1.0)


def wait_until(pred, timeout_s, desc):
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        if pred():
            return
        time.sleep(0.05)
    raise AssertionError('Timeout waiting for: ' + desc)


def write_test_frames(path):
    doc = dict(
        drone_map=MAP,
        car_map_id='1792549441088',
        car_base_height=0.20,
        map_from_drone_map=dict(x=0.0, y=0.0, z=0.0, yaw_deg=0.0),
        map_from_car_map=dict(x=0.0, y=0.0, z=0.0, yaw_deg=0.0),
    )
    Path(path).write_text(yaml.safe_dump(doc), encoding='utf-8')


def write_test_nav_yaml(path, map_dir):
    doc = dict(config=dict(
        deployment_verified=True,
        map_id=str(map_dir),
        lever_body=[0.0, 0.0, 0.0],
        sensor_offset_imu=[0.0, 0.0, 0.0],
        body_half_extent=[0.15, 0.15, 0.12],
        clearance=0.10,
        bounds_min=[-4.2, -4.2, -0.20],
        bounds_max=[4.2, 4.2, 2.5],
        max_vel=0.5,
        max_acc=0.5,
        max_vel_z=0.3,
        max_acc_z=0.3,
        allow_unknown_above=False,
        yaw_rate_deg=15.0,
        takeoff_height=0.70,
        vertical_test_guard=True,
        vertical_test_land_vel=0.10,
        allow_short_goals=True,
        odom_timeout=0.5,
    ))
    Path(path).write_text(yaml.safe_dump(doc), encoding='utf-8')


def run_mission_subprocess(out_dir, frames_path, height, distance, land_vel, hb_timeout=0.8):
    log_path = Path(out_dir) / 'mission_proc.log'
    cmd = [
        sys.executable, '-uB', str(NT_DIR / 'nav_tether_test2.py'),
        '--attach-base',
        '--car-hb-timeout', str(hb_timeout),
        '--height', str(height),
        '--distance', str(distance),
        '--land-vel', str(land_vel),
        '--frames', str(frames_path),
        '--out', str(out_dir),
    ]
    f = open(log_path, 'w', encoding='utf-8')
    proc = subprocess.Popen(cmd, stdout=f, stderr=subprocess.STDOUT, start_new_session=True)
    return proc, f, log_path


def auto_arm_when_waiting(world, log_path, stop_evt):
    """Simulate pilot manually arming in POSCTL once nav_tether_test2 prints the arm prompt."""
    while not stop_evt.is_set():
        if log_path.is_file():
            txt = log_path.read_text(encoding='utf-8', errors='ignore')
            if '地面人工解锁' in txt:
                time.sleep(0.3)
                with world.lock:
                    world.armed = True
                return
        time.sleep(0.05)


def main():
    assert os.environ.get('ROS_MASTER_URI') == 'http://127.0.0.1:11461', os.environ.get('ROS_MASTER_URI')
    out_root = Path(sys.argv[1]).resolve()
    out_root.mkdir(parents=True, exist_ok=True)
    os.environ['ORANGE_STACK_STATE_DIR'] = str(out_root / 'stack_state')
    os.environ['ORANGE_WINCH_STATE_DIR'] = str(out_root / 'winch_authority')

    map_dir = out_root / 'maps' / MAP
    map_dir.mkdir(parents=True, exist_ok=True)
    (map_dir / 'meta.json').write_text('{}')
    (map_dir / 'map_world.pcd').write_bytes(b'synthetic map bytes for attach fingerprint')
    map_key = cache_key((map_dir / 'meta.json').read_bytes(), str(map_dir / 'map_world.pcd'),
                        load_reloc_config(str(stack_ctl.DEFAULT_RELOC_CONFIG)))
    frames_path = out_root / 'frames.yaml'
    nav_yaml = out_root / 'nav.yaml'
    write_test_frames(frames_path)
    write_test_nav_yaml(nav_yaml, map_dir)

    rospy.init_node('stage1_acceptance_harness', disable_signals=True)

    winch_srv = WinchTcpServer()
    m65 = RealWsMockM65()
    world = SimWorld(m65, map_dir, map_key=map_key)

    # Dynamic car bag watcher wired to real /rc_record/{session,bag_path,status} with loopback rosbag writer.
    car_watcher = CarBagWatcher(
        m65.endpoint,
        bag_dir=out_root / 'run1',
        prefix='tether_test2',
        state_dir=out_root / 'car_bag_state',
        recorder_factory=lambda name: _MockCarBagBackend(name),
        log_fn=lambda msg: print('[car_bag] ' + msg, flush=True),
        dynamic_session=True,
    )
    sub_sess = rospy.Subscriber('/rc_record/session', String, lambda m: car_watcher.events.put(('session', m.data)), queue_size=20)
    sub_path = rospy.Subscriber('/rc_record/bag_path', String, lambda m: car_watcher.events.put(('path', m.data)), queue_size=50)
    sub_stat = rospy.Subscriber('/rc_record/status', String, lambda m: car_watcher.events.put(('status', m.data)), queue_size=50)
    watcher_stop = threading.Event()

    def _drain_watcher():
        while not watcher_stop.wait(0.05):
            car_watcher.drain()

    watcher_thread = threading.Thread(target=_drain_watcher, daemon=True)
    watcher_thread.start()

    base_modules = ['recorder', 'winch', 'car_motion', 'drone_gateway', 'ego_planner']
    base_opts = dict(
        map=str(map_dir),
        frames=str(frames_path),
        nav_config=str(nav_yaml),
        car=m65.endpoint,
        bag_dir=str(out_root / 'run1'),
        bag_prefix='tether_test2',
        winch_host='127.0.0.1',
        winch_port=winch_srv.port,
        winch_anchor='car',
        no_car_bag=True,  # handled in-process by CarBagWatcher above for deterministic mock M65 pull
        live_grid_only=True,
        preview=False,
    )

    metrics = {}
    try:
        # Step 0: Start L1/L2 base ONCE via stack_ctl (fusion/reloc/car_bridge simulated by SimWorld).
        print('=== [0] Starting resident base stack via stack_ctl ===', flush=True)
        for mod in base_modules:
            stack_ctl.spawn_module(mod, base_opts, reuse=True)
        for mod in base_modules:
            stack_ctl.wait_module_ready(mod, timeout_s=30.0)

        wait_until(lambda: world.car_motion_status.get('stopped') is True, 8.0, 'car_motion stationary 2s')
        wait_until(lambda: world.winch_status is not None and world.winch_status.mode == 'LOW', 10.0, 'winch auto LOW')
        wait_until(lambda: world.nav_input_status.get('state') == 'READY', 8.0, 'nav_inputs READY')
        wait_until(lambda: world.gateway_status.get('real_output') is True, 8.0, 'gateway real_output')

        initial_pids = {m: stack_ctl.load_module_record(m)['procs'][0]['pid'] for m in base_modules}
        print('Base stack READY, initial PIDs:', initial_pids, flush=True)

        # ------------------------------------------------------------------ TEST 1: Two consecutive runs ---
        print('=== [1] Same-base two consecutive runs with different params + bag pairing ===', flush=True)
        run1_dir = out_root / 'run1'
        run2_dir = out_root / 'run2'
        run1_dir.mkdir(exist_ok=True)
        run2_dir.mkdir(exist_ok=True)

        # Run 1: h=0.60, d=0.80, lv=0.10
        verify_reloc_ready(map_dir, expected_key=world.map_key, timeout_s=5.0)
        s1 = switch_recorder_session(run1_dir, 'tether_test2', timeout_s=5.0)
        assert not s1['deferred'], s1
        gw1 = configure_gateway_run(0.60, 0.10, str(map_dir), timeout_s=5.0)
        assert gw1['run_seq'] == 1, gw1
        pw1 = trigger_winch_prewind(duty=220, duration_sec=0.4, settle_sec=0.1, check_car_stopped=True, timeout_s=10.0)
        assert pw1['writes_sent'] >= 2, pw1
        wait_until(lambda: world.winch_status.mode == 'LOW', 5.0, 'winch back to LOW after prewind 1')

        # Turn ON CH6 to start Run 1 bag.
        world.ch6_high = True
        wait_until(lambda: car_watcher.active is not None, 5.0, 'run1 CH6/M65 bag opened')

        proc1, f1, log1 = run_mission_subprocess(run1_dir, frames_path, 0.60, 0.80, 0.10)
        arm_stop1 = threading.Event()
        threading.Thread(target=auto_arm_when_waiting, args=(world, log1, arm_stop1), daemon=True).start()
        rc1 = proc1.wait(timeout=70)
        arm_stop1.set()
        f1.close()
        assert rc1 == 0, 'Run 1 failed (rc=%d):\n%s' % (rc1, log1.read_text(encoding='utf-8', errors='ignore'))

        # Verify ground disarmed and base PIDs unchanged.
        wait_until(lambda: not world.armed and world.landed == ExtendedState.LANDED_STATE_ON_GROUND, 5.0, 'run1 disarmed')
        wait_until(lambda: world.mode == 'POSCTL', 5.0, 'run1 postflight POSCTL')

        # CRITICAL non-truncation test: switch recorder session to run2 while CH6 is STILL HIGH!
        s2_deferred = switch_recorder_session(run2_dir, 'tether_test2', timeout_s=5.0)
        assert s2_deferred['deferred'] is True, 'Expected deferred session switch while CH6 active: %s' % s2_deferred
        assert car_watcher.active is not None and car_watcher.active['bag_dir'] == run1_dir.resolve()

        # Now turn OFF CH6 -> run1 bag seals cleanly in run1, and session flips to run2 automatically!
        world.ch6_high = False
        wait_until(lambda: (run1_dir / 'car_m65_000001.bag').is_file() and car_watcher.active is None, 10.0, 'run1 bags sealed')
        assert (run1_dir / 'tether_test2_000001.bag').is_file()

        # Run 2: SAME base, NO restart! Params: h=0.85, d=1.05, lv=0.16
        for mod in base_modules:
            assert stack_ctl.load_module_record(mod)['procs'][0]['pid'] == initial_pids[mod], '%s restarted!' % mod
        verify_reloc_ready(map_dir, expected_key=world.map_key, timeout_s=5.0)
        gw2 = configure_gateway_run(0.85, 0.16, str(map_dir), timeout_s=5.0)
        assert gw2['run_seq'] == 2, gw2
        pw2 = trigger_winch_prewind(duty=220, duration_sec=0.4, settle_sec=0.1, check_car_stopped=True, timeout_s=10.0)
        assert pw2['writes_sent'] >= 2, pw2
        wait_until(lambda: world.winch_status.mode == 'LOW', 5.0, 'winch back to LOW after prewind 2')

        # Open CH6 for Run 2 -> must land in run2!
        world.ch6_high = True
        wait_until(lambda: car_watcher.active is not None and car_watcher.active['bag_dir'] == run2_dir.resolve(),
                   6.0, 'run2 CH6/M65 bag opened in run2')

        proc2, f2, log2 = run_mission_subprocess(run2_dir, frames_path, 0.85, 1.05, 0.16)
        arm_stop2 = threading.Event()
        threading.Thread(target=auto_arm_when_waiting, args=(world, log2, arm_stop2), daemon=True).start()
        rc2 = proc2.wait(timeout=70)
        arm_stop2.set()
        f2.close()
        assert rc2 == 0, 'Run 2 failed (rc=%d):\n%s' % (rc2, log2.read_text(encoding='utf-8', errors='ignore'))

        world.ch6_high = False
        wait_until(lambda: (run2_dir / 'car_m65_000001.bag').is_file() and car_watcher.active is None, 10.0, 'run2 bags sealed')
        assert (run2_dir / 'tether_test2_000001.bag').is_file()
        for bpath in (
            run1_dir / 'tether_test2_000001.bag', run1_dir / 'car_m65_000001.bag',
            run2_dir / 'tether_test2_000001.bag', run2_dir / 'car_m65_000001.bag',
        ):
            with rosbag.Bag(str(bpath)) as b:
                assert b.get_message_count() > 0, bpath
        for mod in base_modules:
            assert stack_ctl.load_module_record(mod)['procs'][0]['pid'] == initial_pids[mod], '%s changed PID!' % mod
        metrics['two_runs_same_base'] = 'PASS (run1=0.60m/0.80m/0.10, run2=0.85m/1.05m/0.16, PIDs unchanged, bags paired)'
        print('[PASS] Test 1:', metrics['two_runs_same_base'], flush=True)

        # Exercise the public shell while the first mission waits for manual arm.
        shell = [str(SCRIPTS / 'nav_tether_test2.sh'), '--attach-base', '--map', str(map_dir),
                 '--frames', str(frames_path), '--skip-prewind', '--distance', '0.65']
        attached = out_root / 'attach'
        contender = out_root / 'contender'
        with subprocess.Popen(shell + ['--out', str(attached)], start_new_session=True) as entry:
            try:
                def waiting_for_arm():
                    assert entry.poll() is None, 'attach entry exited before manual arm prompt'
                    log = attached / 'nav_test.log'
                    return log.is_file() and '地面人工解锁' in log.read_text(errors='replace')
                wait_until(waiting_for_arm, 25.0, 'attach entry waiting for pilot')
                cmdline = Path('/proc/%d/cmdline' % entry.pid).read_bytes().split(b'\0')
                assert os.fsencode(NT_DIR / 'nav_tether_test2.py') in cmdline, cmdline
                seq = world.gateway_status['run_seq']
                other = subprocess.run(shell + ['--out', str(contender)], capture_output=True, timeout=8)
                assert other.returncode != 0 and '已有导航测试'.encode() in other.stderr, other
                assert not contender.exists() and world.gateway_status['run_seq'] == seq
                entry.send_signal(signal.SIGTERM)  # Only the public entry PID, not the process group.
                entry.wait(timeout=10)
            finally:
                if entry.poll() is None:
                    entry.kill()
        metrics['attach_entry_sigterm_and_lock'] = 'PASS (entry PID owns mission, concurrent run had no side effects)'
        print('[PASS] Attach entry:', metrics['attach_entry_sigterm_and_lock'], flush=True)

        # ------------------------------------------------------------------ TEST 2: Scenario A (SIGKILL mission) ---
        print('=== [2] Scenario A: SIGKILL mission process during car follow ===', flush=True)
        runA_dir = out_root / 'runA'
        runA_dir.mkdir(exist_ok=True)
        wait_until(lambda: not world.armed and world.mode == 'POSCTL', 5.0, 'ready for runA')
        # A second public entry must now acquire the released lock and configure the base itself.
        # Slow down mock car slightly so we reliably catch it mid-motion.
        m65.speed_mps = 0.20
        logA = runA_dir / 'nav_test.log'
        procA = subprocess.Popen(shell + ['--out', str(runA_dir), '--height', '0.70', '--land-vel', '0.12'],
                                 start_new_session=True)
        arm_stopA = threading.Event()
        threading.Thread(target=auto_arm_when_waiting, args=(world, logA, arm_stopA), daemon=True).start()
        wait_until(lambda: world.car_motion_status.get('state') == 'MOVING', 45.0, 'runA car MOVING')
        arm_stopA.set()

        stops_before_A = m65.stop_count
        world.start_sp_monitor()
        time.sleep(0.15)
        os.kill(procA.pid, signal.SIGKILL)
        procA.wait(timeout=5)

        # Verify car_motion heartbeat watchdog triggers /navi_stop and confirms STOPPED.
        wait_until(lambda: m65.stop_count > stops_before_A, 3.0, 'Scenario A car_motion heartbeat /navi_stop')
        wait_until(lambda: world.car_motion_status.get('state') == 'STOPPED' and world.car_motion_status.get('stop_confirmed'),
                   6.0, 'Scenario A car_motion STOPPED confirmed')
        max_gap_A, count_A = world.stop_sp_monitor()
        assert count_A >= 50 and max_gap_A < 0.10, 'Scenario A setpoint gap too large: %.4fs (count=%d)' % (max_gap_A, count_A)
        assert world.gateway_status.get('vertical_aborted') is True, world.gateway_status
        for mod in base_modules:
            assert stack_ctl.module_running(mod) and stack_ctl.load_module_record(mod)['procs'][0]['pid'] == initial_pids[mod]

        # Simulate pilot landing & disarming, then reset gateway latch via configure_run without restarting base.
        world.force_pilot_land_and_disarm()
        time.sleep(0.3)
        gw_recover = configure_gateway_run(0.70, 0.12, str(map_dir), reset_aborted=True, timeout_s=5.0)
        assert gw_recover['gateway_status']['vertical_aborted'] is False
        metrics['scenario_A_sigkill_mission'] = 'PASS (max_setpoint_gap=%.4fs, samples=%d, car_stopped=True, base_alive=True)' % (max_gap_A, count_A)
        print('[PASS] Test 2:', metrics['scenario_A_sigkill_mission'], flush=True)

        # ------------------------------------------------------------------ TEST 3: Scenario B (Kill & restart ego_planner) ---
        print('=== [3] Scenario B: SIGKILL & restart ego_planner during OFFBOARD hover ===', flush=True)
        # Put vehicle into OFFBOARD hover via gateway services directly (simulating active hover).
        world.smooth_move_to([m65.x, m65.y, 0.0], speed=0.8)
        world.landed = ExtendedState.LANDED_STATE_ON_GROUND
        world.mode = 'POSCTL'
        world.armed = False
        time.sleep(0.2)
        configure_gateway_run(0.65, 0.12, str(map_dir), vertical_test_guard=False, allow_short_goals=True, reset_aborted=True, timeout_s=5.0)
        world.armed = True
        time.sleep(0.2)
        from std_srvs.srv import Trigger
        prep_tko = rospy.ServiceProxy('/drone_nav/prepare_takeoff', Trigger)
        tko_srv = rospy.ServiceProxy('/drone_nav/takeoff', Trigger)
        resp_pt = prep_tko()
        assert resp_pt.success, resp_pt.message
        time.sleep(1.1)
        world.mode = 'OFFBOARD'
        wait_until(lambda: world.gateway_status.get('state') == 'READY', 3.0, 'Scenario B gateway READY')
        assert tko_srv().success
        wait_until(lambda: world.gateway_status.get('takeoff') == 'DONE', 10.0, 'Scenario B takeoff DONE')

        # Monitor setpoints & nav_odom while SIGKILLing the ENTIRE ego_planner unit (roslaunch + all 3 nodes) and restarting via stack_ctl.
        world.start_sp_monitor()
        odom_before = world.nav_odom_count
        for pid in stack_ctl.tagged_pids('ego_planner'):
            try:
                os.kill(pid, signal.SIGKILL)
            except ProcessLookupError:
                pass
        wait_until(lambda: not stack_ctl.tagged_pids('ego_planner'), 3.0, 'ego_planner fully killed')
        time.sleep(1.5)
        assert world.nav_odom_count > odom_before + 30, 'nav_inputs odom interrupted during ego_planner kill!'
        assert world.nav_input_status.get('state') == 'READY', world.nav_input_status
        assert world.gateway_status.get('state') == 'READY', world.gateway_status
        for mod in ('recorder', 'winch', 'car_motion', 'drone_gateway'):
            assert stack_ctl.module_running(mod) and stack_ctl.load_module_record(mod)['procs'][0]['pid'] == initial_pids[mod]

        # Restart ego_planner via stack_ctl while staying in OFFBOARD hover!
        assert stack_ctl.main(['restart', 'ego_planner', '--timeout', '30']) == 0
        time.sleep(0.5)
        max_gap_B, count_B = world.stop_sp_monitor()
        assert count_B >= 60 and max_gap_B < 0.10, 'Scenario B setpoint gap too large: %.4fs (count=%d)' % (max_gap_B, count_B)
        rospy.wait_for_service('/drone_nav/check_trajectory', timeout=5.0)
        from traj_utils.srv import CheckTrajectory
        from drone_navigation.ros_common import path_of
        chk = rospy.ServiceProxy('/drone_nav/check_trajectory', CheckTrajectory)
        chk_resp = chk(path_of([[m65.x, m65.y, 0.65]]))
        assert chk_resp is not None
        world.force_pilot_land_and_disarm()
        time.sleep(0.3)
        metrics['scenario_B_kill_ego'] = 'PASS (max_setpoint_gap=%.4fs, samples=%d, nav_inputs_uninterrupted=True, ego_restarted=True)' % (max_gap_B, count_B)
        print('[PASS] Test 3:', metrics['scenario_B_kill_ego'], flush=True)

        # ------------------------------------------------------------------ TEST 4: Scenario C (M65 disconnect during stop) ---
        print('=== [4] Scenario C: M65 disconnect on abort -> STOP_UNCONFIRMED blocks landing -> reconnect stop-only ===', flush=True)
        runC_dir = out_root / 'runC'
        runC_dir.mkdir(exist_ok=True)
        world.smooth_move_to([m65.x, m65.y, 0.0], speed=0.8)
        configure_gateway_run(0.70, 0.12, str(map_dir), vertical_test_guard=True, allow_short_goals=True, reset_aborted=True, timeout_s=5.0)
        m65.speed_mps = 0.20
        land_reqs_before_C = world.land_requests
        world.permits.clear()

        procC, fC, logC = run_mission_subprocess(runC_dir, frames_path, 0.70, 0.65, 0.12, hb_timeout=0.8)
        arm_stopC = threading.Event()
        threading.Thread(target=auto_arm_when_waiting, args=(world, logC, arm_stopC), daemon=True).start()
        wait_until(lambda: world.car_motion_status.get('state') == 'MOVING', 45.0, 'runC car MOVING')
        arm_stopC.set()

        goals_before_cut = m65.goal_count
        stops_before_cut = m65.stop_count
        # Cut M65 rosbridge AND block reconnects temporarily -> triggers abort + STOP_UNCONFIRMED.
        m65.cut_link(reject_new=True)

        wait_until(lambda: world.car_motion_status.get('state') == 'STOP_UNCONFIRMED', 8.0, 'Scenario C STOP_UNCONFIRMED')
        assert world.car_motion_status.get('allow_landing') is False, world.car_motion_status
        rcC = procC.wait(timeout=20)
        fC.close()
        assert rcC != 0, 'Mission must abort on STOP_UNCONFIRMED!'
        assert world.land_requests == land_reqs_before_C, 'Landing MUST NOT be requested during STOP_UNCONFIRMED!'
        assert False in world.permits, 'vertical_test_permit must drop to False!'

        # Restore M65 link -> car_motion watchdog reconnects stop-only, confirms STOPPED, ZERO goal replay!
        m65.restore_link()
        wait_until(lambda: world.car_motion_status.get('state') == 'STOPPED' and world.car_motion_status.get('stop_confirmed'),
                   10.0, 'Scenario C stop-only recovery to STOPPED')
        assert m65.goal_count == goals_before_cut, 'Old GOAL replayed after reconnect! (%d vs %d)' % (m65.goal_count, goals_before_cut)
        assert m65.stop_count > stops_before_cut, 'Recovery did not send /navi_stop!'
        metrics['scenario_C_car_disconnect'] = (
            'PASS (STOP_UNCONFIRMED=True, allow_landing=False, land_requests_delta=0, '
            'reconnected_stop_only=True, goal_replays=0)'
        )
        print('[PASS] Test 4:', metrics['scenario_C_car_disconnect'], flush=True)

        # Verify winch writes contain prewind 220 and zeroing 0 without crash.
        winch_writes = [m for m in winch_srv.messages if m]
        assert b'DUTY=220#' in winch_writes and b'DUTY=0#' in winch_writes, winch_writes[:20]
        metrics['winch_resident_serial'] = 'PASS (total_tcp_writes=%d, prewind_220_and_zero_verified=True)' % len(winch_writes)

        world.force_pilot_land_and_disarm()
        time.sleep(0.2)

        report_path = out_root / 'stage1_acceptance_report.json'
        report_path.write_text(json.dumps(metrics, ensure_ascii=False, indent=2), encoding='utf-8')
        print('\n=== STAGE 1 ISOLATED ACCEPTANCE REPORT ===', flush=True)
        print(json.dumps(metrics, ensure_ascii=False, indent=2), flush=True)
        return 0
    finally:
        watcher_stop.set()
        sub_sess.unregister()
        sub_path.unregister()
        sub_stat.unregister()
        car_watcher.finish()
        world.force_pilot_land_and_disarm()
        for mod in reversed(base_modules):
            stack_ctl.stop_module(mod, force=True)
        world.close()
        m65.close()
        winch_srv.close()


if __name__ == '__main__':
    raise SystemExit(main())
