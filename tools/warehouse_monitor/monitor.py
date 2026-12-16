#!/usr/bin/env python3
"""Read ROS navigation telemetry and serve a loopback-only browser viewer."""
import argparse
import base64
from collections import OrderedDict, deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import math
import os
from pathlib import Path
import threading
import sys
import time
from urllib.parse import parse_qs, urlsplit
import uuid

import numpy as np
import rospy
import rosservice
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import PoseArray, PoseStamped, TransformStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Bool, String
from tf2_msgs.msg import TFMessage
from traj_utils.msg import Bspline
try:
    from traj_utils.msg import PathTrajectory
except ImportError:
    PathTrajectory = None
try:
    from tether_winch_control.msg import WinchStatus
except ImportError:
    WinchStatus = None

from drone_navigation.core import Spline, rotation
from orange_gates import LIMITS
from orange_gates.policy import policy_matches

from map_cloud import display_map, sample
from recording_status import module_quality
from live_topics import LiveTopics
import dll_drift

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "scripts"))
from nav_test.camera_scan_health import CameraScanTelemetry, SERVICES as SCAN_SERVICES


MAP_FRESH = 1.25
POSE_FRESH = .8
CLOUD_FRESH = 1.25
PLAN_FRESH = .8
TRAIL_LENGTH = 4800
PATH_GENERATION = 1 << 32
OUTDOOR_OBSERVER_MAP = "20261105_114605_outdoor"


def xyz(p):
    return [p.x, p.y, p.z]


def xyzw(q):
    return np.array([q.x, q.y, q.z, q.w], dtype=float)


def quaternion(value):
    q = np.asarray(value, dtype=float)
    rotation(q)
    return q / np.linalg.norm(q)


def multiply(a, b):
    u, v = a[:3], b[:3]
    return np.r_[a[3] * v + b[3] * u + np.cross(u, v), a[3] * b[3] - u @ v]


def floats(points):
    return base64.b64encode(np.asarray(points, dtype="<f4").tobytes()).decode("ascii")


def cloud_xyz(msg):
    fields = {f.name: f for f in msg.fields}
    offsets = []
    for key in ("x", "y", "z"):
        field = fields.get(key)
        if not field or field.datatype != 7 or field.count != 1 or field.offset + 4 > msg.point_step:
            raise ValueError("PointCloud2 XYZ fields")
        offsets.append(field.offset)
    if not msg.width or not msg.height:
        return np.empty((0, 3))
    if msg.row_step < msg.width * msg.point_step or len(msg.data) < msg.row_step * msg.height:
        raise ValueError("PointCloud2 dimensions")
    dtype = np.dtype(dict(names=["x", "y", "z"], formats=[(">f4" if msg.is_bigendian else "<f4")] * 3,
                         offsets=offsets, itemsize=msg.point_step))
    records = np.ndarray((msg.height, msg.width), dtype, buffer=msg.data,
                         strides=(msg.row_step, msg.point_step))
    points = np.column_stack([records[k].ravel() for k in ("x", "y", "z")])
    return points[np.isfinite(points).all(axis=1)]


class Monitor(LiveTopics):
    def __init__(self, maps):
        self.live = {}
        self.anchor_mode = None
        self.maps = maps.resolve()
        self.lock = threading.RLock()
        self.map_lock = threading.Lock()
        self.map_cache = None
        self.epoch = uuid.uuid4().hex
        self.sequence = 0
        self.map_path = None
        self.map_key = None
        self.map_error = None
        self.solution = None
        self.transform = None
        self.relocation = (0, False, "WAITING")
        self.executor = (0, {})
        self.poses = {}
        self.source = None
        self.pose = None
        self.trail = deque(maxlen=TRAIL_LENGTH)
        self.drift = dll_drift.Comparison()
        self.ywl_samples = OrderedDict()
        self.ywl_status = None
        self.ywl_seed_stamp = 0
        self.ywl_result_stamp = 0
        self.ywl_prior_hashes = None
        self.imu_to_body = None
        self.viewing_observer = None
        self.cloud = None
        self.cloud_at = 0
        self.plans = OrderedDict()
        self.aligned = False
        self.subs = []
        self.winch = self.car_status = None
        self.winch_at = self.car_status_at = 0
        self.tether_points = None
        self.tether_points_at = 0.
        self.car_source = None
        self.bridge_tf = {}
        self.gateway_status = None
        self.gateway_at = 0.
        self.input_status = None
        self.input_at = 0.
        self.prior_grid_ready = None
        self.prior_grid_at = 0.
        self.car_motion = None
        self.car_motion_at = 0.
        self.rc_status = None
        self.rc_status_at = 0.
        self.rc_quality = None
        self.rc_quality_at = 0.
        self.rc_bag_path = ""
        self.rc_session = None
        self.rc_session_at = 0.
        self.camera_scan = None
        self.camera_scan_services = (0., set())

    def subscribe(self):
        self.camera_scan = CameraScanTelemetry(allow_missing_corners=True)
        self.camera_scan_timer = rospy.Timer(rospy.Duration(1.), self.poll_camera_scan_services)
        topics = [
            ("/drone_reloc/result", String, self.on_result, {}),
            ("/drone_reloc/status", String, self.on_relocation, {}),
            ("/tf", TFMessage, self.on_tf, {}),
            ("/tf_static", TFMessage, self.on_mount, {}),
            ("/drone_nav/odom", Odometry, self.on_pose, {"callback_args": "navigation"}),
            ("/fastlio/odom_world", Odometry, self.on_pose, {"callback_args": "fastlio"}),
            (dll_drift.BASE, PoseStamped, None, {}),
            (dll_drift.DLL, PoseStamped, None, {}),
            (dll_drift.EDGE, TransformStamped, None, {}),
            (dll_drift.HEALTH, DiagnosticArray, None, {}),
            (dll_drift.MODE, String, None, {}),
            (dll_drift.NAV_MODE, String, None, {}),
            ("/ywl/odom", Odometry, self.on_ywl_pose, {}),
            ("/ywl/status", DiagnosticArray, self.on_ywl_status, {}),
            ("/ywl/initial_transform", TransformStamped, self.on_ywl_init, {}),
            ("/drone_nav/cloud", PointCloud2, self.on_cloud, {"buff_size": 4 * 1024 * 1024}),
            ("/drone_nav/bspline", Bspline, self.on_legacy_plan, {}),
            ("/drone_nav/executor_status", String, self.on_executor, {}),
        ]
        topics.extend(self.live_subscriptions())
        topics.extend([("/uav/odom", Odometry, self.on_pose, {"callback_args":"uav"}),
                       ("/uav/_ego/cloud", PointCloud2, self.on_cloud, {"buff_size": 4 * 1024 * 1024}),
                       ("/uav/_ego/bspline", Bspline, self.on_uav_plan, {})])
        topics.append(("/tether_winch_control/endpoints", PoseArray, self.on_endpoints, {}))
        topics.append(("/car/status", String, self.on_car_status, {}))
        topics.append(("/drone_nav/gateway_status", String, self.on_gateway_status, {}))
        topics.append(("/drone_nav/input_status", String, self.on_input_status, {}))
        topics.append(("/drone_nav/prior_grid_ready", Bool, self.on_prior_grid_ready, {}))
        topics.append(("/car_motion/status", String, self.on_car_motion_status, {}))
        topics.append(("/rc_record/status", String, self.on_rc_status, {}))
        topics.append(("/rc_record/health", String, self.on_rc_health, {}))
        topics.append(("/rc_record/bag_path", String, self.on_rc_bag_path, {}))
        topics.append(("/rc_record/session", String, self.on_rc_session, {}))
        if WinchStatus is not None:
            topics.append(("/tether_winch_control/status", WinchStatus, self.on_winch, {}))
        if PathTrajectory is not None:
            topics.append(("/drone_nav/path_trajectory", PathTrajectory, self.on_path_plan, {}))
        for topic, kind, callback, options in topics:
            options = dict(options)
            if topic in dll_drift.TOPICS:
                argument = options.pop("callback_args", None)
                options["callback_args"] = (topic, callback, argument)
                callback = self.on_drift_input
            depth = 12 if topic in dll_drift.TOPICS else 1
            self.subs.append(rospy.Subscriber(topic, kind, callback, queue_size=depth, **options))

    def poll_camera_scan_services(self, _event):
        self.anchor_mode = rospy.get_param("/warehouse_base/anchor_mode", None)
        try:
            online = set(SCAN_SERVICES).intersection(rosservice.get_service_list())
        except rosservice.ROSServiceIOException:
            online = set()
        self.camera_scan_services = (time.monotonic(), online)

    def camera_scan_health(self, now):
        if self.camera_scan is None:
            return dict(ok=False, state="WAITING", cornersFresh=False, smallInfoOk=False,
                        fullInfoOk=False, detail="等待相机遥测")
        state = self.camera_scan.snapshot(now)
        received, online = self.camera_scan_services
        if state["ok"] and (now - received > 3. or online != set(SCAN_SERVICES)):
            state.update(ok=False, state="WAITING", detail="等待读码与会话服务")
        return state

    def on_drift_input(self, msg, routing):
        topic, callback, argument = routing
        with self.lock:
            try:
                old_run = self.drift.run
                self.drift.feed(topic, msg, time.monotonic_ns())
                if topic == dll_drift.MODE and old_run != self.drift.run and self.dll_mode():
                    self.clear_motion()
            except (AttributeError, ValueError, KeyError, TypeError, OverflowError) as exc:
                self.drift.reset()
                rospy.logwarn_throttle(5, "DLL comparison input: %s", exc)
            if callback is not None:
                if argument is None:
                    callback(msg)
                else:
                    callback(msg, argument)

    def dll_mode(self):
        return self.drift.mode == "dll" and time.monotonic_ns()-self.drift.mode_at < 2500000000

    def next_id(self):
        self.sequence += 1
        return self.sequence

    def clear_motion(self):
        self.epoch = uuid.uuid4().hex
        self.pose = self.cloud = None
        self.trail.clear()
        self.ywl_samples.clear()
        self.viewing_observer = None
        self.plans.clear()
        for key in ('spline', '/uav/goal', '/uav/follow_target'):
            self.live.pop(key, None)
        self.source = None
        self.aligned = False
        self.cloud_at = 0

    def on_result(self, msg):
        try:
            value = json.loads(msg.data)
            if value.get("ok") is not True or value.get("confirmed") is not True:
                with self.lock:
                    self.solution = None
                    self.ywl_result_stamp = 0
                    self.clear_motion()
                return
            folder = Path(value["map"])
            if not folder.is_absolute():
                folder = self.maps / folder
            path = (folder if folder.suffix == ".pcd" else folder / "map_world.pcd").resolve()
            q = quaternion(value["transform"]["q_xyzw"])
            offset = np.asarray(value["transform"]["translation"], dtype=float)
            if offset.shape != (3,) or not np.isfinite(offset).all():
                raise ValueError("invalid map translation")
            allowed = path.name == "map_world.pcd" and self.maps in path.parents
            try:
                info = path.stat() if allowed and path.is_file() else None
            except OSError:
                info = None
            stamp = value.get("stamp")
            result_stamp = round(stamp * 1e9) if type(stamp) in (int, float) and math.isfinite(stamp) else 0
            hashes = self.ywl_crop_hashes(path.parent) if info and path.parent.name == OUTDOOR_OBSERVER_MAP else None
            with self.lock:
                self.ywl_result_stamp = result_stamp
                self.ywl_prior_hashes = hashes
                self.map_error = None if info else "定位地图不在地图目录内，或缺少 map_world.pcd"
                self.map_path = path if info else None
                self.map_key = ("%s-%d-%d" % (path.parent.name, info.st_mtime_ns, info.st_size)) if info else None
                self.solution = (q, offset)
                self.clear_motion()
        except (KeyError, ValueError, TypeError, OSError, AttributeError) as exc:
            rospy.logwarn_throttle(5, "monitor relocation result: %s", exc)

    def on_relocation(self, msg):
        try:
            value = json.loads(msg.data)
            with self.lock:
                self.relocation = (time.monotonic(), value["valid"] is True and value["state"] == "LOCALIZED",
                                   str(value["state"]))
                if not self.relocation[1] and self.aligned:
                    self.clear_motion()
        except (KeyError, ValueError, TypeError):
            return

    def on_tf(self, msg):
        for tf in msg.transforms:
            if (tf.header.frame_id, tf.child_frame_id) == ("drone_map", "drone_odom"):
                try:
                    q = quaternion(xyzw(tf.transform.rotation))
                    offset = np.asarray(xyz(tf.transform.translation), dtype=float)
                    if not np.isfinite(offset).all():
                        return
                except ValueError:
                    return
                with self.lock:
                    self.transform = (time.monotonic(), q, offset)
                return

    def valid_alignment(self, now):
        if not self.map_key or not self.solution or not self.transform:
            return False
        when, valid, _ = self.relocation
        tf_when, tf_q, tf_offset = self.transform
        q, offset = self.solution
        return (valid and now - when <= 2.5 and now - tf_when <= MAP_FRESH
                and abs(q @ tf_q) >= 1 - 1e-8 and float(np.max(np.abs(offset - tf_offset))) <= 1e-4)

    @staticmethod
    def ywl_crop_hashes(source):
        crop = source.with_name(source.name + "_screenshot_roi")
        try:
            manifest = json.loads((crop / "manifest.json").read_text())
            if (manifest["map_frame"] != "drone_map" or Path(manifest["source"]["map_dir"]).resolve() != source
                    or Path(manifest["map_dir"]).resolve() != crop):
                return None
            return manifest["sha256"]["map_world.pcd"], manifest["sha256"]["meta.json"]
        except (KeyError, ValueError, TypeError, OSError):
            return None

    def on_winch(self, msg):
        def number(value):
            return value if math.isfinite(value) else None

        header = getattr(msg, "_connection_header", None) or {}
        value = dict(anchorMode=header.get("anchor_mode", "fixed"), frame=msg.header.frame_id, mode=msg.mode, enabled=msg.enabled, inputValid=msg.input_valid, reason=msg.reason,
                     distanceM=number(msg.distance_m), radialVelocityMps=number(msg.radial_velocity_mps),
                     commandValid=msg.command_valid, targetDuty=number(msg.target_duty),
                     lastSentDuty=number(msg.last_sent_duty), lastSendTime=number(msg.last_send_time.to_sec()),
                     communicationError=msg.communication_error)
        with self.lock:
            self.winch_at, self.winch = time.monotonic(), value

    def on_endpoints(self, msg):
        points = [list(xyz(p.position)) for p in msg.poses]
        with self.lock:
            self.tether_points = (points if msg.header.frame_id == "map" and len(points) == 2
                                  and np.isfinite(points).all() else None)
            self.tether_points_at = time.monotonic()

    def on_car_status(self, msg):
        try:
            data = json.loads(msg.data)
            if not isinstance(data, dict):
                return
            # The bridge can include NaN in an optional score. Only forward fields used here.
            status = {k: data[k] for k in ("online", "map_id", "map_name", "map_ok", "valid", "why",
                      "drone_map", "drone_map_ok", "car_base_height", "ugv_state") if k in data}
            json.dumps(status, allow_nan=False)
        except (ValueError, TypeError):
            return
        with self.lock:
            self.car_status, self.car_status_at = status, time.monotonic()
            self.car_source = (getattr(msg, "_connection_header", None) or {}).get("callerid")

    def on_mount(self, msg):
        edges = {}
        for tf in msg.transforms:
            parent, child = tf.header.frame_id.lstrip("/"), tf.child_frame_id.lstrip("/")
            if (parent, child) == ("body", "drone_base"):
                try:
                    mount = quaternion(xyzw(tf.transform.rotation))
                except ValueError:
                    continue
                with self.lock:
                    self.imu_to_body = (tf.header.stamp.to_nsec(), mount)
            if parent == "map" and child in ("drone_map", "car_map"):
                try:
                    q = quaternion(xyzw(tf.transform.rotation))
                    x, y, z = xyz(tf.transform.translation)
                    if not all(map(math.isfinite, (x, y, z))):
                        continue
                    yaw = math.atan2(rotation(q)[1, 0], rotation(q)[0, 0])
                    edges[child] = dict(x=x, y=y, z=z, yawDeg=math.degrees(yaw))
                except ValueError:
                    continue
        # The bridge publishes both static edges together. Never combine two publishers/generations.
        if edges:
            source = (getattr(msg, "_connection_header", None) or {}).get("callerid")
            with self.lock:
                self.bridge_tf[source] = edges

    def on_ywl_init(self, msg):
        if (msg.header.frame_id, msg.child_frame_id) == ("drone_map", "ywl_odom"):
            with self.lock:
                self.ywl_seed_stamp = msg.header.stamp.to_nsec()

    def cache_ywl(self, stamp, kind, value):
        self.ywl_samples.setdefault(stamp, {})[kind] = (time.monotonic(), value)
        while len(self.ywl_samples) > 8:
            self.ywl_samples.popitem(last=False)

    def on_ywl_pose(self, msg):
        if (msg.header.frame_id, msg.child_frame_id) != ("drone_map", "ywl_imu"):
            return
        point = xyz(msg.pose.pose.position)
        if not np.isfinite(point).all():
            return
        try:
            quat = quaternion(xyzw(msg.pose.pose.orientation))
        except ValueError:
            return
        with self.lock:
            self.cache_ywl(msg.header.stamp.to_nsec(), "pose", (point, quat))

    def on_ywl_status(self, msg):
        for status in msg.status:
            if status.name != "ywl_localization":
                continue
            values = {item.key: item.value for item in status.values}
            stamp = msg.header.stamp.to_nsec()
            with self.lock:
                valid = status.message == "TRACKING" and status.level == 0
                self.ywl_status = (time.monotonic(), status.message, values.get("reason", ""), valid)
                if valid:
                    self.cache_ywl(stamp, "status", (values.get("map_pcd_sha256"), values.get("map_meta_sha256")))
                else:
                    self.ywl_samples.clear()
            return

    def ywl_view(self, now):
        if self.ywl_status is None or self.map_path is None or self.map_path.parent.name != OUTDOOR_OBSERVER_MAP:
            return None, None
        received, state, reason, valid = self.ywl_status
        if not valid:
            return None, f"YWL {state} · {reason}"
        if now - received > .5:
            return None, "YWL 状态已过期"
        if (not self.ywl_result_stamp or not self.ywl_seed_stamp or not self.imu_to_body
                or self.ywl_seed_stamp < max(self.ywl_result_stamp - 500_000_000, self.imu_to_body[0])):
            return None, "等待本轮 YWL 初值与机体朝向"
        ros_now = rospy.Time.now().to_nsec()
        for stamp in sorted(self.ywl_samples, reverse=True):
            sample = self.ywl_samples[stamp]
            if (set(sample) == {"pose", "status"} and stamp >= self.ywl_seed_stamp
                    and -50_000_000 <= ros_now - stamp <= 500_000_000
                    and all(now - at <= .5 for at, _ in sample.values())):
                if sample["status"][1] != self.ywl_prior_hashes:
                    return None, "YWL 地图校验不一致"
                point, quat = sample["pose"][1]
                body = multiply(quat, self.imu_to_body[1])
                return [stamp / 1e9, *point, *body.tolist()], None
        return None, "等待同刻 YWL 位姿与状态"

    def on_pose(self, msg, source):
        expected = {"navigation":"drone_nav_base", "uav":"uav_base"}.get(source, "drone_base")
        if (msg.header.frame_id, msg.child_frame_id) != ("drone_odom", expected):
            return
        point = np.asarray(xyz(msg.pose.pose.position))
        if not np.isfinite(point).all():
            return
        try:
            q = quaternion(xyzw(msg.pose.pose.orientation))
        except ValueError:
            return
        now, stamp = time.monotonic(), msg.header.stamp.to_sec()
        if stamp <= 0:
            return
        with self.lock:
            previous = self.poses.get(source)
            if previous and previous[1] == stamp:
                return
            if previous and stamp < previous[1] and source == self.source:
                self.clear_motion()
            self.poses[source] = (now, stamp, point, q)
            uav = self.poses.get("uav")
            if source != "uav" and uav and now - uav[0] <= POSE_FRESH:
                return
            nav = self.poses.get("navigation")
            prefer_fastlio = self.drift.mode_topic == dll_drift.MODE and self.dll_mode()
            if prefer_fastlio and source != "fastlio":
                return
            if source == "fastlio" and nav and now - nav[0] <= POSE_FRESH and not prefer_fastlio:
                return
            if not self.valid_alignment(now):
                return
            if self.source is not None and self.source != source:
                # Start a fresh trail when the physical reference point changes.
                # A plan may have arrived before navigation odometry.
                self.pose = None
                self.trail.clear()
                self.epoch = uuid.uuid4().hex
            self.source = source
            map_q, offset = self.solution
            world = rotation(map_q) @ point + offset
            body = multiply(map_q, q)
            self.pose = [stamp, *world.tolist(), *body.tolist()]
            self.aligned = True
            if not self.viewing_observer and (not self.trail or now - self.trail[-1][1] >= .095):
                self.trail.append((self.next_id(), now, world.tolist()))

    def on_cloud(self, msg):
        if msg.header.frame_id != "drone_odom":
            return
        now = time.monotonic()
        with self.lock:
            if now - self.cloud_at < .24 or not self.valid_alignment(now):
                return
            self.cloud_at = now
            epoch, solution = self.epoch, self.solution
        try:
            cloud = sample(cloud_xyz(msg), [.07, .07, .06], 6500)
            q, offset = solution
            encoded = floats(cloud @ rotation(q).T + offset)
        except (ValueError, TypeError) as exc:
            rospy.logwarn_throttle(5, "monitor cloud: %s", exc)
            return
        with self.lock:
            if self.epoch == epoch:
                self.cloud = (self.next_id(), now, encoded, len(cloud))

    def on_executor(self, msg):
        try:
            value = json.loads(msg.data)
            with self.lock:
                self.executor = time.monotonic(), value
        except ValueError:
            return

    def on_gateway_status(self, msg):
        try:
            value = json.loads(msg.data)
            if isinstance(value, dict):
                with self.lock:
                    self.gateway_status = value
                    self.gateway_at = time.monotonic()
        except ValueError:
            return

    def on_input_status(self, msg):
        try:
            value = json.loads(msg.data)
            if isinstance(value, dict):
                with self.lock:
                    self.input_status = value
                    self.input_at = time.monotonic()
        except ValueError:
            return

    def on_prior_grid_ready(self, msg):
        with self.lock:
            self.prior_grid_ready = bool(msg.data)
            self.prior_grid_at = time.monotonic()

    def on_car_motion_status(self, msg):
        try:
            value = json.loads(msg.data)
            if isinstance(value, dict):
                with self.lock:
                    self.car_motion = value
                    self.car_motion_at = time.monotonic()
        except ValueError:
            return

    def on_rc_status(self, msg):
        text = str(msg.data or "").strip()
        if not text:
            return
        parsed = {}
        for part in text.split():
            k, sep, v = part.partition("=")
            if sep:
                parsed[k] = v
        if parsed:
            with self.lock:
                self.rc_status = parsed
                self.rc_status_at = time.monotonic()

    def on_rc_bag_path(self, msg):
        with self.lock:
            self.rc_bag_path = str(msg.data or "").strip()

    def on_rc_health(self, msg):
        try:
            quality = module_quality(json.loads(msg.data))
        except (ValueError, OverflowError, TypeError, RecursionError):
            return
        with self.lock:
            self.rc_quality, self.rc_quality_at = quality, time.monotonic()

    def on_rc_session(self, msg):
        try:
            value = json.loads(msg.data)
            if isinstance(value, dict):
                with self.lock:
                    self.rc_session = value
                    self.rc_session_at = time.monotonic()
        except ValueError:
            return

    def _stack_health(self, now, aligned, exec_state):
        fastlio = self.poses.get("fastlio")
        fusion_ok = bool(fastlio and now - fastlio[0] <= 1.2)
        reloc_at, reloc_valid, reloc_state = self.relocation
        reloc_fresh = now - reloc_at <= 2.5
        reloc_ok = bool(reloc_fresh and reloc_valid and aligned)
        car_st = self.car_status if now - self.car_status_at <= 3.0 else None
        car_bridge_ok = bool(car_st and car_st.get("online") and car_st.get("map_ok") and car_st.get("valid"))
        rc_st = self.rc_status if now - self.rc_status_at <= 3.0 else None
        rc_sess = self.rc_session if self.rc_session is not None else {}
        rc_healthy = None if rc_st is None else (rc_st.get("healthy") == "True")
        rc_state = rc_st.get("state", "") if rc_st else ""
        quality = self.rc_quality if now - self.rc_quality_at < 3 else None
        active_path = rc_sess.get("active_bag_path", "") if rc_state == "REC" else ""
        if rc_state == "REC" and not active_path and self.rc_bag_path.startswith("OPEN "):
            candidate = self.rc_bag_path[5:]
            if candidate == rc_st.get("last"):
                active_path = candidate
        if quality and (not rc_st or quality["directory"] != rc_sess.get("bag_dir")
                        or quality["prefix"] != rc_sess.get("bag_prefix")
                        or (quality["audit"] == "writing") != (rc_state == "REC")
                        or (active_path and quality["path"] != active_path)):
            quality = None
        try:
            rc_bags = int(rc_st.get("bags", "0")) if rc_st else 0
        except ValueError:
            rc_bags = 0
        winch = self.winch if now - self.winch_at <= 1.5 else None
        winch_ok = bool(winch and winch.get("enabled") and winch.get("inputValid")
                        and winch.get("mode") in ("LOW", "MID", "HIGH")
                        and not winch.get("communicationError"))
        cm = self.car_motion if now - self.car_motion_at <= 2.5 else None
        cm_state = str(cm.get("state") or "") if cm else ""
        cm_ok = bool(policy_matches(cm) and cm.get("online") and cm.get("map_ok") and cm.get("localized")
                     and cm_state in ("READY", "IDLE", "STOPPED")
                     and cm.get("stop_confirmed") is True and not cm.get("error"))
        gw = self.gateway_status if now - self.gateway_at <= 1.5 else None
        gw_state = str(gw.get("state") or "") if gw else ""
        inp = self.input_status if now - self.input_at <= 1.5 else None
        gw_ok = bool(policy_matches(gw) and policy_matches(inp) and gw.get("real_output") is True and gw_state in ("READY", "PREPARED", "ALIGNING") and not gw.get("reason")
                     and gw.get("vertical_aborted") is not True
                     and inp and inp.get("state") == "READY")
        prior_ok = self.prior_grid_ready if self.prior_grid_at > 0 else None
        ego_ok = bool(exec_state and policy_matches(self.executor[1]) and exec_state != "FAULT" and prior_ok is not False)
        return dict(
            fusion=dict(ok=fusion_ok, state="READY" if fusion_ok else "WAITING",
                        detail="里程计新鲜" if fusion_ok else "等待 /fastlio/odom_world"),
            reloc=dict(ok=reloc_ok, state=reloc_state if reloc_fresh else "WAITING",
                       mapId=self.map_path.parent.name if self.map_path else None,
                       confirmed=bool(self.solution is not None),
                       detail=(f"已对齐 {self.map_path.parent.name}" if reloc_ok and self.map_path
                               else ("已重定位待对齐" if reloc_fresh and reloc_valid else "等待重定位"))),
            car_bridge=dict(ok=car_bridge_ok, online=bool(car_st and car_st.get("online")),
                            mapOk=bool(car_st and car_st.get("map_ok")),
                            detail=("车机已对齐" if car_bridge_ok
                                    else (car_st.get("why") if car_st and car_st.get("why") else "等待小车状态"))),
            recorder=dict(ok=bool(rc_st and rc_healthy is True),
                          state=rc_state or "WAITING",
                          healthy=rc_healthy,
                          rcValid=(rc_st.get("rc_valid") == "True") if rc_st else None,
                          bags=rc_bags,
                          bagDir=rc_sess.get("bag_dir", ""),
                          bagPrefix=rc_sess.get("bag_prefix", ""),
                          pendingBagDir=rc_sess.get("pending_bag_dir", ""),
                          activeBagPath=active_path,
                          recordingQuality=quality,
                          detail=(f"{rc_state} · {rc_bags} 包" if rc_st else "等待录包器")),
            winch=dict(ok=winch_ok,
                       mode=winch.get("mode", "") if winch else "",
                       lastSentDuty=winch.get("lastSentDuty") if winch else None,
                       anchorMode=winch.get("anchorMode", "") if winch else "",
                       enabled=bool(winch and winch.get("enabled")),
                       inputValid=bool(winch and winch.get("inputValid")),
                       communicationError=(winch.get("communicationError", "") if winch else ""),
                       detail=((winch.get("communicationError") or winch.get("reason") or winch.get("mode") or "")
                               if winch else "等待绞盘")),
            car_motion=dict(ok=cm_ok,
                            error_policy_version=cm.get('error_policy_version') if cm else None,
                            thresholds_sha256=cm.get('thresholds_sha256') if cm else None,
                            mapId=str(cm.get("map_id", "")) if cm else "",
                            pose=cm.get("pose_xyyaw") if (cm and cm.get("online") and cm.get("map_ok")
                                                         and cm.get("localized") and now - self.car_motion_at < LIMITS['readiness']['track_age_s']) else None,
                            pnc=cm.get("pnc") if cm and now - self.car_motion_at < LIMITS['readiness']['track_age_s'] else None,
                            pathBackend=cm.get("path_backend") if cm else None,
                            trackId=cm.get("track_id") if cm else None,
                            leaseActive=bool(cm and cm.get("lease_active")),
                            trackPhase=cm.get("track_phase") if cm else None,
                            segment=cm.get("segment") if cm else None,
                            progress=cm.get("progress") if cm else None,
                            state=cm_state or "WAITING",
                            online=bool(cm and cm.get("online")),
                            stopped=bool(cm and cm.get("stopped")),
                            stopConfirmed=bool(cm and cm.get("stop_confirmed")),
                            allowLanding=bool(cm and cm.get("allow_landing")),
                            driveModeOk=bool(cm and cm.get("drive_mode_ok")),
                            reason=(cm.get("error") or cm.get("reason") or "") if cm else "",
                            detail=("错误码版本不一致" if cm and not policy_matches(cm) else
                                    (cm.get("error") or cm.get("reason") or
                                     ("停稳已复核 · 允许下降" if cm.get("allow_landing") else cm_state))
                                    if cm else "等待 car_motion")),
            drone_gateway=dict(ok=gw_ok,
                               error_policy_version=gw.get('error_policy_version') if gw else None,
                               thresholds_sha256=gw.get('thresholds_sha256') if gw else None,
                               state=gw_state or "WAITING",
                               realOutput=bool(gw and gw.get("real_output")),
                               runSeq=gw.get("run_seq") if gw else None,
                               height=gw.get("vertical_test_height") if gw else None,
                               landVel=gw.get("vertical_test_land_vel") if gw else None,
                               allowPlannerMotion=gw.get("allow_planner_motion") if gw else None,
                               postflightMode=gw.get("postflight_mode", "") if gw else "",
                               verticalAborted=bool(gw and gw.get("vertical_aborted")),
                               reason=gw.get("reason", "") if gw else "",
                               detail=("错误码版本不一致" if (gw and not policy_matches(gw)) or (inp and not policy_matches(inp)) else
                                       (gw.get("reason") or
                                        f"{gw_state} · seq={gw.get('run_seq', 0)}")
                                       if gw else "等待网关")),
            ego_planner=dict(ok=ego_ok,
                             executor=exec_state or "WAITING",
                             priorGridReady=prior_ok,
                             detail=(f"执行器 {exec_state}" + (" · 先验栅格就绪" if prior_ok else "")
                                     if exec_state else "等待 EGO 执行器")),
            camera_scan=self.camera_scan_health(now),
        )

    def on_uav_plan(self, msg):
        self.on_plan(msg, "uav", 0, False)

    def on_legacy_plan(self, msg):
        self.on_plan(msg, False, 0, False)

    def on_path_plan(self, msg):
        if msg.identity.trajectory_id == msg.spline.traj_id:
            self.on_plan(msg.spline, True, msg.identity.path_seq, msg.pending_start)

    def on_plan(self, msg, path, sequence, pending):
        now = time.monotonic()
        with self.lock:
            if not self.valid_alignment(now):
                return
            solution = self.solution
        try:
            spline = Spline(msg.order, msg.knots, [xyz(p) for p in msg.pos_pts],
                            msg.start_time.to_sec(), msg.traj_id)
            count = max(2, min(1200, math.ceil(spline.duration * 25) + 1))
            positions = np.array([spline.position(t) for t in np.linspace(0, spline.duration, count)])
            q, offset = solution
            encoded = floats(positions @ rotation(q).T + offset)
        except (ValueError, TypeError) as exc:
            rospy.logwarn_throttle(5, "monitor B-spline: %s", exc)
            return
        with self.lock:
            if self.solution is not solution or not self.valid_alignment(time.monotonic()):
                return
            key = (path, sequence, msg.traj_id, pending)
            self.plans[key] = dict(id=self.next_id(), points=encoded, pending=pending)
            if path == "uav":
                self.live["spline"] = (now, self.plans[key], None)
            self.plans.move_to_end(key)
            while len(self.plans) > 20:
                self.plans.popitem(last=False)

    def snapshot(self, query, local_map=False):
        epoch = query.get("epoch", [""])[0]
        cursors = [int(query.get(key, ["0"])[0]) for key in ("trail", "cloud", "plan")]
        now = time.monotonic()
        with self.lock:
            aligned = self.valid_alignment(now)
            if not aligned and (self.aligned or self.cloud or self.plans):
                self.clear_motion()
            comparison = None
            observed = ywl_reason = None
            if self.dll_mode():
                comparison = self.drift.live(rospy.Time.now().to_nsec(), aligned, time.monotonic_ns())
            elif aligned and self.source == "fastlio":
                observed, ywl_reason = self.ywl_view(now)
            observer = "ywl" if observed else None
            if self.viewing_observer != observer:
                self.viewing_observer = observer
                self.epoch = uuid.uuid4().hex
                self.trail.clear()
            if observed and (not self.trail or self.trail[-1][1] != observed[0]):
                self.trail.append((self.next_id(), observed[0], observed[1:4]))
            same_epoch = epoch == self.epoch
            trail_id, cloud_id, plan_id = cursors if same_epoch else (0, 0, 0)
            fresh_pose = bool(self.pose and self.source in self.poses
                              and now - self.poses[self.source][0] <= POSE_FRESH)
            cloud = self.cloud if aligned and self.cloud and now - self.cloud[1] <= CLOUD_FRESH else None
            exec_at, executor = self.executor
            state = executor.get("state", "") if now - exec_at <= PLAN_FRESH else ""
            plan = None
            if aligned and state in {"RUNNING", "HOLD", "ALIGNING_HEADING"}:
                generation = executor.get("generation", 0)
                trajectory = executor.get("trajectory_id")
                if isinstance(generation, int) and isinstance(trajectory, int):
                    path = generation >= PATH_GENERATION
                    seq = generation - PATH_GENERATION if path else 0
                    plan = self.plans.get((path, seq, trajectory, state == "ALIGNING_HEADING"))
            uav_state = self.sample_live("/uav/state", now)
            if uav_state:
                state = uav_state
                plan = self.sample_live("spline", now, math.inf) if aligned and state == "MOVING" else None
            trail_reset = bool(trail_id and self.trail and trail_id < self.trail[0][0])
            status = self.car_status if now - self.car_status_at <= 3 else None
            edges = self.bridge_tf.get(self.car_source, {})
            if not self.car_status and len(self.bridge_tf) == 1:
                edges = next(iter(self.bridge_tf.values()))
            bridge = dict(status=status, mapFromDroneMap=edges.get("drone_map"), mapFromCarMap=edges.get("car_map")) if self.car_status or self.bridge_tf else None
            result = dict(
                tetherEndpoints=self.tether_points if now-self.tether_points_at <= .5 else None,
                winch=self.winch if now - self.winch_at <= 1.5 else None, carBridge=bridge,
                epoch=self.epoch, localMap=local_map, mapKey=self.map_key, mapId=self.map_path.parent.name if self.map_path else None,
                mapError=self.map_error, relocation=self.relocation[2] if now - self.relocation[0] <= 2.5 else "WAITING",
                aligned=aligned, pose=observed or (self.pose if aligned and fresh_pose else None),
                poseSource=observer or (self.source if aligned and fresh_pose else None),
                dllComparison=comparison, ywlReason=ywl_reason,
                executor=state, cloudId=cloud[0] if cloud else 0,
                cloudCount=cloud[3] if cloud else 0,
                planId=plan["id"] if plan else 0, pending=plan["pending"] if plan else False,
                trailId=self.trail[-1][0] if self.trail else 0, trailReset=trail_reset,
                trail=[item[2] for item in self.trail if item[0] > trail_id],
                stackHealth=self._stack_health(now, aligned, state),
            )
            self.live_snapshot(result, now)
            if cloud and cloud[0] != cloud_id:
                result["cloud"] = cloud[2]
            if plan and plan["id"] != plan_id:
                result["plan"] = plan["points"]
            return result

    def map_payload(self, key):
        with self.map_lock:
            with self.lock:
                if not self.map_key or self.map_key != key:
                    return None
                path = self.map_path
            if self.map_cache and self.map_cache[0] == key:
                return self.map_cache[1]
            metadata, raw = display_map(path)
            header = json.dumps(metadata, separators=(",", ":")).encode()
            payload = len(header).to_bytes(4, "little") + header + raw
            self.map_cache = key, payload
            return payload


def start_status_bridge():
    try:
        from drone_status import Bridge
        bridge = Bridge(os.environ.get("ROS_MASTER_URI", "http://127.0.0.1:11311"))
        bridge.run_id = rospy.get_param("/run_id", None)
        bridge.subscribe()
        threading.Thread(target=bridge.poll_loop, daemon=True).start()
        return bridge
    except (ImportError, OSError, AttributeError, rospy.ROSException) as error:
        rospy.logwarn("warehouse monitor: board status unavailable: %s", error)
        return None


def server(port, monitor, frontend, telemetry_only=False):
    class Handler(BaseHTTPRequestHandler):
        def reply(self, payload, kind, code=200):
            self.send_response(code)
            self.send_header("Content-Type", kind)
            self.send_header("Content-Length", str(len(payload)))
            self.send_header("Cache-Control", "no-store")
            self.send_header("X-Content-Type-Options", "nosniff")
            self.send_header("Content-Security-Policy", "default-src 'none'; script-src 'self'; style-src 'self'; connect-src 'self'; img-src 'self' data:; frame-ancestors 'none'")
            self.end_headers()
            self.wfile.write(payload)

        def do_GET(self):
            host = self.headers.get("Host", "").split(":")[0].lower()
            if host not in {"localhost", "127.0.0.1"}:
                self.send_error(403)
                return
            url = urlsplit(self.path)
            query = parse_qs(url.query)
            static = {"/": ("index.html", "text/html; charset=utf-8"),
                      "/monitor.js": ("monitor.js", "text/javascript; charset=utf-8"),
                      "/console.css": ("console.css", "text/css; charset=utf-8"),
                      "/scene.css": ("scene.css", "text/css; charset=utf-8"),
                      "/monitor.css": ("monitor.css", "text/css; charset=utf-8")}
            try:
                if not telemetry_only and url.path in static:
                    name, kind = static[url.path]
                    payload = (frontend / name).read_bytes()
                    if name == "index.html":
                        payload = payload.replace(b'data-mode="online"', b'data-mode="board"', 1)
                        payload = b"\n".join(line for line in payload.splitlines() if b"data-desktop" not in line)
                    self.reply(payload, kind)
                elif url.path == "/telemetry":
                    self.reply(json.dumps(monitor.snapshot(query, telemetry_only), separators=(",", ":"), allow_nan=False).encode(),
                               "application/json")
                elif telemetry_only and url.path == "/status":
                    status = self.server.drone_status
                    if status is None:
                        self.send_error(503)
                        return
                    self.reply(json.dumps(status.snapshot(), ensure_ascii=False, allow_nan=False).encode(),
                               "application/json; charset=utf-8")
                elif not telemetry_only and url.path == "/map":
                    payload = monitor.map_payload(query.get("key", [""])[0])
                    if payload is None:
                        self.send_error(404)
                    else:
                        self.reply(payload, "application/octet-stream")
                else:
                    self.send_error(404)
            except (BrokenPipeError, ConnectionResetError):
                pass
            except (ValueError, OSError, KeyError) as exc:
                rospy.logwarn_throttle(5, "monitor HTTP %s: %s", url.path, exc)
                self.send_error(400 if url.path == "/telemetry" else 500)

        def log_message(self, *_):
            pass

    http = ThreadingHTTPServer(("127.0.0.1", port), Handler)
    http.drone_status = None
    return http


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", type=int, default=8765)
    parser.add_argument("--maps", type=Path, default=Path.home() / "test_data/mapping")
    parser.add_argument("--telemetry-only", action="store_true")
    parser.add_argument("--board-status", action="store_true")
    parser.add_argument("--stop-on-stdin-close", action="store_true")
    args = parser.parse_args(rospy.myargv()[1:])
    monitor = Monitor(args.maps)
    with server(args.port, monitor, Path(__file__).resolve().parent / "web", args.telemetry_only) as http:
        rospy.init_node("warehouse_monitor", anonymous=True, disable_rosout=True)
        monitor.subscribe()
        if args.board_status:
            http.drone_status = start_status_bridge()
        if args.stop_on_stdin_close:
            def watch_stdin():
                while sys.stdin.buffer.read(8192):
                    pass
                rospy.signal_shutdown("desktop connection closed")

            threading.Thread(target=watch_stdin, daemon=True).start()
        http.timeout = .5
        print("只读仓库监看 http://127.0.0.1:%d/" % args.port, flush=True)
        while not rospy.is_shutdown():
            http.handle_request()


if __name__ == "__main__":
    main()
