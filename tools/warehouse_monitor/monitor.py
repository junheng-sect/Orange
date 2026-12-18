#!/usr/bin/env python3
"""Read ROS navigation telemetry and serve a loopback-only browser viewer."""
import argparse
import base64
from collections import deque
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
from geometry_msgs.msg import PoseStamped, TransformStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage
from traj_utils.msg import Bspline

from orange_gates import LIMITS

from recording_status import module_quality
# serve.sh 以脚本路径运行，从当前检出加载与任务一致的 UAV 工具。
sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from tools.warehouse_common.map_cloud import display_map, sample
from tools.uav.camera_scan_health import CameraScanTelemetry, SERVICES as SCAN_SERVICES
from tools.uav.math_util import Spline, rotation
from live_topics import LiveTopics
import dll_drift


MAP_FRESH = 1.25
POSE_FRESH = .8
CLOUD_FRESH = 1.25
TRAIL_LENGTH = 4800


def xyz(p):
    return [p.x, p.y, p.z]


def xyzw(q):
    return np.array([q.x, q.y, q.z, q.w], dtype=float)


def quaternion(value):
    q = np.asarray(value, dtype=float)
    # 保留原始 TF / 定位消息的单位四元数校验，不能先归一化再检查。
    if q.shape != (4,) or not np.isfinite(q).all() or abs(q @ q - 1.) > .002:
        raise ValueError("invalid unit quaternion")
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
        self.poses = {}
        self.source = None
        self.pose = None
        self.trail = deque(maxlen=TRAIL_LENGTH)
        self.drift = dll_drift.Comparison()
        self.cloud = None
        self.cloud_at = 0
        self.aligned = False
        self.subs = []
        self.ugv_status = None
        self.ugv_status_at = 0.
        self.site_snapshot = None
        self.bridge_tf = {}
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
            ("/uav_reloc/result", String, self.on_result, {}),
            ("/uav_reloc/status", String, self.on_relocation, {}),
            ("/tf", TFMessage, self.on_tf, {}),
            ("/tf_static", TFMessage, self.on_mount, {}),
            ("/fastlio/odom_world", Odometry, self.on_pose, {"callback_args": "fastlio"}),
            (dll_drift.BASE, PoseStamped, None, {}),
            (dll_drift.DLL, PoseStamped, None, {}),
            (dll_drift.EDGE, TransformStamped, None, {}),
            (dll_drift.HEALTH, DiagnosticArray, None, {}),
            (dll_drift.MODE, String, None, {}),
            (dll_drift.NAV_MODE, String, None, {}),
        ]
        topics.extend(self.live_subscriptions())
        topics.extend([("/uav/odom", Odometry, self.on_pose, {"callback_args":"uav"}),
                       ("/uav/_ego/cloud", PointCloud2, self.on_cloud, {"buff_size": 4 * 1024 * 1024}),
                       ("/uav/_ego/bspline", Bspline, self.on_uav_plan, {})])
        from map_manager.msg import MapStatus, FrameStatus, SiteConfig
        from ugv_bridge.msg import UGVStatus
        topics.append(("/ugv/status", UGVStatus, self.receive_live, {"callback_args":"/ugv/status"}))
        topics.append(("/map/site_config", SiteConfig, self.on_site, {}))
        topics.append(("/map/frame_status", FrameStatus, self.receive_live, {"callback_args":"/map/frame_status"}))
        topics.append(("/map/status", MapStatus, self.on_ugv_status, {}))
        topics.append(("/rc_record/status", String, self.on_rc_status, {}))
        topics.append(("/rc_record/health", String, self.on_rc_health, {}))
        topics.append(("/rc_record/bag_path", String, self.on_rc_bag_path, {}))
        topics.append(("/rc_record/session", String, self.on_rc_session, {}))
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
        for key in ('spline', '/uav/goal', '/uav/align_goal', '/uav/follow_pose'):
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
            with self.lock:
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
            if (tf.header.frame_id, tf.child_frame_id) == ("uav_map", "uav_odom"):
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

    def on_site(self, msg):
        with self.lock:
            if self.site_snapshot is not None and self.site_snapshot.session_id != msg.session_id:
                self.ugv_status = None
                self.live.clear()
            self.site_snapshot = msg

    def on_ugv_status(self, msg):
        status = dict(ready=msg.ready, online=bool(msg.actual_ugv_map_id), map_id=msg.actual_ugv_map_id,
                      floor_id=msg.actual_ugv_floor_id, actual_uav_map=msg.actual_uav_map,
                      map_ok=msg.actual_ugv_map_id == msg.expected_ugv_map_id and
                             msg.actual_ugv_floor_id == msg.expected_ugv_floor_id,
                      valid=msg.ugv_ready, why=msg.why, uav_map=msg.expected_uav_map,
                      uav_map_ok=msg.uav_ready, site_id=msg.site_id,
                      site_signature=msg.site_signature, session_id=msg.session_id)
        with self.lock:
            if self.site_snapshot is not None:
                if (msg.session_id != self.site_snapshot.session_id or
                        msg.site_signature != self.site_snapshot.site_signature):
                    return
                if self.site_snapshot.has_ugv_map:
                    status['ugv_base_height'] = self.site_snapshot.ugv_base_height
            self.ugv_status, self.ugv_status_at = status, time.monotonic()

    def on_mount(self, msg):
        edges = {}
        for tf in msg.transforms:
            parent, child = tf.header.frame_id.lstrip("/"), tf.child_frame_id.lstrip("/")
            if parent == "map" and child in ("uav_map", "ugv_map"):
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

    def on_pose(self, msg, source):
        expected = "uav_control" if source == "uav" else "uav_base"
        if (msg.header.frame_id, msg.child_frame_id) != ("uav_odom", expected):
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
            if not self.trail or now - self.trail[-1][1] >= .095:
                self.trail.append((self.next_id(), now, world.tolist()))

    def on_cloud(self, msg):
        if msg.header.frame_id != "uav_odom":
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

    def _stack_health(self, now, aligned):
        fastlio = self.poses.get("fastlio")
        fusion_ok = bool(fastlio and now - fastlio[0] <= 1.2)
        reloc_at, reloc_valid, reloc_state = self.relocation
        reloc_fresh = now - reloc_at <= 2.5
        reloc_ok = bool(reloc_fresh and reloc_valid and aligned)
        ugv_st = self.ugv_status if now - self.ugv_status_at <= LIMITS['bridge']['stale_s'] else None
        frames = self.sample_live('/map/frame_status', now, LIMITS['bridge']['stale_s'])
        frame_ok = bool(frames and frames.configured and frames.uav_pose_valid and
                        (not self.site_snapshot or (frames.session_id == self.site_snapshot.session_id
                         and frames.site_signature == self.site_snapshot.site_signature and
                         (not self.site_snapshot.has_ugv_map or (frames.ugv_pose_valid and frames.ugv_twist_valid)))))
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
        # 底座未启动时没有 /map/status，车图只能从常驻车桥回读。
        ttl = LIMITS["bridge"]["stale_s"]
        car = self.sample_live("/ugv/status", now, ttl)
        actual, remaining = None, 0.
        if car and car.ws_connected and car.map_id and car.floor_id:
            age = rospy.get_time() - car.header.stamp.to_sec()
            if -LIMITS["localization"]["future_s"] <= age <= ttl:
                remaining = ttl - max(age, now - self.live["/ugv/status"][0])
                actual = dict(mapId=car.map_id, floorId=car.floor_id, generation=car.connection_gen)
        return dict(
            actualMap=actual, mapFreshFor=remaining,
            fusion=dict(ok=fusion_ok, state="READY" if fusion_ok else "WAITING",
                        detail="里程计新鲜" if fusion_ok else "等待 /fastlio/odom_world"),
            reloc=dict(ok=reloc_ok, state=reloc_state if reloc_fresh else "WAITING",
                       mapId=self.map_path.parent.name if self.map_path else None,
                       confirmed=bool(self.solution is not None),
                       detail=(f"已对齐 {self.map_path.parent.name}" if reloc_ok and self.map_path
                               else ("已重定位待对齐" if reloc_fresh and reloc_valid else "等待重定位"))),
            tf_bridge=dict(ok=frame_ok, detail="坐标有效" if frame_ok else
                           (frames.why if frames and frames.why else "等待坐标桥")),
            map_manager=dict(status=ugv_st, ok=bool(ugv_st and ugv_st.get("ready")), online=bool(ugv_st),
                            mapOk=bool(ugv_st and ugv_st.get("map_ok")),
                            detail=("车机已对齐" if ugv_st and ugv_st.get("ready")
                                    else (ugv_st.get("why") if ugv_st and ugv_st.get("why") else "等待小车状态"))),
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
            camera_scan=self.camera_scan_health(now),
        )

    def on_uav_plan(self, msg):
        now = time.monotonic()
        with self.lock:
            if not self.valid_alignment(now):
                return
            solution = self.solution
        try:
            if msg.order != 3 or not math.isfinite(msg.start_time.to_sec()):
                raise ValueError("invalid cubic B-spline header")
            spline = Spline([xyz(p) for p in msg.pos_pts], msg.knots)
            limits = LIMITS["navigation"]
            if not limits["spline_min_s"] < spline.duration < limits["spline_max_s"]:
                raise ValueError("invalid spline duration")
            count = max(2, min(1200, math.ceil(spline.duration * 25) + 1))
            positions = np.array([spline(t)[0] for t in np.linspace(0, spline.duration, count)])
            q, offset = solution
            encoded = floats(positions @ rotation(q).T + offset)
        except (ValueError, TypeError) as exc:
            rospy.logwarn_throttle(5, "monitor B-spline: %s", exc)
            return
        with self.lock:
            if self.solution is not solution or not self.valid_alignment(time.monotonic()):
                return
            plan = dict(id=self.next_id(), points=encoded, pending=False)
            self.live["spline"] = (now, plan, None)

    def snapshot(self, query, local_map=False):
        epoch = query.get("epoch", [""])[0]
        cursors = [int(query.get(key, ["0"])[0]) for key in ("trail", "cloud", "plan")]
        now = time.monotonic()
        with self.lock:
            aligned = self.valid_alignment(now)
            if not aligned and (self.aligned or self.cloud or "spline" in self.live):
                self.clear_motion()
            comparison = None
            if self.dll_mode():
                comparison = self.drift.live(rospy.Time.now().to_nsec(), aligned, time.monotonic_ns())
            same_epoch = epoch == self.epoch
            trail_id, cloud_id, plan_id = cursors if same_epoch else (0, 0, 0)
            fresh_pose = bool(self.pose and self.source in self.poses
                              and now - self.poses[self.source][0] <= POSE_FRESH)
            cloud = self.cloud if aligned and self.cloud and now - self.cloud[1] <= CLOUD_FRESH else None
            state = self.sample_live("/uav/state", now) or ""
            plan = self.sample_live("spline", now, math.inf) if aligned and state == "MOVING" else None
            trail_reset = bool(trail_id and self.trail and trail_id < self.trail[0][0])
            status = self.ugv_status if now - self.ugv_status_at <= LIMITS['bridge']['stale_s'] else None
            edges = self.bridge_tf.get('/tf_bridge', {})
            if not edges and len(self.bridge_tf) == 1:
                edges = next(iter(self.bridge_tf.values()))
            bridge = dict(status=status, mapFromUavMap=edges.get("uav_map"), mapFromUgvMap=edges.get("ugv_map")) if self.ugv_status or self.bridge_tf else None
            result = dict(
                ugvBridge=bridge,
                epoch=self.epoch, localMap=local_map, mapKey=self.map_key, mapId=self.map_path.parent.name if self.map_path else None,
                mapError=self.map_error, relocation=self.relocation[2] if now - self.relocation[0] <= 2.5 else "WAITING",
                aligned=aligned, pose=self.pose if aligned and fresh_pose else None,
                poseSource=self.source if aligned and fresh_pose else None,
                dllComparison=comparison,
                executor=state, cloudId=cloud[0] if cloud else 0,
                cloudCount=cloud[3] if cloud else 0,
                planId=plan["id"] if plan else 0, pending=plan["pending"] if plan else False,
                trailId=self.trail[-1][0] if self.trail else 0, trailReset=trail_reset,
                trail=[item[2] for item in self.trail if item[0] > trail_id],
                stackHealth=self._stack_health(now, aligned),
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
        from uav_status import Bridge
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
                      "/view.css": (frontend.parents[1] / "warehouse_common/view.css", "text/css; charset=utf-8"),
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
                    status = self.server.uav_status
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
    http.uav_status = None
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
            http.uav_status = start_status_bridge()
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
