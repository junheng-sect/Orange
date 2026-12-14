"""Run one monitored, forward-only M65 leg. Defaults to a read-only preflight."""

import argparse
import json
import math
import os
from pathlib import Path
import secrets
import signal
import sys
import time

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [
    str(ROOT / p)
    for p in ("scripts/nav_test", "src/navigation/orange_gates/src",
              "src/navigation/car_motion/src", "src/localization/car_bridge/src")
]
from orange_gates import DIGEST, LIMITS
from car_bag_recorder import _StdlibWebSocket, parse_car_endpoint
from car_motion import track
from car_motion.m65_core import (
    clearance,
    custom_path_msg,
    map_obstacles,
    pose_msg,
    pose_xyyaw,
    rotate,
    same_path,
    scan_points,
    wrap,
)
from simulate import routes

CAR = LIMITS["car"]
STATUS, PATH, HEART, STOP = ["/orange_pnc/" + name for name in ("status", "path", "heartbeat", "stop")]
NAV, ODOM, POSE, SCAN = "/navigation_status", "/raw_odom", "/tracked_pose", "/scan"
VEL, NVEL, VENDOR, GOAL = "/cmd_vel", "/navi_cmd_vel", "/custom_path", "/move_base_simple/goal"
TASK, ESTOP, CHARGE, LOC = [
    "/androidmsg_" + s + "status" for s in ("navigation", "emergency", "charge", "location")
]
TOPICS = [
    STATUS,
    PATH,
    NAV,
    ODOM,
    POSE,
    SCAN,
    VEL,
    NVEL,
    VENDOR,
    GOAL,
    TASK,
    ESTOP,
    CHARGE,
    LOC,
    "/driver_info",
    "/current_floormap",
    "/map",
    "/map_status",
    "/navi_stop",
    "/task_op",
    "/wall_update",
    "/location_status",
    "/camera01_scan",
    "/camera02_scan",
]
clock = time.monotonic


def check(ok, why):
    if not ok:
        raise RuntimeError(why)


def mirrored(manual, stamp, v, w, previous=None):
    zeroing = any(abs(t - stamp) < 0.12 and cv == 0 and cw == 0 for t, cv, cw in manual)
    if (
        previous
        and zeroing
        and stamp - previous[0] < 0.12
        and abs(v) + abs(w) < abs(previous[1]) + abs(previous[2])
    ):
        if any(abs(v - k * previous[1]) < 1e-6 and abs(w - k * previous[2]) < 1e-6 for k in (0.5, 0.25)):
            return True
    nearby = [(cv, cw) for t, cv, cw in manual if abs(t - stamp) < 0.12]
    if previous and stamp - previous[0] < 0.12:
        if abs(w) + 1e-5 < abs(previous[2]):
            nearby.append((0.0, previous[2]))
        if v + 1e-5 < previous[1]:
            nearby.append((previous[1], 0.0))
    if nearby and (
        0 <= v <= max(a for a, b in nearby) + 1e-6
        and min(0, min(b for a, b in nearby)) - 1e-6 <= w <= max(0, max(b for a, b in nearby)) + 1e-6
    ):
        return True
    factors = (1.0, 0.5, 0.25) if zeroing else (1.0,)
    return any(
        abs(stamp - t) < 0.12 and abs(v - factor * cv) < 1e-6 and abs(w - factor * cw) < 1e-6
        for t, cv, cw in manual
        for factor in factors
    )


def project(route, p, progress):
    delta = np.diff(route[:, :2], axis=0)
    ds = np.linalg.norm(delta, axis=1)
    s = np.r_[0.0, ds.cumsum()]
    lo, hi = max(0.0, progress - 0.10), min(s[-1], progress + 0.22)
    j = np.where((s[1:] >= lo) & (s[:-1] <= hi))[0]
    f = np.sum((p[:2] - route[j, :2]) * delta[j], axis=1) / ds[j] ** 2
    f = np.clip(f, np.maximum(0, (lo - s[j]) / ds[j]), np.minimum(1, (hi - s[j]) / ds[j]))
    d = np.linalg.norm(p[:2] - route[j, :2] - f[:, None] * delta[j], axis=1)
    k = d.argmin()
    i = j[k]
    heading = route[i, 2] + f[k] * wrap(route[i + 1, 2] - route[i, 2])
    return max(progress, s[i] + ds[i] * f[k]), d[k], wrap(p[2] - heading), s[-1]


class Run:
    def __init__(self, a):
        self.a = a
        self.file = (a.out / "telemetry.jsonl").open("x", buffering=1)
        self.ws = _StdlibWebSocket(*parse_car_endpoint(a.endpoint), timeout=2.0)
        self.ws.sock.settimeout(0.4)
        self.latest, self.stamps, self.ages = {}, {}, {}
        self.armed = self.echo = self.moved = self.active = self.done = False
        self.session = a.key + "-" + secrets.token_hex(6)
        self.quiet = self.stable = self.anchor = None
        self.peak_v = self.peak_w = 0.0
        self.s = 0.0
        self.status = {}
        self.nav_enabled = False
        self.samples = []
        self.sent = self.last_ack = self.last_event = None
        self.idle_since = clock()
        self.grid = self.laser = self.p = None
        self.v = self.w = 0.0
        self.clear_catalog = False
        self.manual = []
        self.relay = []
        self.previous_relay = None
        self.hold = self.correcting = self.dropped = False
        self.results = dict(mode=a.mode, route=a.route, speed=a.speed, success=False, stopped=False,
                            thresholds_sha256=DIGEST)
        self.send(op="call_service", service="/get_maps", args={}, id="catalog")
        for topic in TOPICS:
            self.send(op="subscribe", topic=topic, queue_length=1, throttle_rate=75 if topic == SCAN else 0)

    def record(self, k, v):
        self.file.write(json.dumps([clock(), k, v], separators=(",", ":")) + "\n")

    def send(self, **msg):
        self.ws.send(json.dumps(msg, allow_nan=False))

    def publish(self, topic, m):
        self.record("tx:" + topic, m)
        self.send(op="publish", topic=topic, msg=m)

    def poll(self, stopping=False):
        msg = json.loads(self.ws.recv())
        now = clock()
        if msg.get("id") == "catalog" and msg.get("op") == "service_response":
            data = json.loads(msg["values"]["message"])
            self.clear_catalog = any(
                str(m.get("mapId")) == track.MAP_ID
                and str(f.get("floorId")) == track.FLOOR_ID
                and m.get("shapeAreas") == []
                for f in data["floors"]
                for m in f["maps"]
            )
            self.record("no_virtual_walls", self.clear_catalog)
        if msg.get("op") != "publish":
            return
        topic, m = msg["topic"], msg["msg"]
        self.record(topic, m)
        if stopping and topic not in (POSE, ODOM, STATUS, NAV, VEL, NVEL):
            return
        if topic in (POSE, ODOM, SCAN):
            st = m["header"]["stamp"]
            stamp = st["secs"] + st["nsecs"] * 1e-9
            if self.stamps.get(topic) == stamp:
                return
            delay = now - stamp
            self.ages[topic] = min(delay, self.ages.get(topic, delay))
            if (
                stamp < self.stamps.get(topic, 0)
                or delay - self.ages[topic] > 0.35
                or (topic in self.latest and now - self.latest[topic][0] > 0.4)
            ):
                self.quiet = self.stable = None
                if self.armed and not stopping:
                    raise RuntimeError("feedback_gap " + topic)
            self.stamps[topic] = stamp
        self.latest[topic] = (now, m)
        if topic == POSE:
            check(m["header"]["frame_id"].strip("/") == "map", "pose frame")
            self.p = np.array(pose_xyyaw(m))
            check(np.isfinite(self.p).all(), "pose")
            if (
                self.anchor is None
                or np.linalg.norm(self.p[:2] - self.anchor[:2]) > CAR["rest_pose_m"]
                or abs(wrap(self.p[2] - self.anchor[2])) > math.radians(CAR["rest_yaw_deg"])
            ):
                self.anchor = self.p.copy()
                self.stable = now
            if self.armed and not stopping:
                self.s, c, h, self.length = project(self.route, self.p, self.s)
                self.samples.append([stamp, *self.p, self.s, c, h, self.correcting])
                check(c <= CAR["lap_cross_m"] and abs(h) <= math.radians(CAR["lap_yaw_deg"]),
                      "cross or yaw %.3f %.3f" % (c, h))
        elif topic == ODOM:
            t = m["twist"]["twist"]
            self.v = t["linear"]["x"]
            self.w = t["angular"]["z"]
            check(math.isfinite(self.v + self.w), "odom")
            if abs(self.v) > CAR["rest_speed_mps"] or abs(self.w) > CAR["rest_yaw_rate_radps"]:
                self.quiet = None
                if self.armed:
                    self.moved = True
            elif self.quiet is None:
                self.quiet = now
            self.peak_v = max(self.peak_v, abs(self.v))
            self.peak_w = max(self.peak_w, abs(self.w))
        elif topic == SCAN:
            self.laser = scan_points(m)
        elif topic == "/map":
            track.check_grid(m)
            self.grid = map_obstacles(m)
        elif topic == STATUS:
            st = json.loads(m["data"])
            self.status = st
            if self.armed and st.get("id") == self.session and not stopping:
                check(st.get("thresholds_sha256") == DIGEST, "controller threshold mismatch")
                self.last_ack = now
                self.hold = st["state"] == "HELD"
                if st["state"] in ("TRACKING", "HELD"):
                    self.active = True
                if st["state"] == "ARRIVED":
                    self.done = True
                if self.dropped and st["state"] == "FAULT" and st["reason"] == "heartbeat":
                    if "watchdog_s" in self.results:
                        return
                    self.results["watchdog_s"] = now - self.dropped
                    check(now - self.dropped < 0.65, "watchdog too slow")
                    return
                check(st["state"] not in ("FAULT", "REJECTED"), str(st))
                check(st["drive"] == (self.a.mode == "orange"), "output changed")
                if self.echo and not self.dropped and not self.done and self.a.mode in ("orange", "shadow"):
                    self.publish(HEART, {"data": self.session + " " + str(st["seq"])})
        elif topic == NAV:
            self.nav_enabled = m["status"] == 1
            if self.armed and not stopping:
                check(self.a.mode == "vendor", "vendor conflict")
                if self.nav_enabled:
                    self.active = True
                elif m["status"] == 2 and self.active:
                    self.done = True
                else:
                    raise RuntimeError("vendor status " + str(m))
        elif topic in (VEL, NVEL):
            v, w = m["linear"]["x"], m["angular"]["z"]
            if topic == VEL and v == 0 and w == 0 and self.armed:
                self.manual.append((now, 0.0, 0.0))
            if abs(v) + abs(w) > 1e-6:
                self.idle_since = now
                if self.armed and not stopping:
                    if self.a.mode == "orange":
                        # rosbridge can deliver the driver's echo before the originating command.
                        if topic == VEL:
                            self.manual.append((now, v, w))
                        else:
                            self.relay.append((now, v, w))
                    else:
                        check(self.a.mode == "vendor" and topic == NVEL, "competing velocity")
                    check(abs(v) <= 0.18 and abs(w) <= 0.55, "command speed")
        elif topic in (VENDOR, PATH, GOAL, "/task_op", "/navi_stop", "/wall_update"):
            if self.armed and not stopping:
                if self.dropped and (topic, m.get("data")) in (("/navi_stop", 5), ("/task_op", 4)):
                    return  # stop-only phase, require heartbeat fault and rest independently
                if self.correcting and topic == GOAL:
                    check(
                        not self.echo and np.linalg.norm(np.array(pose_xyyaw(m))[:2] - self.p[:2]) < 0.05,
                        "goal conflict",
                    )
                else:
                    check(
                        topic == self.control and not self.echo and same_path(self.message, m),
                        "conflict " + topic,
                    )
                self.echo = True
            elif topic in (VENDOR, PATH, GOAL):
                self.idle_since = now

    def stopped(self):
        return (
            self.quiet is not None
            and self.stable is not None
            and min(self.latest[t][0] for t in (POSE, ODOM)) - max(self.quiet, self.stable) >= CAR["stopped_s"]
            and clock() - min(self.latest[t][0] for t in (POSE, ODOM)) < 0.35
            and not self.nav_enabled
        )

    def validate(self, pre=False):
        now = clock()
        check(now - self.latest[SCAN][0] <= CAR["scan_timeout_s"], "stale " + SCAN)
        for topic in [POSE, ODOM, "/driver_info"]:
            check(now - self.latest[topic][0] < 0.4, "stale " + topic)
        for t, val in [(ESTOP, 32), (CHARGE, 41), (LOC, 10), ("/map_status", 0)]:
            check(self.latest[t][1]["data"] == val, t)
        if "/location_status" in self.latest:
            check(self.latest["/location_status"][1]["data"] in (3, 13), "location")
        f = self.latest["/current_floormap"][1]
        check(
            str(f["mapId"]) == track.MAP_ID and str(f["floorId"]) == track.FLOOR_ID and self.clear_catalog,
            "site",
        )
        d = self.latest["/driver_info"][1]
        check(
            d["MotorInitStatus"] == 1
            and d["Power"] >= 20
            and all(
                d[k] == 0
                for k in "EmergencyStatus MotorEnabled ChargeStatus Shutdown LeftAlarm RightAlarm MoveAlarm StopAlarm".split()
            ),
            "driver",
        )
        allowed = (2, 83) if pre or self.a.mode != "vendor" else (1, 2, 83)
        check(now - self.latest[TASK][0] < 2.5 and self.latest[TASK][1]["data"] in allowed, "manager")
        check(abs(self.v) <= 0.20 and abs(self.w) <= 0.55 and self.v >= -0.035, "speed")
        if pre:
            check(self.stopped() and now - self.idle_since >= 2, "not stopped")
            check(self.grid is not None, "grid")
            if self.a.mode in ("orange", "shadow"):
                check(
                    now - self.latest[STATUS][0] < 0.35
                    and self.status.get("thresholds_sha256") == DIGEST
                    and self.status["drive"] == (self.a.mode == "orange")
                    and not self.status["ready"]
                    and self.status["stopped"]
                    and self.status["state"] in ("IDLE", "ARRIVED"),
                    str(self.status),
                )
        if not pre and self.a.mode == "orange":
            while self.relay and now - self.relay[0][0] > 0.12:
                stamp, v, w = self.relay.pop(0)
                check(
                    mirrored(self.manual, stamp, v, w, self.previous_relay), "unmatched navigation velocity"
                )
                self.previous_relay = (stamp, v, w)
            self.manual = [m for m in self.manual if now - m[0] < 0.4]
        if not pre and self.a.mode in ("orange", "shadow"):
            timeout = CAR["feedback_gap_s"] if self.last_ack else CAR["action_sync_s"]
            check(now - (self.last_ack or self.sent) <= timeout, "pnc ack timeout")
        if not pre and self.a.mode == "shadow":
            check(not self.moved, "motion in shadow")

    def prepare(self):
        start = clock()
        while clock() - start < 4.0:
            self.poll()
        self.validate(True)
        a = self.a
        if a.route in ("alignP", "alignQ"):
            goal = track.START if a.route == "alignP" else track.Q
            check(
                a.mode == "vendor"
                and np.linalg.norm(goal[:2] - self.p[:2]) <= 0.05
                and math.pi / 36 < abs(wrap(goal[2] - self.p[2])) <= math.pi / 6,
                "heading-only guard",
            )
            self.route = track.POINTS[:70] if a.route == "alignQ" else track.POINTS[69:]
            self.s = np.linalg.norm(np.diff(self.route[:, :2], axis=0), axis=1).sum()
            self.correcting = True
        elif a.route == "probe":
            self.route = np.array(
                [
                    [*tuple(self.p[:2] + rotate([s, 0], self.p[2])), self.p[2]]
                    for s in np.linspace(0, a.distance, max(6, math.ceil(a.distance / 0.03) + 1))
                ]
            )
        elif a.route in ("toP", "toQ"):
            goal = track.START if a.route == "toP" else track.Q
            gap = float(np.linalg.norm(goal[:2] - self.p[:2]))
            check(0.08 <= gap <= 1.35, "P distance")
            n = math.ceil(gap / 0.025) + 1
            t = np.linspace(0, 1, n)
            start = self.p[:2]
            end = goal[:2]
            u = gap * np.array([math.cos(self.p[2]), math.sin(self.p[2])])
            v = gap * np.array([math.cos(goal[2]), math.sin(goal[2])])
            xy = (
                np.outer(2 * t**3 - 3 * t**2 + 1, start)
                + np.outer(t**3 - 2 * t**2 + t, u)
                + np.outer(-2 * t**3 + 3 * t**2, end)
                + np.outer(t**3 - t**2, v)
            )
            deriv = (
                np.outer(6 * t * t - 6 * t, start)
                + np.outer(3 * t * t - 4 * t + 1, u)
                + np.outer(-6 * t * t + 6 * t, end)
                + np.outer(3 * t * t - 2 * t, v)
            )
            self.route = np.c_[xy, np.arctan2(deriv[:, 1], deriv[:, 0])]
        elif a.route == "PBCQ":
            self.route = track.POINTS[: track.Q_INDEX + 1]
        elif a.route == "QDAP":
            self.route = track.POINTS[track.Q_INDEX :]
        else:
            self.route = routes(a.outputs)[a.route]
        if not self.correcting:
            check(
                np.linalg.norm(self.route[0, :2] - self.p[:2]) <= 0.05
                and abs(wrap(self.route[0, 2] - self.p[2])) <= math.pi / 36,
                "start mismatch",
            )
        check_path = self.route[-1:, :2] if self.correcting else self.route[:, :2]
        self.results.update(start=self.p.tolist(), reference=self.route.tolist(), site=track.TRACK_ID)
        clearance(np.vstack((self.p[:2], check_path)), self.grid, self.laser, self.p)
        print(
            "preflight",
            a.mode,
            a.route,
            "from",
            self.p,
            "to",
            self.route[-1],
            "nearest lidar",
            np.linalg.norm(self.laser, axis=1).min(),
            flush=True,
        )
        if a.mode == "check":
            return
        self.control = VENDOR if a.mode == "vendor" else PATH
        self.message = custom_path_msg(self.route[:, :2], self.route[:, 2])
        for e in self.message["poseEntrys"]:
            e["point_line_speed"] = a.speed
            if a.mode != "vendor":
                e["session_id"] = self.session
        pubs = {self.control: "map_msgs/PoseEntryList"}
        if a.mode == "vendor":
            pubs[GOAL] = "geometry_msgs/PoseStamped"
        else:
            pubs.update({HEART: "std_msgs/String", STOP: "std_msgs/String"})
        if a.mode != "shadow":
            pubs["/navi_stop"] = "std_msgs/Int16"
        for topic, kind in pubs.items():
            self.send(op="advertise", topic=topic, type=kind)
        start = clock()
        while clock() - start < 0.55:
            self.poll()
        self.validate(True)
        clearance(np.vstack((self.p[:2], check_path)), self.grid, self.laser, self.p)

    def drive(self):
        self.sent = self.last_event = clock()
        self.armed = True
        if self.correcting:
            self.publish(GOAL, pose_msg([*self.p[:2], self.route[-1, 2]]))
        else:
            self.publish(self.control, self.message)
        last = last_check = self.sent
        while True:
            self.poll()
            t = clock()
            self.validate()
            if t - last_check >= 0.09:
                last_check = t
                if self.a.mode == "vendor":
                    arc = np.r_[0.0, np.linalg.norm(np.diff(self.route[:, :2], axis=0), axis=1).cumsum()]
                    clearance(
                        np.vstack((self.p[:2], self.route[arc >= self.s, :2])),
                        self.grid,
                        self.laser,
                        self.p,
                    )
            if t - last >= 2:
                print(
                    "t=%.1f s=%.3f v=%.3f w=%.3f" % (t - self.sent, self.s, self.v, self.w),
                    self.p,
                    flush=True,
                )
                last = t
            elapsed = t - self.sent
            check(elapsed < 44, "timeout")
            if t - self.last_event > 2:
                check(self.echo and self.active, "missing echo/activation")
            if self.a.mode == "shadow" and elapsed >= 2.5:
                check(self.status["v"] > 0 and self.stopped(), "shadow invalid")
                self.results.update(shadow=self.status, success=True)
                return
            if self.a.drop and elapsed >= 1.25 and not self.dropped:
                check(self.active and self.echo and self.moved, "no motion before watchdog test")
                self.dropped = t
            if self.dropped:
                if "watchdog_s" in self.results and self.stopped():
                    self.results["success"] = True
                    return
                check(
                    t - self.dropped < (0.7 if "watchdog_s" not in self.results else 4.0),
                    "watchdog timeout",
                )
            if self.a.interrupt and elapsed >= self.a.interrupt:
                check(self.active and self.echo and self.moved, "no motion before cancel")
                self.results["interrupted"] = True
                return
            if self.done and self.moved and self.echo and self.stopped():
                target = self.route[-1]
                err = float(np.linalg.norm(self.p[:2] - target[:2]))
                yaw = wrap(self.p[2] - target[2])
                if not self.correcting:
                    self.results.update(raw_error=err, raw_yaw_deg=math.degrees(yaw))
                check(err <= 0.05 and self.length - self.s <= 0.05, "missed station")
                if self.a.mode == "vendor" and not self.correcting and abs(yaw) > math.pi / 36:
                    self.last_event = t
                    self.correcting = True
                    self.echo = self.active = self.done = False
                    self.quiet = self.stable = self.anchor = None
                    self.publish(GOAL, pose_msg([*self.p[:2], target[2]]))
                    continue
                check(abs(yaw) <= math.pi / 36, "heading")
                self.results.update(
                    success=True,
                    duration_s=elapsed,
                    error_m=err,
                    yaw_deg=math.degrees(yaw),
                    corrected=self.correcting,
                )
                return

    def recover_stop(self):
        # On a broken link establish a stop-only connection. Never replay the previous goal.
        self.ws.close()
        try:
            self.ws = _StdlibWebSocket(*parse_car_endpoint(self.a.endpoint), timeout=1.0)
            self.ws.sock.settimeout(0.5)
            for t in (POSE, ODOM, NAV, VEL, NVEL, STATUS):
                self.send(op="subscribe", topic=t, queue_length=1)
            self.send(op="advertise", topic="/navi_stop", type="std_msgs/Int16")
            self.anchor = self.quiet = self.stable = None
            self.stamps.clear()
            self.ages.clear()
            start = clock()
            repeats = 0
            while clock() - start < 5:
                if repeats < 3 and clock() - start >= 0.12 * repeats:
                    self.publish("/navi_stop", {"data": 5})
                    repeats += 1
                self.poll(stopping=True)
                if self.stopped() and clock() - self.idle_since > 2:
                    self.results["stopped"] = True
                    return
        except Exception as exc:
            self.results["recovery_error"] = repr(exc)

    def finish(self):
        try:
            if self.armed:
                self.armed = False
                start = clock()
                if not self.results["success"] or self.a.mode == "shadow":
                    if self.a.mode != "vendor":
                        self.publish(STOP, {"data": self.session})
                    if self.a.mode != "shadow":
                        self.publish("/navi_stop", {"data": 5})
                self.anchor = self.quiet = self.stable = None
                while clock() - start < 5:
                    self.poll(stopping=True)
                    if (
                        self.stopped()
                        and clock() - self.idle_since > 2
                        and (self.a.mode != "orange" or self.status.get("stopped"))
                    ):
                        break
                self.results["stop_check_s"] = clock() - start
                if self.results.get("interrupted") and self.stopped():
                    self.results["success"] = True
            self.results["stopped"] = self.stopped() and (
                self.a.mode != "orange" or self.status.get("stopped", False)
            )
        except Exception as exc:
            self.results["stop_error"] = repr(exc)
            self.results["stopped"] = False
            if self.a.mode in ("vendor", "orange"):
                self.recover_stop()
        finally:
            self.ws.close()
            self.file.close()
            self.results.update(
                peak_v=self.peak_v,
                peak_w=self.peak_w,
                final=self.p.tolist() if self.p is not None else None,
                status=self.status,
            )
            if self.samples:
                np.savetxt(
                    self.a.out / "trace.csv",
                    self.samples,
                    delimiter=",",
                    comments="",
                    header="stamp,x,y,yaw,progress,cross,heading,correction",
                )
                d = np.array(self.samples)
                if np.any(d[:, 7] == 0):
                    self.results.update(
                        p95_cm=np.percentile(d[d[:, 7] == 0, 5], 95) * 100, max_cm=d[:, 5].max() * 100
                    )
            (self.a.out / "result.json").write_text(json.dumps(self.results, indent=2))
            print({k: v for k, v in self.results.items() if k != "reference"}, flush=True)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--mode", choices=["check", "shadow", "orange", "vendor"], default="check")
    p.add_argument(
        "--route",
        choices=["probe", "PBCQ", "QDAP", "S", "ABC", "toP", "toQ", "alignP", "alignQ"],
        default="probe",
    )
    p.add_argument("--distance", type=float, default=0.15)
    p.add_argument("--speed", type=float, default=0.05)
    p.add_argument("--interrupt", type=float)
    p.add_argument("--drop", action="store_true")
    p.add_argument("--out", type=Path, required=True)
    p.add_argument("--outputs", type=Path, default=Path(os.getenv("LOG_ANALYSIS_DIR", ".")) / "outputs")
    p.add_argument("--key", default="")
    p.add_argument("--endpoint", default=os.getenv("CAR_ROSBRIDGE_URL"))
    p.add_argument("--supervised", action="store_true")
    a = p.parse_args()
    if a.mode in ("vendor", "orange") and not a.supervised:
        p.error("requires a supervised, cleared test area")
    if a.mode in ("orange", "shadow") and len(a.key) != 16:
        p.error("missing release session key")
    if not (0.10 <= a.distance <= 1.1 and 0.05 <= a.speed <= 0.15):
        p.error("distance or speed")
    if a.drop and (
        a.mode != "orange" or a.route != "probe" or a.speed != 0.05 or a.distance != 0.15 or a.interrupt
    ):
        p.error("watchdog test only permitted on a 0.05 m/s, 15 cm probe")
    if a.interrupt is not None and (a.mode != "orange" or not 1 <= a.interrupt <= 4):
        p.error("invalid stop test")
    a.out.mkdir(parents=True, exist_ok=False)
    r = Run(a)
    signal.signal(signal.SIGTERM, lambda *_: sys.exit(2))
    try:
        r.prepare()
        if a.mode != "check":
            r.drive()
        else:
            r.results["success"] = True
    except (Exception, KeyboardInterrupt, SystemExit) as e:
        r.results["reason"] = repr(e)
    finally:
        r.finish()
    if not r.results["stopped"]:
        print("未确认停车，请现场急停并独立复核。", file=sys.stderr)
    if not r.results["success"] or not r.results["stopped"] or "stop_error" in r.results:
        sys.exit(1)


if __name__ == "__main__":
    main()
