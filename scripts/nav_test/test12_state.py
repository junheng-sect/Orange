#!/usr/bin/env python3
"""Read-only ROS probes for test12 readiness and navigation task cleanup."""
import argparse
import json
import math
import sys
import time

from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import PoseStamped, TransformStamped, Vector3Stamped
from mavros_msgs.msg import ExtendedState, State
from nav_msgs.msg import Odometry
import rosgraph
import rospy
from std_msgs.msg import String


def fresh(message, seconds=2.5):
    if message is None or message.header.stamp.is_zero():
        return False
    return -0.05 <= (rospy.Time.now() - message.header.stamp).to_sec() <= seconds


def valid_pose(pose):
    p, q = pose.position, pose.orientation
    values = (p.x, p.y, p.z, q.x, q.y, q.z, q.w)
    return all(map(math.isfinite, values)) and abs(sum(x*x for x in values[3:]) - 1) < 0.02


def decode(message):
    try:
        result = json.loads(message.data) if message else {}
        return result if isinstance(result, dict) else {}
    except ValueError:
        return {}

def dll_ready(samples):
    pose = samples.get("/dll_localization/pose")
    correction = samples.get("/dll_localization/correction")
    diagnostics = samples.get("/dll_localization/status")
    if not (fresh(pose, .5) and fresh(correction, .5) and fresh(diagnostics, 1.5)):
        return False
    if (pose.header.frame_id != "drone_map" or correction.header.frame_id != "drone_map"
            or correction.child_frame_id != "drone_odom" or pose.header.stamp != correction.header.stamp
            or not valid_pose(pose.pose)):
        return False
    for status in diagnostics.status:
        if status.name == "fastlio_dll" and status.message == "TRACKING" and status.level == 0:
            fields = {item.key: item.value for item in status.values}
            try:
                age = (pose.header.stamp.to_nsec() - int(fields["accepted_stamp_ns"])) / 1e9
            except (KeyError, ValueError):
                return False
            return fields.get("local_input") == "fresh" and 0 <= age < 1.5
    return False


def ywl_ready(samples, bootstrap=False):
    topic = "/ywl/bootstrap_odom" if bootstrap else "/ywl/odom"
    odom = samples.get(topic)
    diagnostics = samples.get("/ywl/status")
    if not (fresh(odom, .5) and fresh(diagnostics, .5)
            and odom.header.frame_id == ("ywl_odom" if bootstrap else "drone_map")
            and odom.child_frame_id == "ywl_imu" and valid_pose(odom.pose.pose)
            and odom.header.stamp == diagnostics.header.stamp):
        return False
    if not bootstrap:
        velocity = samples.get("/ywl/velocity")
        if not (fresh(velocity, .5) and velocity.header.frame_id == "drone_map"
                and velocity.header.stamp == odom.header.stamp
                and all(map(math.isfinite, (velocity.vector.x, velocity.vector.y, velocity.vector.z)))):
            return False
    return any(status.name == "ywl_localization"
               and status.message == ("WAITING_INIT" if bootstrap else "TRACKING")
               and status.level == (1 if bootstrap else 0) for status in diagnostics.status)


def check(stage, map_dir):
    if stage == "recorder":
        master = rosgraph.Master("/test12_recorder_probe")
        return any(name.startswith("/outdoor_dll_ywl_record_")
                   for name in dict(master.getSystemState()[1]).get("/mavros/rc/in", []))

    rospy.init_node("test12_state", anonymous=True, disable_signals=True)
    samples = {}

    def receive(message, topic):
        samples[topic] = message

    ground_probe = stage in ("ground", "ground-stop")
    topics = [("/mavros/state", State), ("/mavros/extended_state", ExtendedState)] if ground_probe else {
        "fastlio": [("/fastlio/odom_world", Odometry)],
        "dll": [("/dll_localization/pose", PoseStamped), ("/dll_localization/correction", TransformStamped),
                ("/dll_localization/status", DiagnosticArray)],
        "ywl-bootstrap": [("/ywl/bootstrap_odom", Odometry), ("/ywl/status", DiagnosticArray)],
        "ywl": [("/ywl/odom", Odometry), ("/ywl/velocity", Vector3Stamped), ("/ywl/status", DiagnosticArray)],
        "reloc": [("/drone_reloc/result", String), ("/drone_reloc/status", String),
                  ("/drone_reloc/pose", PoseStamped)],
    }[stage]
    subscribers = [rospy.Subscriber(name, kind, receive, callback_args=name, queue_size=1)
                   for name, kind in topics]

    def ready():
        if ground_probe:
            state = samples.get("/mavros/state")
            ext = samples.get("/mavros/extended_state")
            if stage == "ground-stop":
                return (fresh(state, 2) and state.connected and not state.armed and fresh(ext, 1.5)
                        and ext.landed_state == ExtendedState.LANDED_STATE_ON_GROUND)
            return (fresh(state) and state.connected and not state.armed and state.mode != "OFFBOARD"
                    and fresh(ext) and ext.landed_state == ExtendedState.LANDED_STATE_ON_GROUND)
        if stage == "fastlio":
            odom = samples.get("/fastlio/odom_world")
            return (fresh(odom, 0.5) and odom.header.frame_id == "drone_odom"
                    and odom.child_frame_id == "drone_base" and valid_pose(odom.pose.pose))
        if stage == "dll":
            return dll_ready(samples)
        if stage in ("ywl", "ywl-bootstrap"):
            return ywl_ready(samples, bootstrap=stage == "ywl-bootstrap")
        result = decode(samples.get("/drone_reloc/result"))
        status = decode(samples.get("/drone_reloc/status"))
        pose = samples.get("/drone_reloc/pose")
        stamp = status.get("stamp")
        return (result.get("confirmed") is True and result.get("map") == map_dir
                and status.get("valid") is True and status.get("state") == "LOCALIZED"
                and isinstance(stamp, (int, float)) and math.isfinite(stamp)
                and -0.05 <= rospy.Time.now().to_sec() - stamp <= 2.5
                and fresh(pose, 0.5) and pose.header.frame_id == "drone_map" and valid_pose(pose.pose))

    try:
        deadline = time.monotonic() + (4 if ground_probe else 2)
        while time.monotonic() < deadline:
            if ready():
                return True
            time.sleep(0.05)
        return False
    finally:
        for subscriber in subscribers:
            subscriber.unregister()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("stage", choices=("ground", "ground-stop", "fastlio", "reloc", "recorder", "dll", "ywl", "ywl-bootstrap"))
    parser.add_argument("map_dir", nargs="?")
    args = parser.parse_args()
    if not check(args.stage, args.map_dir):
        if args.stage in ("ground", "ground-stop"):
            print("飞控尚未确认已连接、已着地且已上锁", file=sys.stderr)
        raise SystemExit(1)
