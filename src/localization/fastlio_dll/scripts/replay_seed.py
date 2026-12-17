#!/usr/bin/env python3
"""Derive the confirmed A seed from a private FAST-LIO + gravity replay."""
import argparse
import json
import math
import os
from pathlib import Path
import signal
import socket
import subprocess
import threading
import time

import rosbag
import rosgraph
import roslib.packages
import rospy
from nav_msgs.msg import Odometry
from tf2_msgs.msg import TFMessage

RAW = ("/livox/lidar", "/livox/imu")


def validate_bag(path):
    with rosbag.Bag(str(path)) as bag:
        topics = bag.get_type_and_topic_info().topics
        for name, expected in zip(RAW, ("livox_ros_driver2/CustomMsg", "sensor_msgs/Imu")):
            if name not in topics or topics[name].msg_type != expected:
                raise ValueError(f"missing {expected} on {name}")
        lidar = topics[RAW[0]]
        return {"duration_s": bag.get_end_time() - bag.get_start_time(),
                "lidar_scans": lidar.message_count, "lidar_hz": lidar.frequency,
                "imu_messages": topics[RAW[1]].message_count}


def assert_isolated(master):
    pubs, _, _ = master.getSystemState()
    for topic, nodes in pubs:
        if topic.startswith(("/mavros", "/navigation", "/ego")):
            raise RuntimeError(f"unexpected control publisher {topic}: {nodes}")


class Replay:
    def __init__(self, args):
        self.args = args
        self.launches = []
        self.streams = []

    def spawn(self, name, *command):
        log = (self.args.out / (name + ".log")).open("w")
        self.streams.append(log)
        process = subprocess.Popen(command, start_new_session=True, stdout=log, stderr=subprocess.STDOUT)
        self.launches.append(process)
        return process

    def wait_for(self, predicate, timeout, failure):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            if any(p.poll() is not None for p in self.launches):
                raise RuntimeError("replay child exited before readiness; inspect the run logs")
            try:
                if predicate():
                    return
            except (OSError, rosgraph.MasterException):
                pass
            time.sleep(0.1)
        raise RuntimeError(failure)

    def start_nodes(self, master):
        self.spawn("baseline", "roslaunch", "fast_lio", "mapping_mid360s.launch")
        self.spawn("bridge", "roslaunch", "fastlio_gravity_bridge", "gravity_bridge.launch",
                   "send_to_mavros:=false")
        expected = ("/laserMapping", "/gravity_bridge")
        self.wait_for(lambda: set(expected) <= {n for group in master.getSystemState() for _, nodes in group
                                               for n in nodes}, 45, "localization nodes did not start")
        return expected[0]

    def execute(self, info):
        args = self.args
        self.spawn("master", "roscore", "-p", str(args.port))
        master = rosgraph.Master("/dll_replay_seed")
        self.wait_for(lambda: master.getPid() > 0, 15, "isolated master failed to start")
        master.setParam("/use_sim_time", True)
        rospy.init_node("dll_replay_seed", disable_signals=True)
        sealed = False
        seed_lock = threading.Lock()
        seed_inputs = rosbag.Bag(str(args.out / "seed_inputs.bag"), "w")

        def capture(topic, msg):
            with seed_lock:
                if sealed:
                    return
                stamp = msg.header.stamp if topic == "/Odometry" else rospy.Time.now()
                seed_inputs.write(topic, msg, stamp)

        subs = [
            rospy.Subscriber("/Odometry", Odometry, lambda m: capture("/Odometry", m), queue_size=40),
            rospy.Subscriber("/tf_static", TFMessage, lambda m: capture("/tf_static", m), queue_size=10),
        ]
        node = self.start_nodes(master)
        self.wait_for(lambda: all(node in dict(master.getSystemState()[1]).get(name, ()) for name in RAW),
                      15, "localizer did not subscribe to both raw inputs")
        assert_isolated(master)
        cmd = ["rosbag", "play", "--clock", "--delay=1", "--quiet", f"--rate={args.rate:g}"]
        if args.seconds:
            cmd += [f"--duration={args.seconds:g}"]
        player = self.spawn("bag", *cmd, str(args.bag), "--topics", *RAW)
        if player.wait():
            raise RuntimeError("rosbag play failed")
        time.sleep(0.75)
        assert_isolated(master)
        publishers = {topic: nodes for topic, nodes in master.getSystemState()[0]}
        (args.out / "run.json").write_text(json.dumps(
            {"bag": str(args.bag), "map": str(args.map), "rate": args.rate, "mode": "seed",
             "port": args.port, "requested_seconds": args.seconds, "ros_publishers": publishers,
             **info}, indent=2) + "\n")
        for sub in subs:
            sub.unregister()
        with seed_lock:
            sealed = True
            seed_inputs.close()
        self.compute_seed()

    def compute_seed(self):
        from drone_relocalization.geometry import R_quat, quat_R, unpack
        from drone_relocalization.matching import MapModel
        from drone_relocalization.offline import startup
        from drone_relocalization.session import BagSession
        from drone_relocalization.settings import load
        import hashlib
        import numpy as np

        args = self.args
        derived = args.out / "seed_inputs.bag"
        # The seed uses freshly generated FAST-LIO poses and fixed TF, with the same raw scans.
        with rosbag.Bag(str(args.bag)) as original, rosbag.Bag(str(derived), "a") as target:
            end = rospy.Time.from_sec(original.get_start_time() + (args.seconds or 14))
            for topic, msg, stamp in original.read_messages(topics=["/livox/lidar"], end_time=end):
                target.write(topic, msg, stamp)
        config = args.reloc_config or Path(roslib.packages.get_pkg_dir("drone_relocalization")) / "config/indoor.yaml"
        model = MapModel(str(args.map), load(str(config)))
        session = BagSession(str(derived))
        try:
            report = startup(model, session, at=0, solver_rate=0)
            (args.out / "seed_evaluation.json").write_text(json.dumps(report, indent=2, allow_nan=False) + "\n")
            if not report["ok"]:
                raise RuntimeError("two-window offline relocalization failed: " + report["why"])

            stamp = report["status"]["stamp"]
            row = session.od[np.searchsorted(session.od[:, 0], stamp, side="right") - 1]
            result = dict(report["result"], confirmed=True, stamp=stamp, map=str(args.map))
            map_r, map_t = unpack(result)
            rotation = map_r @ session.Rwc
            translation = map_r @ session.twc + map_t
            encoded = lambda r, t: dict(q_xyzw=R_quat(r), translation=t.tolist())
            seed = {
                "schema_version": 1,
                "anchor_ns": rospy.Time.from_sec(row[0]).to_nsec(),
                "map_sha256": {name: hashlib.sha256((args.map / name).read_bytes()).hexdigest()
                               for name in ("map_world.pcd", "meta.json")},
                "map_from_camera": encoded(rotation, translation),
                "map_from_imu": encoded(rotation @ quat_R(row[4:8]), rotation @ row[1:4] + translation),
                "result": result, "status": report["status"],
            }
            (args.out / "seed.json").write_text(json.dumps(seed, indent=2, allow_nan=False) + "\n")
        finally:
            session.close()

    def close(self):
        rospy.signal_shutdown("replay finished")

        def send(process, sig):
            if process.poll() is None:
                try:
                    os.killpg(process.pid, sig)
                except ProcessLookupError:
                    pass

        # roslaunch needs the master for its XML-RPC shutdown handshake.
        children = list(reversed(self.launches[1:]))
        for process in children:
            send(process, signal.SIGINT)
        for process in children + self.launches[:1]:
            if process is self.launches[0]:
                send(process, signal.SIGINT)
            try:
                process.wait(timeout=18)
            except subprocess.TimeoutExpired:
                send(process, signal.SIGTERM)
                try:
                    process.wait(timeout=4)
                except subprocess.TimeoutExpired:
                    send(process, signal.SIGKILL)
                    process.wait()
        for stream in self.streams:
            stream.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--map", type=Path, required=True)
    parser.add_argument("--bag", type=Path, required=True)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--reloc-config", type=Path, help="relocalizer YAML for seed mode")
    parser.add_argument("--port", type=int, required=True)
    parser.add_argument("--rate", type=float, default=1)
    parser.add_argument("--seconds", type=float)
    args = parser.parse_args()
    if not 0.25 <= args.rate <= 1 or not 1024 <= args.port <= 65535 or args.port == 11311:
        parser.error("use a private replay port and rate in [0.25, 1]")
    if args.reloc_config is not None:
        args.reloc_config = args.reloc_config.resolve(strict=True)
    if args.seconds is None:
        args.seconds = 14
    if not math.isfinite(args.seconds) or args.seconds <= 0:
        parser.error("--seconds must be positive")
    args.map, args.bag, args.out = (p.resolve() for p in (args.map, args.bag, args.out))
    info = validate_bag(args.bag)
    with socket.socket() as sock:
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        sock.bind(("127.0.0.1", args.port))
    args.out.mkdir(parents=True, exist_ok=False)
    os.environ.update(ROS_MASTER_URI=f"http://127.0.0.1:{args.port}", ROS_HOSTNAME="127.0.0.1",
                      ROS_IP="127.0.0.1", ROS_HOME=str(args.out / "ros_home"))
    replay = Replay(args)
    try:
        signal.signal(signal.SIGTERM, signal.default_int_handler)
        replay.execute(info)
    finally:
        replay.close()


if __name__ == "__main__":
    main()
