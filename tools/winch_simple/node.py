#!/usr/bin/env python3
"""独立运行的固定/移动锚点收放线节点。"""
import argparse
import math
from pathlib import Path
import threading
from time import monotonic

from geometry_msgs.msg import Pose, PoseArray, PoseStamped
from nav_msgs.msg import Odometry
import rospy
from std_msgs.msg import Float32, Int32, String
import yaml

from control import Controller, endpoint
from tcp_sender import Sender


def point(pose, offset):
    p, q = pose.position, pose.orientation
    xyz = endpoint((p.x, p.y, p.z), (q.x, q.y, q.z, q.w), offset)
    if not all(math.isfinite(v) for v in xyz):
        raise ValueError("无效端点")
    return xyz


class Node:
    def __init__(self, cfg, mode):
        self.cfg = cfg
        self.car = mode == "car"
        self.control = Controller(cfg, mode)
        self.lock, self.changed = threading.Lock(), threading.Event()
        self.anchor = cfg["fixed_anchor"]
        self.deadlines = {}
        self.pair = None
        self.state = rospy.Publisher("/winch/state", String, queue_size=1)
        self.duty = rospy.Publisher("/winch/duty", Int32, queue_size=1)
        self.distance = rospy.Publisher("/winch/distance", Float32, queue_size=1)
        if self.car:
            self.ends = rospy.Publisher("/winch/endpoints", PoseArray, queue_size=1)
            rospy.Subscriber(cfg["car_topic"], PoseStamped, self.pose, "car", queue_size=1)
            rospy.Subscriber(cfg["drone_topic"], PoseStamped, self.pose, "drone", queue_size=1)
        else:
            rospy.Subscriber(cfg["odom_topic"], Odometry, self.pose, "drone", queue_size=1)
        rospy.Subscriber("/winch/mode", String, self.command, queue_size=1)
        rospy.Subscriber("/winch/manual_duty", Int32, self.command, queue_size=1)

    def command(self, msg):
        with self.lock:
            if isinstance(msg, Int32):
                self.control.manual(msg.data, monotonic())
            else:
                self.control.mode(msg.data)
            self.changed.set()

    def expire(self, now):
        if any(now >= end for end in self.deadlines.values()):
            self.deadlines = {k: end for k, end in self.deadlines.items() if now < end}
            self.control.reset()
            self.pair = None

    def pose(self, msg, side):
        with self.lock:
            now = monotonic()
            self.expire(now)
            stamp = msg.header.stamp.to_sec()
            age = rospy.get_time() - stamp
            try:
                if self.car and msg.header.frame_id.strip("/") != "map":
                    raise ValueError("车机位姿都须使用 map")
                if stamp <= 0 or not 0 <= age < self.cfg["pose_timeout_s"]:
                    raise ValueError("无效定位时间")
                pose = msg.pose if self.car else msg.pose.pose
                xyz = point(pose, self.cfg["car_anchor_offset" if side == "car" else "attachment_offset"])
                self.deadlines[side] = now + self.cfg["pose_timeout_s"] - age
                if side == "car":
                    self.anchor = xyz
                elif not self.car or "car" in self.deadlines:
                    self.control.update(stamp, self.anchor, xyz, now)
                    self.pair = (msg.header.stamp, self.anchor, xyz)
            except ValueError:
                self.deadlines.pop(side, None)
                self.control.reset()
                self.pair = None
            self.changed.set()

    def publish(self, state, duty):
        self.state.publish(state)
        self.duty.publish(duty)
        self.distance.publish(self.control.distance)
        if self.car and self.pair:
            stamp, *points = self.pair
            msg = PoseArray()
            msg.header.frame_id, msg.header.stamp = "map", stamp
            for xyz in points:
                pose = Pose()
                pose.position.x, pose.position.y, pose.position.z = xyz
                pose.orientation.w = 1
                msg.poses.append(pose)
            self.ends.publish(msg)

    def run(self):
        sender = Sender(self.cfg, self.changed)
        rospy.on_shutdown(sender.close)
        previous, due = None, 0
        try:
            while not rospy.is_shutdown():
                self.changed.clear()
                with self.lock:
                    now = monotonic()
                    self.expire(now)
                    state, target = self.control.output(now)
                    sender.update(target, paused=state == "OFF")
                    current = state, sender.last_sent_duty
                    if now >= due or current != previous:
                        self.publish(*current)
                        previous = current
                        due = now + 1 / self.cfg["status_hz"]
                    wake = min(due, self.control.manual_until or due, *self.deadlines.values())
                self.changed.wait(max(0, wake - monotonic()))
        finally:
            sender.close()


if __name__ == "__main__":
    cfg = yaml.safe_load(Path(__file__).with_name("winch.yaml").read_text())
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--mode", choices=("fixed", "car"), default=cfg["anchor_mode"])
    args = parser.parse_args(rospy.myargv()[1:])
    rospy.init_node("winch_simple", disable_rosout=True)
    Node(cfg, args.mode).run()
