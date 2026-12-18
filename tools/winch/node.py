#!/usr/bin/env python3
"""独立运行的固定/移动锚点收放线节点。"""
import argparse
import math
from pathlib import Path
import threading
from time import monotonic

from geometry_msgs.msg import Point, Pose, PoseArray, PoseStamped, Quaternion
from nav_msgs.msg import Odometry
import rospy
from std_msgs.msg import Float32, Header, Int32, String
import yaml

from control import Controller, endpoint, pose_remaining
from tcp_sender import Sender, tcp_options


def point(p, q, offset):
    xyz = endpoint((p.x, p.y, p.z), (q.x, q.y, q.z, q.w), offset)
    if not all(math.isfinite(v) for v in xyz):
        raise ValueError("无效端点")
    return xyz


class Node:
    def __init__(self, cfg, mode, session=None):
        self.session = session
        self.cfg, self.ugv = cfg, mode == "ugv"
        self.control = Controller(cfg, mode)
        self.lock, self.changed = threading.Lock(), threading.Event()
        self.anchor = cfg["fixed_anchor"]
        self.deadlines, self.pair = {}, None
        self.state = rospy.Publisher("/winch/state", String, queue_size=1)
        self.duty = rospy.Publisher("/winch/duty", Int32, queue_size=1)
        self.distance = rospy.Publisher("/winch/distance", Float32, queue_size=1)
        if self.ugv:
            from map_manager.msg import FrameStatus
            self.binding = None
            self.accept = False
            rospy.Subscriber("/map/frame_status", FrameStatus, self.validity, queue_size=8)
            self.ends = rospy.Publisher("/winch/endpoints", PoseArray, queue_size=1)
            rospy.Subscriber(cfg["ugv_topic"], PoseStamped, self.pose, "ugv", queue_size=1)
            rospy.Subscriber(cfg["uav_topic"], PoseStamped, self.pose, "uav", queue_size=1)
        else:
            rospy.Subscriber(cfg["odom_topic"], Odometry, self.pose, "uav", queue_size=1)
        rospy.Subscriber("/winch/mode", String, self.command, queue_size=1)
        rospy.Subscriber("/winch/manual_duty", Int32, self.command, queue_size=1)

    def validity(self, msg):
        with self.lock:
            binding = msg.session_id, msg.site_signature, msg.connection_gen
            self.accept = ((not self.session or msg.session_id == self.session)
                           and msg.configured and msg.ugv_pose_valid and msg.uav_pose_valid)
            if binding != self.binding or not self.accept:
                self.binding = binding
                self.deadlines.clear()
                self.pair = None
                self.control.reset()
                self.changed.set()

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
            age = (rospy.Time.now() - msg.header.stamp).to_nsec() / 1e9
            try:
                if stamp <= 0:
                    raise ValueError("无效定位时间")
                self.deadlines[side] = now + pose_remaining(self.cfg, age)
                pose = msg.pose if self.ugv else msg.pose.pose
                offset = self.cfg["ugv_anchor_offset" if side == "ugv" else "attachment_offset"]
                xyz = point(pose.position, pose.orientation, offset)
                frame = msg.header.frame_id.lstrip("/")
                if self.ugv and (frame != "map" or not self.accept):
                    raise ValueError("定位坐标系不匹配")
                if side == "ugv":
                    self.anchor = xyz
                elif not self.ugv or "ugv" in self.deadlines:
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
        if self.ugv and self.pair:
            stamp, *points = self.pair
            poses = [Pose(Point(*xyz), Quaternion(w=1)) for xyz in points]
            self.ends.publish(Header(frame_id="map", stamp=stamp), poses)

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
                        previous, due = current, now + 1 / self.cfg["status_hz"]
                    wake = min(due, self.control.manual_until or due, *self.deadlines.values())
                self.changed.wait(max(0, wake - monotonic()))
        finally:
            sender.close()


if __name__ == "__main__":
    cfg = yaml.safe_load(Path(__file__).with_name("winch.yaml").read_text())
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--mode", choices=("fixed", "ugv"), default=cfg["anchor_mode"])
    parser.add_argument("--session")
    tcp_options(parser, cfg)
    args = parser.parse_args(rospy.myargv()[1:])
    if not args.host.strip() or not 1 <= args.port <= 65535:
        parser.error("主机不能为空，端口范围为 1～65535")
    cfg.update(host=args.host.strip(), port=args.port)
    rospy.init_node("winch", disable_rosout=True)
    Node(cfg, args.mode, args.session).run()
