"""ROS1 回放解析的合成样本，纯本地运行。"""
import json
import math
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

import numpy as np
try:
    from rosbags.rosbag1 import Writer
    from rosbags.typesys import Stores, get_typestore, get_types_from_msg
except ImportError:
    Writer = None

import replay_bag as replay


@unittest.skipIf(Writer is None, "测试需要 rosbags")
class ReplayBagTests(unittest.TestCase):
    def setUp(self):
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.path = Path(tmp.name) / "sample.bag"
        self.store = get_typestore(Stores.ROS1_NOETIC)
        for name, definition in {
            "tf2_msgs/msg/TFMessage": "geometry_msgs/TransformStamped[] transforms",
            "mavros_msgs/msg/ExtendedState": "std_msgs/Header header\nuint8 landed_state",
            "uav_navigation/msg/NavigationCommand": "std_msgs/Header header\ngeometry_msgs/Point position\nfloat64 yaw",
        }.items():
            self.store.register(get_types_from_msg(definition, name))
        self.cls = self.store.types
        self.samples = []

    def header(self, t, frame="uav_odom"):
        stamp = self.cls["builtin_interfaces/msg/Time"](*divmod(self.ns(t), 10**9))
        return self.cls["std_msgs/msg/Header"](0, stamp, frame)

    @staticmethod
    def ns(t):
        return 10**10 + round(t * 10**9)

    def q(self, yaw=0.):
        return self.cls["geometry_msgs/msg/Quaternion"](0., 0., math.sin(yaw/2), math.cos(yaw/2))

    def pose(self, p):
        return self.cls["geometry_msgs/msg/Pose"](self.cls["geometry_msgs/msg/Point"](*p), self.q())

    def emit(self, t, topic, msg):
        if isinstance(msg, dict):
            msg = self.cls["std_msgs/msg/String"](json.dumps(msg))
        self.samples.append((t, topic, msg))

    def odom(self, t, p=(1., 0., 1.), frame="uav_odom", stamp=None):
        pcov = self.cls["geometry_msgs/msg/PoseWithCovariance"](self.pose(p), np.zeros(36))
        zero = self.cls["geometry_msgs/msg/Vector3"](0., 0., 0.)
        twist = self.cls["geometry_msgs/msg/TwistWithCovariance"](
            self.cls["geometry_msgs/msg/Twist"](zero, zero), np.zeros(36))
        self.emit(t, replay.NAV, self.cls["nav_msgs/msg/Odometry"](
            self.header(t if stamp is None else stamp, frame), "uav_nav_base", pcov, twist))

    def solution(self, t=0., key="aa", confirmed=True):
        self.emit(t, replay.RESULT, dict(ok=True, confirmed=confirmed, map="demo", map_key=key,
            transform=dict(translation=[2., 1., .5], q_xyzw=[0., 0., math.sqrt(.5), math.sqrt(.5)])))

    def tf(self, t=0., move=(5., 1., .2), static=True):
        v = self.cls["geometry_msgs/msg/Vector3"](*move)
        tf = self.cls["geometry_msgs/msg/Transform"](v, self.q(math.pi/2))
        parent, child = ("map", "uav_map") if static else ("uav_map", "uav_odom")
        edge = self.cls["geometry_msgs/msg/TransformStamped"](self.header(t, parent), child, tf)
        self.emit(t, "/tf_static" if static else "/tf", self.cls["tf2_msgs/msg/TFMessage"]([edge]))

    def ugv(self, t=0.):
        self.emit(t, replay.UGV, self.cls["geometry_msgs/msg/PoseStamped"](
            self.header(t, "map"), self.pose((5., 2., .4))))

    def parse(self, **kwargs):
        with Writer(self.path) as writer:
            connections = {}
            for t, topic, msg in sorted(self.samples, key=lambda s: s[0]):
                name = msg.__msgtype__
                if topic not in connections:
                    connections[topic] = writer.add_connection(topic, name, typestore=self.store)
                writer.write(connections[topic], self.ns(t), self.store.serialize_ros1(msg, name))
        before = self.path.read_bytes()
        data = replay.parse_bag(self.path, **kwargs)
        self.assertEqual(before, self.path.read_bytes())
        json.dumps(data, allow_nan=False)
        return data

    def test_legacy_tf_and_vehicle(self):
        self.tf()
        self.samples[-1][2].transforms[0].child_frame_id = "drone_map"
        self.emit(0., "/car/status", dict(valid=True,online=True,map_ok=True,drone_map_ok=True))
        for t in (.1,.2):
            self.emit(t, "/car/pose", self.cls["geometry_msgs/msg/PoseStamped"](
                self.header(t, "map"), self.pose((5.,2.,.4))))
            self.emit(t, "/drone_reloc/pose", self.cls["geometry_msgs/msg/PoseStamped"](
                self.header(t, "drone_map"), self.pose((2.,0.,.7))))
        result = self.parse()
        self.assertEqual(result["frame"], "uav_map")
        self.assertEqual(len(result["ugv"]),2)
        np.testing.assert_allclose(result["ugv"][0][1:4],[1,0,.2],atol=1e-12)

    def test_uav_mixed_frames_and_winch_repeated_pair(self):
        self.tf()
        self.tf(.01, (2.,1.,.5), static=False)
        for i, frame in enumerate(("uav_map", "map", "uav_odom")):
            t = .1 + .1*i
            msg = self.cls["geometry_msgs/msg/PoseStamped"](self.header(t, frame), self.pose((1.,0.,1.)))
            self.emit(t, replay.GOAL, msg)
            if not i:
                self.emit(t, replay.POSE, msg)
            if i == 1:
                self.emit(t, replay.FOLLOW, msg)
        for t in (.2, .21):
            self.emit(t, replay.CABLE, self.cls["geometry_msgs/msg/PoseArray"](
                self.header(.2, "map"), [self.pose((5.,1.,.2)), self.pose((5.,1.,1.2))]))
        self.emit(.22, "/winch/duty", self.cls["std_msgs/msg/Int32"](-1))
        self.emit(.23, "/winch/distance", self.cls["std_msgs/msg/Float32"](float("nan")))
        result = self.parse()
        self.assertEqual(result["mapId"], "")
        self.assertEqual(result["sources"]["uav"], replay.POSE)
        np.testing.assert_allclose(result["goals"], [[1.,0.,1.],[-1.,4.,.8],[2.,2.,1.5]])
        self.assertEqual(len(result["ends"]),1)
        np.testing.assert_allclose(result["target"][0][1:4],result["goals"][1])
        self.assertEqual(result["channels"]["/winch/duty"][0][1],-1)
        self.assertIsNone(result["channels"]["/winch/distance"][0][1])

    def test_relative_follow_and_alignment_goals(self):
        self.tf()
        self.tf(.01, (2.,1.,.5), static=False)
        for topic, t, frame in [(replay.POSE,.1,'uav_map'), (replay.GOAL,.11,'uav_map'),
                                (replay.FOLLOW_POSE,.2,'map'), (replay.ALIGN_GOAL,.3,'uav_odom')]:
            self.emit(t, topic, self.cls["geometry_msgs/msg/PoseStamped"](
                self.header(t, frame), self.pose((1.,0.,1.))))
        data = self.parse()
        np.testing.assert_allclose(data["goals"], [[1.,0.,1.], [2.,2.,1.5]])
        np.testing.assert_allclose(data["target"][0][1:4], [-1.,4.,.8])

    def test_projection_targets_and_real_events(self):
        self.solution()
        self.tf()
        self.odom(.1)
        self.ugv(.1)
        self.emit(.1, replay.ENDS, self.cls["geometry_msgs/msg/PoseArray"](
            self.header(.1, "map"), [self.pose((5., 2., .5)), self.pose((3., 3., 1.7))]))
        self.emit(.1, replay.TARGET, self.cls["uav_navigation/msg/NavigationCommand"](
            self.header(.1), self.cls["geometry_msgs/msg/Point"](1., 0., 1.), math.pi/2))
        for i, state in enumerate([1, 3, 2, 2, 4, 1]):
            self.emit(i/10, replay.EXTENDED, self.cls["mavros_msgs/msg/ExtendedState"](self.header(i/10), state))
        progress = []
        data = self.parse(flight=dict(map_id="path/demo", map_sha256="b"*64, phases=[
            dict(phase="PREFLIGHT", ros=8.), dict(phase="WAIT_ARM", ros=9.9),
            dict(phase="TAKEOFF", ros=10.1), dict(phase="DONE", ros=12.)]),
            goal=dict(goals_map=[[3, 2, 1]]), progress=lambda p, msg: progress.append(p))
        self.assertEqual(data["startNs"], "10000000000")
        self.assertEqual(data["frame"], "uav_map")
        self.assertEqual((data["mapId"], data["relocKey"], data["pcdSha"]), ("demo", "aa", "b"*64))
        self.assertEqual(data["goals"], [[3, 2, 1]])
        self.assertEqual(data["sources"], dict(uav=replay.NAV, ugv=replay.UGV))
        np.testing.assert_allclose(data["uav"][0], [.1, 2, 2, 1.5, 0, 0, math.sqrt(.5), math.sqrt(.5), 0], atol=1e-10)
        np.testing.assert_allclose(data["ugv"][0], [.1, 1, 0, .2, 0, 0, -math.sqrt(.5), math.sqrt(.5), 0], atol=1e-10)
        np.testing.assert_allclose(data["target"][0], [.1, 2, 2, 1.5, 0, 0, 1, 0, 0], atol=1e-10)
        np.testing.assert_allclose(data["ends"][0], [.1, 1, 0, .3, 2, 2, 1.5, 0], atol=1e-10)
        self.assertEqual(data["events"][0], dict(t=0., kind="phase", label="开始时 · 等待解锁"))
        self.assertEqual([(e["t"], e["kind"]) for e in data["events"][1:]],
                         [(.1, "phase"), (.2, "takeoff"), (.5, "landing")])
        self.assertEqual(progress, sorted(progress))
        self.assertEqual(progress[-1], 100)

    def test_invalid_status_between_samples_and_long_gap_break_tracks(self):
        self.solution()
        for t, valid in [(0., True), (.04, False), (.08, True), (.15, False), (.25, True)]:
            self.emit(t, replay.STATUS, dict(valid=valid, state="LOCALIZED"))
        for t in (0., .1, .2, .3, .4, 1.5):
            self.odom(t)
        self.assertEqual([(p[0], p[-1]) for p in self.parse()["uav"]],
                         [(0., 0), (.1, 1), (.3, 2), (.4, 2), (1.5, 3)])

    def test_changed_static_transform_excludes_ugv(self):
        self.solution()
        self.tf()
        self.tf(.2, (5., 2., .2))
        self.odom(.1)
        self.ugv(.1)
        data = self.parse()
        self.assertEqual(data["frame"], "uav_map")
        self.assertFalse(data["ugv"])
        self.assertTrue(any("静态变换" in note for note in data["warnings"]))

    def test_dynamic_transform_must_match_confirmed_solution(self):
        self.solution()
        for t, x in [(0., 2.), (.1, 2.1), (.2, 2.)]:
            self.tf(t, move=(x, 1., .5), static=False)
            self.odom(t)
        self.assertEqual([(p[0], p[-1]) for p in self.parse()["uav"]], [(0., 0), (.2, 1)])

    def test_conflicting_keys_prevent_cross_frame_overlay(self):
        self.solution()
        self.tf()
        self.ugv()
        self.odom(.1)
        self.solution(.2, key="bb")
        self.odom(.2)
        data = self.parse(goal={"goals_map": [[1., 2., 3.]]})
        self.assertEqual((data["frame"], data["mapId"], data["relocKey"]), ("uav_odom", "", ""))
        self.assertFalse(data["ugv"] or data["goals"])
        self.assertTrue(data["warnings"])

    def test_bad_time_and_pose_never_join_across_a_gap(self):
        self.odom(0., stamp=-10.)  # Zero header falls back to the record time.
        self.odom(.2, p=(math.nan, 1., 2.))
        self.odom(.3, stamp=.25)
        self.odom(.4, stamp=.25)
        self.odom(.5, stamp=.24)
        output = self.parse()["uav"]
        self.assertEqual([(r[0], r[-1]) for r in output], [(0., 0), (.24, 1), (.25, 1)])

    def test_no_transform_ugv_only(self):
        self.ugv()
        data = self.parse()
        self.assertEqual(data["frame"], "map")
        self.assertFalse(data["uav"])
        self.assertEqual(data["ugv"][0][1:4], [5., 2., .4])

    def test_missing_tf_cannot_co_register_world_and_uav_map(self):
        self.solution()
        self.odom(.1)
        self.ugv(.1)
        data = self.parse()
        self.assertEqual(data["frame"], "uav_map")
        self.assertTrue(data["uav"])
        self.assertFalse(data["ugv"])
        self.assertTrue(any("同图变换" in w for w in data["warnings"]))

    def test_invalid_ugv_pose_never_bridges_two_valid_periods(self):
        for t, valid in [(0., True), (.1, False), (.2, True)]:
            self.emit(t, replay.UGV_STATUS, dict(online=True, map_ok=True, valid=valid))
            self.ugv(t)
        self.assertEqual([(r[0], r[-1]) for r in self.parse()["ugv"]], [(0., 0), (.2, 1)])

    def test_opening_in_air_is_not_a_takeoff(self):
        self.odom(0.)
        for t, state in [(0., 2), (.1, 1)]:
            self.emit(t, replay.EXTENDED, self.cls["mavros_msgs/msg/ExtendedState"](self.header(t), state))
        data = self.parse(flight={"phases": [{"phase": "LANDING", "ros": 9.}]})
        self.assertEqual([(evt["kind"], evt["t"]) for evt in data["events"]], [("phase", 0.), ("landing", .1)])

    def test_unrelated_frame_is_not_uav_odom(self):
        self.odom(0., frame="px4_map")
        with self.assertRaisesRegex(ValueError, "坐标系"):
            self.parse()


if __name__ == "__main__":
    unittest.main()
