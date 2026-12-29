"""无 ROS 环境验证相对随动、控制坐标与会话隔离。"""
import math
from pathlib import Path
import sys
import threading
from types import SimpleNamespace as NS
import unittest
from unittest.mock import Mock, patch

import numpy as np
import yaml

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import node
from math_util import rotation, rz, wrap
from node import Control, ZERO, Z
from roof_feed import RoofFeed

C = NS(**yaml.safe_load((HERE/'uav.yaml').read_text()))
IDENTITY = np.eye(3), ZERO


def vector(x=0., y=0., z=0.):
    return NS(x=x, y=y, z=z)


def message(t, frame='map', **fields):
    return NS(header=NS(frame_id=frame, stamp=NS(to_sec=lambda: t)), **fields)


def feed(f, t, x=0., heading=0., speed=.15, omega=.2, y=0.):
    f.receive(message(t, pose=NS(position=vector(x, y, .2),
              orientation=[0., 0., math.sin(heading/2), math.cos(heading/2)])), '/ugv/pose_map', t)
    f.receive(message(t, twist=NS(
              linear=vector(speed), angular=vector(z=omega))), '/ugv/twist_map', t)


def command(t=10., lease='a', yaw=0., mode=0, frame='ugv_base', dx=.1, dz=.8, roof_z=.3):
    return message(t, frame, lease_id=lease, yaw_mode=mode, yaw_rad=yaw,
                   offset=vector(dx, 0., dz), roof_z_m=roof_z)


def tilted(deg=.9):
    a = math.radians(deg)/2
    return rotation([0., -math.sin(a), 0., math.cos(a)])


class RelativeTest(unittest.TestCase):
    def setUp(self):
        n = self.n = Control(C)
        n.warn, n.cancel = Mock(), Mock()
        n.mode, n.state = 'OFFBOARD', 'HOVER'
        n.ready = n.connected = n.armed = n.air = True
        n.p, n.actual = Z, (Z, ZERO, 0.)
        feed(n.rel_feed, 10.)

    def test_pair_without_static_offset(self):
        f = self.n.rel_feed
        self.assertTrue(f.ready(10.))
        self.assertIsNone(f.position)
        self.assertFalse(f.ready(10.36))
        f.wheels.clear()
        self.assertFalse(f.ready(10.))
        f.wheels.append((10.18, ZERO[:2], 0.))
        self.assertFalse(f.ready(10.18))

    def test_frame_status_must_stay_fresh(self):
        n = node.Node.__new__(node.Node)
        n.lock, n.rel_feed, n.frame_binding = threading.RLock(), self.n.rel_feed, None
        def status(t, gen=1, valid=True):
            n.frame_health(message(t, session_id='one', site_signature='site', connection_gen=gen,
                                   configured=True, ugv_pose_valid=True, ugv_twist_valid=valid))
        with patch.object(node, 'rospy', create=True) as ros:
            ros.get_time.return_value = 10.
            for bad in (0., 8., 10.2, math.nan):
                status(10.)
                feed(n.rel_feed, 10.)
                status(bad)
                self.assertFalse(n.frames_current(10.))
                self.assertFalse(n.rel_feed.ready(10.))
            status(10.)
            feed(n.rel_feed, 10.)
            status(10., gen=2)
            self.assertFalse(n.rel_feed.ready(10.))
            feed(n.rel_feed, 10.)
            status(10., gen=2, valid=False)
            self.assertFalse(n.rel_feed.ready(10.))
            status(10., gen=2)
            feed(n.rel_feed, 10.9)
            self.assertTrue(n.frames_current(10.9))
            self.assertTrue(n.rel_feed.ready(11.01))
            # 车姿和轮速尚新，坐标桥心跳中断时仍须清空，并等新配对。
            self.assertFalse(n.frames_current(11.01))
            ros.get_time.return_value = 11.01
            n.roof_input(message(11.01, twist=NS(linear=vector(), angular=vector())), '/ugv/twist_map')
            self.assertFalse(n.rel_feed.wheels)
            status(11.01, gen=2)
            self.assertFalse(n.rel_feed.ready(11.01))
            feed(n.rel_feed, 11.01)
            self.assertTrue(n.rel_feed.ready(11.01))

    def test_equivalent_target_and_feed(self):
        f, old = self.n.rel_feed, RoofFeed(Mock())
        transform = rz(.9), np.array([.3, -.1, .2])
        r, shift = transform
        for i in range(60):
            t = 10.+i*.02
            if i % 3 == 0:
                for obj in (f, old):
                    feed(obj, t, i*.003, i*.02, .15 if i < 30 else 0.)
            a = f.sample_relative(t, .02, [.1,0.,.8], .3, transform)
            stamp, xy, speed, _ = old.predict(t, [.1, 0.])
            old._sample(.02, stamp, xy, speed)
            np.testing.assert_allclose(a[:2], (r @ [*old.position, 1.]+shift, r[:, :2] @ speed))
            self.assertAlmostEqual(a[2][2], 1.)
        self.assertIsNone(f.sample_relative(12., .02, [.1,0.,.8], .3, transform))

    def test_tangent_and_history(self):
        f = self.n.rel_feed
        f.wheels.append((10.1, np.zeros(2), .5))
        p, v, m, h = f.sample_relative(10.2, .02, [.1, 0., .8], .3, (rz(math.pi/2), ZERO))
        self.assertAlmostEqual(h, .07)
        arm = rz(h)[:,0]*.1
        np.testing.assert_allclose(m, [.015,0.,1.]+arm)
        np.testing.assert_allclose(p, rz(math.pi/2) @ m)
        np.testing.assert_allclose(v, -.5*arm)

    def test_projection_follows_live_vertical_not_car_yaw(self):
        n = self.n
        feed(n.rel_feed, 11., heading=math.pi/2, speed=0., omega=.2)
        n.relative_command(11., command(11.), IDENTITY)
        n.relative_sample(11., .02, True)
        r = tilted()
        n.relative_inputs(True, (r, ZERO))
        p, v = n.relative_sample(11.02, .02, True)
        # 转动臂只有车系的 10 cm。改变 TF 后立即按新竖直方向投影。
        tangent = rz(.2*.02) @ [-.02, 0., 0.]
        roof = np.array([0., .1, .5]) + .02*tangent
        np.testing.assert_allclose(p[:2], (r @ roof)[:2], atol=1e-12)
        np.testing.assert_allclose(v, r @ tangent, atol=1e-12)
        self.assertAlmostEqual(n.follow_pose[0][2], 1.)
        n.relative_inputs(True, (tilted(180.), ZERO))
        n.follow(11.04, .02)
        self.assertEqual((n.state, n.phase), ('HOVER', 'brake'))

    def test_projected_goal_checked_before_activation(self):
        n = self.n
        r = tilted()
        # 沿 map Z 抬高会落在边界内，沿里程计 Z 抬高的真实目标已越界。
        shift = np.array([C.bounds_max[0]-.09, 0., 0.])
        self.assertTrue(n.inside(r @ [.1, 0., 1.] + shift))
        n.relative_command(10., command(), (r, shift))
        self.assertEqual(n.state, 'HOVER')
        self.assertIn('a', n.revoked_leases)

    def test_yaw_modes_and_live_transform(self):
        n = self.n
        for i, mode in enumerate([0, 1]):
            t = 11.+i
            feed(n.rel_feed, t, heading=2.9)
            n.relative_command(t, command(t, str(i), .5, mode), IDENTITY)
            for j in range(3):
                tf = rz(.7+j*.1), ZERO
                n.relative_inputs(True, tf)
                n.follow(t+.02*j, .02)
                m, angle = n.follow_pose
                expected = wrap(2.9+.004*j+.5) if mode == 0 else .5
                self.assertAlmostEqual(angle, expected)
                self.assertAlmostEqual(n.yaw_target, wrap(expected+.7+j*.1))
                self.assertEqual(m[2], 1.)
            n.stop()

    def test_reject_invalid_command(self):
        n = self.n
        for msg in (command(9.), command(11.), command(frame='map'), command(lease=''),
                    command(dx=math.nan), command(dz=math.inf), command(roof_z=math.nan),
                    command(mode=2), command(yaw=math.nan)):
            n.relative_command(10., msg, IDENTITY)
            self.assertEqual(n.state, 'HOVER')
        n.relative_command(10., command(), None)
        n.relative_command(11., command(11.), IDENTITY)
        self.assertFalse(n.follow_lease)
        n.relative_command(10., command(dx=5.), IDENTITY)
        self.assertEqual(n.state, 'HOVER')
        self.assertIn('a', n.revoked_leases)

    def test_no_competing_goals_and_replay(self):
        n = self.n
        n.relative_command(10., command(), IDENTITY)
        n.relative_command(10.1, command(10.1, 'b', dx=-1.), IDENTITY)
        n.relative_command(10.1, command(9.9, dx=-1.), IDENTITY)
        n.command(10.1, 'follow_target', (Z, 1.))
        self.assertEqual((n.follow_lease, n.begin, n.phase), ('a', 10., 'follow_rel'))
        n.command(10.1, 'stop')
        n.relative_command(10.2, command(10.2), IDENTITY)
        n.relative_command(10.2, command(10., 'late'), IDENTITY)
        self.assertEqual(n.state, 'HOVER')
        n.relative_command(10.2, command(10.2, 'b'), IDENTITY)
        self.assertEqual(n.follow_lease, 'b')
        n.relative_command(10.3, command(10.3, 'b', dx=.2, dz=.7), IDENTITY)
        n.follow(10.3, .02)
        self.assertAlmostEqual(n.follow_pose[0][2], .9)
        n.command(10.31, 'stop')
        self.assertEqual(n.revoked_leases, {'a','b'})

    def test_gap_brakes_without_delayed_revive(self):
        n = self.n
        n.relative_command(10., command(), IDENTITY)
        n.follow(10., .02)
        with patch.object(node, 'follow_step', wraps=node.follow_step) as step:
            n.follow(10.31, .02)
            np.testing.assert_array_equal(step.call_args.args[5], ZERO)
            self.assertIsNone(n.follow_pose)
            self.assertEqual(n.state, 'FOLLOWING')
        feed(n.rel_feed, 10.51)
        n.follow(10.51, .02)
        self.assertEqual((n.state,n.phase), ('HOVER','brake'))
        n.relative_command(10.51, command(10.51), IDENTITY)
        self.assertEqual(n.state, 'HOVER')
        n.relative_command(10.51, command(10.51,'b'), IDENTITY)
        n.relative_command(11.02, command(11.02,'b'), IDENTITY)
        self.assertIn('b', n.revoked_leases)

    def test_disconnect_tf_and_bounds(self):
        n = self.n
        for i in range(4):
            t = 10.+i
            feed(n.rel_feed, t)
            n.relative_command(t, command(t, str(i)), IDENTITY)
            self.assertEqual(n.state, 'FOLLOWING')
            if i == 0:
                n.relative_inputs(False, IDENTITY)
            elif i == 1:
                n.relative_inputs(True, None)
            elif i == 2:
                n.relative_inputs(True, (np.eye(3), 4*Z))
                n.follow(t, .02)
            else:
                n.relative_command(t+.01, command(t+.01, str(i), dx=9.), IDENTITY)
            self.assertEqual((n.state,n.phase), ('HOVER','brake'))
            self.assertIn(str(i), n.revoked_leases)
            self.assertIsNone(n.follow_pose)


class ClientGeometryTest(unittest.TestCase):
    def setUp(self):
        fake = {k:Mock() for k in ('rospy', 'tf2_ros', 'tf2_geometry_msgs', 'geometry_msgs.msg',
                                    'std_msgs.msg', 'mavros_msgs.msg', 'uav_msgs.msg')}
        stub = patch.dict(sys.modules, fake)
        stub.start()
        self.addCleanup(stub.stop)
        from uav_client import UAVClient
        self.uav = UAVClient.__new__(UAVClient)
        self.uav.relative = True
        self.uav.wait_follow_ready = Mock()
        self.uav.pose = Mock(side_effect=lambda frame, ugv=False:
                             (1., 2., .2, 90.) if ugv else (1.04, 2.06, .5, 100.))
        self.uav.goto = Mock()
        self.ros = fake['rospy']

    def test_wait_checks_monitor_once_per_sample_and_keeps_state_guard(self):
        u = self.uav
        u.check_cancel = Mock()
        u.ready, u.state, u.fcu = True, 'HOVER', NS(mode='OFFBOARD')
        u.c = C
        self.ros.is_shutdown.return_value = False
        with patch('uav_client.time') as clock:
            clock.monotonic.return_value = u.last = 10.
            u.wait(Mock(side_effect=[False, False, True]), during='HOVER')
            self.assertEqual(u.check_cancel.call_count, 3)
            self.assertEqual(clock.sleep.call_count, 2)
            u.fcu.mode = 'POSCTL'
            with self.assertRaisesRegex(RuntimeError, '控制未就绪'):
                u.wait(lambda: False, during='HOVER')
            self.assertEqual(u.check_cancel.call_count, 4)

    def test_fixed_yaw_and_height_conversion(self):
        u = self.uav
        r, t = rz(math.pi/2), np.array([.1,.2,.3])
        u.transform = Mock(side_effect=lambda p, c: (r, t) if p == 'map' else (r.T, -r.T@t))
        binding, angle = u.measure_roof_offset()
        np.testing.assert_allclose(binding, [.06,-.04,.3])
        self.assertAlmostEqual(angle, 10.)
        session = u.follow_ugv(binding, 1.35, height_frame='uav_map',
                               yaw_mode='map_fixed', yaw_frame='uav_map', yaw_deg=-89.5)
        self.assertEqual(session.msg.yaw_mode, session.msg.YAW_MAP_FIXED)
        self.assertAlmostEqual(session.msg.yaw_rad, math.radians(.5))
        self.assertAlmostEqual(session.msg.offset.z, 1.45)
        self.assertAlmostEqual(session.msg.roof_z_m, .3)
        session = u.follow_ugv(binding, .7, yaw_deg=angle)
        self.assertEqual(session.msg.yaw_mode, session.msg.YAW_UGV_RELATIVE)
        self.assertAlmostEqual(session.msg.yaw_rad, math.radians(10.))
        self.assertAlmostEqual(session.msg.offset.z, .7)

    def test_tilted_takeoff_transfer_follow_and_return_agree(self):
        u = self.uav
        offset, angle = u.measure_roof_offset()
        r, t = rz(.37) @ tilted(), np.array([-.2, .5, -.1])
        world = r.T, -r.T @ t
        u.transform = Mock(side_effect=lambda p, c: {('uav_odom','map'):(r,t),
            ('map','uav_odom'):world, ('uav_map','map'):(rz(.6), .4*Z),
            ('uav_map','uav_odom'):(rz(.6) @ r.T, rz(.6) @ world[1]+.4*Z)}[p,c])
        roof = np.array([1.04, 2.06, .5])
        takeoff = r @ roof+t+Z*(1.882/r[2,2])
        f = RoofFeed(Mock())
        feed(f, 10., x=1., y=2., heading=math.pi/2, speed=0., omega=0.)
        for frame, height in [('ugv_base', 2.182), ('uav_map', 2.782)]:
            opts = dict(height_frame=frame, yaw_mode='ugv_relative', yaw_deg=angle, yaw_frame='map')
            goal, _ = u.roof_goal(offset, height, **opts)
            msg = u.follow_ugv(offset, height, **opts).msg
            live, _, target_map, _ = f.sample_relative(10., .02,
                [msg.offset.x, msg.offset.y, msg.offset.z], msg.roof_z_m, (r,t))
            landing = u.return_to_roof(offset, angle, height, height_frame=frame)
            np.testing.assert_allclose(target_map, goal[:3], atol=1e-12)
            np.testing.assert_allclose(live, takeoff, atol=1e-12)
            np.testing.assert_allclose(landing[:3], takeoff, atol=1e-12)
            self.assertAlmostEqual(np.linalg.norm(target_map[:2]-roof[:2]), .02956, places=4)

    def test_return_once_restores_heading(self):
        u = self.uav
        offset, angle = u.measure_roof_offset()
        u.pose.side_effect = None
        u.pose.return_value = (1.,2.,.2,175.)
        u.transform = Mock(side_effect=[IDENTITY, (rz(math.pi),np.array([.2,.1,-.15]))])
        goal = u.return_to_roof(offset, angle, 1.35)
        u.goto.assert_called_once_with(*goal,frame='uav_odom',precision=True)
        self.assertAlmostEqual(goal[2],1.5)
        self.assertAlmostEqual(goal[3],-175.)

    def test_status_freshness(self):
        u = self.uav
        u.c = C
        self.ros.get_time.return_value = 10.
        for stamp, ready, active, expected in [(9.,True,False,False), (10.,False,False,False),
                                               (10.,True,True,False), (10.,True,False,True)]:
            u.receipt = message(stamp, feed_ready=ready, active=active)
            self.assertEqual(u.follow_idle(), expected)
