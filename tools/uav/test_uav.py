"""默认纯 Python。私有 Noetic 容器用 UAV_LOOPBACK=1 追加真实规划器测试。"""
import os, sys, unittest
from pathlib import Path
from types import SimpleNamespace as NS
import numpy as np
import yaml

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from math_util import Alignment, Spline, brake_step, climb_profile, follow_step, reference, rz, wrap, xyz
from node import Control, Z, ZERO

C = NS(**yaml.safe_load((HERE/'uav.yaml').read_text()))


class MathTest(unittest.TestCase):
    def test_align(self):
        a = Alignment(C)
        for i in range(20):
            a.add(10+i/10, ZERO, 3., Z, 3.-2*np.pi+.5)
        self.assertIsNone(a.r)
        a.add(12., ZERO, 3., Z, 3.5)
        a.add(15., ZERO, 0., -Z, 0.)
        np.testing.assert_allclose(a.t, Z)
        np.testing.assert_allclose(a.r, rz(.5))
        p, v = reference(Z, ZERO, rz(.5), Z, C.lever_body)
        np.testing.assert_allclose(v, np.cross(Z, p))
        moving = Alignment(C)
        for i in range(50):
            moving.add(10+i/10, Z*i, 0., Z*i, 0.)
        self.assertIsNone(moving.r)

    def test_cubic(self):
        s = Spline([ZERO, ZERO, ZERO, Z], [0]*4+[2]*4)
        for t in np.linspace(0, 2, 11):
            np.testing.assert_allclose(s(t), [Z*t**3/8, Z*3*t*t/8, Z*6*t/8], atol=1e-10)
        s = Spline([Z*i for i in range(7)], np.arange(-3, 8))
        np.testing.assert_allclose(s(2.25), [Z*3.25, Z, ZERO])
        with self.assertRaises(ValueError):
            Spline([Z]*4, [0]*8)

    def test_profiles(self):
        for h in (.05, .7):
            path = np.array([climb_profile(t, h, .3, .3) for t in np.arange(0, 5, .01)])
            self.assertTrue(np.all(np.diff(path[:, 0]) >= -1e-12))
            np.testing.assert_allclose(path[-1], [h, 0, 0])
            self.assertLessEqual(np.abs(path[:, 1:]).max(), .3)
        p, v, acc, a = ZERO, ZERO, ZERO, 3.
        for _ in range(100):
            p, u, acc, b = follow_step(p, v, acc, a, np.ones(3)*5, ZERO, -3., .02, C)
            self.assertLessEqual(abs(wrap(b-a)), np.deg2rad(.6)+1e-10)
            self.assertLessEqual(np.linalg.norm(u), .450001)
            self.assertLessEqual(np.linalg.norm(u-v), .008001)
            self.assertLessEqual(abs(u[2]-v[2]), .006001)
            a, v = b, u
        for _ in range(60):
            p, v = brake_step(p, v, .02, C)
        np.testing.assert_allclose(v, ZERO)


class FlightTest(unittest.TestCase):
    def setUp(self):
        n = self.n = Control(C)
        self.calls = []
        n.request = n.warn = self.calls.append
        n.cancel = lambda: self.calls.append('cancel')
        n.align.r, n.align.t = np.eye(3), ZERO
        n.px, n.pv, n.pa, n.ground = ZERO, ZERO, 0., True
        n.heartbeat(10., 'POSCTL', True, True)
        self.update(10.)

    def update(self, t):
        n = self.n
        n.lio_at = n.px_at = n.fcu_at = n.ext_at = t
        return n.tick(t, .02)

    def fly(self):
        n = self.n
        n.command(10., 'takeoff', .5)
        self.update(12.99)
        self.assertFalse(self.calls)
        self.update(13.)
        self.assertEqual((self.calls, n.phase), (['OFFBOARD'], 'prepare'))
        n.heartbeat(13.1, 'OFFBOARD', True, True)
        self.update(13.1)
        n.air, n.ground, n.measured, n.px = True, False, Z*.5, Z*.5
        self.update(16.)
        self.update(17.)
        self.assertEqual(n.state, 'HOVER')
        return n

    def test_emergency(self):
        n = self.fly()
        n.phase, n.state = 'ego', 'MOVING'
        n.planner_status(17., '5')
        self.assertEqual(n.state, 'HOVER')
        n.fcu_at = 14.
        self.assertIsNone(n.tick(17., .02))

    def test_pilot(self):
        self.fly()
        self.n.heartbeat(17.1, 'POSCTL', True, True)
        self.assertIsNone(self.update(17.2))
        self.assertEqual((self.n.state, self.calls[-1]), ('IDLE', 'cancel'))

    def test_loss(self):
        n = self.fly()
        for loss in ('bounds', 'stale', 'future'):
            n.command(17., 'follow_target', (Z, 0))
            self.assertEqual(n.state, 'FOLLOWING')
            n.measured = Z*(3 if loss == 'bounds' else .5)
            n.lio_at = dict(bounds=17., stale=16.49, future=17.051)[loss]
            self.assertIsNotNone(n.tick(17., .02))
            self.assertFalse(n.ready)
            self.assertEqual(n.state, 'HOVER')
            n.measured = Z*.5
            self.update(17.)
        n.px_at = 16.
        self.assertIsNone(n.tick(17., .02))
        self.assertEqual(n.state, 'IDLE')

    def test_press(self):
        n = self.fly()
        n.command(17., 'land', 0.)
        self.assertAlmostEqual(self.update(17.1)[1][2], -.1)
        n.p = -.1*Z
        self.assertTrue(self.update(17.2)[4])
        self.assertAlmostEqual(n.v[2], -.65)
        n.ground = True
        for i in range(10):
            self.assertIsNone(self.update(24.+i/10))
        self.assertEqual(self.calls.count('disarm'), 1)
        n.armed = False
        self.assertIsNone(self.update(25.))
        self.assertIn('POSCTL', self.calls)
        self.assertEqual(n.state, 'IDLE')


@unittest.skipUnless(os.getenv('UAV_LOOPBACK') == '1', '仅隔离 Noetic')
class Loopback(unittest.TestCase):
    def test_preview(self):
        import rospy, tf2_ros
        from geometry_msgs.msg import PoseStamped, Vector3Stamped, Point, TransformStamped
        from nav_msgs.msg import Odometry
        from sensor_msgs.point_cloud2 import create_cloud_xyz32
        from sensor_msgs.msg import PointCloud2
        from mavros_msgs.msg import State, ExtendedState, PositionTarget
        from std_msgs.msg import Empty, String, Float32, Bool, Header
        from traj_utils.msg import Bspline
        self.assertEqual(os.environ['ROS_MASTER_URI'].rstrip('/'), 'http://127.0.0.1:11431')
        rospy.init_node('uav_loopback')
        self.assertNotIn('/mavros/setpoint_raw/local', dict(rospy.get_published_topics()))
        tf, frames = tf2_ros.StaticTransformBroadcaster(), []
        for parent, child in [('drone_odom','camera_init'), ('body','drone_base'), ('drone_map','drone_odom')]:
            m = TransformStamped()
            m.header.frame_id, m.child_frame_id, m.transform.rotation.w = parent, child, 1.
            frames.append(m)
        tf.sendTransform(frames)
        topics = {'/fastlio/odom_world': Odometry, '/fastlio/velocity': Vector3Stamped,
                  '/mavros/local_position/odom': Odometry, '/cloud_registered': PointCloud2,
                  '/mavros/state': State, '/mavros/extended_state': ExtendedState,
                  '/uav/takeoff': Float32, '/uav/land': Float32, '/uav/stop': Empty,
                  '/uav/goal': PoseStamped, '/uav/follow_target': PoseStamped}
        pub = {k: rospy.Publisher(k, v, queue_size=3) for k, v in topics.items()}
        last = {}
        for key, typ in [('state', String), ('ready', Bool), ('setpoint_preview', PositionTarget),
                         ('_ego/bspline', Bspline), ('pose', PoseStamped), ('_ego/cloud', PointCloud2)]:
            rospy.Subscriber('/uav/'+key, typ, lambda msg, k=key: last.update({k: msg}))
        f, e = State(connected=True, mode='POSCTL'), ExtendedState(landed_state=1)
        pos, trace, px_vz = ZERO, [], 0.
        # 每个方向都提供可观测的自由空间，保留规划器的未知栅格保护。
        plane = np.arange(-2.6, 2.61, .08)
        walls = [[x, y, z] for x in (-2.6, 2.6) for y in plane for z in np.arange(-.8, 2.1, .08)]
        walls += [[y, x, z] for x, y, z in walls]
        walls += [[x, y, z] for x in plane for y in plane for z in (-.8, 2.)]
        walls += [[.84, y, z] for z in np.arange(-.8, 2.01, .05) for y in (-.05, 0., .05)]
        def until(condition, seconds=24):
            nonlocal pos
            end = rospy.get_time()+seconds
            while not condition():
                self.assertLess(rospy.get_time(), end, (last.keys(), last.get('state'), pos))
                t, sp = rospy.Time.now(), last.get('setpoint_preview')
                if f.mode == 'OFFBOARD' and sp and not sp.type_mask & sp.IGNORE_PZ:
                    pos = xyz(sp.position)
                    pos[2] = max(0., pos[2])
                    trace.append(pos.copy())
                if pos[2] > .02:
                    e.landed_state = ExtendedState.LANDED_STATE_IN_AIR
                f.header.stamp = t+rospy.Duration(5.)  # 模拟超前心跳，extended_state 保留零戳
                pub['/mavros/state'].publish(f)
                pub['/mavros/extended_state'].publish(e)
                for frame, p, topic in [('px4_map',pos,'/mavros/local_position/odom'),
                                       ('drone_odom',pos-C.lever_body,'/fastlio/odom_world')]:
                    o = Odometry(header=Header(stamp=t, frame_id=frame), child_frame_id='drone_base')
                    o.pose.pose.position, o.pose.pose.orientation.w = Point(*p), 1.
                    o.twist.twist.linear.z = px_vz if frame == 'px4_map' else 0.
                    pub[topic].publish(o)
                v = Vector3Stamped(header=Header(stamp=t, frame_id='camera_init'))
                pub['/fastlio/velocity'].publish(v)
                pub['/cloud_registered'].publish(create_cloud_xyz32(v.header, [pos]+walls))
                rospy.sleep(.03)
        def state(s):
            until(lambda: last['state'].data == s)
            print(s, pos, flush=True)
        until(lambda: last.get('ready') and last['ready'].data)
        self.assertEqual(last['pose'].header.frame_id, 'drone_map')
        self.assertEqual(last['_ego/cloud'].width, len(walls))
        f.armed, started = True, rospy.get_time()
        until(lambda: rospy.get_time()-started > .3)
        pub['/uav/takeoff'].publish(.5)
        state('MOVING')
        f.mode = 'OFFBOARD'
        state('HOVER')
        self.assertAlmostEqual(pos[2], .5, places=2)
        goal = PoseStamped()
        goal.header.frame_id, goal.pose.orientation.w = 'drone_map', 1.
        goal.pose.position = Point(1.7, 0., .5)
        pub['/uav/goal'].publish(goal)
        state('MOVING')
        state('HOVER')
        self.assertIn('_ego/bspline', last.keys())
        self.assertLess(np.linalg.norm(pos-[1.7,0,.5]), .04)
        self.assertGreater(min(np.linalg.norm(p[:2]-[.84,0.]) for p in trace), .4)
        goal.header.stamp, goal.pose.position.x = rospy.Time.now(), 1.9
        pub['/uav/follow_target'].publish(goal)
        state('FOLLOWING')
        until(lambda: last['setpoint_preview'].acceleration_or_force.x > 0., .5)
        sp = last['setpoint_preview']
        self.assertFalse(sp.type_mask & (sp.IGNORE_AFX | sp.IGNORE_AFY | sp.IGNORE_AFZ))
        state('HOVER')
        self.assertGreaterEqual(rospy.get_time()-goal.header.stamp.to_sec(), .5)
        for inject_overspeed in (True, False):
            pub['/uav/land'].publish(.1)
            state('LANDING')
            until(lambda: last['setpoint_preview'].type_mask & PositionTarget.IGNORE_PZ)
            self.assertAlmostEqual(last['setpoint_preview'].velocity.z, -.65)
            if inject_overspeed:
                px_vz = -.41
                state('HOVER')
                until(lambda: not last['setpoint_preview'].type_mask & PositionTarget.IGNORE_PZ)
                self.assertEqual(last['setpoint_preview'].velocity.z, 0.)
                self.assertAlmostEqual(last['setpoint_preview'].position.z, pos[2], places=2)
                px_vz = 0.
        pos, e.landed_state, start = pos*[1,1,0], 1, rospy.get_time()
        until(lambda: rospy.get_time()-start > .3)
        f.armed = False
        state('IDLE')
        pub['/uav/stop'].publish(Empty())
