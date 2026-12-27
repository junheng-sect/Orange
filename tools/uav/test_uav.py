"""默认纯 Python。私有 Noetic 容器用 UAV_LOOPBACK=1 追加真实规划器测试。"""
import os, sys, unittest
from pathlib import Path
from types import SimpleNamespace as NS
import numpy as np
import yaml

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from math_util import (Alignment, SHORT_LINE_MAX_ACC, SHORT_LINE_MAX_ACC_Z, SHORT_LINE_MAX_VEL,
                       SHORT_LINE_MAX_VEL_Z, SHORT_LINE_MIN_S, Spline, brake_step, climb_profile,
                       follow_step, line_step, reference, rz, wrap, xyz)
from node import Control, Z, ZERO

C = NS(**yaml.safe_load((HERE/'uav.yaml').read_text()))


class MathTest(unittest.TestCase):
    def test_short_lines_rest_to_rest(self):
        # MN 点 1 两段对准的三维位移，另测极短段、垂直段及速度主导的斜线。
        slow = NS(**{**vars(C), 'max_vel':.12, 'max_vel_z':.06})
        for delta, c, duration in [([.02970638,-.00245185,.00866255], C, 1.0),
                                   ([-.03439793,.01805930,.00861164], C, 1.071790),
                                   ([.0002,0.,0.], C, 1.0), ([0.,0.,-.19], C, 2.704291),
                                   ([.06,0.,.12], slow, 3.75), ([.18,0.,.01], slow, 2.81684)]:
            with self.subTest(delta=delta):
                end = Z+delta
                for t in (-1., 0.):
                    np.testing.assert_array_equal(line_step(t, Z, end, c), (Z, ZERO, ZERO))
                np.testing.assert_array_equal(line_step(duration+.001, Z, end, c), (end, ZERO, ZERO))
                p, v, a = np.array([line_step(t, Z, end, c) for t in np.linspace(0.,duration,501)]).transpose(1,0,2)
                np.testing.assert_allclose(p[250], (Z+end)/2, atol=1e-6)
                self.assertLess(np.linalg.norm(a[250]), 1e-5)
                self.assertTrue(np.all(np.diff(p, axis=0) @ delta >= -1e-14))
                self.assertGreaterEqual(duration, SHORT_LINE_MIN_S)
                limits = [(v, min(c.max_vel, SHORT_LINE_MAX_VEL), min(c.max_vel_z, SHORT_LINE_MAX_VEL_Z)),
                          (a, min(c.max_acc, SHORT_LINE_MAX_ACC), min(c.max_acc_z, SHORT_LINE_MAX_ACC_Z))]
                for samples, total, vertical in limits:
                    self.assertLessEqual(np.linalg.norm(samples, axis=1).max(), total+1e-12)
                    self.assertLessEqual(abs(samples[:,2]).max(), vertical+1e-12)
                dt = duration/500
                np.testing.assert_allclose((p[2:]-p[:-2])/(2*dt), v[1:-1], atol=1e-5)
                np.testing.assert_allclose((v[2:]-v[:-2])/(2*dt), a[1:-1], atol=3e-5)
        np.testing.assert_array_equal(line_step(0., Z, Z, C), (Z, ZERO, ZERO))
        for t in (0., .5, 2., 3., 5.):
            np.testing.assert_allclose(line_step(t, ZERO, Z, C),
                                       [Z*x for x in climb_profile(t, 1., C.max_vel_z, C.max_acc_z)])

    def test_align(self):
        a = Alignment(C)
        home = np.array([2., -1., .5])
        for i in range(20):
            a.add(10+i/10, home, 3., home+Z, 3.-2*np.pi+.5)
        self.assertIsNone(a.t)
        a.add(12., home, 3., home+Z, 3.5)
        a.add(15., ZERO, 0., -Z, 0.)
        np.testing.assert_allclose(a.t, Z)
        p, v = reference(Z, ZERO, rz(.5), Z, C.lever_body)
        np.testing.assert_allclose(v, np.cross(Z, p))
        moving = Alignment(C)
        for i in range(50):
            moving.add(10+i/10, Z*i, 0., Z*i, 0.)
        self.assertIsNone(moving.t)
        for side in (0, 1):
            rotating = Alignment(C)
            for i in range(30):
                angles = [0., .2]
                angles[side] += i*.01
                rotating.add(10+i/10, home, angles[0], home+Z, angles[1])
            self.assertIsNone(rotating.t)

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
        n.align.t = ZERO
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
            n.state, n.phase = 'FOLLOWING', 'follow'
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

    def test_short_goal_uses_last_reference_and_waits_for_brake(self):
        n = self.fly()
        start = n.p.copy()
        goal = start + [.03, 0., 0.]
        n.measured = start + [.005, 0., -.008]
        n.command(17., 'goal', (goal, 0.))
        p, v, _, a, _ = self.update(17.)
        np.testing.assert_array_equal((p, v), (start, ZERO))
        self.assertIsNone(a)
        self.assertEqual(n.phase, 'line')
        mid = self.update(17.02)
        self.assertGreater(mid[0][0], 0.)
        self.assertIsNone(mid[3])
        n.pv = np.array([-.025, .012, .02])
        self.update(17.04)
        n.command(17.04, 'stop')
        n.command(17.04, 'goal', (goal, 0.), align=True)
        self.assertEqual((n.state, n.phase), ('MOVING','goal_brake'))
        p, v = n.actual[:2]
        for i in range(1, 5):
            p, v = brake_step(p, v, .02, C)
            result = self.update(17.04+.02*i)
            np.testing.assert_allclose(result[:2], (p, v))
            self.assertIsNone(result[3])
        self.assertEqual(n.phase, 'line')
        np.testing.assert_array_equal(n.start, p)
        np.testing.assert_array_equal(n.v, ZERO)
        self.assertIsNotNone(n.alignment)
        # 短段全程禁发加速度前馈，约 1 s 后平滑结束进入转向。
        for i in range(1, 20):
            res = self.update(17.12+i*.04)
            self.assertIsNone(res[3])
        self.assertEqual(n.phase, 'line')
        self.update(18.5)
        np.testing.assert_array_equal(n.p, goal)
        self.assertEqual(n.phase, 'turn')
        self.update(19.5)
        self.assertEqual((n.state,n.phase), ('MOVING','align_wait'))

    def test_takeoff_long_line_keeps_accel_feedforward(self):
        n = self.n
        n.command(10., 'takeoff', .5)
        self.update(13.)
        n.heartbeat(13.1, 'OFFBOARD', True, True)
        self.update(13.1)
        res = self.update(13.2)
        self.assertEqual(n.phase, 'line')
        self.assertIsNotNone(res[3])
        self.assertGreater(res[3][2], 0.)

    def test_enu_translation_does_not_rotate_flight_or_braking(self):
        n = self.fly()
        home = np.array([1., .4, .2])
        offset = np.array([.12, -.07, .03])
        n.align = Alignment(C)
        for i in range(21):
            n.align.add(i/10., home, -.7, home+offset, -.7+np.deg2rad(3.053))
        n.px, n.pv, n.pa = home+offset, np.array([.1, -.04, .03]), -.32
        n.p, n.a = np.array([-1.3, .23, .5]), -.8
        n.state, n.phase, n.begin, n.spline_at = 'MOVING', 'ego', 17., 17.
        n.status_at = 17.
        n.spline = Spline([n.p]*3+[n.p+[.35,.4,.12]], [0]*4+[2]*4)
        p, v, a, acc, _ = self.update(17.2)
        ref, vel, feed = n.spline(.2)
        np.testing.assert_allclose(p, ref+offset)
        np.testing.assert_allclose([v, acc], [vel, feed])
        self.assertAlmostEqual(a, -.8)
        n.command(17.2, 'stop')
        np.testing.assert_allclose([n.p, n.v], [home, n.pv])
        self.assertAlmostEqual(n.a, n.pa)

    def test_ego_handoff_after_brake_and_candidate_timeout(self):
        n = self.fly()
        sent = []
        n.send_goal = lambda *args: sent.append(n.start.copy())
        n.pv = np.array([.025, .004, 0.])
        self.update(17.02)
        n.command(17.02, 'stop')
        n.command(17.02, 'goal', (Z*1.26, .1))
        self.assertEqual(n.phase, 'goal_brake')
        p, v = n.actual[:2]
        for i in range(1, 4):
            self.assertFalse(sent)
            p, v = brake_step(p, v, .02, C)
            np.testing.assert_allclose(self.update(17.02+.02*i)[:2], (p, v))
        self.assertEqual(n.phase, 'ego')
        np.testing.assert_allclose(sent, [p])
        n.measured = p + [.1143, 0., 0.]
        n.status_at = 17.3
        np.testing.assert_allclose(self.update(17.3)[:2], (p, ZERO))
        n.status_at = 20.1
        self.update(20.1)
        self.assertEqual((n.state, n.phase), ('HOVER', 'brake'))
        self.assertIn('未收到可用轨迹', self.calls[-2])

    def test_press(self):
        n = self.fly()
        n.command(17., 'land', 0.)
        self.assertAlmostEqual(self.update(17.1)[1][2], -.1)
        n.p = -C.press_depth_m*Z
        for i in range(25):
            result = self.update(17.2+i*.02)
            self.assertFalse(result[4])
            self.assertAlmostEqual(result[1][2], -.1)
        self.assertTrue(self.update(17.7)[4])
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
        self.preview()

    def preview(self, probe=None, *, master_port=11431):
        import rospy, tf2_ros
        from geometry_msgs.msg import PoseStamped, Vector3Stamped, Point, TransformStamped
        from nav_msgs.msg import Odometry
        from sensor_msgs.point_cloud2 import create_cloud_xyz32
        from sensor_msgs.msg import PointCloud2
        from mavros_msgs.msg import State, ExtendedState, PositionTarget
        from std_msgs.msg import Empty, String, Float32, Bool, Header
        from traj_utils.msg import Bspline
        self.assertEqual(os.environ['ROS_MASTER_URI'].rstrip('/'), f'http://127.0.0.1:{master_port}')
        rospy.init_node('uav_loopback')
        self.assertNotIn('/mavros/setpoint_raw/local', dict(rospy.get_published_topics()))
        tf, frames = tf2_ros.StaticTransformBroadcaster(), []
        level = os.getenv('UAV_LEVEL_LOOPBACK') == '1'
        local = ([('uav_odom','uav_odom_raw'), ('uav_odom_raw','camera_init')] if level
                 else [('uav_odom','camera_init')])
        for parent, child in local + [('body','uav_base'), ('uav_map','uav_odom')]:
            m = TransformStamped()
            m.header.frame_id, m.child_frame_id, m.transform.rotation.w = parent, child, 1.
            frames.append(m)
        if level:
            # 构造非零的两次对齐。输入点云和速度先逆变换到 camera_init。
            from math_util import rotation
            for frame, axis, angle in zip(frames, ('y','x'), (.012,-.018)):
                setattr(frame.transform.rotation,axis,np.sin(angle/2))
                frame.transform.rotation.w = np.cos(angle/2)
            align = rotation(frames[0].transform.rotation) @ rotation(frames[1].transform.rotation)
        tf.sendTransform(frames)
        topics = {'/fastlio/odom_world': Odometry, '/fastlio/velocity': Vector3Stamped,
                  '/mavros/local_position/odom': Odometry, '/cloud_registered': PointCloud2,
                  '/mavros/state': State, '/mavros/extended_state': ExtendedState,
                  '/uav/takeoff': Float32, '/uav/land': Float32, '/uav/stop': Empty,
                  '/uav/goal': PoseStamped}
        pub = {k: rospy.Publisher(k, v, queue_size=3) for k, v in topics.items()}
        last = {}
        for key, typ in [('state', String), ('ready', Bool), ('setpoint_preview', PositionTarget),
                         ('_ego/bspline', Bspline), ('pose', PoseStamped), ('_ego/cloud', PointCloud2),
                         ('odom', Odometry)]:
            rospy.Subscriber('/uav/'+key, typ, lambda msg, k=key: last.update({k: msg}))
        f, e = State(connected=True, mode='POSCTL'), ExtendedState(landed_state=1)
        pos, trace, px_vz = ZERO, [], 0.
        offset, bias = np.array([.31, -.17, .04]), np.zeros(3)
        px_yaw = np.deg2rad(3.053)
        # 每个方向都提供可观测的自由空间，保留规划器的未知栅格保护。
        ceiling = 2.45 if probe else 2.
        plane = np.arange(-2.6, 2.61, .08)
        walls = [[x, y, z] for x in (-2.6, 2.6) for y in plane for z in np.arange(-.8, 2.1, .08)]
        walls += [[y, x, z] for x, y, z in walls]
        walls += [[x, y, z] for x in plane for y in plane for z in (-.8, ceiling)]
        walls += [[.84, y, z] for z in np.arange(-.8, 2.01, .05) for y in (-.05, 0., .05)]
        # 先投射穿过竖直航段的顶面回波，避免同一帧的其他射线先访问交叉格而提前截断。
        walls[:0] = [[x, y, ceiling] for x in (.015, -.015) for y in (.085, -.015)]
        cloud = (np.asarray(walls) @ align).tolist() if level else walls
        test_v = np.array([.01, -.015, .005])
        def until(condition, seconds=24):
            nonlocal pos
            end = rospy.get_time()+seconds
            while not condition():
                self.assertLess(rospy.get_time(), end, (last.keys(), last.get('state'), pos))
                t, sp = rospy.Time.now(), last.get('setpoint_preview')
                if f.mode == 'OFFBOARD' and sp and not sp.type_mask & sp.IGNORE_PZ:
                    pos = xyz(sp.position)-offset
                    pos[2] = max(0., pos[2])
                    trace.append(pos.copy())
                if pos[2] > .02:
                    e.landed_state = ExtendedState.LANDED_STATE_IN_AIR
                f.header.stamp = t+rospy.Duration(5.)  # 模拟超前心跳，extended_state 保留零戳
                pub['/mavros/state'].publish(f)
                pub['/mavros/extended_state'].publish(e)
                for frame, p, topic in [('px4_map',pos+offset,'/mavros/local_position/odom'),
                                       ('uav_odom',pos+bias-C.lever_body,'/fastlio/odom_world')]:
                    o = Odometry(header=Header(stamp=t, frame_id=frame), child_frame_id='uav_base')
                    o.pose.pose.position, o.pose.pose.orientation.w = Point(*p), 1.
                    if frame == 'px4_map':
                        o.pose.pose.orientation.z = np.sin(px_yaw/2)
                        o.pose.pose.orientation.w = np.cos(px_yaw/2)
                    o.twist.twist.linear.z = px_vz if frame == 'px4_map' else 0.
                    pub[topic].publish(o)
                v = Vector3Stamped(header=Header(stamp=t, frame_id='camera_init'))
                if probe and f.armed and sp and not sp.type_mask & sp.IGNORE_VZ:
                    v.vector.z = sp.velocity.z
                if level and not f.armed:
                    v.vector.x, v.vector.y, v.vector.z = align.T @ test_v
                pub['/fastlio/velocity'].publish(v)
                pub['/cloud_registered'].publish(create_cloud_xyz32(v.header, [align.T @ pos if level else pos]+cloud))
                rospy.sleep(.03)
        def state(s):
            until(lambda: last['state'].data == s)
            print(s, pos, flush=True)
        until(lambda: last.get('ready') and last['ready'].data)
        self.assertEqual(last['pose'].header.frame_id, 'uav_map')
        self.assertEqual(last['_ego/cloud'].width, len(walls))
        if level:
            self.assertEqual(last['_ego/cloud'].header.frame_id, 'uav_odom')
            np.testing.assert_allclose(np.frombuffer(last['_ego/cloud'].data,dtype='<f4').reshape(-1,3),
                                       walls,atol=1e-6)
            np.testing.assert_allclose(xyz(last['odom'].twist.twist.linear), test_v, atol=1e-8)
            print('调平两级 TF、控制点速度和 EGO 输入点云逐点核对通过',len(walls),flush=True)
        f.armed, started = True, rospy.get_time()
        until(lambda: rospy.get_time()-started > .3)
        pub['/uav/takeoff'].publish(.5)
        state('MOVING')
        f.mode = 'OFFBOARD'
        state('HOVER')
        self.assertAlmostEqual(pos[2], .5, places=2)
        goal = PoseStamped()
        goal.header.frame_id, goal.pose.orientation.w = 'uav_map', 1.
        if probe:
            return probe(pub, goal, state, until, trace)
        # 复现 R27-04 → R27-05 的朝架残差。观察到的 LIO 位置应与指令独立。
        bias[0] = .1143
        until(lambda: abs(last['pose'].pose.position.x-bias[0]) < 1e-6)
        self.assertAlmostEqual(last['setpoint_preview'].yaw, 0.)
        goal.pose.position = Point(0., 0., 1.26)
        trace.clear()
        pub['/uav/goal'].publish(goal)
        state('MOVING')
        state('HOVER')
        msg = last['_ego/bspline']
        curve = Spline([xyz(p) for p in msg.pos_pts], msg.knots)
        np.testing.assert_allclose(curve(0.), [Z*.5, ZERO, ZERO], atol=1e-9)
        self.assertAlmostEqual(pos[2], 1.26, places=2)
        self.assertLess(np.max(np.abs(np.array(trace)[:,:2])), .001)
        bias[0] = 0.
        goal.pose.position = Point(1.7, 0., .5)
        pub['/uav/goal'].publish(goal)
        state('MOVING')
        state('HOVER')
        self.assertIn('_ego/bspline', last.keys())
        self.assertLess(np.linalg.norm(pos-[1.7,0,.5]), .04)
        self.assertGreater(min(np.linalg.norm(p[:2]-[.84,0.]) for p in trace), .4)
        # 指令只需前移 10 cm，实测相距 21.43 cm。仍走 EGO 并从悬停指令起步。
        bias[0] = -.1143
        until(lambda: abs(last['pose'].pose.position.x-(1.7+bias[0])) < 1e-6)
        previous = last['_ego/bspline'].traj_id
        goal.pose.position = Point(1.8, 0., .5)
        pub['/uav/goal'].publish(goal)
        state('MOVING')
        state('HOVER')
        msg = last['_ego/bspline']
        self.assertGreater(msg.traj_id, previous)
        curve = Spline([xyz(p) for p in msg.pos_pts], msg.knots)
        np.testing.assert_allclose(curve(0.), [[1.7,0.,.5], ZERO, ZERO], atol=1e-9)
        np.testing.assert_allclose(pos, [1.8,0.,.5], atol=1e-6)
        bias[0] = 0.
        until(lambda: abs(last['pose'].pose.position.x-1.8) < 1e-6)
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
                self.assertAlmostEqual(last['setpoint_preview'].position.z-offset[2], pos[2], places=2)
                px_vz = 0.
        pos, e.landed_state, start = pos*[1,1,0], 1, rospy.get_time()
        until(lambda: rospy.get_time()-start > .3)
        f.armed = False
        state('IDLE')
        pub['/uav/stop'].publish(Empty())
