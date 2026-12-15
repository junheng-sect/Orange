#!/usr/bin/env python3
"""单机控制。内部参考均用 drone_odom，输出时才转 PX4 ENU。"""
import argparse
import threading
from collections import deque
from math import radians
from pathlib import Path
from types import SimpleNamespace
import numpy as np
import yaml
from math_util import (Alignment, FollowFeed, Spline, brake_step, cloud_xyz, follow_step, line_step,
                       reference, rotation, turn, wrap, xyz, yaw, validate)

Z = np.array([0., 0., 1.])
ZERO = np.zeros(3)
norm = np.linalg.norm


def held_since(start, condition, now):
    if not condition:
        return None
    return now if start is None else start


class Control:
    def __init__(self, cfg):
        self.c, self.align = validate(cfg), Alignment(cfg)
        self.state, self.mode, self.phase = 'IDLE', '', ''
        self.armed = self.connected = self.ready = self.released = False
        self.fcu_at = self.px_at = self.lio_at = self.ext_at = self.status_at = 0.
        self.ground = self.air = False
        self.pre = self.touch = self.map_tf = self.ground_z = None
        self.p = self.v = self.measured = self.speed = self.follow_acc = ZERO
        self.settled_at = None
        self.a = self.heading = 0.

    def fresh(self, now, stamp, timeout=None):
        return stamp > 0 and -self.c.future_tolerance_s <= now-stamp <= (timeout or self.c.odom_timeout_s)

    def inside(self, p):
        return (np.all(p >= self.c.bounds_min) and np.all(p <= self.c.bounds_max)
                and (self.map_tf is None or (self.map_tf[0] @ p + self.map_tf[1])[2] <= self.c.max_map_z))

    def heartbeat(self, now, mode, armed, connected):
        if armed and not self.armed:
            self.arm_at = now
        if (self.mode == 'OFFBOARD' and mode != 'OFFBOARD') or (self.phase == 'prepare'
                and (not armed or mode not in ('POSCTL', 'OFFBOARD'))):
            self.stop(True)
        self.fcu_at, self.mode, self.armed, self.connected = now, mode, armed, connected
        if not armed:
            self.released = False

    def stop(self, release=False, *, warning=None):
        if warning:
            self.warn(warning)
        self.cancel()
        if release or self.state == 'IDLE' or self.phase == 'prepare' or self.touch is not None:
            self.state, self.phase, self.released = 'IDLE', '', True
            self.touch = self.pre = self.ground_z = None
        elif self.phase != 'brake':
            self.p, v, self.a = self.actual
            # 退出下压立即定高，重复 stop 也不能把实测下降速度重新送回飞控。
            self.v = ZERO if self.phase == 'press' else v
            self.state, self.phase, self.press = 'HOVER', 'brake', None
        self.acc, self.follow_acc, self.settled_at = None, ZERO, None

    def command(self, now, cmd, value=None):
        if cmd == 'stop':
            return self.stop()
        if not self.ready or not self.armed or not self.connected:
            return
        c = self.c
        if cmd == 'takeoff':
            if (self.state != 'IDLE' or self.mode not in ('POSCTL', 'OFFBOARD') or not self.on_ground(now)
                    or not np.isfinite(value) or value <= 0 or not self.inside(self.measured+Z*value)):
                return
            self.state, self.phase, self.height = 'MOVING', 'prepare', value
            self.attempts, self.next_try, self.released = 0, now, False
            return
        if self.mode != 'OFFBOARD' or self.state not in ('HOVER', 'FOLLOWING'):
            return
        if cmd == 'land' and self.state == 'HOVER' and self.air and np.isfinite(value):
            if self.ground_z is None:
                return self.warn('未记录本次起飞参考高度，拒绝降落')
            if not self.fresh(now, self.ext_at, c.fcu_timeout_s):
                return
            self.state, self.phase, self.saw_descent = 'LANDING', 'down', False
            self.fast_low = self.slow_low = self.press = None
            self.descent = min(value, c.max_vel_z) if value > 0 else c.land_vel
            self.p, self.v, self.a = self.measured, ZERO, self.heading
        elif cmd in ('goal', 'follow_target') and self.inside(value[0]):
            if cmd == 'follow_target':
                if self.state != 'FOLLOWING':
                    self.follow_acc, self.follow_feed = ZERO, FollowFeed(c)
                self.follow_feed.update(now, value[0])
                self.state, self.phase = 'FOLLOWING', 'follow'
            elif self.state == 'HOVER':
                self.state, self.phase, self.start = 'MOVING', 'line', self.measured
                if norm(value[0]-self.measured) >= c.short_leg_m:
                    self.phase, self.spline = 'ego', None
                    self.send_goal(*value)
            else:
                return
            self.target, self.yaw_target, self.begin = *value, now

    def on_ground(self, now):
        return self.ground and self.fresh(now, self.ext_at, self.c.fcu_timeout_s)

    def prepare(self, now):
        c = self.c
        if (not self.ready or not self.on_ground(now) or not self.armed
                or self.mode not in ('POSCTL', 'OFFBOARD')):
            self.stop(True)
        elif self.mode == 'OFFBOARD':
            self.start, self.ground_z, self.begin = self.measured, self.actual[0][2], now
            self.target, self.yaw_target = self.start+Z*self.height, self.heading
            self.phase, self.p, self.v, self.a = 'line', self.start, ZERO, self.heading
        elif now >= max(self.arm_at+c.takeoff_delay_s, self.pre+1, self.next_try):
            if self.attempts >= c.mode_attempts:
                return self.stop(True)
            self.attempts += 1
            self.next_try = now + c.mode_retry_s
            self.request('OFFBOARD')

    def planner_status(self, now, status):
        self.status_at = now
        # 该规划器把 EMERGENCY_STOP 编为 5，输入超时时还会发非数字状态。
        if self.phase == 'ego' and status not in ('0', '1', '2', '3', '4', '6'):
            self.stop(warning='规划器停止，取消目标')

    def move(self, now, dt):
        c, elapsed = self.c, now-self.begin
        if self.phase == 'ego':
            if not self.fresh(now, self.status_at, c.planner_timeout_s):
                return self.stop(warning='规划器状态过期，刹停悬停')
            if self.spline is None:
                if elapsed > c.candidate_timeout_s:
                    self.stop(warning='未收到可用轨迹，取消目标')
                return
            t = now-self.spline_at
            self.p, self.v, self.acc = self.spline(t)
            if t < self.spline.duration:
                return
            if t-self.spline.duration > c.planner_timeout_s or norm(self.p-self.target) > c.arrival_m:
                return self.stop(warning='轨迹已结束但未到目标，取消目标')
        elif self.phase == 'line':
            self.p, self.v, self.acc = line_step(elapsed, self.start, self.target, c)
            if norm(self.v) or norm(self.acc):
                return
        self.phase, self.p, self.v, self.acc = 'turn', self.target, ZERO, None
        stable = norm(self.target-self.measured) <= c.arrival_m and norm(self.speed) <= c.settled_mps
        if stable:
            self.a = turn(self.a, self.yaw_target, dt, c)
        arrived = (stable and self.air and self.fresh(now, self.ext_at, c.fcu_timeout_s)
                   and abs(wrap(self.heading-self.yaw_target)) <= radians(c.arrival_deg)
                   and abs(wrap(self.a-self.yaw_target)) < 1e-6)
        self.settled_at = held_since(self.settled_at, arrived, now)
        if self.settled_at is not None and now >= self.settled_at+c.settle_s:
            self.state, self.phase, self.settled_at = 'HOVER', '', None

    def land(self, now, dt):
        c = self.c
        p, v, _ = self.actual
        if self.press is None:
            h, vxy = p[2]-self.ground_z, norm(v[:2])
            if h > c.press_fast_height_m and v[2] < -c.press_fast_vz_mps:
                self.saw_descent = True
            fast = (self.saw_descent and h <= c.press_fast_height_m and
                    abs(v[2]) <= c.press_fast_vz_mps and vxy <= c.press_xy_mps)
            slow = h <= c.press_slow_height_m and abs(v[2]) <= c.press_slow_vz_mps and vxy <= c.press_xy_mps
            self.fast_low = held_since(self.fast_low, fast, now)
            self.slow_low = held_since(self.slow_low, slow, now)
            self.v = -Z*self.descent
            self.p = self.p + self.v*dt
            if ((self.fast_low is not None and now >= self.fast_low+c.press_fast_hold_s) or
                    (self.slow_low is not None and now >= self.slow_low+c.press_slow_hold_s) or
                    self.p[2] <= self.ground_z-c.press_depth_m):
                self.press, self.phase = now, 'press'
        if self.press is not None:
            if abs(v[2]) > c.press_max_vz_mps:
                return self.stop(warning=f'下压实测 vz={v[2]:+.3f} m/s，绝对值超过 {c.press_max_vz_mps:.2f} m/s，已停降，请接管')
            if now-self.press >= c.press_timeout_s:
                return self.stop(warning='下压超时，已停降，请飞手接管')
            self.v = -Z*c.press_vel

    def touchdown(self, now):
        if self.touch is None:
            self.touch = self.next_try = now
        if not self.armed:
            self.request('POSCTL')
            self.stop(True)
        elif not self.on_ground(now) or now-self.touch >= self.c.disarm_timeout_s:
            self.warn('无法确认上锁，请飞手接管')
            self.stop(True)
        elif now >= self.next_try:
            self.next_try = now+1.
            self.request('disarm')

    def tick(self, now, dt):
        c, r = self.c, self.align.r
        px_ok = self.connected and self.fresh(now, self.fcu_at, c.fcu_timeout_s) and self.fresh(now, self.px_at)
        self.ready = bool(px_ok and r is not None and self.fresh(now, self.lio_at) and self.inside(self.measured))
        if not px_ok or r is None:
            if self.state != 'IDLE':
                self.stop(True)
            self.pre = None
            return
        self.actual = r.T @ (self.px-self.align.t), r.T @ self.pv, wrap(self.pa-yaw(r))
        self.acc = None
        if self.state == 'LANDING' and (self.touch is not None or self.on_ground(now)):
            return self.touchdown(now)
        if self.phase == 'prepare':
            self.pre = self.pre or now
            self.prepare(now)
        if self.state == 'IDLE' or self.phase == 'prepare':
            if self.released or not self.ready or not self.on_ground(now) or self.mode != 'POSCTL':
                self.pre = None
                return
            self.pre = self.pre or now
            self.p, self.v, self.a = self.actual[0]-Z*c.ground_drop_m, ZERO, self.actual[2]
        elif not self.armed or self.mode != 'OFFBOARD':
            return self.stop(True)
        elif not self.ready and self.phase != 'brake':
            self.stop()
        elif self.state == 'MOVING':
            self.move(now, dt)
        elif self.state == 'LANDING':
            self.land(now, dt)
        elif self.state == 'FOLLOWING':
            if now-self.begin > c.follow_timeout_s:
                self.stop()
            else:
                feed = self.follow_feed.v if now <= self.begin+c.follow_feed_gap_s else ZERO
                self.p, self.v, self.follow_acc, self.a = follow_step(
                    self.p, self.v, self.follow_acc, self.a, self.target, feed, self.yaw_target, dt, c)
                self.acc = self.follow_acc
        elif self.phase == 'brake':
            self.p, self.v = brake_step(self.p, self.v, dt, c)
        if self.state in ('MOVING', 'FOLLOWING') and self.phase != 'prepare' and not self.inside(self.p):
            self.stop()
        return (r @ self.p + self.align.t, r @ self.v, wrap(self.a+yaw(r)),
                None if self.acc is None else r @ self.acc, self.phase == 'press')


def stamp(m):
    return m.header.stamp.to_sec()


class Node(Control):
    def __init__(self, args):
        super().__init__(SimpleNamespace(**yaml.safe_load(args.config.read_text())))
        self.lock, self.samples = threading.RLock(), deque(maxlen=40)
        self.buf = tf2_ros.Buffer(debug=False)
        self.listener = tf2_ros.TransformListener(self.buf)
        self.pub = {k: rospy.Publisher('/uav/'+k, typ, queue_size=2) for k, typ in (
            ('pose', PoseStamped), ('odom', Odometry), ('state', String), ('ready', Bool),
            ('_ego/cloud', PointCloud2), ('_ego/sensor_odom', Odometry), ('_ego/goal', PoseStamped),
            ('_ego/cancel', Empty), ('setpoint_preview', PositionTarget))}
        self.busy = {k: threading.Lock() for k in ('disarm', 'OFFBOARD', 'POSCTL')}
        self.out = rospy.Publisher('/mavros/setpoint_raw/local', PositionTarget, queue_size=1) if args.enable_output else None
        self.warn = rospy.logwarn
        self.cancel = lambda: self.pub['_ego/cancel'].publish(Empty())
        for key, typ in [('takeoff', Float32), ('goal', PoseStamped), ('follow_target', PoseStamped),
                         ('land', Float32), ('stop', Empty), ('_ego/status', String), ('_ego/bspline', Bspline)]:
            rospy.Subscriber('/uav/'+key, typ, self.recv, key, queue_size=1)
        for key, typ in [('state', State), ('extended_state', ExtendedState), ('local_position/odom', Odometry)]:
            rospy.Subscriber('/mavros/'+key, typ, self.recv, key, queue_size=5)
        od = message_filters.Subscriber('/fastlio/odom_world', Odometry)
        vel = message_filters.Subscriber('/fastlio/velocity', Vector3Stamped)
        cloud = message_filters.Subscriber('/cloud_registered', PointCloud2, queue_size=1, buff_size=16777216)
        message_filters.TimeSynchronizer([od, vel], 20).registerCallback(self.lio)
        message_filters.TimeSynchronizer([od, cloud], 10).registerCallback(self.cloud)

    def tf(self, parent, child):
        tf = self.buf.lookup_transform(parent, child, rospy.Time()).transform
        return rotation(tf.rotation), xyz(tf.translation)

    def lio(self, o, vel):
        try:
            s = stamp(o)
            if (o.header.frame_id, o.child_frame_id, vel.header.frame_id) != ('drone_odom', 'drone_base', 'camera_init'):
                return
            if not self.fresh(rospy.get_time(), s) or s <= self.lio_at:
                return
            with self.lock:
                px = min(self.samples, key=lambda x: abs(x[0]-s), default=None)
            if px is None or abs(px[0]-s) > self.c.pairing_s:
                return
            _, pos, speed, angle, omega = px
            r = rotation(o.pose.pose.orientation)
            p, v = reference(xyz(o.pose.pose.position), self.tf('drone_odom','camera_init')[0] @ xyz(vel.vector),
                             r, omega, self.c.lever_body)
            nav = Odometry(header=o.header, child_frame_id='uav_base')
            nav.pose.pose = Pose(Point(*p), o.pose.pose.orientation)
            nav.twist.twist = Twist(Vector3(*(r.T @ v)), Vector3(*omega))
            pose, transform = PoseStamped(o.header, nav.pose.pose), None
            try:
                tf = self.buf.lookup_transform('drone_map', 'drone_odom', rospy.Time())
                transform = rotation(tf.transform.rotation), xyz(tf.transform.translation)
                pose = do_transform_pose(pose, tf)
                pose.header.stamp = o.header.stamp
            except tf2_ros.TransformException:
                pass
            with self.lock:
                stationary = (self.connected and self.fresh(rospy.get_time(), self.fcu_at, self.c.fcu_timeout_s)
                              and self.on_ground(rospy.get_time()) and max(norm(v), norm(speed)) <= self.c.settled_mps)
                self.align.add(s, p, yaw(r), pos, angle, stationary)
                self.lio_at, self.measured, self.speed, self.heading, self.map_tf = s, p, v, yaw(r), transform
            self.pub['odom'].publish(nav)
            self.pub['pose'].publish(pose)
        except (ValueError, tf2_ros.TransformException) as e:
            rospy.logwarn_throttle(2., str(e))

    def cloud(self, o, m):
        try:
            if ((m.header.frame_id, o.header.frame_id, o.child_frame_id) != ('camera_init', 'drone_odom', 'drone_base')
                    or not self.fresh(rospy.get_time(), stamp(m))):
                return
            a, t = self.tf('drone_odom', 'camera_init')
            imu, r = xyz(o.pose.pose.position), rotation(o.pose.pose.orientation)
            points = cloud_xyz(m, a, t, imu+r @ self.c.lever_body, r, self.c.body_half_extent)
            if not len(points):
                return
            origin = imu + r @ self.tf('drone_base', 'body')[0] @ self.c.sensor_offset_imu
            sensor = Odometry(header=o.header, child_frame_id='lidar')
            sensor.pose.pose = Pose(Point(*origin), o.pose.pose.orientation)
            fields = [PointField(k, i*4, PointField.FLOAT32, 1) for i, k in enumerate('xyz')]
            cloud = PointCloud2(o.header, 1, len(points), fields, False, 12, 12*len(points), points.tobytes(), True)
            self.pub['_ego/sensor_odom'].publish(sensor)
            self.pub['_ego/cloud'].publish(cloud)
        except (KeyError, ValueError, tf2_ros.TransformException) as e:
            rospy.logwarn_throttle(2., str(e))

    def send_goal(self, p, a):
        target = PoseStamped(Header(stamp=rospy.Time.now(), frame_id='drone_odom'),
                             Pose(Point(*p), Quaternion(0, 0, np.sin(a/2), np.cos(a/2))))
        self.pub['_ego/goal'].publish(target)

    def recv(self, m, key):
        with self.lock:
            now = rospy.get_time()
            try:
                if key == 'state':
                    self.heartbeat(now, m.mode, m.armed, m.connected)
                elif key == 'extended_state':
                    self.ext_at, self.ground, self.air = now, m.landed_state == 1, m.landed_state == 2
                elif key == 'local_position/odom':
                    if ((m.header.frame_id, m.child_frame_id) != ('px4_map', 'drone_base')
                            or not self.fresh(now, stamp(m)) or stamp(m) <= self.px_at):
                        return
                    r = rotation(m.pose.pose.orientation)
                    sample = stamp(m), xyz(m.pose.pose.position), r @ xyz(m.twist.twist.linear), yaw(r), xyz(m.twist.twist.angular)
                    self.samples.append(sample)
                    self.px_at, self.px, self.pv, self.pa, _ = sample
                elif key == '_ego/status':
                    self.planner_status(now, m.data)
                elif key == '_ego/bspline':
                    start = m.start_time.to_sec()
                    if (self.phase == 'ego' and start >= self.begin
                            and (self.spline is None or start > self.spline_at)):
                        if m.order != 3 or not self.fresh(now, start):
                            return self.stop()
                        self.spline = Spline([xyz(p) for p in m.pos_pts], m.knots)
                        self.spline_at = start
                elif key in ('goal', 'follow_target'):
                    if m.header.frame_id not in ('drone_odom', 'drone_map', 'map'):
                        return
                    if key == 'follow_target' and not self.fresh(now, stamp(m), self.c.follow_timeout_s):
                        return
                    r, t = self.tf('drone_odom', m.header.frame_id)
                    self.command(now, key, (r @ xyz(m.pose.position)+t, yaw(r @ rotation(m.pose.orientation))))
                else:
                    self.command(now, key, getattr(m, 'data', None))
            except (ValueError, tf2_ros.TransformException) as e:
                rospy.logwarn_throttle(1., str(e))
                if key == '_ego/bspline':
                    self.stop()

    def request(self, action):
        def call():
            try:
                with self.lock:
                    if action == 'OFFBOARD' and (self.phase != 'prepare' or self.mode != 'POSCTL' or not self.armed):
                        return
                    if action == 'disarm' and (self.touch is None or not self.on_ground(rospy.get_time())):
                        return
                    if action == 'POSCTL' and (self.armed or self.mode != 'OFFBOARD'):
                        return
                if action == 'disarm':
                    rospy.ServiceProxy('/mavros/cmd/arming', CommandBool)(False)
                else:
                    rospy.ServiceProxy('/mavros/set_mode', SetMode)(0, action)
            except rospy.ServiceException as e:
                rospy.logwarn(str(e))
            finally:
                self.busy[action].release()
        if self.out is not None and self.busy[action].acquire(False):
            threading.Thread(target=call, daemon=True).start()

    def publish(self, p, v, a, acc, press):
        m = PositionTarget(header=Header(frame_id='px4_map', stamp=rospy.Time.now()))
        m.coordinate_frame, m.type_mask = m.FRAME_LOCAL_NED, m.IGNORE_YAW_RATE
        m.position, m.velocity, m.yaw = Point(*p), Vector3(*v), a
        if acc is None:
            m.type_mask |= m.IGNORE_AFX | m.IGNORE_AFY | m.IGNORE_AFZ
        else:
            m.acceleration_or_force = Vector3(*acc)
        if press:
            m.type_mask |= m.IGNORE_PZ
        self.pub['setpoint_preview'].publish(m)
        if self.out is not None:
            self.out.publish(m)

    def run(self):
        rate, last, i = rospy.Rate(50), rospy.get_time(), 0
        while not rospy.is_shutdown():
            with self.lock:
                now = rospy.get_time()
                target = self.tick(now, max(1e-6, min(now-last, .05)))
                if target:
                    self.publish(*target)
                if i % 5 == 0:
                    self.pub['state'].publish(self.state)
                    self.pub['ready'].publish(self.ready)
                last, i = now, i+1
            rate.sleep()


if __name__ == '__main__':
    import rospy, tf2_ros, message_filters
    from geometry_msgs.msg import PoseStamped, Pose, Point, Quaternion, Vector3, Vector3Stamped, Twist
    from mavros_msgs.msg import State, ExtendedState, PositionTarget
    from mavros_msgs.srv import SetMode, CommandBool
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import PointCloud2, PointField
    from std_msgs.msg import Bool, Float32, String, Empty, Header
    from tf2_geometry_msgs import do_transform_pose
    from traj_utils.msg import Bspline
    parser = argparse.ArgumentParser()
    parser.add_argument('--config', type=Path, default=Path(__file__).with_name('uav.yaml'))
    parser.add_argument('--enable-output', action='store_true')
    rospy.init_node('uav_simple')
    Node(parser.parse_args(rospy.myargv()[1:])).run()
