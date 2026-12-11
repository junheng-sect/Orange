"""Bounded position and velocity references for a moving M65 roof."""
from collections import deque
from copy import copy
import json
import threading
import time

import numpy as np
import rospy
from geometry_msgs.msg import PoseStamped, TwistStamped
from std_msgs.msg import Empty, String
from traj_utils.srv import CheckTrajectory

from drone_navigation.core import check_goal_bounds, wrap
from drone_navigation.msg import NavigationCommand
from drone_navigation.ros_common import quat, rotation, xyz
from drone_navigation.srv import SetRoofFollow
from nav_forward import path_of, yaw_of
from tether_m65 import rotate
from vertical_profile import DEFAULT_FOLLOW_PROFILE, MAX_MAP_Z, TETHER_FOLLOW_PROFILES
from .roof_reference import RoofEstimate, advance, stopping_points
from .runtime import MissionAbort, is_msg_fresh

MAX_AGE = .35
PERIOD = .02
CLEARANCE_LEASE = .25


def step_reference(position, velocity, target, feedforward, vmax, amax, dt=PERIOD):
    return advance((position, velocity, None), target, feedforward, vmax, amax, dt, shaped=False)


def roof_velocity(transform, offset, car_yaw, twist):
    body = np.asarray(twist[:2]) + twist[2] * np.array([-offset[1], offset[0]])
    return np.linalg.solve(transform[:2, :2], rotate(body, car_yaw))


def summarize(samples):
    if not samples:
        return {}
    rows = np.asarray(samples)
    distances = np.hypot(rows[:, 1], rows[:, 2])
    moving = np.flatnonzero(rows[:, 3] > .01)
    start = rows[moving[0], 0] if moving.size else rows[0, 0]
    stop = rows[moving[-1], 0] if moving.size else rows[-1, 0]
    first = rows[(rows[:, 0] >= start - .25) & (rows[:, 0] <= start + 1.5)]
    last = rows[rows[:, 0] >= stop - 1.5]
    lag = first[np.argmin(first[:, 1])]
    lead = last[np.argmax(last[:, 1])]
    maximum = int(np.argmax(distances))
    cross = int(np.argmax(np.abs(rows[:, 2])))
    return dict(max_xy_m=float(distances[maximum]), max_at_ros=float(rows[maximum, 0]),
                p95_xy_m=float(np.percentile(distances, 95)),
                startup_lag_m=max(0., -float(lag[1])), startup_lag_at_ros=float(lag[0]),
                stop_lead_m=max(0., float(lead[1])), stop_lead_at_ros=float(lead[0]),
                max_cross_track_m=abs(float(rows[cross, 2])),
                max_cross_track_at_ros=float(rows[cross, 0]))


class RoofFollow:
    def __init__(self, drone, car, height, profile=DEFAULT_FOLLOW_PROFILE, *,
                 check_service='/drone_nav/check_trajectory'):
        self.drone, self.car, self.height = drone, car, height
        if profile not in TETHER_FOLLOW_PROFILES:
            raise ValueError('未知随动配置：' + str(profile))
        self.profile = profile
        self.poses, self.twists = deque(maxlen=64), deque(maxlen=64)
        self.lock = threading.Lock()
        self.status = None
        self.samples = []
        self.stop = threading.Event()
        self.clearance_ready = threading.Event()
        self.worker = None
        self.error = ''
        self.first_fault = None
        self.input_times = {}
        self.last_clearance = None
        self.parked = None
        self.reference = None
        # Only one request is in flight. Reuse its TCPROS connection for this trip;
        # a transport failure is reported to the guard like any other failed check.
        self.check = rospy.ServiceProxy(check_service, CheckTrajectory, persistent=True)
        self.set_mode = rospy.ServiceProxy('/drone_nav/set_roof_follow', SetRoofFollow)
        self.command = rospy.Publisher('/drone_nav/roof_follow_command', NavigationCommand, queue_size=1)
        self.cancel = rospy.Publisher('/drone_nav/cancel', Empty, queue_size=1)
        self.subscribers = [
            rospy.Subscriber('/car/pose', PoseStamped, self._receive, (self.poses, 'map'), queue_size=10),
            rospy.Subscriber('/car/twist', TwistStamped, self._receive, (self.twists, 'car_base'), queue_size=10),
            rospy.Subscriber('/car/status', String, self._status, queue_size=1),
        ]

    def _status(self, msg):
        try:
            self.status = (time.monotonic(), json.loads(msg.data))
        except ValueError:
            self.status = None

    def _receive(self, msg, args):
        buffer, frame = args
        with self.lock:
            if msg.header.frame_id != frame:
                buffer.clear()
                return
            if buffer and msg.header.stamp <= buffer[-1][0].header.stamp:
                buffer.clear()
            buffer.append((msg, time.monotonic()))

    def _telemetry(self, now, odom_stamp, home_z):
        with self.lock:
            poses, twists = tuple(self.poses), tuple(self.twists)
        self.input_times = dict(odom_stamp=odom_stamp, odom_age_s=now - odom_stamp)
        for name, items in (('pose', poses), ('twist', twists)):
            if items:
                msg, receipt = items[-1]
                stamp = msg.header.stamp.to_sec()
                self.input_times.update({name + '_stamp': stamp, name + '_age_s': now - stamp,
                                         name + '_receipt_age_s': time.monotonic() - receipt})
        st = self.status
        if st is None or time.monotonic() - st[0] > 2. or not (
            st[1].get('valid') and st[1].get('clock') and st[1].get('drone_map_ok')
        ):
            raise MissionAbort('车桥地图、定位或对时失效')
        if st[1].get('calibration') != self.calibration:
            raise MissionAbort('车桥标定与本趟标定不一致')
        if not all(items and is_msg_fresh(*items[-1], MAX_AGE) for items in (poses, twists)):
            raise MissionAbort('车位姿或速度缺失/超过 0.35 s')

        def evaluate(when):
            pose = min(poses, key=lambda item: abs(item[0].header.stamp.to_sec() - when))[0]
            twist = min(twists, key=lambda item: abs(item[0].header.stamp.to_sec() - when))[0]
            stamp = pose.header.stamp.to_sec()
            self.input_times.update(query_stamp=when, selected_pose_stamp=stamp,
                                    selected_twist_stamp=twist.header.stamp.to_sec())
            if abs(when - stamp) > MAX_AGE or abs(twist.header.stamp.to_sec() - stamp) > .12:
                raise MissionAbort('车位姿与速度无法按源戳配对')
            v = np.r_[xyz(twist.twist.linear)[:2], twist.twist.angular.z]
            p = pose.pose
            local = self.car_map_from_world @ np.r_[xyz(p.position), 1.]
            yaw = wrap(yaw_of(p.orientation) + self.car_map_yaw)
            if not np.isfinite(np.r_[local, yaw, v]).all():
                raise MissionAbort('车姿或速度含无效数值')
            roof = self.car.target_above(np.r_[local[:2], yaw], home_z, self.height)
            speed = roof_velocity(self.car.car_from_odom, self.car.roof_offset, yaw, v)
            age = when - stamp
            roof[:2] += speed * age
            return roof, speed, age, abs(when - twist.header.stamp.to_sec())

        return evaluate(now), evaluate(odom_stamp)

    def setup(self):
        from car_bridge.calib import signature
        site = self.car.site
        self.calibration = signature(site)
        self.car_map_from_world = np.linalg.inv(site['map_car'])
        self.car_map_yaw = np.arctan2(self.car_map_from_world[1, 0], self.car_map_from_world[0, 0])

    def require_inputs(self, home_z):
        now = rospy.Time.now().to_sec()
        self._telemetry(now, now, home_z)

    def start(self, home_z, yaw, axis, guard):
        self.require_inputs(home_z)
        run_seq = self.drone.s.get('gateway_status', 'run_seq')
        if type(run_seq) is not int:
            raise MissionAbort('网关没有本趟 run_seq')
        p, _, _ = self.drone.pose()
        self.reference = (p[:2].copy(), np.zeros(2), np.zeros(2))
        self._mode(run_seq, True, guard)
        self.worker = threading.Thread(target=self._run, args=(run_seq, home_z, yaw, axis),
                                       daemon=True, name='roof-follow')
        self.worker.start()

    def _mode(self, run_seq, start, guard):
        reply = self.drone.service_call('set_roof_follow', self.set_mode, guard=guard,
                                        run_seq=run_seq, start=start, profile=self.profile)
        if not reply.success:
            raise MissionAbort(reply.message)

    def finish(self, guard):
        self._mode(self.drone.s.get('gateway_status', 'run_seq'), False, guard)
        self.stop.set()
        self.worker.join(.5)

    def abort(self):
        self.stop.set()
        for _ in range(3):
            self.cancel.publish(Empty())
            time.sleep(.02)

    def close(self):
        self.stop.set()
        if self.worker is not None:
            self.worker.join(.5)
        self.check.close()
        for subscriber in self.subscribers:
            subscriber.unregister()

    def guard(self):
        if self.error:
            raise MissionAbort(self.error)

    def _check_async(self, points):
        request = path_of(points)
        result = []
        started = time.monotonic()

        def query():
            try:
                reply = self.check(request)
                reason = '' if reply.valid else (reply.reason or '空中轨迹未通过')
            except Exception as exc:
                reason = str(exc) or '净空检查失败'
            result.append(dict(reason=reason, elapsed_s=time.monotonic() - started))

        threading.Thread(target=query, daemon=True, name='roof-clearance').start()
        return result

    def _run(self, run_seq, home_z, yaw, axis):
        shaped = self.profile == 'shaped-pva'
        estimate = RoofEstimate()
        checked = time.monotonic()
        check_at, pending, previous = -np.inf, None, checked - PERIOD
        last_sample = -np.inf
        vmax = min(.45, self.drone.cfg['max_vel'])
        amax = min(.40, self.drone.cfg['max_acc'])
        z = home_z + self.height
        try:
            while not self.stop.is_set() and not rospy.is_shutdown():
                wall = time.monotonic()
                stamp = rospy.Time.now()
                odom, received = self.drone.s.odom, self.drone.s.odom_at
                if not is_msg_fresh(odom, received, MAX_AGE):
                    stamp_s = odom.header.stamp.to_sec() if odom is not None else None
                    self.input_times.update(odom_stamp=stamp_s,
                                            odom_age_s=stamp.to_sec()-stamp_s if stamp_s is not None else None)
                    raise MissionAbort('飞机里程计过期')
                now, sample_stamp = stamp.to_sec(), odom.header.stamp.to_sec()
                (target, feed, age, twist_age), (roof, roof_speed, _, _) = self._telemetry(now, sample_stamp, home_z)
                parked = self.parked
                if parked is not None:
                    target, feed = parked, np.zeros(2)
                p = xyz(odom.pose.pose.position)
                velocity = rotation(quat(odom.pose.pose.orientation)) @ xyz(odom.twist.twist.linear)
                if not np.isfinite(np.r_[p, velocity]).all():
                    raise MissionAbort('飞机里程计含无效数值')
                dt = max(.001, wall - previous)
                previous = wall
                if not shaped:
                    dt = min(PERIOD, dt)
                pose_stamp = now - age
                target_xy = target[:2]
                if shaped and parked is None:
                    target_xy = estimate.update(target_xy, feed, pose_stamp, dt)
                self.reference = advance(self.reference, target_xy, feed, vmax, amax, dt, shaped)
                pos, vel, accel = self.reference
                if pending:
                    self.last_clearance = pending[0]
                    if self.last_clearance['reason']:
                        raise MissionAbort('空中净空失效：' + self.last_clearance['reason'])
                    checked, pending = check_at, None
                    self.clearance_ready.set()
                if wall - checked > CLEARANCE_LEASE:
                    raise MissionAbort('空中净空检查超时')
                r, t = self.drone.reference
                ref = np.r_[pos, z]
                check_goal_bounds([ref], self.drone.cfg, ['roof follow'])
                if (r @ ref + t)[2] > MAX_MAP_Z:
                    raise MissionAbort('随动参考超过室内地图限高')
                if pending is None and wall - check_at >= .10:
                    # Check reaction travel and braking from measured motion, plus
                    # the reference's own short rollout and braking endpoint.
                    stop_actual = p + velocity * (CLEARANCE_LEASE + np.linalg.norm(velocity) / (2. * amax))
                    future = self.reference
                    prediction = copy(estimate)
                    points = [p, stop_actual, p, ref]
                    for n in range(1, 8):
                        future_target = target_xy + feed * (.05 * n)
                        if shaped and parked is None:
                            future_target = prediction.update(future_target, feed, pose_stamp, .05)
                        future = advance(future, future_target, feed, vmax, amax, .05, shaped)
                        points.append(np.r_[future[0], z])
                    if shaped:
                        # GridMap::checkPath accepts at most 2000 poses per request.
                        points.extend(np.r_[xy, z] for xy in stopping_points(future, amax, 2000 - len(points)))
                    else:
                        fp, fv, _ = future
                        points.append(np.r_[fp + fv * np.linalg.norm(fv) / (2. * amax), z])
                    pending, check_at = self._check_async(points), wall
                if sample_stamp > last_sample:
                    error = p[:2] - roof[:2]
                    along, cross = np.dot(error, axis), np.dot(error, [-axis[1], axis[0]])
                    self.samples.append([sample_stamp, float(along), float(cross), float(np.linalg.norm(roof_speed)),
                                         float(np.linalg.norm(vel)), float(np.linalg.norm(velocity[:2])), age, twist_age])
                    last_sample = sample_stamp
                cmd = NavigationCommand()
                cmd.header.stamp, cmd.header.frame_id, cmd.generation = stamp, 'drone_odom', run_seq
                cmd.position.x, cmd.position.y, cmd.position.z = ref
                cmd.velocity.x, cmd.velocity.y = vel
                cmd.acceleration.x, cmd.acceleration.y = accel
                cmd.yaw = yaw
                self.command.publish(cmd)
                self.stop.wait(max(0., PERIOD - (time.monotonic() - wall)))
        except Exception as exc:
            if not self.stop.is_set():
                reason = str(exc) or type(exc).__name__
                wall = time.monotonic()
                self.first_fault = dict(source='roof_follow', reason=reason, phase=self.drone.s.phase,
                                        run_seq=run_seq, ros=rospy.Time.now().to_sec(), monotonic=wall,
                                        inputs=self.input_times.copy(), last_clearance=self.last_clearance,
                                        pending_clearance_s=wall-check_at if pending == [] else None)
                self.error = reason
                self.cancel.publish(Empty())
