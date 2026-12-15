"""Bounded position and velocity references for a moving M65 roof."""
from orange_gates import LIMITS
from orange_gates.events import fault_event, refusal_code
from bisect import bisect_right
from collections import deque
from copy import copy
import json
import math
import threading
import time

import numpy as np
import rospy
from geometry_msgs.msg import PoseStamped, TwistStamped
from std_msgs.msg import Empty, String
from traj_utils.srv import CheckTrajectory

from drone_navigation.core import BoundaryError, check_goal_bounds, heading, wrap
from drone_navigation.msg import NavigationCommand
from drone_navigation.ros_common import odom_fault_code, age_metrics, boundary_measurement, quat, rotation, xyz
from drone_navigation.srv import SetRoofFollow
from nav_forward import path_of, yaw_of
from tether_m65 import rotate
from vertical_profile import DEFAULT_FOLLOW_PROFILE, MAX_MAP_Z, TETHER_FOLLOW_PROFILES
from .roof_reference import RoofEstimate, advance, advance_velocity, stopping_points
from .runtime import FlightPathFault, MissionAbort, check_map_height, is_msg_fresh

MAX_AGE = LIMITS['follow']['pose_age_s']
PAIR_SKEW = LIMITS['follow']['pose_twist_skew_s']
HEAD_SKEW = LIMITS['follow']['head_skew_s']
HEAD_SKEW_DURATION = LIMITS['follow']['head_skew_duration_s']
PERIOD = .02
CLEARANCE_LEASE = LIMITS['navigation']['clearance_lease_s']
TRACK_YAW_RATE = math.radians(LIMITS['follow']['yaw_rate_dps'])
TRACK_SAMPLE_COLUMNS = ['car_yaw_odom_rad', 'drone_yaw_odom_rad', 'yaw_reference_rad',
                        'relative_yaw_error_rad', 'xy_error_m', 'relative_z_m']


def step_reference(position, velocity, target, feedforward, vmax, amax, dt=PERIOD):
    return advance((position, velocity, None), target, feedforward, vmax, amax, dt, shaped=False)


def roof_velocity(transform, offset, car_yaw, twist):
    body = np.asarray(twist[:2]) + twist[2] * np.array([-offset[1], offset[0]])
    return np.linalg.solve(transform[:2, :2], rotate(body, car_yaw))


def odom_heading(transform, car_yaw):
    """Invert the horizontal projection used by capture_roof_offset, including tilt."""
    x, y = np.linalg.solve(transform[:2, :2], [math.cos(car_yaw), math.sin(car_yaw)])
    return math.atan2(y, x)


def advance_heading(reference, target, dt):
    """Keep an unwrapped setpoint across +/-pi, filtering on the shortest arc."""
    if not all(math.isfinite(v) for v in (reference, target, dt)) or dt < 0.:
        raise MissionAbort('随动航向或时间无效')
    step = -math.expm1(-dt / .12) * wrap(target - reference)
    limit = TRACK_YAW_RATE * dt
    return reference + max(-limit, min(limit, step))


def roof_arc_step(transform, offset, yaw, twist, dt):
    """Exact roof displacement and final velocity over one constant body-twist step."""
    turn = twist[2] * dt
    half = turn / 2.
    scale = math.sin(half) / half if half else 1.
    delta = roof_velocity(transform, offset, yaw + half, twist) * (dt * scale)
    return delta, roof_velocity(transform, offset, yaw + turn, twist)


class TelemetryIssue(MissionAbort):
    """Keep the failed check and its readings together even when older samples are selected."""
    def __init__(self, code, source, reason, metric, actual=None, limit=None):
        super().__init__(reason)
        self.code = code
        self.source, self.metric, self.actual, self.limit = source, metric, actual, limit


def body_velocity(msg):
    v = msg.twist
    values = np.array([v.linear.x, v.linear.y, v.angular.z])
    if not np.isfinite(values).all():
        raise TelemetryIssue('0132', 'F24', '车速含无效数值', 'twist_invalid')
    return values


def propagate_car(xy, yaw, velocity, dt):
    turn = velocity[2] * dt
    return xy + rotate(velocity[:2], yaw + turn / 2.) * dt, yaw + turn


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
        self.head_skew_since = None
        self.lock = threading.Lock()
        self.status = None
        self.samples = []
        self.carry_samples = []
        self.stop = threading.Event()
        self.clearance_ready = threading.Event()
        self.emergency_hold = threading.Event()
        self.input_hold = threading.Event()
        self.worker = None
        self.error = ''
        self.first_fault = None
        self.input_times = {}
        self.last_clearance = None
        self.track_heading = False
        # A shelf transfer tracks roof XY but keeps the supplied yaw and a
        # constant drone_map Z, including when drone_odom is slightly tilted.
        self.shelf_map_z = None
        self.yaw_reference = self.xy_error_m = None
        self.parked_yaw = None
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
                self.head_skew_since = None
                return
            if buffer and msg.header.stamp <= buffer[-1][0].header.stamp:
                buffer.clear()
                self.head_skew_since = None
            received = time.monotonic()
            buffer.append((msg, received))
            if self.poses and self.twists:
                skew = self.poses[-1][0].header.stamp - self.twists[-1][0].header.stamp
                if abs(skew.to_sec()) <= HEAD_SKEW:
                    self.head_skew_since = None
                elif self.head_skew_since is None:
                    self.head_skew_since = received

    def _telemetry(self, now, odom_stamp, home_z):
        with self.lock:
            poses, twists = tuple(self.poses), tuple(self.twists)
            skew_since = self.head_skew_since
            wall = time.monotonic()
        self.input_times = dict(odom_stamp=odom_stamp, odom_age_s=now - odom_stamp)
        for name, items in (('pose', poses), ('twist', twists)):
            if items:
                msg, receipt = items[-1]
                stamp = msg.header.stamp.to_sec()
                self.input_times.update({name + '_stamp': stamp, name + '_age_s': now - stamp,
                                         name + '_receipt_age_s': time.monotonic() - receipt})
        st = self.status
        bridge_limit = LIMITS['follow']['bridge_timeout_s']
        if st is not None:
            bridge_age = time.monotonic() - st[0]
            if bridge_age > bridge_limit:
                raise TelemetryIssue('0126', 'F21', '车桥状态过期', 'bridge_age', bridge_age, bridge_limit)
        if st is None:
            raise TelemetryIssue('0126', 'F20', '车桥状态缺失', 'bridge_missing')
        for flag in ('valid', 'clock', 'drone_map_ok'):
            if not st[1].get(flag):
                raise TelemetryIssue('0127', 'F20', '车桥地图、定位或对时失效：' + flag, flag)
        if st[1].get('calibration') != self.calibration:
            raise TelemetryIssue('0127', 'F20', '车桥标定与本趟标定不一致', 'calibration')
        for name, items in (('pose', poses), ('twist', twists)):
            if not items:
                raise TelemetryIssue('0128', 'F21', '车位姿或速度缺失', name + '_missing')
            if not is_msg_fresh(*items[-1], MAX_AGE):
                reason = '车位姿或速度时间戳无效或超过 %g s' % MAX_AGE
                for suffix in ('_age_s', '_receipt_age_s'):
                    key = name + suffix
                    if self.input_times[key] > MAX_AGE and self.input_times[name + '_stamp'] > 0:
                        raise TelemetryIssue('0128', 'F21', reason, key, self.input_times[key], MAX_AGE)
                future = -self.input_times[name + '_age_s']
                if future > LIMITS['localization']['future_s']:
                    raise TelemetryIssue('0128', 'F21', reason, name + '_future', future, LIMITS['localization']['future_s'])
                raise TelemetryIssue('0128', 'F21', reason, name + '_stamp')
        if skew_since is not None and wall - skew_since >= HEAD_SKEW_DURATION:
            self.input_times['head_skew_duration_s'] = wall - skew_since
            self.input_times.update(head_skew_s=abs(self.input_times['pose_stamp'] - self.input_times['twist_stamp']),
                                    head_skew_limit_s=HEAD_SKEW)
            raise TelemetryIssue('0131', 'F23', '车位姿与速度最新源戳持续偏斜', 'head_skew_duration',
                                 wall - skew_since, HEAD_SKEW_DURATION)

        twist_stamps = [msg.header.stamp.to_sec() for msg, _ in twists]

        def evaluate(when, live):
            pose = min(poses, key=lambda item: abs(item[0].header.stamp.to_sec() - when))[0]
            stamp = pose.header.stamp.to_sec()
            paired = min(range(len(twists)), key=lambda i: abs(twist_stamps[i] - stamp))
            feed = min(range(len(twists)), key=lambda i: abs(twist_stamps[i] - when)) if live else paired
            age = when - stamp
            skew = abs(twist_stamps[paired] - stamp)
            pair_ok = abs(age) <= MAX_AGE and skew <= PAIR_SKEW
            if live or not pair_ok:
                self.input_times.update(query_stamp=when, selected_pose_stamp=stamp,
                                        selected_twist_stamp=twist_stamps[feed], paired_twist_stamp=twist_stamps[paired])
            if not pair_ok:
                if abs(age) > MAX_AGE:
                    raise TelemetryIssue('0129', 'F22', '车位姿与查询时刻无法按源戳配对', 'pose_query_skew', abs(age), MAX_AGE)
                raise TelemetryIssue('0130', 'F22', '车位姿与速度无法按源戳配对', 'pose_twist_skew', skew, PAIR_SKEW)
            p = pose.pose
            local = self.car_map_from_world @ np.r_[xyz(p.position), 1.]
            yaw = wrap(yaw_of(p.orientation) + self.car_map_yaw)
            if not np.isfinite(np.r_[local, yaw]).all():
                raise TelemetryIssue('0132', 'F24', '车姿含无效数值', 'pose_invalid')
            xy, cursor = local[:2], stamp
            velocity = body_velocity(twists[paired][0])
            if live or (self.track_heading and when >= stamp):
                # Anchor at the pose epoch, then hold each observed wheel velocity
                # until its successor. Braking does not erase travel before the stop.
                after_pose = bisect_right(twist_stamps, stamp)
                if after_pose and stamp - twist_stamps[after_pose - 1] <= PAIR_SKEW:
                    velocity = body_velocity(twists[after_pose - 1][0])
                for i in range(after_pose, bisect_right(twist_stamps, when)):
                    xy, yaw = propagate_car(xy, yaw, velocity, twist_stamps[i] - cursor)
                    cursor, velocity = twist_stamps[i], body_velocity(twists[i][0])
            xy, yaw = propagate_car(xy, yaw, velocity, when - cursor)
            roof = self.car.target_above(np.r_[xy, yaw], home_z, self.height)
            twist = body_velocity(twists[feed][0])
            speed = roof_velocity(self.car.car_from_odom, self.car.roof_offset, yaw, twist)
            result = roof, speed, age, abs(when - twist_stamps[feed])
            return result + (yaw, twist) if self.track_heading else result

        return evaluate(now, True), evaluate(odom_stamp, False)

    def setup(self):
        from car_bridge.calib import signature
        site = self.car.site
        self.calibration = signature(site)
        self.car_map_from_world = np.linalg.inv(site['map_car'])
        self.car_map_yaw = np.arctan2(self.car_map_from_world[1, 0], self.car_map_from_world[0, 0])

    def require_inputs(self, home_z):
        now = rospy.Time.now().to_sec()
        self._telemetry(now, now, home_z)

    def _telemetry_warning(self, error):
        if not isinstance(error, TelemetryIssue):
            error = TelemetryIssue('0127', 'F20', str(error), 'follow_telemetry')
        self.drone.warn(error.code, str(error), source=error.source, metric=error.metric, actual=error.actual,
                        limit=error.limit, unit='s' if error.limit is not None else '', detail=self.input_times.copy())

    def check_carried(self, home_z):
        # Compare simultaneous estimates, including the direction of the
        # measured roof offset. A sliding aircraft must not redefine home.
        odom = self.drone.s.odom
        if not is_msg_fresh(odom, self.drone.s.odom_at, LIMITS['localization']['odom_timeout_s']):
            raise MissionAbort('载机归位期间飞机里程计过期')
        try:
            _, sample = self._telemetry(rospy.Time.now().to_sec(), odom.header.stamp.to_sec(), home_z)
        except MissionAbort as error:
            self._telemetry_warning(error)
            # Discard this precision sample. The independent vehicle guard and
            # live swept-volume check still run on the same tick.
            return False
        measured = xyz(odom.pose.pose.position)
        yaw = heading(self.car.car_from_odom[:3, :3], yaw_of(odom.pose.pose.orientation))
        self.input_times.update(carry_xy_m=float(np.linalg.norm(measured[:2] - sample[0][:2])),
                                carry_z_m=float(measured[2] - home_z),
                                carry_yaw_deg=math.degrees(wrap(yaw - sample[4] - self.car.roof_yaw_offset)))

        stamp = odom.header.stamp.to_sec()
        if not self.carry_samples or stamp > self.carry_samples[-1][0]:
            for key, unit in (('carry_xy_m', 'm'), ('carry_z_m', 'm'), ('carry_yaw_deg', '°')):
                value, limit = self.input_times[key], LIMITS['follow'][key]
                if abs(value) > limit:
                    self.drone.warn({'carry_xy_m': '0832', 'carry_z_m': '0833', 'carry_yaw_deg': '0834'}[key], '载机相对位姿偏差', source='F06', metric=key, actual=value, limit=limit, unit=unit)
            self.carry_samples.append([stamp, self.input_times['carry_xy_m'],
                                       self.input_times['carry_z_m'], self.input_times['carry_yaw_deg']])
        return True

    def start(self, home_z, yaw, axis, guard):
        while True:
            try:
                self.require_inputs(home_z)
                break
            except MissionAbort as error:
                self._telemetry_warning(error)
                guard()
                time.sleep(PERIOD)
        run_seq = self.drone.s.get('gateway_status', 'run_seq')
        if type(run_seq) is not int:
            raise MissionAbort('网关没有本趟 run_seq')
        p, _, _ = self.drone.pose()
        self.reference = (p[:2].copy(), np.zeros(2), np.zeros(2))
        self.yaw_reference = yaw
        self._mode(run_seq, True, guard)
        self.worker = threading.Thread(target=self._run, args=(run_seq, home_z, yaw, axis),
                                       daemon=True, name='roof-follow')
        self.worker.start()

    def _mode(self, run_seq, start, guard):
        reply = self.drone.service_call('set_roof_follow', self.set_mode, guard=guard,
                                        run_seq=run_seq, start=start, profile=self.profile)
        if not reply.success:
            if getattr(self.drone, 'on_request_blocked', None) is not None:
                code = refusal_code(reply.message, ('0730', '0872', '0411', '0338', '0327'), '0872')
                self.drone.warn(code, reply.message, source='F19' if start else 'G16',
                                cause='enter' if start else 'exit', metric='roof_follow_mode', actual='拒绝')
                self.drone.request_blocked(reply.message)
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

    def guard_cancel(self, cancel):
        # The worker records its fault before publishing cancel; an earlier or
        # external cancellation still belongs to the gateway.
        fault = self.first_fault
        if fault and (not cancel or (cancel.get('caller') == rospy.get_name()
                                     and cancel.get('run_seq') == fault['run_seq']
                                     and cancel['monotonic'] >= fault['monotonic'])):
            self.guard()

    def _check_async(self, points, braking=False):
        request = path_of(points)
        result = []
        started = time.monotonic()

        def query():
            try:
                reply = self.check(request)
                transport_error = False
                reason = '' if reply.valid else (reply.reason or '空中轨迹未通过')
            except Exception as exc:
                transport_error = True
                reason = str(exc) or '净空检查失败'
            result.append(dict(braking=braking, reason=reason, transport_error=transport_error, elapsed_s=time.monotonic() - started))

        threading.Thread(target=query, daemon=True, name='roof-clearance').start()
        return result

    def _send(self, stamp, run_seq, ref, vel, accel, slope, yaw):
        cmd = NavigationCommand()
        cmd.header.stamp, cmd.header.frame_id, cmd.generation = stamp, 'drone_odom', run_seq
        cmd.position.x, cmd.position.y, cmd.position.z = ref
        cmd.velocity.x, cmd.velocity.y = vel
        cmd.acceleration.x, cmd.acceleration.y = accel
        cmd.velocity.z = float(slope @ vel)
        cmd.acceleration.z = float(slope @ accel)
        cmd.yaw = yaw
        self.command.publish(cmd)

    def _run(self, run_seq, home_z, yaw, axis):
        shaped = self.profile == 'shaped-pva'
        estimate = RoofEstimate()
        checked = last_approved = time.monotonic()
        check_at, pending, previous = -np.inf, None, checked - PERIOD
        last_sample = -np.inf
        last_command_at = None
        vmax = min(LIMITS['follow']['max_velocity_mps'], self.drone.cfg['max_vel'])
        amax = min(LIMITS['follow']['max_acceleration_mps2'], self.drone.cfg['max_acc'])
        odom_error = None
        try:
            r, t = self.drone.reference
            z, slope = home_z + self.height, np.zeros(2)
            if self.shelf_map_z is not None:
                if not self.track_heading or r[2, 2] <= 0:
                    raise MissionAbort('货架转场缺少车姿守卫或地图竖直方向无效')
                z = (self.shelf_map_z - t[2]) / r[2, 2]
                slope = -r[2, :2] / r[2, 2]
                # Keep the 3D velocity/acceleration inside the gateway limits.
                vmax *= r[2, 2]
                amax *= r[2, 2]

            def on_plane(xy):
                return np.r_[xy, z + slope @ xy]

            while not self.stop.is_set() and not rospy.is_shutdown():
                wall = time.monotonic()
                stamp = rospy.Time.now()
                odom, received = self.drone.s.odom, self.drone.s.odom_at
                if not is_msg_fresh(odom, received, LIMITS['localization']['odom_timeout_s']):
                    stamp_s = odom.header.stamp.to_sec() if odom is not None else None
                    self.input_times.update(odom_stamp=stamp_s,
                                            odom_age_s=stamp.to_sec()-stamp_s if stamp_s is not None else None)
                    reason = '飞机里程计过期' if odom is not None else '未收到飞机里程计'
                    metrics = age_metrics(odom, received, 'odom', '飞机里程计', LIMITS['localization']['odom_timeout_s'])
                    odom_error = fault_event(odom_fault_code(odom, received, LIMITS['localization']['odom_timeout_s']), reason, 'roof_follow', 'P05', stamp.to_sec(), metrics)
                    raise MissionAbort(reason)
                now, sample_stamp = stamp.to_sec(), odom.header.stamp.to_sec()
                p = xyz(odom.pose.pose.position)
                velocity = rotation(quat(odom.pose.pose.orientation)) @ xyz(odom.twist.twist.linear)
                if not np.isfinite(np.r_[p, velocity]).all():
                    reason = '0109 飞机里程计含无效数值，' + ('位置非有限' if not np.isfinite(p).all() else '速度非有限')
                    odom_error = fault_event('0109', reason, 'roof_follow', 'P02', now)
                    raise MissionAbort(reason)
                if pending:
                    self.last_clearance = pending[0]
                    if (self.last_clearance.get('transport_error') or
                            self.last_clearance.get('reason', '').startswith(('stale map', 'nonfinite path', 'path segment too long'))):
                        clearance_code = ('0719' if self.last_clearance.get('transport_error') else
                                          '0717' if self.last_clearance['reason'].startswith('stale map') else '0720')
                        self.drone.warn(clearance_code, self.last_clearance['reason'], source='F28', metric='clearance_rpc',
                                        actual=self.last_clearance.get('elapsed_s'), limit=CLEARANCE_LEASE, unit='s')
                        checked = -math.inf
                    elif self.last_clearance['reason']:
                        if self.last_clearance.get('braking'):
                            raise FlightPathFault('制动路径净空失效：' + self.last_clearance['reason'],
                                                  'F27', node='roof_follow', code='0702')
                        self.drone.warn('0705', self.last_clearance['reason'], source='F27', metric='clearance_brake')
                        self.clearance_ready.clear()
                        checked = -math.inf
                    else:
                        checked = last_approved = check_at
                        if wall - checked <= CLEARANCE_LEASE:
                            self.clearance_ready.set()
                    pending = None
                unavailable = self.input_hold.is_set() or self.emergency_hold.is_set()
                try:
                    live, sampled = self._telemetry(now, sample_stamp, home_z)
                except MissionAbort as error:
                    self._telemetry_warning(error)
                    unavailable = True
                if wall - checked > CLEARANCE_LEASE:
                    if wall-last_approved > CLEARANCE_LEASE:
                        self.drone.warn('0721', '净空待复验，制动保持', source='F28', metric='clearance_lease',
                                        actual=wall-last_approved, episode=last_approved,
                                        duration_s=wall-last_approved-CLEARANCE_LEASE,
                                        limit=CLEARANCE_LEASE, unit='s')
                    self.clearance_ready.clear()
                    unavailable = True
                if unavailable:
                    # No extrapolation from stale car samples. Keep sending bounded
                    # braking references, with the original stopping-volume checks.
                    estimate = RoofEstimate()
                    dt = min(PERIOD, max(.001, wall - previous))
                    previous, last_command_at = wall, now
                    self.reference = advance_velocity(self.reference, np.zeros(2), amax, dt)
                    pos, vel, accel = self.reference
                    ref = on_plane(pos)
                    check_goal_bounds([ref], self.drone.cfg, ['roof brake'])
                    check_map_height((r @ ref + t)[2], MAX_MAP_Z, '制动参考', 'roof_follow')
                    if pending is None and wall - check_at >= LIMITS['follow']['check_period_s']:
                        stop_actual = p + velocity * (CLEARANCE_LEASE + np.linalg.norm(velocity) / (2. * amax))
                        points = [p, stop_actual, p, ref]
                        points.extend(on_plane(xy) for xy in stopping_points(
                            self.reference, amax, LIMITS['navigation']['max_path_points'] - len(points)))
                        pending, check_at = self._check_async(points, braking=True), wall
                    self._send(stamp, run_seq, ref, vel, accel, slope, yaw)
                    self.stop.wait(max(0., PERIOD - (time.monotonic() - wall)))
                    continue
                target, feed, age, twist_age = live[:4]
                roof, roof_speed = sampled[:2]
                parked = self.parked
                if parked is not None:
                    target, feed = parked, np.zeros(2)
                if self.track_heading:
                    # Commands use the live prediction. Guards and error decomposition use
                    # the car state at the aircraft odometry stamp, never the live heading.
                    car_yaw, twist = live[4:]
                    transform = self.car.car_from_odom
                    offset = self.car.roof_yaw_offset
                    measured = yaw_of(odom.pose.pose.orientation)
                    tangent = odom_heading(transform, sampled[4])
                    if self.shelf_map_z is None:
                        desired = odom_heading(transform, car_yaw + offset) if parked is None else self.parked_yaw
                        yaw_dt = 0. if last_command_at is None else max(0., now - last_command_at)
                        yaw = advance_heading(yaw, desired, yaw_dt)
                        last_command_at = now
                        axis = (math.cos(tangent), math.sin(tangent))
                        yaw_error = wrap(heading(transform[:3, :3], measured) - sampled[4] - offset)
                    else:
                        yaw_error = wrap(measured - yaw)
                        self.input_times['height_error_m'] = float((r @ p + t)[2] - self.shelf_map_z)
                    self.yaw_reference = yaw
                    self.xy_error_m = float(np.linalg.norm(p[:2] - roof[:2]))
                    for key, value, unit in (('xy_error_m', self.xy_error_m, 'm'),
                                             ('yaw_error_deg', math.degrees(yaw_error), '°')):
                        limit = LIMITS['follow'][key]
                        if abs(value) > limit and (key == 'xy_error_m' or self.track_heading):
                            self.drone.warn('0842' if key == 'xy_error_m' else '0843', '机车随动偏差', source='F25', metric=key, actual=value, limit=limit, unit=unit)
                    self.input_times.update(relative_yaw_error_rad=yaw_error, xy_error_m=self.xy_error_m)
                dt = max(.001, wall - previous)
                previous = wall
                if not shaped:
                    dt = min(PERIOD, dt)
                pose_stamp = now - age
                target_xy = target[:2]
                if shaped and parked is None:
                    target_xy = estimate.update(target_xy, feed, pose_stamp, dt)
                prior_reference = self.reference
                self.reference = advance(self.reference, target_xy, feed, vmax, amax, dt, shaped)
                pos, vel, accel = self.reference
                ref = on_plane(pos)
                try:
                    check_goal_bounds([ref], self.drone.cfg, ['roof follow'])
                    check_map_height((r @ ref + t)[2], MAX_MAP_Z, '随动参考', 'roof_follow')
                except (BoundaryError, FlightPathFault) as exc:
                    self.drone.warn('0507' if isinstance(exc, BoundaryError) else '0508', str(exc), source='P14', metric='reference_bounds')
                    self.reference = prior_reference
                    self.clearance_ready.clear()
                    pending = None
                    checked = -math.inf
                    continue
                if pending is None and wall - check_at >= LIMITS['follow']['check_period_s']:
                    # Check reaction travel and braking from measured motion, plus
                    # the reference's own short rollout and braking endpoint.
                    stop_actual = p + velocity * (CLEARANCE_LEASE + np.linalg.norm(velocity) / (2. * amax))
                    future = self.reference
                    prediction = copy(estimate)
                    points = [p, stop_actual, p, ref]
                    future_target, future_feed = target_xy, feed
                    for n in range(1, 8):
                        if self.track_heading and parked is None:
                            delta, future_feed = roof_arc_step(transform, self.car.roof_offset,
                                                               car_yaw + twist[2] * .05 * (n - 1), twist, .05)
                            future_target = future_target + delta
                            if shaped:
                                future_target = prediction.update(future_target, delta / .05, pose_stamp, .05)
                        else:
                            future_target = target_xy + feed * (.05 * n)
                            if shaped and parked is None:
                                future_target = prediction.update(future_target, feed, pose_stamp, .05)
                        future = advance(future, future_target, future_feed, vmax, amax, .05, shaped)
                        points.append(on_plane(future[0]))
                    if shaped:
                        # GridMap::checkPath accepts at most 2000 poses per request.
                        points.extend(on_plane(xy) for xy in stopping_points(future, amax, LIMITS['navigation']['max_path_points'] - len(points)))
                    else:
                        fp, fv, _ = future
                        points.append(on_plane(fp + fv * np.linalg.norm(fv) / (2. * amax)))
                    pending, check_at = self._check_async(points), wall
                if sample_stamp > last_sample:
                    error = p[:2] - roof[:2]
                    along, cross = np.dot(error, axis), np.dot(error, [-axis[1], axis[0]])
                    row = [sample_stamp, float(along), float(cross), float(np.linalg.norm(roof_speed)),
                           float(np.linalg.norm(vel)), float(np.linalg.norm(velocity[:2])), age, twist_age]
                    if self.track_heading:
                        row.extend([tangent, measured, yaw, yaw_error, self.xy_error_m, float(p[2] - home_z)])
                    self.samples.append(row)
                    last_sample = sample_stamp
                self._send(stamp, run_seq, ref, vel, accel, slope, yaw)
                self.stop.wait(max(0., PERIOD - (time.monotonic() - wall)))
        except Exception as exc:
            if not self.stop.is_set():
                reason = str(exc) or type(exc).__name__
                wall = time.monotonic()
                self.first_fault = dict(source='roof_follow', reason=reason, phase=self.drone.s.phase,
                                        run_seq=run_seq, ros=rospy.Time.now().to_sec(), monotonic=wall,
                                        inputs=self.input_times.copy(), last_clearance=self.last_clearance,
                                        pending_clearance_s=wall-check_at if pending == [] else None)
                if isinstance(exc, BoundaryError):
                    exc = FlightPathFault(reason, 'F17', [boundary_measurement(exc)], 'roof_follow', code='0505')
                if isinstance(exc, FlightPathFault):
                    self.first_fault['error_event'] = exc.event
                elif odom_error:
                    self.first_fault['error_event'] = odom_error
                self.error = reason
                self.cancel.publish(Empty())
