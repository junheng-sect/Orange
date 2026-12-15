import threading,time,math,copy
import numpy as np
import rospy
from std_msgs.msg import Empty,String
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry,Path
from traj_utils.msg import Bspline,PathStart,PathTrajectory
from traj_utils.srv import CheckTrajectory
from drone_navigation.msg import NavigationCommand
from orange_gates.policy import WARNS
from .core import SplineError,Spline,wrap,yaw,brake
from .ros_common import *
from .process_health import process_token

NAV = LIMITS['navigation']
class Executor:
    def __init__(self):
        self.lock=threading.RLock();self.spline=None;self.spline_goal=None;self.pending_spline=None;self.goal=None;self.odom=None;self.odom_at=0.;self.active=False;self.gen=0;self.yaw=0.;self.last_id=-1;self.plan_at=0.;self.plan='';self.fault='';self.goal_at=0.;self.c=config();self.checked_id=None;self.checked_at=0.;self.check_reason='waiting for map validation';self.last_reference=None
        self.plan_evidence = None
        self.error_event = self.error_code = None
        self.early_spline=None;self.early_at=0.
        self.braking = None
        self.last_velocity = np.zeros(3)
        self.last_goal_stamp = rospy.Time(0)
        self.path_mode = False
        self.path_candidate = None
        self.path_checked_at = -math.inf
        self.approved_next = None
        self.align_since = None
        self.heading_since = None
        self.heading_at = None
        self.acknowledged_id = None
        self.process_pub = rospy.Publisher('/drone_nav/executor_process', String, queue_size=1, latch=True)
        self.process_pub.publish(String(process_token()))
        self.start_pub = rospy.Publisher('/drone_nav/path_start', PathStart, queue_size=1)
        self.odom_age=odom_timeout(self.c)
        # Turn on the spot at yaw_rate_deg (deg/s, default 10), one step per 50 Hz tick.
        rate=float(self.c.get('yaw_rate_deg',10.))
        if not 0.<rate<=90.:raise ValueError('yaw_rate_deg must be in (0, 90]')
        self.yaw_step=math.radians(rate)*.02
        self.pub=rospy.Publisher('/drone_nav/command',NavigationCommand,queue_size=1)
        self.stat=rospy.Publisher('/drone_nav/executor_status',String,queue_size=1)
        self.cancel=rospy.Publisher('/drone_nav/cancel',Empty,queue_size=1)
        self.check=rospy.ServiceProxy('/drone_nav/check_trajectory',CheckTrajectory)
        rospy.Subscriber('/drone_nav/planner_goal',PoseStamped,self.on_goal,queue_size=1)
        rospy.Subscriber('/drone_nav/planner_path',Path,self.on_path,queue_size=1)
        rospy.Subscriber('/drone_nav/path_trajectory',PathTrajectory,self.on_path_trajectory,queue_size=1)
        rospy.Subscriber('/drone_nav/bspline',Bspline,self.on_spline,queue_size=1)
        rospy.Subscriber('/drone_nav/cancel',Empty,self.on_cancel,queue_size=1)
        rospy.Subscriber('/drone_nav/odom',Odometry,self.on_odom,queue_size=1)
        rospy.Subscriber('/drone_nav/planner_status',String,self.on_plan,queue_size=1)
        rospy.Subscriber('/drone_nav/planner_fault', String, self.on_plan_evidence, queue_size=1)
        loop(self.validate,10);loop(self.tick)
    def on_plan(self,m):
        with self.lock:self.plan=m.data;self.plan_at=time.monotonic()
    def on_plan_evidence(self, msg):
        # Diagnostic-only. Never update plan_at, fail an action or wait for this topic.
        data = read_status(msg)
        with self.lock:
            if not self.active or self.goal is None or not isinstance(data, dict):
                return
            stamp = data.get('stamp')
            if (type(stamp) in (int, float) and math.isfinite(stamp)
                    and self.goal.header.stamp.to_sec() <= stamp <= rospy.Time.now().to_sec() + LIMITS['localization']['future_s']):
                self.plan_evidence = (time.monotonic(), data)

    def _emergency(self):
        data = {}
        if self.plan_evidence:
            received, evidence = self.plan_evidence
            if (evidence.get('state') == self.plan and time.monotonic() - received <= NAV['planner_heartbeat_s']
                    and abs(rospy.Time.now().to_sec() - evidence['stamp']) <= NAV['planner_heartbeat_s']):
                data = evidence
        cause = data.get('reason')
        if not isinstance(cause, str):
            cause = None
        reasons = {'collision': '重规划失败，预测占据点已进入紧急制动时间窗',
                   'prior': '先验地图对齐失效', 'no_cloud': '栅格尚未收到避障点云',
                   'no_odom': '规划器或栅格尚未收到可用里程计',
                   'cloud': '栅格未及时更新配对点云，请核对点云与里程计时间戳',
                   'odom': '栅格未及时更新配对里程计，请核对点云与里程计时间戳',
                   'planner_odom': '规划器里程计超时'}
        fallback = '地图输入或对齐不可用，未收到细分原因' if self.plan == 'FAULT' else '未收到具体触发源'
        reason = ('规划器报告 FAULT' if self.plan == 'FAULT' else '规划器进入 EMERGENCY_STOP（状态 5）')
        metrics = []
        if (cause in ('collision', 'cloud', 'odom', 'planner_odom') and
                all(type(data.get(k)) in (int, float) and math.isfinite(data[k]) for k in ('actual', 'limit'))):
            label = {'collision': '至预测占据点时间', 'cloud': '栅格点云更新间隔',
                     'odom': '栅格配对里程计更新间隔', 'planner_odom': '规划器里程计接收间隔'}[cause]
            metrics.append(measurement(cause + '_s', label, data['actual'], data['limit'], 's',
                                       minimum=cause == 'collision'))
        message = reason + '，' + reasons.get(cause, fallback)
        confirmed = {'planner_failed': '0601', 'collision_confirmed': '0701',
                     'braking_failed': '0701', 'avoidance_unavailable': '0701'}
        if cause in confirmed:
            self.fail(message, confirmed[cause], metrics, 'P15')
            return
        code = {'collision': '0704', 'prior': '0714', 'no_cloud': '0715', 'no_odom': '0715',
                'cloud': '0715', 'odom': '0715', 'planner_odom': '0715'}.get(cause, '0716')
        self.wait_for_validation(message, code, metrics, 'P15', cause=cause or 'unknown')

    def on_odom(self,m):
        with self.lock:self.odom=m;self.odom_at=time.monotonic()
    def on_cancel(self,_):
        with self.lock:
            if self.path_mode:
                self.last_goal_stamp = max(self.last_goal_stamp, rospy.Time.now())
            self.active=False;self.spline=None;self.spline_goal=None;self.pending_spline=None;self.goal=None;self.early_spline=None
            self.path_candidate = self.approved_next = None
    def on_path(self, path):
        goal = path_endpoint(path)
        if goal is not None:
            self.on_goal(goal)

    def on_goal(self,m):
        with self.lock:
            path_mode = m.header.seq >= PATH_GENERATION
            if (path_mode or self.path_mode) and m.header.stamp <= self.last_goal_stamp:
                return
            reset_warnings()
            self.plan_evidence = None
            self.error_event = self.error_code = None
            self.last_goal_stamp = m.header.stamp
            self.braking = None
            self.path_mode = path_mode
            self.path_candidate = self.approved_next = None
            self.align_since = self.heading_since = self.heading_at = None
            self.acknowledged_id = None
            if path_mode:
                self.spline = self.spline_goal = None
                self.path_checked_at = -math.inf
                self.path_last_id = -1
            # Retain the approved reference (normally its endpoint on a waypoint
            # handoff) until the next goal's candidate passes the map check.
            self.active=True;self.pending_spline=None;self.goal=m;self.goal_at=time.monotonic();self.gen=m.header.seq;self.fault=''
            if self.spline is None:
                self.checked_id=None;self.checked_at=0.;self.last_reference=None
                if self.odom is not None:self.yaw=yaw(quat(self.odom.pose.pose.orientation))
            # A stationary planner can publish before this subscriber receives
            # the goal on its separate connection. Adopt only a recent candidate
            # whose start timestamp belongs to this goal; map validation remains
            # mandatory before it can become the command reference.
            candidate=self.early_spline;self.early_spline=None
            if candidate is not None and time.monotonic()-self.early_at<=NAV['trajectory_valid_s']:
                self.on_spline(candidate)
    def on_spline(self,m):
        with self.lock:
            if self.path_mode and self.active:
                return
            if not self.active or self.goal is None:
                try:
                    Spline(m.order,m.knots,[[p.x,p.y,p.z] for p in m.pos_pts],m.start_time.to_sec(),m.traj_id)
                    if abs(rospy.Time.now().to_sec()-m.start_time.to_sec())<=NAV['trajectory_valid_s'] and m.traj_id>self.last_id:
                        self.early_spline=copy.deepcopy(m);self.early_at=time.monotonic()
                except Exception:pass
                return
            if m.start_time<self.goal.header.stamp or m.traj_id<=self.last_id:return
            try:
                s=Spline(m.order,m.knots,[[p.x,p.y,p.z] for p in m.pos_pts],m.start_time.to_sec(),m.traj_id)
                if abs(rospy.Time.now().to_sec()-s.start)>NAV['trajectory_valid_s']:raise SplineError('0608', 'stale/future spline')
                self.pending_spline=s;self.last_id=m.traj_id
            except (ValueError, TypeError, IndexError) as e:
                warn(getattr(e, 'code', '0606'), str(e), source='P24', phase='VALIDATING')
    def on_path_trajectory(self, message):
        with self.lock:
            if not self.active or not self.path_mode or self.goal is None:
                return
            ident, b = message.identity, message.spline
            if (ident.path_stamp != self.goal.header.stamp or ident.path_seq + PATH_GENERATION != self.gen
                    or ident.trajectory_id != b.traj_id or b.traj_id <= self.path_last_id):
                return
            if message.pending_start and (self.spline is not None or self.path_candidate is not None):
                return
            if not message.pending_start and self.spline is None and b.traj_id != self.acknowledged_id:
                return
            try:
                spline = Spline(b.order, b.knots, [xyz(p) for p in b.pos_pts],
                                b.start_time.to_sec(), b.traj_id)
                if message.pending_start:
                    for t in np.arange(0., spline.duration, .02):
                        velocity = spline.state(t)[1]
                        if np.linalg.norm(velocity[:2]) >= .03:
                            self.path_candidate = (spline, math.atan2(velocity[1], velocity[0]), ident)
                            return
                    self.fail('path has no horizontal departure tangent', '0609')
                elif -.60 <= rospy.Time.now().to_sec() - spline.start <= NAV['trajectory_valid_s']:
                    self.pending_spline = spline
                    self.path_last_id = b.traj_id
                    self.last_id = max(self.last_id, b.traj_id)
            except ValueError as error:
                self.fail(str(error), getattr(error, 'code', '0606'))

    def check_alignment_path(self, candidate, goal, origin):
        spline = candidate[0]
        count = max(2, math.ceil(spline.duration * self.c['max_vel'] / .04) + 1)
        if count > 1500:
            with self.lock:
                if self.active and self.goal is goal:
                    self.fail('path candidate exceeds the validation window', '0610', metrics=[
                        measurement('path_samples', '校验采样点数', count, 1500, '点')])
            return
        response = self.check(path_of([origin] + [spline.position(t) for t in np.linspace(0., spline.duration, count)]))
        with self.lock:
            if self.active and self.goal is goal and self.path_candidate is candidate and self.spline is None:
                if response.valid:
                    self.path_checked_at = time.monotonic()
                else:
                    self.check_reason = response.reason
                    self.path_checked_at = -math.inf
                    self.align_since = None

    def send_command(self, p, v, a, terminal=False, stamp=None):
        cmd = NavigationCommand()
        cmd.header.stamp = rospy.Time.now() if stamp is None else rospy.Time.from_sec(stamp)
        cmd.header.frame_id = 'drone_odom'
        put(cmd.position, p)
        put(cmd.velocity, v)
        put(cmd.acceleration, a)
        cmd.yaw = self.yaw
        cmd.generation = self.gen
        cmd.terminal = terminal
        self.pub.publish(cmd)

    def align_path(self):
        elapsed = time.monotonic() - self.goal_at
        if elapsed >= NAV['heading_timeout_s'] or (elapsed >= NAV['candidate_timeout_s'] and self.path_candidate is None):
            timeout = NAV['candidate_timeout_s'] if self.path_candidate is None else NAV['heading_timeout_s']
            warn('0604' if self.path_candidate is None else '0827', '等待起步轨迹复验 ' + self.check_reason, phase='VALIDATING', source='P18', metric='start_elapsed',
                 actual=elapsed, limit=timeout, unit='s', detail=dict(check_reason=self.check_reason))
        if self.path_candidate is None or time.monotonic() - self.path_checked_at > NAV['trajectory_valid_s']:
            status(self.stat, 'VALIDATING', reason=self.check_reason)
            return
        spline, target_yaw, ident = self.path_candidate
        p = spline.state(0.)[0]
        delta = wrap(target_yaw - self.yaw)
        stamp = rospy.Time.now().to_sec()
        dt = .02 if self.heading_at is None else max(0., min(.04, stamp - self.heading_at))
        step = self.yaw_step * dt / .02
        self.yaw = wrap(self.yaw + max(-step, min(step, delta)))
        self.heading_at = stamp
        self.last_reference = (p.copy(), stamp)
        self.last_velocity = np.zeros(3)
        self.send_command(p, np.zeros(3), np.zeros(3), stamp=stamp)
        status(self.stat, 'ALIGNING_HEADING', trajectory_id=spline.id, generation=self.gen)
        measured_yaw = yaw(quat(self.odom.pose.pose.orientation))
        now = time.monotonic()
        if (abs(wrap(target_yaw-measured_yaw)) <= math.radians(NAV['settle_yaw_deg']) and
                abs(wrap(target_yaw-self.yaw)) < 1e-6 and np.linalg.norm(xyz(self.odom.twist.twist.linear)) <= .1):
            self.align_since = now if self.align_since is None else self.align_since
            if now - self.align_since >= NAV['settle_s']:
                self.acknowledged_id = spline.id
                self.start_pub.publish(ident)
        else:
            self.align_since = None

    def path_heading(self, velocity, stamp):
        # Body-frame odometry twist must be rotated before comparing its course.
        q = quat(self.odom.pose.pose.orientation)
        actual = rotation(q) @ xyz(self.odom.twist.twist.linear)
        angle = None
        wall = time.monotonic()
        if np.linalg.norm(actual[:2]) >= NAV['course_speed_mps']:
            angle = abs(wrap(math.atan2(actual[1], actual[0]) - yaw(q)))
        speed = np.linalg.norm(velocity[:2])
        if speed >= 1e-4:
            tangent = math.atan2(velocity[1], velocity[0])
            dt = .02 if self.heading_at is None else max(0., stamp - self.heading_at)
            step = self.yaw_step * dt / .02
            delta = wrap(tangent - self.yaw)
            # Below 3 cm/s the derivative can be nearly zero. Follow the
            # approaching tangent at the same bounded rate until it is usable.
            self.yaw = wrap(self.yaw + max(-step, min(step, delta)))
        self.heading_at = stamp
        return True, angle

    def wait_for_validation(self, reason, code, metrics=(), source='P24', *, cause=''):
        readings = (dynamic_violations(metrics) if code in ('0320', '0321') else
                    ((code, m) for m in metrics or ({},)))
        for reading_code, reading in readings:
            warn(reading_code, reason, phase='VALIDATING', source=source, cause=cause, metric=reading.get('metric',''),
                 actual=reading.get('actual'), limit=reading.get('limit'), unit=reading.get('unit',''),
                 minimum=reading.get('minimum', False))
        self.check_reason = reason
        self.checked_id = self.approved_next = None
        self.brake_for_validation(rospy.Time.now().to_sec())
        status(self.stat, 'VALIDATING', reason=reason)

    def fail(self, reason, code, metrics=(), source=''):
        if code in WARNS:
            return self.wait_for_validation(reason, code, metrics, source or 'P24')
        self.error_code = code
        self.approved_next = None
        self.fault = reason
        self.active = False
        self.spline = self.spline_goal = self.pending_spline = None
        source = source or 'P25'
        self.error_event = fault_event(code, reason, 'executor', source, rospy.Time.now().to_sec(), metrics)
        self.cancel.publish(Empty())
        status(self.stat, 'FAULT', reason=reason, error_code=code, error_event=self.error_event)
        if self.error_event:
            rospy.logerr('%s', format_error(self.error_event))

    def validate(self):
        with self.lock:
            if not self.active or not fresh(self.odom,self.odom_at,self.odom_age):return
            current,pending,goal=self.spline,self.pending_spline,self.goal
            origin=xyz(self.odom.pose.pose.position)
            candidate = self.path_candidate if self.path_mode and current is None and pending is None else None
            path_mode = self.path_mode
            measured_velocity = rotation(quat(self.odom.pose.pose.orientation)) @ xyz(self.odom.twist.twist.linear)
        if candidate is not None:
            self.check_alignment_path(candidate, goal, origin)
            return
        # Refresh the current trajectory's clearance lease before checking a new one.
        # A pending candidate never invalidates an otherwise usable command stream.
        for s in (current,pending):
            if s is None:continue
            t=min(s.duration,max(0.,rospy.Time.now().to_sec()-s.start))
            n=max(2,int(math.ceil((s.duration-t)*max(self.c['max_vel'],.1)/.04)))
            points = [origin]
            if path_mode:
                # Check the actual braking corridor in the same map snapshot
                # as the spline. The return along that corridor is only a query.
                p_stop, v_stop = origin, measured_velocity
                while np.linalg.norm(v_stop) > 1e-5 and len(points) < 150:
                    p_stop, v_stop = brake(p_stop, v_stop, self.c['max_acc'])
                    points.append(p_stop)
                points.append(origin)
            points.extend(s.position(x) for x in np.linspace(t, s.duration, min(n, 1500)))
            if path_mode:
                end_p, end_v, _ = s.state(s.duration)
                points.append(end_p + end_v * np.linalg.norm(end_v) / (2 * self.c['max_acc']))
            try:
                response = self.check(path_of(points))
                if not response.valid and s is current:
                    with self.lock:
                        if not self.active or self.goal is not goal or self.spline is not s:
                            return
                        self.wait_for_validation('trajectory no longer clear: '+response.reason,
                                                 '0717' if response.reason.startswith('stale map') else '0705',
                                                 source='P14')
                    # A failed route check is not evidence that braking itself is unsafe.
                    end = origin + measured_velocity*np.linalg.norm(measured_velocity)/(2*self.c['max_acc'])
                    stop = self.check(path_of([origin, end]))
                    with self.lock:
                        if self.active and self.goal is goal and self.spline is s and not stop.valid:
                            if stop.reason.startswith('occupied inflated footprint'):
                                self.fail('制动区已占据 '+stop.reason, '0701', source='P14')
                            elif stop.reason.startswith('outside flight volume'):
                                self.fail('制动区越界 '+stop.reason, '0504', source='P14')
                            else:
                                warn('0718', stop.reason, source='P14', phase='VALIDATING')
                    return
                with self.lock:
                    if not self.active or self.goal is not goal:return
                    if s is current and self.spline is s:
                        if response.valid:self.checked_id=s.id;self.checked_at=time.monotonic()
                    elif self.pending_spline is s and self.goal is goal:
                        self.check_reason=response.reason
                        if path_mode and not response.valid:
                            self.fail('path continuation not clear: ' + response.reason, '0615', source='P14')
                            return
                        if response.valid:
                            if path_mode and current is not None:
                                if rospy.Time.now().to_sec() >= s.start:
                                    if self.approved_next is not None and self.approved_next[0] is s:
                                        continue
                                    self.fail('path replan map check missed scheduled start', '0615')
                                    return
                                self.approved_next = (s, time.monotonic())
                                continue
                            self.spline=s;self.spline_goal=goal;self.pending_spline=None
                            self.checked_id=s.id;self.checked_at=time.monotonic()
            except Exception as e:
                with self.lock:self.check_reason='map check unavailable: '+str(e)

    def brake_for_validation(self, now):
        if self.last_reference is None:
            return
        if self.braking is None:
            self.braking = self.last_reference[0], self.last_velocity
        self.braking = brake(*self.braking, self.c['max_acc'])
        p, v = self.braking
        self.send_command(p, v, np.zeros(3), stamp=now)
        self.last_reference = (p.copy(), now)

    def _planner_timeout(self, reason, metric, started, timeout):
        label = '规划心跳间隔' if metric == 'planner_gap' else '等待有效轨迹'
        missing = metric == 'planner_gap' and not started
        metrics = [] if missing else [measurement(metric, label, time.monotonic() - started, timeout, 's')]
        if missing:
            reason += '，未收到规划心跳'
        self.wait_for_validation(reason, '0603' if metric == 'planner_gap' else '0604', metrics,
                                 'P23' if metric == 'planner_gap' else 'P18')

    def tick(self):
        with self.lock:
            if not self.active:
                status(self.stat, 'FAULT' if self.fault else 'IDLE', reason=self.fault,
                       error_code=self.error_code if self.fault else None,
                       error_event=self.error_event if self.fault else None)
                return
            if not fresh(self.odom,self.odom_at,self.odom_age):
                self.fail('执行器未收到新鲜的导航里程计', odom_fault_code(self.odom, self.odom_at, self.odom_age),
                          age_metrics(self.odom, self.odom_at, 'odom', '导航里程计', self.odom_age), 'P05')
                return
            if self.plan in ('FAULT','5'):
                self._emergency()
                return
            if self.path_mode and self.spline is None:
                if time.monotonic() - self.plan_at > NAV['planner_heartbeat_s']:
                    self._planner_timeout('planner heartbeat lost during path start，起步时规划心跳断流',
                                          'planner_gap', self.plan_at, NAV['planner_heartbeat_s'])
                else:
                    self.align_path()
                return
            if self.spline_goal is not self.goal and time.monotonic()-self.goal_at>NAV['candidate_timeout_s']:
                self._planner_timeout('no valid trajectory for current goal within %gs: %s' %
                                      (NAV['candidate_timeout_s'], self.check_reason), 'candidate_elapsed',
                                      self.goal_at, NAV['candidate_timeout_s'])
                return
            if self.spline is None:
                if time.monotonic()-self.goal_at>NAV['candidate_timeout_s']:
                    self._planner_timeout('no valid trajectory within %gs: %s' %
                                          (NAV['candidate_timeout_s'], self.check_reason), 'candidate_elapsed',
                                          self.goal_at, NAV['candidate_timeout_s'])
                else:status(self.stat,'PLANNING')
                return
            if time.monotonic()-self.plan_at>NAV['planner_heartbeat_s']:
                self._planner_timeout('planner heartbeat lost during execution，执行中规划心跳断流',
                                      'planner_gap', self.plan_at, NAV['planner_heartbeat_s'])
                return
            now = rospy.Time.now().to_sec()
            if self.path_mode and self.pending_spline is not None and now >= self.pending_spline.start:
                if (self.approved_next is None or self.approved_next[0] is not self.pending_spline or
                        time.monotonic() - self.approved_next[1] > NAV['trajectory_valid_s']):
                    metrics = []
                    if self.approved_next is not None and self.approved_next[0] is self.pending_spline:
                        metrics.append(measurement('validation_age', '交接轨迹复验龄期',
                                                   time.monotonic() - self.approved_next[1], NAV['trajectory_valid_s'], 's'))
                    self.fail('no validated trajectory at scheduled path handoff', '0611', metrics=metrics)
                    return
                self.spline, self.checked_at = self.approved_next
                self.checked_id = self.spline.id
                self.pending_spline = self.approved_next = None
            s = self.spline
            t = now - s.start
            # EGO completes up to 10 ms before the mathematical endpoint. Allow
            # one 50 Hz tick there, but a running trajectory cannot survive a
            # return to WAIT_TARGET (also catches a missed one-shot FAULT).
            if self.plan in ('1','WAIT_TARGET') and t<s.duration-.02:
                self.fail('planner returned to WAIT_TARGET during execution', '0612', metrics=[
                    measurement('early_finish', '轨迹提前结束', s.duration - t, .02, 's')])
                return
            if t < -.05:
                self.fail('trajectory clock rollback', '0613', [
                    measurement('trajectory_lead', '轨迹起点超前', -t, .05, 's')])
                return
            try:
                p,v,a=s.state(t)
                if not np.isfinite(np.r_[p, v, a]).all():
                    raise ValueError('轨迹采样非有限')
            except (ValueError, IndexError, FloatingPointError) as exc:
                self.wait_for_validation(str(exc), '0614')
                return
            speed, accel = np.linalg.norm(v), np.linalg.norm(a)
            vmax = self.c['max_vel'] * NAV['command_limit_ratio']
            amax = self.c['max_acc'] * NAV['command_limit_ratio']
            if speed > vmax or accel > amax:
                self.fail('trajectory limits', '0320', source='P25', metrics=dynamics(speed, accel, vmax, amax))
                return
            if self.checked_id!=s.id or time.monotonic()-self.checked_at>NAV['trajectory_valid_s']:
                if time.monotonic()-self.goal_at>NAV['candidate_timeout_s'] and self.checked_id is None:
                    self.fail(self.check_reason, '0605', [measurement('candidate_elapsed', '等待轨迹复验',
                              time.monotonic() - self.goal_at, NAV['candidate_timeout_s'], 's')])
                else:
                    valid_id = self.checked_id == s.id
                    warn('0611', '等待新鲜轨迹复验 ' + self.check_reason, source='P24', phase='VALIDATING',
                         metric='validation_age' if valid_id else 'candidate_elapsed',
                         actual=time.monotonic() - (self.checked_at if valid_id else self.goal_at),
                         limit=NAV['trajectory_valid_s' if valid_id else 'candidate_timeout_s'], unit='s',
                         detail=dict(check_reason=self.check_reason, matched=valid_id))
                    self.brake_for_validation(now)
                    status(self.stat,'VALIDATING',reason=self.check_reason)
                return
            if self.last_reference is not None:
                old_p,old_t=self.last_reference
                delta = np.linalg.norm(p - old_p)
                limit = NAV['trajectory_jump_m'] + self.c['max_vel'] * max(0., now-old_t) * NAV['trajectory_speed_ratio']
                if delta > limit:
                    self.fail('discontinuous trajectory reference', '0322', source='P26', metrics=[
                        measurement('trajectory_jump', '参考位置瞬跳', delta, limit, 'm')])
                    return
            at_end=t>=s.duration;terminal=at_end and self.spline_goal is self.goal
            angle = None
            if self.path_mode:
                vz_max = self.c['max_vel_z'] * NAV['command_limit_ratio']
                az_max = self.c['max_acc_z'] * NAV['command_limit_ratio']
                if abs(v[2]) > vz_max or abs(a[2]) > az_max:
                    self.fail('path vertical limits', '0320', source='P25', metrics=dynamics(abs(v[2]), abs(a[2]), vz_max, az_max, vertical=True))
                    return
                if at_end and (np.linalg.norm(p-xyz(self.goal.pose.position)) > 1e-4 or np.linalg.norm(v) > .03):
                    self.fail('local horizon expired before a validated continuation', '0615', metrics=[
                        measurement('goal_distance', '到终点距离', np.linalg.norm(p-xyz(self.goal.pose.position)), 1e-4, 'm'),
                        measurement('end_speed', '末端速度', speed, .03, 'm/s')])
                    return
                ok, angle = self.path_heading(v, now)
                if not ok:
                    return
            if at_end:v,a=np.zeros(3),np.zeros(3)
            if terminal and not self.path_mode:
                if np.linalg.norm(xyz(self.odom.pose.pose.position)-p)<=.15 and np.linalg.norm(xyz(self.odom.twist.twist.linear))<=.1:
                    delta=wrap(yaw(quat(self.goal.pose.orientation))-self.yaw)
                    self.yaw=wrap(self.yaw+max(-self.yaw_step,min(self.yaw_step,delta)))
            self.braking = None
            self.last_velocity = v.copy()
            self.last_reference=(p.copy(),now)
            self.send_command(p, v, a, terminal, stamp=now)
            status(self.stat, 'HOLD' if terminal else 'RUNNING', trajectory_id=s.id, generation=self.gen,
                   course_error_deg=math.degrees(angle) if angle is not None else None)
