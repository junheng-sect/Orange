import copy,math,threading,time
import numpy as np
import rospy,message_filters,rosgraph
from nav_msgs.msg import Odometry,Path
from std_msgs.msg import Bool,String,Empty
from std_srvs.srv import Trigger,TriggerResponse
from mavros_msgs.msg import PositionTarget,State,EstimatorStatus,ExtendedState
from mavros_msgs.srv import CommandBool, SetMode
from drone_navigation.msg import NavigationCommand
from drone_navigation.srv import (AnchorHold, AnchorHoldResponse, ConfigureRun, ConfigureRunResponse,
                                  PauseLanding, PauseLandingResponse, SetRoofFollow, SetRoofFollowResponse)
from .core import (Alignment, BoundaryError, LOC, brake, check_goal_bounds, climb_profile, competing_publishers,
                   deployment, descend_profile, heading, rz, wrap, yaw)
from .ros_common import *

from orange_gates import LIMITS, DIGEST
from orange_gates.policy import ERRORS, WARNS, can_abort
from orange_gates.events import refusal
from .process_health import ProcessWatch
NAV, TK = LIMITS['navigation'], LIMITS['takeoff']
LAND, ROOF = LIMITS['landing'], LIMITS['roof_landing']
STOPPED='task stopped; prepare before next route'
GROUND_DROP = LIMITS['takeoff']['ground_drop_m']
LAND_PRESS = LIMITS['landing']['ground_press_m']
LAND_CONFIRM_GRACE = LIMITS['landing']['confirm_grace_s']
LAND_ACTIVE=('DESCENDING','PRESSING','TOUCHED')
LAND_CANDIDATE_HOLD = LIMITS['landing']['candidate_hold_s']
LAND_PRESS_V = LIMITS['landing']['press_velocity_mps']
VERTICAL_TEST_LAND_PRESS_V = LIMITS['landing']['test_press_velocity_mps']
LAND_PRESS_MAX_MEASURED_VZ = LIMITS['landing']['max_touchdown_speed_mps']
LAND_PRESS_TIMEOUT = LIMITS['landing']['press_timeout_s']
LAND_DISARM_INTERVAL = LIMITS['landing']['disarm_interval_s']
LAND_DISARM_TIMEOUT = LIMITS['landing']['disarm_timeout_s']
LAND_PAUSE_MIN_HEIGHT = LIMITS['roof_landing']['retry_min_height_m']
MAX_ANCHOR_HOLD_OFFSET_M = LIMITS['roof_landing']['anchor_limit_m']
MAX_ANCHOR_HOLD_YAW_RAD = math.radians(LIMITS['roof_landing']['anchor_yaw_deg'])


def landing_motion(odom, ground_z):
    # MAVROS odometry twist is in drone_base. Use the local vertical for both press paths.
    velocity = rotation(quat(odom.pose.pose.orientation)) @ xyz(odom.twist.twist.linear)
    return odom.pose.pose.position.z - ground_z, velocity[2], math.hypot(*velocity[:2])


class FastPressCandidate:
    """Evidence from distinct, synchronized odometry samples during one indoor descent."""
    MAX_GAP_NS = round(LAND['fast_gap_s'] * 1e9)
    HOLD_NS = round(LAND['fast_hold_s'] * 1e9)

    def __init__(self):
        self.saw_descent = False
        self.last_stamp = self.last_receipt = self.since = self.qualified_at = None

    def observe(self, stamp, receipt, height, vz, vxy, target_at_ground):
        if self.last_stamp is not None:
            if stamp <= self.last_stamp:
                return
            if stamp - self.last_stamp > self.MAX_GAP_NS or round((receipt - self.last_receipt)*1e9) > self.MAX_GAP_NS:
                self.since = self.qualified_at = None
        self.last_stamp, self.last_receipt = stamp, receipt
        if all(map(math.isfinite, (height, vz, vxy))) and height > LAND['fast_height_m'] and vz < -LAND['fast_vz_mps']:
            self.saw_descent = True
        if not (self.saw_descent and target_at_ground and -LAND_PRESS < height <= LAND['fast_height_m']
                and abs(vz) <= LAND['fast_vz_mps'] and vxy <= LAND['low_xy_speed_mps']):
            self.since = self.qualified_at = None
            return
        if self.since is None:
            self.since = stamp
        if self.qualified_at is None and stamp - self.since >= self.HOLD_NS:
            self.qualified_at = receipt

    def ready_at(self, wall):
        if self.last_receipt is not None and round((wall - self.last_receipt)*1e9) <= self.MAX_GAP_NS:
            return self.qualified_at
        return None


class Gateway:
    def __init__(self):
        self.error_event = self.error_code = self.input_error = self.input_event = None
        self.competitors = []
        self.input_reason = ""
        self.c=config();self.real=bool(rospy.get_param('~enable_output',False))
        self.require_planner=bool(rospy.get_param('~require_planner',True))
        self.allow_planner_motion = rospy.get_param('~allow_planner_motion', True) is True
        self.rejected_planner_goals = 0
        if self.real:
            deployment(self.c)
            if self.require_planner:
                self.check_planner_inflation()
        self.lock=threading.RLock();self.alignment=Alignment();self.odom=None;self.px=None;self.px_at=0.;self.state=None;self.state_at=0.;self.est=None;self.est_at=0.;self.cmd=None;self.cmd_at=0.;self.goal_stamp=None;self.expected_gen=None;self.input_ok=False;self.input_at=0.;self.fault='';self.prepared=False;self.running=False;self.was_offboard=False;self.prepared_at=0.;self.owners_ok=False;self.owners_at=0.;self.hold_p=None;self.hold_v=np.zeros(3);self.hold_yaw=0.;self.last_clock=None;self.clock_at=time.monotonic();self.terminal=None;self.arrived_at=-math.inf
        self.clear_hold_anchor()
        # PX4 samples are only taken in pairs with LIO odometry, so their age follows the LIO limit too.
        self.odom_age=odom_timeout(self.c)
        self.last_path_cancel = rospy.Time(0)
        self.first_cancel = None
        self.first_follow_cancel = None
        self.cancel_count = 0
        self.run_seq = 0
        self.scan_run = self.scan_arrived = self.scan_follow_ready = self.scan_return_ready = False
        self.roof_follow = False
        # Ground takeoff: prepare_takeoff while armed on the ground, select OFFBOARD, then takeoff climbs takeoff_height
        # above the landed hold point at max_vel_z / max_acc_z and holds there.
        self.takeoff_transition = None
        self.ext=None;self.ext_at=0.;self.takeoff_mode=False;self.climb=None;self.climb_end=None;self.takeoff_state='';self.ready=False
        self.takeoff_h=float(self.c.get('takeoff_height',1.));self.takeoff_v=float(self.c.get('max_vel_z',.3));self.takeoff_a=float(self.c.get('max_acc_z',.3))
        if not TK['min_height_m']<=self.takeoff_h<=TK['max_height_m'] or not 0.<self.takeoff_v<=1. or not 0.<self.takeoff_a<=1.:raise ValueError('takeoff_height must be in [0.3, 2.5] m, max_vel_z/max_acc_z in (0, 1]')
        # Slow landing: land_start() lets the hold stream descend at land_vel down to the ground reference recorded
        # at prepare_takeoff, so the pilot is not forced into PX4's AUTO.LAND descent speed.
        self.ground_z=None;self.land=None;self.land_state=''
        self.land_target_z=None;self.land_limit_z=None;self.land_limit_at=None;self.land_limit_reached=False
        self.land_candidate_at=None;self.land_press_at=None;self.land_touch_at=None;self.land_velocity_only=False
        self.fast_press = None
        self.land_press_source = None
        self.land_disarm_at=None;self.land_disarm_pending=False;self.land_disarm_count=0;self.land_disarm_result='';self.land_session=0
        self.vertical_test = self.c.get('vertical_test_guard') is True
        if self.vertical_test:
            self.land_v = self.c.get('vertical_test_land_vel', LAND['default_velocity_mps'])
            if type(self.land_v) not in (float, int) or not LAND['min_velocity_mps'] <= self.land_v <= LAND['max_velocity_mps']:
                raise ValueError('vertical_test_land_vel must be in [0.10, 0.20] m/s')
        else:
            self.land_v=float(rospy.get_param('~land_vel',LAND['default_velocity_mps']))
            if not 0.<self.land_v<=.5:raise ValueError('land_vel must be in (0, 0.5] m/s')
        # No arming request is ever sent. Only ordinary value=False requests after fresh PX4 touchdown.
        self.disarm_service=rospy.ServiceProxy('/mavros/cmd/arming',CommandBool) if self.real else None
        self.posctl_service = rospy.ServiceProxy('/mavros/set_mode', SetMode) if self.real else None
        self.postflight_mode = ''
        self.postflight_until = 0.
        self.preview=rospy.Publisher('/drone_nav/setpoint_preview',PositionTarget,queue_size=1)
        self.output=rospy.Publisher('/mavros/setpoint_raw/local',PositionTarget,queue_size=1) if self.real else None
        self.stat=rospy.Publisher('/drone_nav/gateway_status',String,queue_size=1)
        self.cancel=rospy.Publisher('/drone_nav/cancel',Empty,queue_size=1)
        self.a=message_filters.Subscriber('/drone_nav/odom',Odometry);self.b=message_filters.Subscriber('/mavros/local_position/odom',Odometry)
        self.sync=message_filters.ApproximateTimeSynchronizer([self.a,self.b],30,LIMITS['localization']['pairing_s']);self.sync.registerCallback(self.on_pair)
        rospy.Subscriber('/mavros/state',State,self.on_state,queue_size=1)
        rospy.Subscriber('/mavros/estimator_status',EstimatorStatus,self.on_est,queue_size=1)
        from geometry_msgs.msg import PoseStamped
        rospy.Subscriber('/drone_nav/planner_goal',PoseStamped,self.on_goal,queue_size=1)
        rospy.Subscriber('/drone_nav/planner_path',Path,self.on_path,queue_size=1)
        rospy.Subscriber('/drone_nav/command',NavigationCommand,self.on_cmd,queue_size=1)
        rospy.Subscriber('/drone_nav/input_status',String,self.on_input,queue_size=1)
        rospy.Subscriber('/drone_nav/executor_status',String,self.on_executor,queue_size=1)
        rospy.Subscriber('/drone_nav/cancel',Empty,self.on_cancel,queue_size=1)
        rospy.Subscriber('/drone_nav/arrived',Empty,self.on_arrived,queue_size=1)
        self.land_candidate_max_vz = LAND['test_low_vz_mps'] if self.vertical_test else LAND['low_vz_mps']
        self.land_press_v = VERTICAL_TEST_LAND_PRESS_V if self.vertical_test else LAND_PRESS_V
        rospy.Subscriber('/mavros/extended_state',ExtendedState,self.on_ext,queue_size=1)
        self.vertical_status = (dict(vertical_test_height=self.takeoff_h, vertical_test_land_vel=self.land_v)
                                if self.vertical_test else {})
        self.vertical_guard_at = -math.inf
        self.vertical_aborted = False
        self.follow_started_at = -math.inf
        self.follow_used_run = None
        self.follow_profile = None
        rospy.Subscriber('/drone_nav/roof_follow_command',NavigationCommand,self.on_follow_cmd,queue_size=1)
        rospy.Service('/drone_nav/set_roof_follow', SetRoofFollow, self.set_roof_follow)
        self.planner_inflation_error = ''
        self.supervisor = rospy.Subscriber('/drone_nav/vertical_test_permit', Bool, self.vertical_permit, queue_size=1)
        rospy.Service('/drone_nav/configure_run', ConfigureRun, self.configure_run)
        rospy.Service('/drone_nav/configure_scan_run', ConfigureRun, self.configure_scan_run)
        rospy.Service('/drone_nav/prepare',Trigger,self.prepare)
        rospy.Service('/drone_nav/prepare_takeoff',Trigger,self.prepare_takeoff)
        rospy.Service('/drone_nav/takeoff',Trigger,self.takeoff)
        rospy.Service('/drone_nav/land',Trigger,self.land_start)
        rospy.Service('/drone_nav/pause_landing', PauseLanding, self.pause_landing)
        rospy.Service('/drone_nav/anchor_hold', AnchorHold, self.anchor_hold)
        self.process_watch = ProcessWatch()
        for name in ('planner', 'executor'):
            rospy.Subscriber('/drone_nav/'+name+'_process', String, self.on_process, name, queue_size=1)
        loop(self.check_processes, 10)
        loop(self.ownership,2);loop(self.tick)
        if self.posctl_service is not None:
            # Separate from the setpoint loop. A slow MAVROS service cannot stall flight control.
            loop(self.restore_ground_mode, 10)

    def check_planner_inflation(self):
        try:
            radius = rospy.get_param('/drone_0_ego_planner_node/grid_map/nav_radius')
            height = rospy.get_param('/drone_0_ego_planner_node/grid_map/nav_half_height')
        except KeyError as exc:
            raise ValueError('planner inflation parameters unavailable: %s' % exc)
        if (type(radius) not in (int, float) or type(height) not in (int, float)
                or not math.isfinite(radius) or not math.isfinite(height)
                or radius < max(self.c['body_half_extent'][:2]) + self.c['clearance']
                or height < self.c['body_half_extent'][2] + self.c['clearance']):
            raise ValueError('planner inflation smaller than measured body+clearance')
    def on_process(self, msg, name):
        with self.lock:
            self.check_processes()
            self.process_watch.observe(name, msg.data)

    def check_processes(self):
        with self.lock:
            if self.prepared and self.goal_stamp is not None and not self.roof_follow and not self.fault:
                name = self.process_watch.exited()
                if name:
                    self.fail(name+' 进程已退出', '0602' if name == 'executor' else '0601', source='P23')

    def ownership(self):
        try:
            pubs,_,_=rosgraph.Master(rospy.get_name()).getSystemState()
            competitors=competing_publishers(pubs,rospy.get_name())
            with self.lock:
                self.competitors = competitors
                self.owners_ok = not competitors
                self.owners_at = time.monotonic()
        except Exception:
            # Keep the last observation during a transient master query failure.
            # A verified competitor still revokes ownership immediately.
            warn('0407', 'ROS master 发布权查询失败', source='G07', phase='OWNERSHIP', metric='owner_age',
                 actual=time.monotonic()-self.owners_at if self.owners_at else None, limit=NAV['owner_timeout_s'], unit='s')
    def on_state(self,m):
        with self.lock:
            off=m.connected and m.armed and m.mode=='OFFBOARD'
            if self.was_offboard and not off:
                if m.connected and not m.armed and self.land_state in LAND_ACTIVE and self.on_ground():
                    self.land_state='DONE';self.land=None;self.hold_v=np.zeros(3);self.land_velocity_only=False;self.prepared=False;self.ready=False
                    self.clear_hold_anchor()
                else:
                    cause = '飞控断连' if not m.connected else '非预期上锁' if not m.armed else '飞行模式改变'
                    source = 'D15' if m.connected else 'D11'
                    self.fail('OFFBOARD exited; explicit prepare/start required', '0201' if not m.connected else '0401' if m.armed else '0402', source=source,
                              mode_exit=m.connected and m.armed,
                              detail='%s，原模式 OFFBOARD，当前模式 %s，连接=%s，解锁=%s' %
                                     (cause, m.mode or '未知', m.connected, m.armed))
                    self.prepared = False
            # Freeze the latest measured hold point on the OFFBOARD edge, including
            # movement since the preceding 50 Hz tick. Never retain the prepare pose.
            if off and not self.was_offboard and self.prepared:
                self.output_at = None  # Ground pre-stream predates automatic authority.
                self.capture_hold()
            if time.monotonic() - self.state_at >= NAV['fcu_timeout_s']:
                self.postflight_mode = ''
            previous = self.state
            self.was_offboard=off;self.state=m;self.state_at=time.monotonic()
            if self.posctl_service is not None:
                self.track_ground_mode(previous)

    def track_ground_mode(self, previous):
        state = self.state
        if not state.connected or not fresh(state, self.state_at, NAV['fcu_timeout_s']):
            self.postflight_mode = ''
        elif state.armed:
            if state.mode != 'OFFBOARD' or not previous or not previous.armed:
                self.postflight_mode = ''
            if (self.prepared and state.mode == 'OFFBOARD' and fresh(self.ext, self.ext_at, 1.5)
                    and self.ext.landed_state == ExtendedState.LANDED_STATE_IN_AIR):
                self.postflight_mode = 'airborne'
        elif state.mode != 'OFFBOARD':
            if state.mode != 'POSCTL' or self.postflight_mode not in ('requested', 'confirmed', 'unconfirmed'):
                self.postflight_mode = ''
            elif fresh(self.ext, self.ext_at, 1.5) and self.on_ground():
                self.postflight_mode = 'confirmed'
        elif self.postflight_mode == 'airborne':
            # The disarm and extended-state messages may arrive in either order.
            self.postflight_mode = 'wait_ground'
            self.postflight_until = time.monotonic() + 4.

    def restore_ground_mode(self):
        with self.lock:
            if (self.postflight_mode != 'wait_ground' or time.monotonic() >= self.postflight_until
                    or not fresh(self.state, self.state_at, NAV['fcu_timeout_s'])
                    or not self.state.connected or self.state.armed or self.state.mode != 'OFFBOARD'
                    or not fresh(self.ext, self.ext_at, 1.5) or not self.on_ground()):
                return
            self.postflight_mode = 'requested'
            self.postflight_until = time.monotonic() + 4.
            deadline = self.postflight_until
        try:
            sent = self.posctl_service(base_mode=0, custom_mode='POSCTL').mode_sent
        except rospy.ServiceException:
            sent = False
        with self.lock:
            if not sent and self.postflight_mode == 'requested' and self.postflight_until == deadline:
                self.postflight_mode = 'unconfirmed'
    def on_est(self,m):
        with self.lock:
            self.est=m;self.est_at=time.monotonic()
            if self.takeoff_transition is not None and self.climb is not None:
                self.takeoff_transition.on_estimator(m)
                if not self.estimator_ok():
                    self._fail_estimate()
    def on_ext(self,m):
        with self.lock:
            self.ext=m;self.ext_at=time.monotonic()
            if (self.vertical_test and self.prepared and self.takeoff_state == 'GROUND'
                    and m.landed_state == m.LANDED_STATE_IN_AIR):
                self.fail('airborne before takeoff request', '0403', source='D15',
                          detail='尚未请求起飞，飞控已报告在空中')
            if self.takeoff_transition is not None and self.climb is not None:
                self.takeoff_transition.on_extended(m, self.ext_at)
                if not self.estimator_ok():
                    self._fail_estimate()
    def on_ground(self):
        return self.ext is not None and time.monotonic()-self.ext_at<LAND['feedback_age_s'] and self.ext.landed_state==ExtendedState.LANDED_STATE_ON_GROUND
    def on_input(self,m):
        data = read_status(m)
        with self.lock:
            if not policy_matches(data):
                self.input_ok = self.cloud_ok = False
                self.input_error, self.input_event = None, None
                self.input_reason = '导航输入事件版本不一致'
                return
            self.cloud_ok = data.get('cloud_ok', data.get('state') == 'READY')
            self.input_ok = data.get('state') == 'READY' or (
                self.prepared and data.get('state') == 'WAITING' and data.get('pose_ok') is True)
            self.input_error = data.get('error_code') if can_abort(data.get('error_code')) else None
            event = data.get('error_event')
            self.input_event = event if (isinstance(event, dict) and event.get('code') == self.input_error
                                         and policy_matches(event) and event.get('level') == 'ERROR' and event.get('node') == 'inputs') else None
            self.input_reason = data.get('reason')
            self.input_at = time.monotonic()
    def on_executor(self,m):
        with self.lock:
            status_msg = read_status(m)
            if status_msg.get('state') == 'FAULT' and self.running:
                code = status_msg.get('error_code')
                event = status_msg.get('error_event')
                if policy_matches(status_msg) and isinstance(code, str) and code in WARNS:
                    # A mislabelled advisory is not evidence of an input failure (0114).
                    record_warning_metrics(code, status_msg.get('reason') or WARNS[code][0], phase='EXECUTOR')
                    return
                if not policy_matches(status_msg) or not can_abort(code):
                    self.fail('executor fault', '0114', source='P05', detail='执行器故障，未取得本版有效事件')
                    return
                if not policy_matches(event) or event.get('code') != code or event.get('level') != 'ERROR':
                    event = None
                self.fail('executor fault', code, event=event)
    def on_cancel(self, message):
        with self.lock:
            following = self.roof_follow
            if self.scan_run:
                self.scan_arrived = self.scan_follow_ready = False
                if following or not self.running:
                    # A second cancel, a cancel during the handoff, or a follow
                    # stop cannot be paired with a delayed planner arrival.
                    self.terminal = None
                    if self.takeoff_state == 'DONE':
                        self.fault = self.fault or STOPPED
            self.roof_follow = False
            self.last_path_cancel = rospy.Time.now()
            self.cancel_count += 1
            if self.first_cancel is None or (following and self.first_follow_cancel is None):
                header = getattr(message, '_connection_header', None) or {}
                event = dict(ros=self.last_path_cancel.to_sec(), monotonic=time.monotonic(), run_seq=self.run_seq,
                             caller=header.get('callerid'), during_follow=following, gateway_fault=self.fault)
                if following:
                    self.first_follow_cancel = event
                if self.first_cancel is None:
                    self.first_cancel = event
            if self.expected_gen is not None and self.expected_gen >= PATH_GENERATION:
                self.goal_stamp = self.expected_gen = None
            self.cmd=None
            if self.running or following:
                self.capture_brake()
                self.fault=self.fault or STOPPED
            self.running=False
            self.hold_terminal()
    def on_arrived(self,_):
        with self.lock:
            if self.scan_run and (self.roof_follow or self.terminal is None or self.goal_stamp is None):
                return
            self.arrived_at=time.monotonic();self.hold_terminal()
    def hold_terminal(self):
        # The mission reports a normal arrival with arrived + cancel; either may land first. Then hold the
        # final trajectory point streamed just before, not the braked current pose (that freezes wherever
        # the settle check fired). Any other stop (faults, action cancel, health loss) keeps braking in place.
        now=time.monotonic()
        if self.terminal is None or self.running or self.fault!=STOPPED or now-self.arrived_at>.3 or now-self.terminal[2]>.3:return
        self.hold_p,self.hold_v,self.hold_yaw=self.terminal[0].copy(),np.zeros(3),self.terminal[1];self.terminal=None
        if self.scan_run and self.takeoff_state == 'DONE':
            self.scan_arrived = True
    def on_path(self, path):
        goal = path_endpoint(path)
        if goal is not None:
            self.on_goal(goal)

    def on_goal(self,m):
        if not self.allow_planner_motion:
            with self.lock:
                self.rejected_planner_goals += 1
            return
        if self.real and not self.require_planner:
            try:
                self.check_planner_inflation()
            except Exception as exc:
                with self.lock:
                    self.planner_inflation_error = str(exc)
                self.cancel.publish(Empty())
                return
        with self.lock:
            if self.roof_follow:
                return
            # Inflation lookup may block. Commit the path only if no cancel
            # superseded it while the lock was released.
            if (self.scan_run or m.header.seq >= PATH_GENERATION) and m.header.stamp <= self.last_path_cancel:
                return
            self.planner_inflation_error = ''
            if (self.prepared and not self.fault and self.land_state not in LAND_ACTIVE and
                    (self.goal_stamp is None or m.header.stamp > self.goal_stamp)):
                if self.scan_run:
                    self.arrived_at = -math.inf
                    self.terminal = None
                    self.scan_arrived = self.scan_follow_ready = False
                self.goal_stamp=m.header.stamp;self.expected_gen=m.header.seq
    def _invalid_reference(self, p, v, a, angle, follow=False):
        for label, value in (('位置', p), ('速度', v), ('加速度', a), ('航向', angle)):
            if not np.isfinite(value).all():
                return [measurement('invalid_field', '非法字段', label + '含非有限值')]
        vmax, amax = self.c['max_vel'], self.c['max_acc']
        if follow:
            vmax = min(LIMITS['follow']['max_velocity_mps'], vmax)
            amax = min(LIMITS['follow']['max_acceleration_mps2'], amax)
        vmax *= NAV['command_limit_ratio']
        amax *= NAV['command_limit_ratio']
        speed, accel = np.linalg.norm(v), np.linalg.norm(a)
        if speed > vmax or accel > amax:
            return dynamics(speed, accel, vmax, amax)
        vz, az = self.takeoff_v * NAV['command_limit_ratio'], self.takeoff_a * NAV['command_limit_ratio']
        if abs(v[2]) > vz or abs(a[2]) > az:
            return dynamics(abs(v[2]), abs(a[2]), vz, az, vertical=True)
        return []

    def reject_command(self, reason, metrics, code='0319'):
        # Switch to a measured brake. Never keep publishing the rejected reference.
        if (not fresh(self.px, self.px_at, self.odom_age) or self.alignment.r is None
                or not np.isfinite(np.r_[xyz(self.px.pose.pose.position), xyz(self.px.twist.twist.linear)]).all()):
            self.fail(reason, '0310', metrics, 'G13')
            return
        readings = (dynamic_violations(metrics) if metrics and metrics[0]['metric'] in ('speed', 'vertical_speed')
                    else ((code, item) for item in metrics))
        for reading_code, item in readings:
            warn(reading_code, reason, source='G13', phase='CONTROL', metric=item['metric'],
                 actual=item['actual'], limit=item.get('limit'), unit=item.get('unit', ''),
                 minimum=item.get('minimum', False))
        self.capture_brake()
        self.cmd = self.terminal = None
        self.running = False
        self.braking_since = getattr(self, 'braking_since', None) or time.monotonic()

    def accept_command(self, msg):
        now = time.monotonic()
        if self.running:
            warn_gap('0314', '运动参考更新间隔', 'reference_gap', now-self.cmd_at,
                     NAV['command_warn_s'], self.cmd_at, 'CONTROL', source='G14')
        self.braking_since = None
        self.clear_hold_anchor()
        self.cmd, self.cmd_at, self.running = msg, now, True

    def on_cmd(self,m):
        if not self.allow_planner_motion:
            return
        with self.lock:
            if not self.roof_follow and self.prepared and not self.fault and self.land is None and self.land_state not in LAND_ACTIVE and self.goal_stamp is not None and m.generation==self.expected_gen and m.header.stamp>=self.goal_stamp and fresh(m,time.monotonic(),NAV['command_timeout_s']):
                if self.cmd is not None and m.header.stamp <= self.cmd.header.stamp:
                    return
                if m.header.frame_id != 'drone_odom':
                    self.reject_command('控制参考坐标系错误', [measurement('frame', '坐标系', m.header.frame_id)], '0318')
                    return
                invalid = self._invalid_reference(xyz(m.position), xyz(m.velocity), xyz(m.acceleration), m.yaw)
                if invalid:
                    self.reject_command('invalid navigation command', invalid)
                    return
                try:
                    check_goal_bounds([xyz(m.position)], self.c, ['command'])
                except BoundaryError as exc:
                    self.reject_command(str(exc), [boundary_measurement(exc)], '0507')
                    return
                self.accept_command(m)

    def _scan_airborne_hold(self):
        """Test7 only. Verify flight continuity at the planner/follow boundary."""
        now = time.monotonic()
        return (self.prepared and self.takeoff_state == 'DONE' and self.ground_z is not None
                and not self.takeoff_mode and self.climb is None and self.land is None
                and self.land_state in ('', 'PAUSED') and not self.running and not self.roof_follow
                and self.was_offboard and self.state is not None and self.state.connected
                and self.state.armed and self.state.mode == 'OFFBOARD' and now - self.state_at < 2.
                and fresh(self.ext, self.ext_at, LAND['feedback_age_s']) and self.ext.landed_state == ExtendedState.LANDED_STATE_IN_AIR
                and self.input_ok and now - self.input_at <= self.odom_age
                and self.owners_ok and now - self.owners_at <= NAV['owner_timeout_s'] and now - self.clock_at <= NAV['clock_timeout_s']
                and not self.vertical_aborted and now - self.vertical_guard_at <= NAV['permit_timeout_s']
                and self.alignment.r is not None and fresh(self.px, self.px_at, self.odom_age)
                and (not self.real or self.estimator_ok()))

    def set_roof_follow(self, req):
        if req.start and self.real and not self.require_planner:
            try:
                self.check_planner_inflation()
            except Exception as exc:
                return SetRoofFollowResponse(False, refusal('0730', str(exc)))
        with self.lock:
            if (req.run_seq != self.run_seq or not self.allow_planner_motion or not self.vertical_test
                    or not self.ready or self.fault or self.vertical_aborted
                    or self.takeoff_state != 'DONE' or self.land is not None):
                return SetRoofFollowResponse(False, refusal('0872', 'roof follow requires this run in READY airborne hold'))
            if req.start:
                if self.running or self.goal_stamp is not None or self.follow_used_run == self.run_seq:
                    return SetRoofFollowResponse(False, refusal('0411', 'navigation busy or roof follow already used'))
                if self.scan_run and (not self.scan_follow_ready or not self._scan_airborne_hold()):
                    return SetRoofFollowResponse(False, refusal('0411', 'scan transfer requires a settled planner arrival and prepare'))
                profile = req.profile or 'legacy-pva'
                if profile not in ('legacy-pva', 'legacy-pv', 'shaped-pva'):
                    return SetRoofFollowResponse(False, refusal('0338', 'unknown roof follow profile'))
                self.follow_used_run = self.run_seq
                self.scan_follow_ready = False
                self.follow_profile = profile
                self.follow_started_at = time.monotonic()
                self.roof_follow = True
                return SetRoofFollowResponse(True, 'roof follow enabled')
            if not self.roof_follow or self.cmd is None or not fresh(self.cmd, self.cmd_at, NAV['command_timeout_s']):
                return SetRoofFollowResponse(False, refusal('0327' if self.roof_follow and self.cmd is not None else '0872', 'active fresh roof reference required'))
            if np.linalg.norm(xyz(self.cmd.velocity)) > LIMITS['follow']['park_speed_mps']:
                return SetRoofFollowResponse(False, refusal('0327', 'roof reference is still moving'))
            r, t = self.alignment.r, self.alignment.t
            self.hold_p = r @ xyz(self.cmd.position) + t
            self.hold_yaw = heading(r, self.cmd.yaw)
            self.hold_v = np.zeros(3)
            self.roof_follow = self.running = False
            self.cmd = None
            return SetRoofFollowResponse(True, 'roof follow finished in stationary hold')

    def on_follow_cmd(self, m):
        with self.lock:
            if (not self.roof_follow or not self.ready or self.fault or m.generation != self.run_seq
                    or (self.cmd is not None and m.header.stamp <= self.cmd.header.stamp)):
                return
            if m.header.frame_id != 'drone_odom':
                self.reject_command('随动参考坐标系错误', [measurement('frame', '坐标系', m.header.frame_id)], '0318')
                return
            if not fresh(m, time.monotonic(), LIMITS['follow']['command_age_s']):
                self.reject_command('随动指令时间无效', [stamp_metric(m, 'follow', '随动参考',
                                    rospy.Time.now().to_sec(), LIMITS['follow']['command_age_s'])], '0323')
                return
            p, v, a = xyz(m.position), xyz(m.velocity), xyz(m.acceleration)
            try:
                check_goal_bounds([p], self.c, ['roof follow'])
            except BoundaryError as exc:
                self.reject_command(str(exc), [boundary_measurement(exc)], '0507')
                return
            except ValueError as exc:
                self.reject_command(str(exc), [measurement('invalid_field', '非法字段', '位置含非有限值'
                                                       if not np.isfinite(p).all() else str(exc))])
                return
            invalid = self._invalid_reference(p, v, a, m.yaw, follow=True)
            if invalid:
                self.reject_command('invalid roof follow reference', invalid)
                return
            self.accept_command(m)
    def on_pair(self,o,p):
        with self.lock:
            metrics = ()
            pp = None
            pair_code = '0105'
            try:
                if o.header.frame_id!='drone_odom' or p.header.frame_id!='px4_map' or p.child_frame_id!='drone_base':raise ValueError('alignment frames')
                pair_code = '0108'
                if not fresh(o,time.monotonic(),self.odom_age) or not fresh(p,time.monotonic(),self.odom_age):
                    now = rospy.Time.now().to_sec()
                    metrics = [stamp_metric(msg, label.lower(), label, now, self.odom_age) for msg, label in
                               ((o, 'LIO'), (p, 'PX4'))]
                    raise ValueError('alignment stale')
                if self.px is not None and p.header.stamp<=self.px.header.stamp:
                    pair_code = '0107'
                    rollback = (self.px.header.stamp - p.header.stamp).to_sec()
                    metrics = [measurement('px4_rollback', 'PX4 时间戳重复或回退量', rollback, 0., 's')]
                    raise ValueError('PX4 timestamp rollback')
                pair_code = '0109'
                po,pp=xyz(o.pose.pose.position),xyz(p.pose.pose.position);ao,ap=yaw(quat(o.pose.pose.orientation)),yaw(quat(p.pose.pose.orientation))
                if not np.isfinite(np.r_[po, pp, xyz(p.twist.twist.linear)]).all():
                    raise ValueError('invalid paired odometry')
                if self.alignment.r is None:
                    self.alignment.add(o.header.stamp.to_sec(),po,ao,pp,ap)
                elif not self.alignment.check(po,ao,pp,ap):
                    distance, angle = self.alignment.residuals(po, ao, pp, ap)
                    for key, value, limit, unit in (
                            ('position_residual', distance, LOC['alignment_position_m'], 'm'),
                            ('yaw_residual', math.degrees(angle), LOC['alignment_yaw_deg'], '°')):
                        if value > limit:
                            warn('0122' if key == 'position_residual' else '0123', 'LIO/PX4 配对残差超限', source='G05', phase='ALIGNMENT',
                                 metric=key, actual=value, limit=limit, unit=unit)
                    if self.state and not self.state.armed and self.on_ground() and not self.prepared:
                        self.alignment = Alignment()
                    return
                self.odom=o;self.px=p;self.px_at=time.monotonic()
                if self.land_state == 'DESCENDING' and self.fast_press is not None:
                    self.fast_press.observe(p.header.stamp.to_nsec(), self.px_at,
                                            *landing_motion(p, self.ground_z),
                                            self.land_target_z <= self.ground_z)
            except Exception as e:
                if self.prepared:
                    # Diagnose only a rejected pair. Keep frame/time checks ahead of numeric checks.
                    if pp is not None and not np.isfinite(pp).all():
                        self.fail(str(e), '0109', metrics, 'G11', detail='PX4 局部位置含非有限值')
                    else:
                        self.fail(str(e), pair_code, metrics, 'G05', detail='LIO/PX4 配对或对齐异常，' + str(e))
                    self.prepared = False
                self.alignment=Alignment()
    def clear_hold_anchor(self):
        self.hold_anchored = False
        self.hold_anchor_offset_m = 0.
        self.hold_anchor_at = None

    def capture_hold(self):
        self.clear_hold_anchor()
        if self.px is not None:
            self.hold_p=xyz(self.px.pose.pose.position);self.hold_v=np.zeros(3);self.hold_yaw=yaw(quat(self.px.pose.pose.orientation))
    def capture_brake(self):
        self.clear_hold_anchor()
        if self.px is not None:
            self.hold_p=xyz(self.px.pose.pose.position);self.hold_v=rotation(quat(self.px.pose.pose.orientation))@xyz(self.px.twist.twist.linear);self.hold_yaw=yaw(quat(self.px.pose.pose.orientation))
    def fail(self, reason, code=None, metrics=(), source='', event=None, detail=None, mode_exit=False):
        if code in WARNS:
            record_warning_metrics(code, reason, metrics, source=source, phase='CONTROL')
            return
        previous_event = self.error_event
        if code and (not self.fault or self.fault == STOPPED):
            self.error_code = code
            if code in ERRORS and self.error_event is None:
                self.error_event = event or fault_event(code, detail or reason, 'gateway', source,
                                                        rospy.Time.now().to_sec(), metrics)
                if mode_exit:
                    self.error_event['mode_exit'] = True
        if self.scan_run:
            self.scan_arrived = self.scan_follow_ready = False
            self.terminal = None
            if self.fault == STOPPED:
                self.fault = reason
        if not self.fault:
            self.roof_follow = False
            self.fault=reason;self.capture_brake();self.running=False;self.cmd=None;self.cancel.publish(Empty())
            self.climb=None;self.land=None;self.land_velocity_only=False
            if self.takeoff_state:self.takeoff_state='STOPPED'
            if self.land_state:self.land_state='STOPPED'
        if self.error_event is not previous_event and not event:
            rospy.logerr('%s', format_error(self.error_event))

    def abort_vertical(self, age=None):
        # Latch for this launch: a queued service call or late heartbeat cannot restart motion.
        self.vertical_aborted = True
        self.ready = False
        metrics = [measurement('permit_state', '监护授权', '主动撤销' if age is None else '发布者断开')]
        if age is not None:
            metrics.append(measurement('permit_age', '监护心跳间隔', age, NAV['permit_timeout_s'], 's'))
        # Explicit withdrawal is a control action, not a missing heartbeat.
        self.fail('vertical test aborted or supervisor heartbeat lost',
                  '0305' if age is not None else None, metrics, 'G10')

    def vertical_permit(self, message):
        with self.lock:
            if not self.vertical_test:
                return
            if message.data:
                self.vertical_guard_at = time.monotonic()
            else:
                self.abort_vertical()

    def _configure_reply(self, ok, message):
        return ConfigureRunResponse(
            success=ok,
            message=message,
            run_seq=self.run_seq,
            takeoff_height=float(self.takeoff_h),
            vertical_test_land_vel=float(self.land_v),
            vertical_test_guard=bool(self.vertical_test),
            allow_short_goals=bool(self.c.get('allow_short_goals', False)),
            vertical_aborted=bool(self.vertical_aborted),
        )

    def configure_scan_run(self, req):
        return self.configure_run(req, scan_run=True)

    def configure_run(self, req, *, scan_run=False):
        sync_params = None
        with self.lock:
            wall = time.monotonic()
            if self.state is None or wall - self.state_at > 2.:
                return self._configure_reply(False, 'fresh /mavros/state required before configure_run')
            if not self.state.connected:
                return self._configure_reply(False, 'FCU must be connected before configure_run')
            if self.state.armed or self.was_offboard or self.state.mode == 'OFFBOARD':
                return self._configure_reply(False, 'vehicle must be disarmed outside OFFBOARD before configure_run')
            if not self.on_ground():
                return self._configure_reply(False, 'fresh PX4 ON_GROUND confirmation required before configure_run')
            if (self.running or self.climb is not None or self.land is not None
                    or self.land_state in LAND_ACTIVE
                    or self.postflight_mode in ('airborne', 'wait_ground', 'requested')):
                return self._configure_reply(False, 'previous run still active; wait until ground settlement completes')

            new_h = float(req.takeoff_height)
            new_vt = bool(req.vertical_test_guard)
            new_lv = float(req.vertical_test_land_vel)
            new_short = bool(req.allow_short_goals)
            if scan_run and not (new_vt and new_short and self.allow_planner_motion):
                return self._configure_reply(False, 'scan run requires supervised takeoff and guarded planner goals')
            if not math.isfinite(new_h) or not TK['min_height_m'] <= new_h <= TK['max_height_m']:
                return self._configure_reply(False, 'takeoff_height must be in [0.3, 2.5] m')
            if not math.isfinite(new_lv):
                return self._configure_reply(False, 'vertical_test_land_vel must be finite')
            if new_vt:
                if not LAND['min_velocity_mps'] <= new_lv <= LAND['max_velocity_mps']:
                    return self._configure_reply(False, 'vertical_test_land_vel must be in [0.10, 0.20] m/s')
            else:
                if not 0. < new_lv <= .5:
                    return self._configure_reply(False, 'land_vel must be in (0, 0.5] m/s')
            req_map = str(req.map_id or '').strip()
            if req_map and self.c.get('map_id') and req_map != self.c['map_id']:
                return self._configure_reply(False, 'map_id mismatch: gateway has %s, requested %s' % (self.c['map_id'], req_map))

            # Atomically clear previous run state and apply new run parameters.
            self.clear_hold_anchor()
            self.fault = ''
            self.prepared = False
            self.ready = False
            self.running = False
            self.cmd = None
            self.goal_stamp = None
            self.expected_gen = None
            self.terminal = None
            self.takeoff_transition = None
            self.takeoff_mode = False
            self.climb = None
            self.climb_end = None
            self.takeoff_state = ''
            self.ground_z = None
            self.land = None
            self.land_state = ''
            self.error_event = self.error_code = None
            self.land_target_z = None
            self.land_limit_z = None
            self.land_limit_at = None
            self.land_limit_reached = False
            self.land_candidate_at = None
            self.land_press_at = None
            self.land_touch_at = None
            self.land_velocity_only = False
            self.fast_press = None
            self.land_press_source = None
            self.land_disarm_at = None
            self.land_disarm_pending = False
            self.land_disarm_count = 0
            self.land_disarm_result = ''
            self.land_session += 1
            self.postflight_mode = ''
            self.planner_inflation_error = ''

            if req.reset_aborted:
                self.vertical_aborted = False
                self.vertical_guard_at = -math.inf

            self.takeoff_h = new_h
            self.land_v = new_lv
            self.vertical_test = new_vt
            self.land_candidate_max_vz = LAND['test_low_vz_mps'] if self.vertical_test else LAND['low_vz_mps']
            self.land_press_v = VERTICAL_TEST_LAND_PRESS_V if self.vertical_test else LAND_PRESS_V
            self.vertical_status = (dict(vertical_test_height=self.takeoff_h, vertical_test_land_vel=self.land_v)
                                    if self.vertical_test else {})
            self.c['takeoff_height'] = self.takeoff_h
            self.c['vertical_test_guard'] = self.vertical_test
            self.c['vertical_test_land_vel'] = self.land_v
            self.c['allow_short_goals'] = new_short
            self.run_seq += 1
            reset_warnings()
            self.scan_run = scan_run
            self.scan_arrived = self.scan_follow_ready = self.scan_return_ready = False
            self.arrived_at = -math.inf
            self.follow_profile = None
            self.first_cancel = None
            self.first_follow_cancel = None
            self.cancel_count = 0
            sync_params = (self.takeoff_h, self.vertical_test, self.land_v, new_short)
            reply = self._configure_reply(True, 'configured run_seq=%d' % self.run_seq)
        if sync_params is not None:
            try:
                rospy.set_param('/drone_nav/config/takeoff_height', sync_params[0])
                rospy.set_param('/drone_nav/config/vertical_test_guard', sync_params[1])
                rospy.set_param('/drone_nav/config/vertical_test_land_vel', sync_params[2])
                rospy.set_param('/drone_nav/config/allow_short_goals', sync_params[3])
            except Exception:
                pass
        return reply

    def prepare(self,_):
        with self.lock:
            if self.vertical_aborted:
                return TriggerResponse(False,'vertical test already aborted')
            # Normal prepare clears takeoff proof. Only a paired terminal
            # arrival on this scan run can carry it into the next segment.
            resume_scan = self.scan_run and self.ground_z is not None
            if resume_scan and (self.fault != STOPPED or not self.scan_arrived or not self._scan_airborne_hold()):
                return TriggerResponse(False, 'scan prepare requires a normal airborne planner arrival')
            if self.alignment.r is None or not fresh(self.px,self.px_at,self.odom_age) or not getattr(self, 'cloud_ok', True) or not self.input_ok or not self.owners_ok or time.monotonic()-self.owners_at>NAV['owner_timeout_s']:
                return TriggerResponse(False,'alignment, inputs or exclusive ownership not ready')
            self.error_event = self.error_code = None
            self.fault='';self.prepared=True;self.ready=False;self.running=False;self.cmd=None;self.goal_stamp=None;self.expected_gen=None;self.prepared_at=time.monotonic();self.terminal=None;self.capture_hold()
            self.output_at = self.braking_since = None
            self.takeoff_transition = None
            self.takeoff_mode=False;self.climb=None;self.climb_end=None;self.land=None;self.land_state=''
            self.takeoff_state = 'DONE' if resume_scan else ''
            self.scan_follow_ready = resume_scan and self.follow_used_run != self.run_seq
            self.scan_return_ready = resume_scan and self.follow_used_run == self.run_seq
            self.scan_arrived = False
            self.arrived_at = -math.inf
            self.land_target_z=None;self.land_limit_z=None;self.land_limit_at=None;self.land_limit_reached=False
            self.land_candidate_at=None;self.land_press_at=None;self.land_touch_at=None;self.land_velocity_only=False
            self.fast_press = self.land_press_source = None
            self.land_disarm_at=None;self.land_disarm_pending=False;self.land_disarm_count=0;self.land_disarm_result='';self.land_session+=1
            return TriggerResponse(True,'prepared: hold stream; manually select OFFBOARD, then start route')
    def prepare_takeoff(self,_):
        with self.lock:
            if self.vertical_test and time.monotonic() - self.vertical_guard_at > NAV['permit_timeout_s']:
                return TriggerResponse(False,'vertical test supervisor not ready')
            if not self.on_ground():return TriggerResponse(False,'PX4 does not report landed')
            if self.real and (self.state is None or time.monotonic()-self.state_at>=NAV['fcu_timeout_s'] or not self.state.armed or self.was_offboard):
                return TriggerResponse(False,'arm on the ground outside OFFBOARD first')
            r=self.prepare(None)
            if r.success:
                self.takeoff_mode=True;self.takeoff_state='GROUND';self.ground_z=float(self.hold_p[2])
                r.message='prepared for takeoff: hold streamed %.1f m below the vehicle; select OFFBOARD, then call takeoff'%GROUND_DROP
            return r
    def takeoff(self,_):
        with self.lock:
            if getattr(self, 'motion_blocked', False) or not self.takeoff_mode or not self.ready or self.climb is not None or self.climb_end is not None or self.takeoff_state == 'WAIT_GROUND':
                return TriggerResponse(False,'not prepared for takeoff, not READY in OFFBOARD, or already climbed')
            if not self.on_ground():return TriggerResponse(False,'PX4 does not report landed')
            if self.vertical_test:
                if not fresh(self.ext, self.ext_at, LAND['feedback_age_s']) or not self.estimator_ok():
                    return TriggerResponse(False, 'fresh landed and estimator status required for takeoff')
                self.takeoff_transition = TakeoffTransition(self.est)
            self.climb=(time.monotonic(),self.hold_p.copy());self.takeoff_state='CLIMBING'
            return TriggerResponse(True,'climbing %.2f m at %.2f m/s'%(self.takeoff_h,self.takeoff_v))
    def _scan_return_hold(self):
        # A completed transfer alone is still at the high observation level.
        # Require a new planner arrival + prepare after follow, also on retries.
        return (self.scan_return_ready and self.follow_used_run == self.run_seq
                and self._scan_airborne_hold() and self.land_state == ''
                and self.cmd is None and self.goal_stamp is None and self.expected_gen is None
                and fresh(self.odom, self.px_at, self.odom_age))

    def land_start(self,_):
        with self.lock:
            if self.roof_follow:
                return TriggerResponse(False, 'finish roof follow before descent')
            if getattr(self, 'motion_blocked', False) or not self.ready or not self.prepared or self.fault:return TriggerResponse(False,'not READY in OFFBOARD')
            if self.land is not None or self.land_state in LAND_ACTIVE or self.land_state == 'PAUSED':return TriggerResponse(False,'landing already started; explicit prepare required')
            if self.scan_run and not (self._scan_return_hold() and self.hold_anchored
                                      and self.hold_anchor_at is not None and time.monotonic() - self.hold_anchor_at >= ROOF['alignment_duration_s']
                                      and np.linalg.norm(xyz(self.odom.twist.twist.linear)) <= ROOF['alignment_speed_mps']):
                return TriggerResponse(False, 'scan descent requires a settled anchored hold after the return leg')
            if self.ground_z is None:return TriggerResponse(False,'no ground reference: prepare a takeoff on the ground first')
            if self.ext is None or time.monotonic()-self.ext_at>=LAND['feedback_age_s']:return TriggerResponse(False,'fresh PX4 landed status required')
            if self.on_ground():return TriggerResponse(False,'PX4 already reports landed')
            z1=float(self.ground_z)-LAND_PRESS
            if self.hold_p[2]-z1<.05:return TriggerResponse(False,'already at the ground reference')
            self.land=(time.monotonic(),self.hold_p.copy(),z1);self.land_state='DESCENDING'
            self.fast_press = FastPressCandidate() if self.vertical_test else None
            self.land_candidate_at = self.land_press_source = None
            self.land_target_z=float(self.hold_p[2]);self.land_limit_z=z1;self.land_limit_at=None;self.land_limit_reached=False
            return TriggerResponse(True,'descending at %.2f m/s until PX4 landed; target limited to %.2f m below ground'%(self.land_v,LAND_PRESS))

    def anchor_hold(self, req):
        """Anchor a stationary hold to a bounded drone_odom position and optional heading."""
        with self.lock:
            wall = time.monotonic()
            if req.run_seq != self.run_seq:
                return AnchorHoldResponse(False, refusal('0408', 'stale run_seq'), 0.)
            if self.scan_run and not (self._scan_return_hold() and req.anchor_yaw):
                return AnchorHoldResponse(False, refusal('0861', 'scan anchor requires a post-transfer planner hold and heading'), 0.)
            if (not self.prepared or not self.ready or self.fault or self.vertical_aborted
                    or self.running or self.takeoff_mode or self.climb is not None
                    or self.land is not None or self.land_state in LAND_ACTIVE or self.land_state == 'PAUSED'
                    or self.hold_p is None):
                return AnchorHoldResponse(False, refusal('0861', 'gateway must be READY in stationary hold'), 0.)
            if self.real and (not self.was_offboard or self.state is None or not self.state.connected
                              or not self.state.armed or self.state.mode != 'OFFBOARD'
                              or wall - self.state_at >= NAV['fcu_timeout_s'] or not self.estimator_ok()):
                return AnchorHoldResponse(False, refusal('0331', 'fresh armed OFFBOARD state and estimator required'), 0.)
            if (not self.owners_ok or wall - self.owners_at > NAV['owner_timeout_s'] or wall - self.clock_at > NAV['clock_timeout_s']
                    or (self.vertical_test and self.ground_z is not None and wall - self.vertical_guard_at > NAV['permit_timeout_s'])):
                return AnchorHoldResponse(False, refusal('0331', 'fresh ownership, clock and supervisor required'), 0.)
            if (self.alignment.r is None or not fresh(self.odom, self.px_at, self.odom_age)
                    or not fresh(self.px, self.px_at, self.odom_age)
                    or not self.input_ok or wall - self.input_at > self.odom_age):
                return AnchorHoldResponse(False, refusal('0141', 'fresh alignment and paired odometry required'), 0.)
            if (not all(math.isfinite(v) for v in (req.x_odom, req.y_odom, req.yaw_odom, req.max_offset_m))
                    or not 0. < req.max_offset_m <= MAX_ANCHOR_HOLD_OFFSET_M):
                return AnchorHoldResponse(False, refusal('0324', 'invalid anchor coordinates or max_offset_m'), 0.)

            target_odom = np.array([req.x_odom, req.y_odom, self.odom.pose.pose.position.z])
            try:
                check_goal_bounds([target_odom], self.c, ['anchor_hold'])
            except ValueError as exc:
                return AnchorHoldResponse(False, refusal('0507', str(exc)), 0.)

            r, t = self.alignment.r, self.alignment.t
            target_xy = (r @ target_odom + t)[:2]
            px_xy = xyz(self.px.pose.pose.position)[:2]
            offset = float(np.linalg.norm(target_xy - px_xy))
            if offset > req.max_offset_m + 1e-9:
                return AnchorHoldResponse(False, refusal('0325', 'anchor XY offset %.1f mm exceeds %.1f mm' % (
                    offset * 1000., req.max_offset_m * 1000.)), offset)
            if np.linalg.norm(target_xy - self.hold_p[:2]) > req.max_offset_m + 1e-9:
                return AnchorHoldResponse(False, refusal('0325', 'anchor XY jump from current hold exceeds limit'), offset)

            if req.anchor_yaw:
                new_yaw = heading(r, req.yaw_odom)
                px_yaw = yaw(quat(self.px.pose.pose.orientation))
                if any(abs(wrap(new_yaw - a)) > MAX_ANCHOR_HOLD_YAW_RAD + 1e-9 for a in (px_yaw, self.hold_yaw)):
                    return AnchorHoldResponse(False, refusal('0326', 'anchor yaw offset exceeds limit'), offset)
                self.hold_yaw = new_yaw

            self.hold_p[:2] = target_xy
            self.hold_v = np.zeros(3)
            self.hold_anchored = True
            self.hold_anchor_offset_m = offset
            self.hold_anchor_at = wall
            return AnchorHoldResponse(True, 'anchored hold XY (offset=%.1f mm)' % (offset * 1000.), offset)

    def pause_landing(self, req):
        """Interrupt only this healthy descent. Hold here until a newly checked route arrives."""
        with self.lock:
            now = time.monotonic()
            age = rospy.Time.now().to_sec() - req.status_stamp
            if (not -LIMITS['localization']['future_s'] <= age <= ROOF['pause_age_s'] or req.run_seq != self.run_seq
                    or req.land_session != self.land_session):
                return PauseLandingResponse(False, 'stale landing session')
            if (not self.vertical_test or self.vertical_aborted or now - self.vertical_guard_at > NAV['permit_timeout_s']
                    or not self.prepared or not self.ready or self.fault or self.running
                    or self.land_state != 'DESCENDING' or self.land is None
                    or self.land_velocity_only or self.land_limit_reached or self.land_disarm_pending
                    or self.land_disarm_count or self.land_press_source is not None):
                return PauseLandingResponse(False, 'not in a supervised position-controlled descent')
            if (not self.was_offboard or self.state is None or not self.state.connected
                    or not self.state.armed or self.state.mode != 'OFFBOARD' or now - self.state_at >= NAV['fcu_timeout_s']
                    or not fresh(self.ext, self.ext_at, LAND['feedback_age_s'])
                    or self.ext.landed_state != ExtendedState.LANDED_STATE_IN_AIR
                    or not self.input_ok or now - self.input_at > self.odom_age
                    or not self.owners_ok or now - self.owners_at > NAV['owner_timeout_s']
                    or not fresh(self.px, self.px_at, self.odom_age) or not self.estimator_ok()
                    or self.ground_z is None or not (self.px.pose.pose.position.z - self.ground_z > LAND_PAUSE_MIN_HEIGHT)):
                return PauseLandingResponse(False, 'airborne feedback or clearance insufficient')
            self.capture_hold()
            self.land = self.fast_press = self.land_candidate_at = None
            self.land_state = 'PAUSED'
            self.land_target_z = float(self.hold_p[2])
            self.goal_stamp = self.expected_gen = self.cmd = self.terminal = None
            return PauseLandingResponse(True, 'descent paused at measured position')

    def land_candidate(self,max_vz):
        if self.px is None or self.ground_z is None:return False
        h, vz, vxy = landing_motion(self.px, self.ground_z)
        return -LAND_PRESS < h <= LAND['low_height_m'] and abs(vz) <= max_vz and vxy <= LAND['low_xy_speed_mps']

    def press_source(self, wall):
        if self.land_candidate(self.land_candidate_max_vz):
            if self.land_candidate_at is None:
                self.land_candidate_at = wall
        else:
            self.land_candidate_at = None
        slow_at = None if self.land_candidate_at is None else self.land_candidate_at + LAND_CANDIDATE_HOLD
        fast_at = self.fast_press.ready_at(wall) if self.fast_press is not None else None
        if fast_at is not None and (slow_at is None or fast_at < slow_at):
            return 'near_ground_slowdown'
        if slow_at is not None and wall >= slow_at:
            return 'low_slow_hold'
        return None
    def request_land_disarm(self,wall):
        if not self.real or self.disarm_service is None or self.land_disarm_pending:return
        if self.land_disarm_at is not None and wall-self.land_disarm_at<LAND_DISARM_INTERVAL:return
        self.land_disarm_at=wall;self.land_disarm_pending=True;self.land_disarm_count+=1
        # Never block the 50 Hz setpoint stream on a MAVROS service or start overlapping calls.
        threading.Thread(target=self.land_disarm_once,args=(self.land_session,),daemon=True).start()
    def land_disarm_once(self,session):
        result='cancelled: landing state changed'
        try:
            with self.lock:
                allowed=(session==self.land_session and self.prepared and not self.fault and
                         self.land_state=='TOUCHED' and time.monotonic()-self.land_touch_at < LAND_DISARM_TIMEOUT
                         and self.on_ground() and self.was_offboard and
                         self.state is not None and self.state.connected and self.state.armed and
                         time.monotonic()-self.state_at<NAV['fcu_timeout_s'])
            if allowed:
                reply=self.disarm_service(value=False) # ordinary disarm; no force flag/command
                result='accepted' if reply.success else 'rejected (result=%s)'%getattr(reply,'result','unknown')
        except Exception as e:result='service error: '+str(e)
        finally:
            with self.lock:
                if session==self.land_session:self.land_disarm_pending=False;self.land_disarm_result=result
    def stop_landing(self, code, reason, detail, metrics=(), source='G24'):
        self.fail(reason, code, metrics, source, detail=detail)
        self.capture_hold();self.land_velocity_only=False
        self.land_target_z=float(self.hold_p[2])
        return self.hold_p.copy(),self.hold_v.copy(),self.hold_yaw
    def land_command(self,wall):
        self.land_velocity_only=False
        # Low/slow heuristic only starts a bounded velocity press. TOUCHED/disarm require PX4 ground.
        if self.on_ground():
            if self.land_state!='TOUCHED':self.land_touch_at=wall
            self.land=None;self.land_state='TOUCHED';self.hold_v=np.zeros(3)
            self.land_target_z=float(self.hold_p[2])
            if self.state is not None and self.state.armed:
                if wall-self.land_touch_at>=LAND_DISARM_TIMEOUT:
                    warn('0820', '已着地，等待人工确认上锁', source='G24', phase='LANDING',
                         metric='disarm_wait', actual=wall-self.land_touch_at,
                         limit=LAND_DISARM_TIMEOUT, unit='s')
                    return self.hold_p.copy(),self.hold_v.copy(),self.hold_yaw
                self.request_land_disarm(wall)
            return self.hold_p.copy(),self.hold_v.copy(),self.hold_yaw
        if self.land_state=='TOUCHED':
            return self.stop_landing('0802', 'PX4 touchdown confirmation lost; pilot takeover required',
                                     '已确认触地后丢失地面确认，当前 landed_state=%s' %
                                     getattr(self.ext, 'landed_state', '未收到'), source='G23')
        # A velocity setpoint has no fixed Z endpoint. Keep the previous 10 cm target clamp as a
        # diagnostic and enforce a measured-position floor while the Z position loop is bypassed.
        if float(self.px.pose.pose.position.z)<=self.land_limit_z:
            return self.stop_landing(
                '0803', 'landing not detected at measured %.2f m below ground; pilot takeover required' % LAND_PRESS,
                '实测高度已到下降下界，仍未确认触地',
                [measurement('px4_z', 'PX4 局部高度', self.px.pose.pose.position.z,
                             self.land_limit_z, 'm', minimum=True, strict=True)], 'G23')
        if self.land_state == 'DESCENDING':
            source = self.press_source(wall)
            if (self.land_limit_at is not None and wall-self.land_limit_at >= LAND_CONFIRM_GRACE
                    and (self.vertical_test or source is None)):
                return self.stop_landing(
                    '0804', 'landing not detected at target limit before near-ground confirmation; pilot takeover required',
                    '下降目标已到下界，等待触地确认超时',
                    [measurement('touchdown_wait', '下界等待时长', wall-self.land_limit_at,
                                 LAND_CONFIRM_GRACE, 's', strict=True)])
            if source is not None:
                self.land_press_source = source
                self.land_state = 'PRESSING'
                self.land_press_at = wall
        if self.land_state=='PRESSING':
            if not self.land_candidate(LAND_PRESS_MAX_MEASURED_VZ):
                metrics = []
                if self.px is not None and self.ground_z is not None:
                    h, vz, vxy = landing_motion(self.px, self.ground_z)
                    metrics = [measurement('ground_height', '相对地面高度', h, LAND['low_height_m'], 'm'),
                               measurement('press_vz', '垂直速度绝对值', abs(vz), LAND_PRESS_MAX_MEASURED_VZ, 'm/s'),
                               measurement('press_vxy', '水平速度', vxy, LAND['low_xy_speed_mps'], 'm/s')]
                # Keep all readings. Only a failing axis selects the primary fault.
                code = next((key for key, reading in zip(('0806', '0807', '0808'), metrics)
                             if reading['excess']), '0809')
                return self.stop_landing(code, 'near-ground velocity press lost low/slow condition; pilot takeover required',
                                         '下压期间不再满足低高度、低速条件' if metrics else '下压期间缺少位置或地面参考',
                                         metrics, 'G23')
            if wall-self.land_press_at>=LAND_PRESS_TIMEOUT:
                return self.stop_landing(
                    '0805', 'landing not detected after %.1f s velocity press; pilot takeover required'%LAND_PRESS_TIMEOUT,
                    '近地速度下压超时，飞控仍未确认触地',
                    [measurement('press_elapsed', '下压时长', wall-self.land_press_at,
                                 LAND_PRESS_TIMEOUT, 's', strict=True)])
        t0,p0,z1=self.land;s,ds=descend_profile(wall-t0,self.land_v,self.takeoff_a)
        p=p0.copy();p[2]=max(z1,p0[2]-s);v=np.array([0.,0.,-ds])
        if p[2]<=z1+1e-9:
            self.land_limit_reached=True
            if self.land_limit_at is None:self.land_limit_at=wall
            # Do not zero descent or let Z position error cancel it at the artificial endpoint.
            self.land_velocity_only=True
        if self.land_state=='PRESSING':self.land_velocity_only=True;v[2]=-self.land_press_v
        self.hold_p,self.hold_v=p.copy(),v.copy();self.land_target_z=float(p[2])
        return p,v,self.hold_yaw
    def estimator_ok(self):
        e=self.est
        if not (fresh(e,self.est_at,NAV['estimator_s']) and e.attitude_status_flag and e.velocity_horiz_status_flag
                and e.velocity_vert_status_flag and (e.pos_horiz_rel_status_flag or e.pos_horiz_abs_status_flag)
                and (e.pos_vert_abs_status_flag or e.pos_vert_agl_status_flag)):
            return False
        if self.takeoff_transition is not None and self.climb is not None:
            return not self.takeoff_transition.problem(e, self.est_at, self.ext, self.ext_at)
        return (not e.const_pos_mode_status_flag or (self.takeoff_mode and self.on_ground())
                or (self.land_state in LAND_ACTIVE and self.near_ground()))
    def near_ground(self):
        # const_pos arrives a moment before PX4's landed state at touchdown; inside the last 10 cm of a
        # descent it is expected, not an estimator fault.
        return self.px is not None and self.ground_z is not None and xyz(self.px.pose.pose.position)[2]-self.ground_z<.10

    def _fail_estimate(self):
        metrics = []
        e = self.est
        source, code = 'G11', '0116'
        if not fresh(self.px, self.px_at, self.odom_age):
            # self.px advances only on a synchronized pair, not every MAVROS message.
            source, code = 'G05', '0112'
            why = 'LIO/PX4 配对里程计缺失或时间无效'
            metrics = age_metrics(self.px, self.px_at, 'px4', '配对 PX4 里程计', self.odom_age)
        elif not fresh(e, self.est_at, NAV['estimator_s']):
            source = 'D12'
            why = 'PX4 估计器状态缺失或时间无效'
            metrics = age_metrics(e, self.est_at, 'estimator', '估计器', 2.)
        else:
            missing = [label for label, valid in (
                ('姿态', e.attitude_status_flag), ('水平速度', e.velocity_horiz_status_flag),
                ('垂直速度', e.velocity_vert_status_flag),
                ('水平位置', e.pos_horiz_rel_status_flag or e.pos_horiz_abs_status_flag),
                ('高度', e.pos_vert_abs_status_flag or e.pos_vert_agl_status_flag)) if not valid]
            if missing:
                why = 'PX4 估计无效，' + '、'.join(missing) + '标志未通过'
            elif self.takeoff_transition is not None and self.climb is not None:
                code = '0117'
                transition = self.takeoff_transition
                transition_source, why = transition.diagnosis(e, self.est_at, self.ext, self.ext_at)
                source = transition_source or source
                if source == 'D10':
                    metrics = age_metrics(self.ext, self.ext_at, 'landed', '着地反馈', 1.)
                elif source == 'D12':
                    metrics = age_metrics(e, self.est_at, 'estimator', '估计器', 2.)
                elif transition.first_air_at is not None:
                    metrics = [measurement('air_const_pos', '离地后等待退出 const_pos',
                                           time.monotonic()-transition.first_air_at, transition.MAX_AIR_REST_S, 's')]
            else:
                code = '0117'
                why = 'PX4 仍处于 const_pos，当前阶段不满足静止估计豁免条件'
        if source in ('D10', 'D12'):
            warn('0207' if source == 'D10' else '0208', why, source=source, phase='CONTROL', detail=dict(metrics=metrics))
            return
        self.fail('PX4 local estimate unavailable', code, metrics, source, detail=why)

    def check_envelope(self):
        # Physical envelope and braking endpoint use the active frame, without goal inset.
        if self.odom is None or not (self.running or self.roof_follow or self.goal_stamp is not None):
            return
        pos = xyz(self.odom.pose.pose.position)
        vel = rotation(quat(self.odom.pose.pose.orientation)) @ xyz(self.odom.twist.twist.linear)
        stop = pos + vel * np.linalg.norm(vel) / (2 * self.c['max_acc'])
        lo, hi = np.asarray(self.c['bounds_min']), np.asarray(self.c['bounds_max'])
        for label, point in (('actual', pos), ('stop', stop)):
            gaps = np.r_[point-lo, hi-point]
            index = int(np.argmin(gaps))
            gap = float(gaps[index])
            metric = label + '_' + ('x_min','y_min','z_min','x_max','y_max','z_max')[index]
            if gap < 0:
                self.fail('活动区域内无法保持或制动', '0501' if label == 'actual' else '0502',
                          [measurement(metric, '到边界净距', gap, 0., 'm', minimum=True)], 'F17')
                return
            if label == 'actual' and gap < NAV['boundary_warn_m']:
                warn('0506', '接近活动区域边界', source='F17', phase='ROUTE', metric=metric, actual=gap,
                     limit=NAV['boundary_warn_m'], unit='m', minimum=True)

    def _command_age(self):
        if self.cmd is None:
            return [measurement('missing_command', '指令状态', '指令缺失')]
        timeout = NAV['command_timeout_s']
        return [measurement('command_gap', '指令接收间隔', time.monotonic() - self.cmd_at, timeout, 's'),
                stamp_metric(self.cmd, 'command', '指令', rospy.Time.now().to_sec(), timeout)]

    def tick(self):
        with self.lock:
            wall=time.monotonic();now=rospy.Time.now().to_sec()
            if self.postflight_mode in ('wait_ground', 'requested') and wall >= self.postflight_until:
                self.postflight_mode = 'unconfirmed'
            if self.last_clock is None or now>self.last_clock:self.clock_at=wall
            if self.last_clock is not None and now < self.last_clock:
                self.fail('ROS clock rollback', '0312', [
                    measurement('clock_rollback', 'ROS 时钟回退量', self.last_clock - now, 0., 's')], 'G08')
                self.prepared = False
            self.last_clock=now
            pxok=fresh(self.px,self.px_at,self.odom_age) and (not self.real or self.estimator_ok())
            blocked = not getattr(self, 'cloud_ok', True) and (self.running or self.roof_follow)
            if (self.vertical_test and self.prepared and self.ground_z is not None and
                    self.land_state != 'DONE' and not self.vertical_aborted and wall - self.vertical_guard_at > NAV['permit_timeout_s']):
                warn('0317', '任务监护心跳延迟', source='G10', phase='SUPERVISION', metric='permit_age',
                           actual=wall-self.vertical_guard_at, limit=NAV['permit_timeout_s'], unit='s')
                if self.was_offboard or not self.supervisor.get_num_connections():
                    # Loss of the control owner is independent of winch telemetry.
                    self.abort_vertical(wall - self.vertical_guard_at)
            if self.prepared:
                if self.was_offboard and self.real:
                    gap = wall-self.state_at
                    warn_gap('0204', '飞控心跳延迟', 'fcu_gap', gap, NAV['fcu_warn_s'], self.state_at, 'CONTROL', source='D10')
                    if gap >= NAV['fcu_timeout_s']:
                        self.fail('飞控心跳过期', '0202',
                                  [measurement('fcu_gap', '飞控心跳间隔', gap, NAV['fcu_timeout_s'], 's', strict=True)], 'D10')
                if getattr(self, 'output_at', None) is not None and self.was_offboard:
                    gap = wall-self.output_at
                    warn_gap('0315', '最终控制指令更新延迟', 'output_gap', gap,
                             NAV['command_warn_s'], self.output_at, 'CONTROL', source='G14')
                    if gap > NAV['command_timeout_s']:
                        self.fail('最终控制流断流', '0302',
                                  [measurement('output_gap', '输出间隔', gap, NAV['command_timeout_s'], 's')], 'G14')
                if self.running:
                    warn_gap('0314', '运动参考指令更新延迟', 'reference_gap', wall-self.cmd_at,
                             NAV['command_warn_s'], self.cmd_at, 'CONTROL', source='G14')
                if pxok:
                    self.check_envelope()
                if not self.owners_ok:
                    self.fail('another setpoint publisher or ownership check lost', '0404', source='G06',
                              detail='存在其他设定值发布者，' + '、'.join(self.competitors)
                              if self.competitors else '未确认本节点独占设定值发布权')
                    self.prepared = False
                elif wall - self.owners_at > NAV['owner_timeout_s']:
                    warn('0407', '等待独占发布权复核', source='G07', phase='OWNERSHIP', metric='owner_age',
                           actual=wall-self.owners_at, limit=NAV['owner_timeout_s'], unit='s')
                if not self.input_ok or wall - self.input_at > self.odom_age:
                    self.fail('navigation inputs/clock stale', self.input_error or ('0113' if self.input_ok else '0114'),
                              [measurement('input_gap', '导航输入状态接收间隔', wall - self.input_at,
                                           self.odom_age, 's')] if self.input_at and self.input_ok else [],
                              'P05', event=self.input_event if not self.input_ok else None,
                              detail='导航输入状态断流' if self.input_ok else
                              '导航输入未就绪，' + (self.input_reason or '未收到有效状态'))
                if wall - self.clock_at > NAV['clock_timeout_s']:
                    self.fail('navigation inputs/clock stale', '0313', [
                        measurement('clock_stall', 'ROS 时钟停滞', wall - self.clock_at, NAV['clock_timeout_s'], 's')], 'G09')
                if self.running and not fresh(self.cmd, self.cmd_at, NAV['command_timeout_s']):
                    self.fail('trajectory command stale', '0301', self._command_age(), 'G14')
                if (self.roof_follow and not self.running and not getattr(self, 'braking_since', None)
                        and wall-self.follow_started_at > NAV['command_timeout_s']):
                    self.fail('roof follow command missing', '0303', [
                        measurement('first_command_wait', '随动首帧等待', wall - self.follow_started_at,
                                    NAV['command_timeout_s'], 's')], 'G14')
                if not pxok:
                    self._fail_estimate()
                    if not self.fault and fresh(self.px,self.px_at,self.odom_age):
                        # Stale auxiliary status cannot authorize motion. Keep a measured brake stream.
                        blocked = True
                        pxok = True
                if self.land_state in LAND_ACTIVE and (self.ext is None or wall-self.ext_at>=LAND['feedback_age_s']):
                    warn('0207', '下降期间等待着地反馈', source='D10', phase='LANDING', metric='landed_gap',
                         actual=wall-self.ext_at if self.ext is not None else None,
                         limit=LAND['feedback_age_s'], unit='s')
                    blocked = True
                # Takeoff ends when PX4 leaves the ground; still landed 3 s after the climb means it never lifted.
                if self.takeoff_mode and self.climb_end is not None and not self.fault:
                    if self.ext is not None and wall-self.ext_at<1. and not self.on_ground():self.takeoff_mode=False;self.takeoff_state='DONE'
                    elif wall - self.climb_end > TK['liftoff_timeout_s']:
                        warn('0823', '起飞未确认，等待飞控状态', source='G17', phase='TAKEOFF', metric='liftoff_elapsed',
                           actual=wall-self.climb_end, limit=TK['liftoff_timeout_s'], unit='s')
                        if self.on_ground():
                            # Never keep an expired climb target active at ground level.
                            self.climb_end = None
                            self.capture_hold()
                            self.takeoff_state = 'WAIT_GROUND'
            if blocked and self.prepared and pxok and not getattr(self, 'motion_blocked', False):
                self.capture_brake()
                self.land_velocity_only = False
            if getattr(self, 'motion_blocked', False) and not blocked:
                # Drop any old moving target. Only a fresh frame can resume this generation.
                if self.running:
                    self.running = False
                    self.cmd = self.terminal = None
                    self.follow_started_at = wall
            self.motion_blocked = blocked
            # Pre-stream at the current measured pose while the pilot is in control.
            if self.prepared and pxok and not self.was_offboard and not self.hold_anchored:self.capture_hold()
            ready=self.ready=self.prepared and not self.fault and pxok and (not self.real or (self.was_offboard and wall-self.state_at<NAV['fcu_timeout_s'] and wall-self.prepared_at>=1.))
            if self.hold_anchored and not ready:self.capture_hold()
            if self.climb is not None and not ready:self.climb=None;self.takeoff_state='STOPPED' # never resume a climb clock that kept running
            if self.land is not None and not ready:self.land=None;self.land_state='STOPPED' # never resume a descent clock that kept running
            status(self.stat,'READY' if ready else ('FAULT' if self.fault else 'PREPARED' if self.prepared else 'ALIGNING'),motion_blocked=blocked,reason=self.fault,error_code=self.error_code,error_event=self.error_event,real_output=self.real,takeoff=self.takeoff_state,land=self.land_state,postflight_mode=self.postflight_mode,
                   land_target_z=self.land_target_z,land_ground_z=self.ground_z,land_limit_z=self.land_limit_z,land_limit_reached=self.land_limit_reached,land_press_source=self.land_press_source,
                   land_z_velocity_only=self.land_velocity_only,land_command_vz=float(self.hold_v[2]),land_disarm_requests=self.land_disarm_count,land_disarm_result=self.land_disarm_result,
                   thresholds_sha256=DIGEST,run_seq=self.run_seq,land_session=self.land_session,vertical_test_guard=self.vertical_test,vertical_aborted=self.vertical_aborted,
                   scan_run=self.scan_run,scan_arrived=self.scan_arrived,
                   hold_anchored=self.hold_anchored,hold_anchor_offset_m=self.hold_anchor_offset_m,
                   roof_follow=self.roof_follow,roof_follow_streaming=self.roof_follow and self.running,
                   follow_profile=self.follow_profile,
                   first_cancel=self.first_cancel,first_follow_cancel=self.first_follow_cancel,cancel_count=self.cancel_count,
                   allow_planner_motion=self.allow_planner_motion,rejected_planner_goals=self.rejected_planner_goals,
                   allow_short_goals=bool(self.c.get('allow_short_goals',False)),planner_inflation_error=self.planner_inflation_error,
                   **self.vertical_status)
            if not self.prepared or not pxok or self.hold_p is None:return
            if self.real and (self.state is None or wall-self.state_at>=NAV['fcu_timeout_s'] or not self.state.connected):return
            acc=None
            if ready and blocked:
                self.hold_p,self.hold_v=brake(self.hold_p,self.hold_v,self.c['max_acc'])
                p,v,a=self.hold_p,self.hold_v,self.hold_yaw
                # Freeze the time parameter while a climb/descent is blocked.
                paused = max(0., wall-(getattr(self, 'output_at', None) or wall))
                if self.climb is not None:
                    self.climb = (self.climb[0]+paused, self.climb[1])
                if self.land is not None:
                    self.land = (self.land[0]+paused, *self.land[1:])
            elif ready and self.land_state in LAND_ACTIVE:
                p,v,a=self.land_command(wall)
            elif ready and self.running and self.cmd is not None:
                r,t=self.alignment.r,self.alignment.t;p=r@xyz(self.cmd.position)+t;v=r@xyz(self.cmd.velocity);acc=r@xyz(self.cmd.acceleration);a=heading(r,self.cmd.yaw)
                if self.roof_follow and self.follow_profile == 'legacy-pv':
                    acc = None
                self.terminal=(p,a,wall) if self.cmd.terminal else None
            elif ready and self.climb is not None:
                # The hold follows the climb, so any interruption brakes from the last climb setpoint.
                t0,p0=self.climb;s,ds,dds,T=climb_profile(wall-t0,self.takeoff_h,self.takeoff_v,self.takeoff_a)
                p=p0+[0.,0.,s];v=np.array([0.,0.,ds]);acc=np.array([0.,0.,dds]);a=self.hold_yaw
                self.hold_p,self.hold_v=p.copy(),v.copy()
                if wall-t0>=T:self.climb=None;self.climb_end=wall;self.takeoff_state='HOLD';self.hold_v=np.zeros(3)
            else:
                self.hold_p,self.hold_v=brake(self.hold_p,self.hold_v,self.c['max_acc']);p,v,a=self.hold_p,self.hold_v,self.hold_yaw
                if self.takeoff_mode and self.on_ground() and (self.climb_end is None or self.fault):p=p-[0.,0.,GROUND_DROP]
            if not np.isfinite(np.r_[p, v, a, acc if acc is not None else []]).all():
                self.fail('最终控制指令无法安全转换', '0311', source='G13')
                return
            m=PositionTarget();m.header.stamp=rospy.Time.now();m.header.frame_id='px4_map';m.coordinate_frame=PositionTarget.FRAME_LOCAL_NED
            # Trajectory setpoints carry EGO's acceleration as PX4 feedforward (less overshoot when braking);
            # the hold/brake stream stays position + velocity only.
            m.type_mask=PositionTarget.IGNORE_YAW_RATE if acc is not None else PositionTarget.IGNORE_AFX|PositionTarget.IGNORE_AFY|PositionTarget.IGNORE_AFZ|PositionTarget.IGNORE_YAW_RATE
            if ready and self.land_velocity_only and self.land_state in ('DESCENDING','PRESSING'):m.type_mask|=PositionTarget.IGNORE_PZ
            put(m.position,p);put(m.velocity,v);m.yaw=a
            if acc is not None:put(m.acceleration_or_force,acc)
            self.preview.publish(m)
            if self.output:
                try:
                    self.output.publish(m)
                except rospy.ROSException as exc:
                    self.fail('最终控制输出不可用', '0304', source='G14', detail=str(exc))
                    return
            self.output_at = time.monotonic()
