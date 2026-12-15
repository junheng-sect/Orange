"""L3 DroneSkill: composable flight primitives, base attach helpers and bounded RPCs."""
import json
import math
import os
import sys
import threading
import time
from pathlib import Path

import actionlib
import numpy as np
import rospy
import tf2_ros
from geometry_msgs.msg import PoseStamped
from mavros_msgs.msg import ExtendedState
from mavros_msgs.srv import ParamGet, SetMode
from std_msgs.msg import String
from std_srvs.srv import Trigger
from traj_utils.srv import CheckTrajectory

_NT_DIR = str(Path(__file__).resolve().parents[1])
if _NT_DIR not in sys.path:
    sys.path.insert(0, _NT_DIR)

from drone_navigation.core import BoundaryError, check_goal_bounds, heading, wrap  # noqa: E402
from drone_navigation.msg import ExecuteRouteAction, ExecuteRouteGoal  # noqa: E402
from drone_navigation.ros_common import TakeoffTransition, fresh as ros_fresh  # noqa: E402
from drone_navigation.srv import AnchorHold, ConfigureRun, ConfigureRunRequest  # noqa: E402
from nav_forward import ACTION_STATE, hint, path_of, rot  # noqa: E402
from nav_land import Fc, precheck  # noqa: E402
import nav_outdoor_full as _nav_full  # noqa: E402
from nav_square import STOP_REASON  # noqa: E402

from orange_gates.policy import ERROR_POLICY_VERSION, policy_matches
from orange_gates.events import refusal_code, format_warning, capture_node_warnings, record_state
from .runtime import FlightJournal, MissionAbort, is_msg_fresh, say  # noqa: E402

from drone_flight_skills.takeoff import takeoff
from drone_flight_skills.landing import land
from orange_gates import LIMITS, DIGEST

ANCHOR_REFUSALS = frozenset(('0188', '0363', '0365', '0367', '0373', '0422', '0520', '0864'))
NAV, LOC = LIMITS['navigation'], LIMITS['localization']
RELOC_STATUS_MAX_AGE = LIMITS['localization']['reloc_status_s']
RELOC_POSE_MAX_AGE = LIMITS['localization']['reloc_pose_s']


def verify_reloc_ready(expected_map, expected_key, timeout_s=LIMITS['readiness']['configure_wait_s']):
    """Cross-run relocalization freshness & map fingerprint verification (never trusts stale TF)."""
    if not expected_key:
        raise ValueError('缺少本趟本地地图指纹，拒绝附着')
    expected_abs = os.path.abspath(os.path.expanduser(str(expected_map)))
    expected_name = os.path.basename(os.path.normpath(expected_abs))
    got = {'status': None, 'status_at': 0.0, 'result': None, 'pose': None, 'pose_at': 0.0}
    lock = threading.Lock()

    def _on_status(msg):
        try:
            data = json.loads(msg.data)
        except ValueError:
            return
        with lock:
            got['status'] = data
            got['status_at'] = time.monotonic()

    def _on_result(msg):
        try:
            data = json.loads(msg.data)
        except ValueError:
            return
        with lock:
            got['result'] = data

    def _on_pose(msg):
        with lock:
            got['pose'] = msg
            got['pose_at'] = time.monotonic()

    s1 = rospy.Subscriber('/drone_reloc/status', String, _on_status, queue_size=4)
    s2 = rospy.Subscriber('/drone_reloc/result', String, _on_result, queue_size=2)
    s3 = rospy.Subscriber('/drone_reloc/pose', PoseStamped, _on_pose, queue_size=4)
    try:
        deadline = time.monotonic() + timeout_s
        last_err = '未收到 /drone_reloc/status 或 /drone_reloc/pose'
        while time.monotonic() < deadline and not rospy.is_shutdown():
            now = time.monotonic()
            with lock:
                st, st_at = got['status'], got['status_at']
                res = got['result']
                pose, pose_at = got['pose'], got['pose_at']
            if st is None or now - st_at > RELOC_STATUS_MAX_AGE:
                last_err = '/drone_reloc/status 缺失或已超龄（>%.1fs），请重启 reloc 模块' % RELOC_STATUS_MAX_AGE
            elif pose is None or now - pose_at > RELOC_POSE_MAX_AGE:
                last_err = '/drone_reloc/pose 缺失或已超龄（>%.1fs），请重启 reloc 模块' % RELOC_POSE_MAX_AGE
            elif st.get('valid') is not True or st.get('state') != 'LOCALIZED':
                last_err = '重定位无效（state=%s, valid=%s），请重启 reloc 模块' % (st.get('state'), st.get('valid'))
            else:
                st_map = st.get('map')
                st_path = st.get('map_path')
                st_key = st.get('map_key')
                res_map = res.get('map') if isinstance(res, dict) else None
                if st_map and st_map != expected_name:
                    last_err = '重定位地图名 %s 与本趟要求 %s 不符，请重启 reloc 模块' % (st_map, expected_name)
                elif st_path and os.path.abspath(st_path) != expected_abs:
                    last_err = '重定位地图路径 %s 与本趟要求 %s 不符，请重启 reloc 模块' % (st_path, expected_abs)
                elif res_map and os.path.abspath(os.path.expanduser(str(res_map))) != expected_abs:
                    last_err = '重定位结果地图 %s 与本趟要求 %s 不符，请重启 reloc 模块' % (res_map, expected_abs)
                elif not st_key:
                    last_err = '运行中的重定位节点未提供地图指纹，请重启 reloc 模块'
                elif st_key != expected_key:
                    last_err = '重定位地图指纹不匹配（运行中 %s != 期望 %s），请重启 reloc 模块' % (
                        st_key[:12], expected_key[:12]
                    )
                elif res is not None and res.get('confirmed') is not True:
                    last_err = '重定位结果未确认（confirmed=%s），请重启 reloc 模块' % res.get('confirmed')
                else:
                    return dict(
                        map=st_map or expected_name,
                        map_path=st_path or expected_abs,
                        map_key=st_key or '',
                        status_age_s=round(now - st_at, 3),
                        pose_age_s=round(now - pose_at, 3),
                    )
            time.sleep(0.05)
        raise RuntimeError(last_err)
    finally:
        s1.unregister()
        s2.unregister()
        s3.unregister()


def configure_gateway_run(takeoff_height, land_vel, map_id, *, vertical_test_guard=True,
                          allow_short_goals=True, reset_aborted=True, timeout_s=LIMITS['readiness']['configure_wait_s'], scan_run=False):
    """Configure on the ground and verify the run mode and parameters echoed by the gateway."""
    endpoint = '/drone_nav/configure_scan_run' if scan_run else '/drone_nav/configure_run'
    rospy.wait_for_service(endpoint, timeout=timeout_s)
    srv = rospy.ServiceProxy(endpoint, ConfigureRun)
    req = ConfigureRunRequest(
        takeoff_height=float(takeoff_height),
        vertical_test_land_vel=float(land_vel),
        vertical_test_guard=bool(vertical_test_guard),
        allow_short_goals=bool(allow_short_goals),
        reset_aborted=bool(reset_aborted),
        map_id=str(map_id or ''),
    )
    resp = srv(req)
    if not resp.success:
        raise RuntimeError('网关地面装参失败：%s' % resp.message)

    expected_seq = int(resp.run_seq)
    matched = {}
    event = threading.Event()

    def _on_gw(msg):
        try:
            data = json.loads(msg.data)
        except ValueError:
            return
        if int(data.get('run_seq', -1)) != expected_seq or data.get('scan_run', False) is not scan_run:
            return
        if not policy_matches(data):
            matched['error'] = '网关错误码版本与任务不一致，请在地面重新加载'
            event.set()
            return
        if data.get('thresholds_sha256') != DIGEST:
            matched['error'] = '门限配置与底座不一致，请在地面重新加载相关模块'
            event.set()
            return
        if bool(data.get('vertical_aborted', True)) is not False:
            return
        if vertical_test_guard:
            h = data.get('vertical_test_height')
            lv = data.get('vertical_test_land_vel')
            if h is None or lv is None:
                return
            if abs(float(h) - float(takeoff_height)) > 1e-6 or abs(float(lv) - float(land_vel)) > 1e-6:
                return
        if bool(data.get('allow_short_goals')) != bool(allow_short_goals):
            return
        matched.update(data)
        event.set()

    sub = rospy.Subscriber('/drone_nav/gateway_status', String, _on_gw, queue_size=5)
    try:
        if not event.wait(timeout=timeout_s):
            raise RuntimeError('网关装参回读确认超时（期望 run_seq=%d, h=%.2f, land_vel=%.2f）'
                               % (expected_seq, takeoff_height, land_vel))
    finally:
        sub.unregister()
    if 'error' in matched:
        raise RuntimeError(matched['error'])
    return dict(
        run_seq=expected_seq,
        takeoff_height=float(takeoff_height),
        vertical_test_land_vel=float(land_vel),
        gateway_status=matched,
    )


class DroneSkill:
    """Composable L3 client for drone_gateway + optional ego_planner (no inheritance required)."""

    def __init__(self, cfg, state, tf_buf, fc, *,
                 prepare=None, check=None, client=None,
                 prepare_takeoff=None, takeoff=None, land=None, set_mode=None,
                 anchor_hold=None,
                 journal=None, real_output=True, use_planner=True,
                 clock=time, say_fn=None):
        self.cfg = cfg
        self.s = state
        self.buf = tf_buf
        self.fc = fc
        self.s.fc = fc
        self.s.record_warning = self.warn
        self.journal = journal if journal is not None else FlightJournal(clock=clock)
        self.real = bool(real_output)
        self.use_planner = bool(use_planner)
        self._clock = clock
        self._say = say_fn or say
        self.lo = np.asarray(cfg['bounds_min'], float)
        self.hi = np.asarray(cfg['bounds_max'], float)

        self._prepare_srv = prepare
        self._check_srv = check
        self.client = client
        self._prepare_takeoff_srv = prepare_takeoff
        self._takeoff_srv = takeoff
        self._land_srv = land
        self._set_mode_srv = set_mode
        self._anchor_hold_srv = anchor_hold
        self.on_gateway_stop = None
        self.on_request_blocked = None
        self.recovering_roof = False
        self.scan_run_seq = None

        self.reference = None
        self.ground_z = None
        self.active = False
        self.stage_deadline = None
        self.leg_deadline = None
        self.map_deadline = None
        self.takeoff_min_odom_z = -math.inf
        self.current_leg = None
        self.current_goal = None
        self.current_yaw = None
        self.holding = False
        self._last_leg_timeout = _nav_full.LEG_TIMEOUT

    @classmethod
    def connect(cls, *, test_name='mission', use_planner=True, real_output=True,
                state_cls=None, wait_release=None, journal=None, clock=time, say_fn=None):
        """Attach to live ROS master topics/services for drone_gateway (+ optional ego_planner)."""
        s = (state_cls or _nav_full.FullState)()
        fc = Fc(s)
        s.fc = fc
        buf = tf2_ros.Buffer()
        listener = tf2_ros.TransformListener(buf)  # keep listener alive on instance
        if wait_release is not None:
            wait_release(s)
        end = clock.monotonic() + LIMITS['readiness']['connect_s']
        while s.fcu is None or not rospy.has_param('/drone_nav/config'):
            if rospy.is_shutdown() or clock.monotonic() >= end:
                raise MissionAbort('%g s没收到配置/飞控状态' % LIMITS['readiness']['connect_s'])
            clock.sleep(0.05)
        if s.initial_armed:
            raise MissionAbort('启动时已经解锁，%s 不触发' % test_name)
        cfg = rospy.get_param('/drone_nav/config')
        required = [
            '/drone_nav/prepare',
            '/drone_nav/prepare_takeoff',
            '/drone_nav/takeoff',
            '/drone_nav/land',
            '/mavros/set_mode',
        ]
        if use_planner:
            required.insert(1, '/drone_nav/check_trajectory')
        for srv_name in required:
            rospy.wait_for_service(srv_name, timeout=LIMITS['readiness']['service_wait_s'])
        client = None
        if use_planner:
            client = actionlib.SimpleActionClient('/drone_nav/execute_route', ExecuteRouteAction)
            if not client.wait_for_server(rospy.Duration(LIMITS['readiness']['service_wait_s'])):
                raise MissionAbort('%g s没等到 execute_route' % LIMITS['readiness']['service_wait_s'])
        check_srv = rospy.ServiceProxy('/drone_nav/check_trajectory', CheckTrajectory) if use_planner else None
        skill = cls(
            cfg, s, buf, fc,
            prepare=rospy.ServiceProxy('/drone_nav/prepare', Trigger),
            check=check_srv,
            client=client,
            prepare_takeoff=rospy.ServiceProxy('/drone_nav/prepare_takeoff', Trigger),
            takeoff=rospy.ServiceProxy('/drone_nav/takeoff', Trigger),
            land=rospy.ServiceProxy('/drone_nav/land', Trigger),
            set_mode=rospy.ServiceProxy('/mavros/set_mode', SetMode),
            anchor_hold=rospy.ServiceProxy('/drone_nav/anchor_hold', AnchorHold),
            journal=journal,
            real_output=real_output,
            use_planner=use_planner,
            clock=clock,
            say_fn=say_fn,
        )
        skill._tf_listener = listener
        return skill

    # ------------------------------------------------------------------ Base attach helpers ---

    @staticmethod
    def verify_reloc(expected_map, expected_key, timeout_s=LIMITS['readiness']['configure_wait_s']):
        return verify_reloc_ready(expected_map, expected_key, timeout_s=timeout_s)

    def configure_run(self, takeoff_height, land_vel, map_id, *, vertical_test_guard=True,
                      allow_short_goals=True, reset_aborted=True, timeout_s=LIMITS['readiness']['configure_wait_s'], scan_run=False):
        info = configure_gateway_run(
            takeoff_height, land_vel, map_id,
            vertical_test_guard=vertical_test_guard,
            allow_short_goals=allow_short_goals,
            reset_aborted=reset_aborted,
            timeout_s=timeout_s,
            scan_run=scan_run,
        )
        self.scan_run_seq = info['run_seq'] if scan_run else None
        self.cfg['takeoff_height'] = float(takeoff_height)
        self.cfg['vertical_test_land_vel'] = float(land_vel)
        self.cfg['vertical_test_guard'] = bool(vertical_test_guard)
        self.cfg['allow_short_goals'] = bool(allow_short_goals)
        if map_id:
            self.cfg['map_id'] = str(map_id)
        return info

    # ------------------------------------------------------------------ State & Monitoring ---

    def begin_monitor(self):
        self.s.begin(self.real, self.cfg['map_id'])

    def end_monitor(self):
        self.s.end()
        self.leg_deadline = self.stage_deadline = self.map_deadline = None

    def set_phase(self, name, *, test_name='mission'):
        with self.s.lock:
            self.s.phase = name
        self.journal.record_phase(name, self.snapshot())
        self._say(test_name + ' 阶段：' + name)

    def pose(self):
        return self.s.pose()

    def snapshot(self):
        p, fp, f = self.s.pose(), self.fc.pos(), self.s.fcu
        valid_pose = p is not None and np.isfinite(np.r_[p[0], p[1], p[2]]).all()
        return dict(
            error_event=getattr(self.s, 'error_event', None),
            error_code=next((self.s.get(name, 'error_code') for name in
                             ('gateway_status', 'input_status', 'executor_status')
                             if self.s.get(name, 'error_code')), None),
            mode=f.mode if f else None,
            armed=bool(f.armed) if f else None,
            landed=self.fc.landed if self.fc.ext_fresh() else None,
            fc_position=fp.tolist() if fp is not None and np.isfinite(fp).all() else None,
            odom_position=p[0].tolist() if valid_pose else None,
            speed=p[2] if valid_pose else None,
            gateway=self.s.get('gateway_status'),
            takeoff=self.s.get('gateway_status', 'takeoff'),
            land=self.s.get('gateway_status', 'land'),
            land_press_source=self.s.get('gateway_status', 'land_press_source'),
            land_target_z=self.s.get('gateway_status', 'land_target_z'),
            land_ground_z=self.s.get('gateway_status', 'land_ground_z'),
            land_limit_z=self.s.get('gateway_status', 'land_limit_z'),
            land_limit_reached=self.s.get('gateway_status', 'land_limit_reached'),
            land_z_velocity_only=self.s.get('gateway_status', 'land_z_velocity_only'),
            land_command_vz=self.s.get('gateway_status', 'land_command_vz'),
            land_disarm_requests=self.s.get('gateway_status', 'land_disarm_requests'),
            land_disarm_result=self.s.get('gateway_status', 'land_disarm_result'),
        )

    def inputs_problem(self, extra_checks=()):
        s = self.s
        if s.phase in ('PREFLIGHT', 'WAIT_ARM'):
            for topic in ('input_status', 'executor_status', 'gateway_status'):
                digest = s.get(topic, 'thresholds_sha256')
                if (s.get(topic) or digest) and s.get(topic, 'error_policy_version') != ERROR_POLICY_VERSION:
                    return topic + ' 错误码版本与本趟不一致'
                if digest and digest != DIGEST:
                    return topic + ' 门限配置与本趟不一致'
        if s.get('input_status') != 'READY' and not (
                s.in_flight() and s.get('input_status') == 'WAITING' and s.get('input_status', 'pose_ok') is True):
            return '导航输入未就绪：' + hint(str(s.get('input_status', 'reason')))
        airborne = self.reference is not None and s.phase in ('TAKEOFF', 'ROUTE', 'HOVER', 'LAND_REQUEST', 'LANDING')
        if s.get('reloc') != 'LOCALIZED' or s.get('reloc', 'valid') is not True:
            if not airborne:
                return '重定位未就绪'
            self.warn('0180', '重定位未就绪，保持本趟冻结参考', source='D07', metric='relocation_state',
                      actual=s.get('reloc'), limit='LOCALIZED', detail=dict(valid=s.get('reloc', 'valid')))
        if s.result.get('confirmed') is not True or s.result.get('map') != self.cfg['map_id']:
            if not airborne:
                return '重定位结果与地图不一致'
            self.warn('0183' if s.result.get('map') != self.cfg['map_id'] else '0180', '重定位结果与地图不一致，禁止切换参考', source='D07', metric='map_id',
                      actual=s.result.get('map'), limit=self.cfg['map_id'], detail=dict(confirmed=s.result.get('confirmed')))
        p = s.pose()
        if p is None or not np.isfinite(np.r_[p[0], p[1], p[2]]).all():
            return _nav_full.odometry_problem(s, p)
        for name, age in (('input_status', NAV['status_timeout_s']), ('reloc', RELOC_STATUS_MAX_AGE), ('gateway_status', NAV['status_timeout_s'])):
            if self._clock.monotonic() - s.st.get(name, {}).get('_at', 0) > age:
                if name == 'reloc' and airborne:
                    self.warn('0184', '重定位状态断流，使用冻结参考', source='D07', metric='reloc_gap',
                              actual=self._clock.monotonic()-s.st[name]['_at'] if name in s.st and '_at' in s.st[name] else None,
                              limit=age, unit='s')
                    continue
                return name + ' 断流'
        if s.get('gateway_status', 'real_output') is not self.real:
            return '网关 real_output 与要求不一致'
        if self.scan_run_seq is not None and (s.get('gateway_status', 'run_seq') != self.scan_run_seq
                                              or s.get('gateway_status', 'scan_run') is not True):
            return '扫码随动任务的网关编号或模式已改变'
        for fn in extra_checks:
            why = fn()
            if why:
                return why
        return ''

    def transform(self):
        msg = self.buf.lookup_transform('drone_map', 'drone_odom', rospy.Time(0), rospy.Duration(0.05))
        delta = rospy.Time.now().to_sec() - msg.header.stamp.to_sec()
        if msg.header.stamp.to_sec() <= 0 or not -LOC['future_s'] <= delta <= RELOC_POSE_MAX_AGE:
            raise MissionAbort('drone_map <- drone_odom 变换过期')
        tr = msg.transform
        r = rot(tr.rotation)
        t = np.array([tr.translation.x, tr.translation.y, tr.translation.z])
        if not np.isfinite(r).all() or not np.isfinite(t).all():
            raise MissionAbort('地图变换数值无效')
        return r, t

    def land_timeout_reason(self):
        timeout = _nav_full.LAND_TIMEOUT
        if self.fc.on_ground():
            return '慢速降落%g s超时：已确认着地但尚未上锁，请飞手确认' % timeout
        return '慢速降落%g s超时：未检测到新鲜着地确认，请飞手接管' % timeout

    def trace_leg(self):
        record = self.journal.record
        if self.current_leg is None or not record or len(record['legs']) <= self.current_leg:
            return
        if self.current_goal is None or self.current_yaw is None:
            return
        leg = record['legs'][self.current_leg]
        p = self.s.pose()
        if not p:
            return
        near = np.linalg.norm(p[0] - self.current_goal) <= NAV['waypoint_xy_m'] and p[2] <= NAV['waypoint_speed_mps']
        yaw_gap = abs(wrap(p[1] - self.current_yaw))
        label = (
            'HOLD' if self.holding
            else 'TURN' if near and yaw_gap > math.radians(5) and self.s.get('executor_status') == 'HOLD'
            else 'SETTLING' if near and yaw_gap <= math.radians(5)
            else 'MOTION'
        )
        events = leg.setdefault('phases', [])
        if not events or events[-1]['phase'] != label:
            events.append(dict(
                phase=label,
                wall=self._clock.time(),
                ros=rospy.Time.now().to_sec(),
                state=self.snapshot(),
            ))
            self.journal.save()

    def guard(self, stopped=False, preparing=False, extra_input_checks=()):
        while True:
            self.feedback_ready = True
            self._guard_once(stopped, preparing, extra_input_checks)
            if self.feedback_ready and self.s.get('gateway_status', 'motion_blocked') is not True:
                return
            if getattr(self, 'wait_checks', None):
                for check in self.wait_checks:
                    check()
            self._clock.sleep(.04)

    def _guard_once(self, stopped, preparing, extra_input_checks):
        if rospy.is_shutdown():
            raise MissionAbort('ROS 已退出')
        capture_node_warnings(self.journal.flight, self.s.get)
        why = self.s.issue or self.inputs_problem(extra_checks=extra_input_checks)
        if why:
            raise MissionAbort(why)
        if self.reference is not None:
            airborne = self.s.phase in ('TAKEOFF', 'ROUTE', 'HOVER', 'LAND_REQUEST', 'LANDING')
            try:
                current = self.transform()
            except (MissionAbort, tf2_ros.LookupException, tf2_ros.ConnectivityException, tf2_ros.ExtrapolationException):
                if not airborne:
                    raise
            else:
                _nav_full.check_frozen_transform(self.reference, current, airborne, self.warn)
        if self.real:
            with self.s.lock:
                f, fcu_at = self.s.fcu, self.s.fcu_at
                offboard_entered_at = self.s.offboard_entered_at
            self.feedback_ready = _nav_full.check_fcu_feedback(self.s, self.fc, f, fcu_at, NAV['fcu_timeout_s'], self._clock)
            phase = self.s.phase
            allowed = {
                'PREFLIGHT': ('POSCTL',),
                'WAIT_ARM': ('POSCTL',),
                'COUNTDOWN': ('POSCTL',),
                'OFFBOARD_ENTRY': ('POSCTL', 'OFFBOARD'),
                'TAKEOFF': ('OFFBOARD',),
                'ROUTE': ('OFFBOARD',),
                'HOVER': ('OFFBOARD',),
                'LAND_REQUEST': ('OFFBOARD', 'POSCTL') if not f.armed and self.fc.on_ground() else ('OFFBOARD',),
                'LANDING': ('OFFBOARD', 'POSCTL') if not f.armed else ('OFFBOARD',),
            }[phase]
            if f.mode not in allowed:
                raise MissionAbort(_nav_full.flight_problem(self.s, '0401', 'D15', '飞手接管/模式改变：' + f.mode,
                                                            mode_exit=f.connected and f.armed))
            if phase == 'OFFBOARD_ENTRY' and f.mode != 'OFFBOARD' and offboard_entered_at is not None:
                raise MissionAbort('切入 OFFBOARD 后又切出，本轮终止')
            if self.feedback_ready and phase in ('ROUTE', 'HOVER') and self.fc.landed != ExtendedState.LANDED_STATE_IN_AIR:
                raise MissionAbort(_nav_full.flight_problem(self.s, '0801', 'G23', '航线期间飞控不再报在空中，landed_state=%s' % self.fc.landed))
            if phase in ('COUNTDOWN', 'OFFBOARD_ENTRY', 'TAKEOFF', 'ROUTE', 'HOVER') and not f.armed:
                raise MissionAbort(_nav_full.flight_problem(self.s, '0402', 'D15', '飞控上锁'))
            if phase == 'PREFLIGHT' and f.armed:
                raise MissionAbort('预检期间已解锁')
            if self.feedback_ready and phase in ('PREFLIGHT', 'WAIT_ARM', 'COUNTDOWN', 'OFFBOARD_ENTRY') and not self.fc.on_ground():
                raise MissionAbort('地面预检/起飞准备期间不在地面')
            if phase in ('LAND_REQUEST', 'LANDING') and self.s.disarmed_at is not None and not self.fc.on_ground():
                if self._clock.monotonic() - self.s.disarmed_at > 2.0:
                    raise MissionAbort('已上锁但没有新鲜着地确认，不算成功')
        if self.s.phase in ('ROUTE', 'HOVER') or not self.real:
            g, reason = self.s.get('gateway_status'), self.s.get('gateway_status', 'reason')
            cancelled = g == 'FAULT' and reason == STOP_REASON
            if cancelled and not stopped and self.on_gateway_stop is not None:
                self.on_gateway_stop(self.s.get('gateway_status', 'first_follow_cancel'))
            expected = stopped and cancelled
            if not (g == 'READY' or expected or (preparing and g == 'PREPARED')):
                raise MissionAbort('网关 %s：%s' % (g or '无消息', hint(str(reason))))
            if self.s.get('executor_status') == 'FAULT':
                raise MissionAbort('执行器故障：' + hint(str(self.s.get('executor_status', 'reason'))))
            self.trace_leg()
        elif self.s.phase == 'TAKEOFF' and self.s.get('gateway_status') != 'READY':
            raise MissionAbort('起飞网关不再 READY')
        now = self._clock.monotonic()
        if self.stage_deadline is not None and now >= self.stage_deadline:
            if self.s.phase in ('LAND_REQUEST', 'LANDING', 'TAKEOFF'):
                limit = LIMITS['takeoff' if self.s.phase == 'TAKEOFF' else 'landing']['timeout_s']
                self.warn('0810' if self.s.phase == 'TAKEOFF' else '0819', '动作确认超时，继续监护',
                          source='D23' if self.s.phase == 'TAKEOFF' else 'D29',
                          metric='stage_elapsed', actual=now-self.stage_deadline+limit,
                          limit=limit, unit='s')
                self.stage_deadline = None
                return
            if self.on_request_blocked is not None and self.s.phase in ('COUNTDOWN', 'OFFBOARD_ENTRY'):
                countdown = self.s.phase == 'COUNTDOWN'
                reason = self.s.phase + ' 阶段等待超时'
                takeoff = LIMITS['takeoff']
                limit = (takeoff['prepare_timeout_s'] if self.s.phase == 'COUNTDOWN'
                         else takeoff['mode_attempts'] * takeoff['mode_retry_s'])
                self.warn('0874' if countdown else '0862', reason, source='D20' if countdown else 'D21', metric='stage_deadline', actual=now-self.stage_deadline+limit,
                          limit=limit, unit='s')
                self.request_blocked(reason)
            raise MissionAbort(self.s.phase + ' 阶段等待超时')
        if self.leg_deadline is not None and now >= self.leg_deadline:
            self.warn('0811', '单段任务超时，继续等待', source='D26', metric='leg_elapsed',
                      actual=now - self.leg_deadline + self._last_leg_timeout, limit=self._last_leg_timeout, unit='s')
            self.leg_deadline = None

    # ------------------------------------------------------------------ Bounded RPC ---

    def request_blocked(self, reason):
        if self.on_request_blocked is not None and not self.recovering_roof:
            self.on_request_blocked(reason)
        # Legacy callers have no supervisor to maintain a guarded wait.
        raise MissionAbort(reason)

    def service_call(self, name, service, *args, guard=None, stopped=False, preparing=False,
                     rpc_timeout_s=None, **kwargs):
        """Bound a stalled RPC without retrying an ambiguously delivered request."""
        check_guard = guard or (lambda **kw: self.guard(**kw))
        check_guard(stopped=stopped, preparing=preparing)
        done, abandoned, result = threading.Event(), threading.Event(), {}
        start = self._clock.monotonic()
        until = min(
            start + (_nav_full.SERVICE_TIMEOUT if rpc_timeout_s is None else rpc_timeout_s),
            self.stage_deadline or math.inf,
            self.map_deadline or math.inf,
        )
        event = dict(service=name, request=kwargs, wall=self._clock.time(), phase=self.s.phase)
        if name in ('check_trajectory', 'check_entry') and args:
            path = args[0]
            event['request'] = dict(
                frame_id=path.header.frame_id,
                positions=[[p.pose.position.x, p.pose.position.y, p.pose.position.z] for p in path.poses],
            )
        if self.journal.flight is not None:
            self.journal.flight.setdefault('services', []).append(event)
            self.journal.save()

        def deliver():
            try:
                if not abandoned.is_set():
                    result['reply'] = service(*args, **kwargs)
            except Exception as exc:
                result['error'] = exc
            finally:
                done.set()

        def rpc_blocked(reason, rpc_code='0370'):
            abandoned.set()
            elapsed = self._clock.monotonic() - start
            event.update(error=reason, end_wall=self._clock.time(), elapsed_s=elapsed)
            self.warn(rpc_code, reason, source='D18', metric='rpc_' + name, actual=elapsed, limit=until-start, unit='s')
            self.request_blocked(reason)

        threading.Thread(target=deliver, daemon=True).start()
        try:
            while not done.wait(0.01):
                check_guard(stopped=stopped, preparing=preparing)
                if self._clock.monotonic() >= until:
                    rpc_blocked('%s 服务调用超时，不重发请求' % name)
                self._clock.sleep(0.02)
            check_guard(stopped=stopped, preparing=preparing)
            if self._clock.monotonic() >= until:
                rpc_blocked('%s 服务调用超时，不重发请求' % name)
            if 'error' in result:
                rpc_blocked('%s 服务调用失败：%s' % (name, result['error']), '0371')
            reply = result['reply']
            event['result'] = {
                k: getattr(reply, k)
                for k in ('success', 'message', 'mode_sent', 'valid', 'reason')
                if hasattr(reply, k)
            }
            return reply
        except BaseException as exc:
            abandoned.set()
            event.setdefault('error', str(exc))
            raise
        finally:
            if 'end_wall' not in event:
                event.update(end_wall=self._clock.time(), elapsed_s=self._clock.monotonic() - start)
            self.journal.save()

    # ------------------------------------------------------------------ Ground & Preflight ---

    def wait_ground_ready(self, input_check=None, released=None):
        s, fc = self.s, self.fc
        timeout = _nav_full.STARTUP_READY_TIMEOUT
        stable = _nav_full.STARTUP_READY_STABLE
        started = self._clock.monotonic()
        end = started + timeout
        healthy_at, last_note = None, None
        while True:
            f = s.fcu
            if s.initial_armed or s.startup_armed or (f is not None and f.armed):
                raise MissionAbort('启动等待期间已解锁，本轮取消；保持上锁后重新启动，不自动起飞')
            if rospy.is_shutdown():
                raise MissionAbort('ROS 已退出')
            if fc.ext_fresh() and not fc.on_ground():
                raise MissionAbort('启动时不在地面，不触发自动起飞')
            est_why = s.ekf_problem()
            why = input_check() if input_check is not None else self.inputs_problem()
            if f is None or not f.connected or self._clock.monotonic() - s.fcu_at >= NAV['fcu_timeout_s']:
                why = '飞控状态未就绪或断流'
            elif not fc.ext_fresh() or fc.pos() is None or fc.descent() is None or fc.ground_z is None:
                why = '飞控位置/速度/着地状态未就绪'
            elif est_why and not s.resting_only():
                why = '飞控数据流未就绪：' + est_why
            elif f.mode != 'POSCTL':
                why = '地面模式未就绪：当前 %s，请保持上锁，用遥控器切到 POSCTL（定点）' % f.mode
            if not why:
                healthy_at = self._clock.monotonic() if healthy_at is None else healthy_at
                if self._clock.monotonic() - healthy_at >= stable and (released is None or released()):
                    self._say('地面启动条件就绪：POSCTL、上锁、着地及输入稳定，开始包络预检')
                    return
            else:
                healthy_at = None
                target = self.journal.flight if self.journal.flight is not None else self.journal.pending_state
                record_state(target, 'D01', why, 'PREFLIGHT', self._clock.time(),
                            metric='startup_elapsed', actual=self._clock.monotonic() - started, unit='s')
                if why != last_note:
                    wait = '每 %g s 复核' if self.on_request_blocked is not None else '最多 %g s'
                    self._say('%s；等待就绪后自动继续预检（%s），不要提前解锁，无需重启脚本' % (why, wait % timeout))
                    last_note = why
            if self._clock.monotonic() >= end:
                if self.on_request_blocked is None or rospy.is_shutdown():
                    raise MissionAbort('启动就绪等待%g s超时：%s；保持上锁后重新启动' % (timeout, why or '输入尚未连续稳定'))
                record_state(self.journal.pending_state, 'D02', why or '输入尚未连续稳定', 'PREFLIGHT',
                            self._clock.time(), metric='startup_elapsed', actual=self._clock.monotonic() - started,
                            limit=timeout, unit='s')
                end += timeout
            self._clock.sleep(0.05)

    def require_disarmed_ground_start(self):
        if (self.s.initial_armed or self.s.startup_armed or self.s.fcu.armed
                or not self.fc.on_ground() or self.fc.ground_z is None):
            raise MissionAbort('必须从地面上锁状态启动，不自动上锁/解锁')

    def freeze_reference(self):
        self.reference = self.transform()
        r, _ = self.reference
        yaw = self.s.pose()[1]
        if np.linalg.norm((r @ np.array([math.cos(yaw), math.sin(yaw), 0.0]))[:2]) < 0.9:
            raise MissionAbort('地图变换不能保持水平航向')
        return self.reference

    def check_targets_bounds(self, targets_odom, names):
        try:
            check_goal_bounds(np.asarray(targets_odom, dtype=float), self.cfg, list(names))
        except BoundaryError as exc:
            self.warn('0520', str(exc), source='P14', metric=exc.face, actual=exc.gap, limit=exc.margin, unit='m', minimum=True)
            raise

    def check_trajectory(self, points_odom, *, guard, stopped=False):
        return self.service_call('check_trajectory', self._check_srv, path_of(points_odom),
                                 guard=guard, stopped=stopped)

    def sample_param(self, param_id='MPC_TKO_RAMP_T', timeout_s=1.0):
        """Diagnostic-only parameter read that never blocks preflight if MAVROS wedges."""
        values = []

        def sample():
            try:
                response = rospy.ServiceProxy('/mavros/param/get', ParamGet)(param_id=param_id)
                if response.success and math.isfinite(response.value.real):
                    values.append(response.value.real)
            except rospy.ServiceException:
                pass

        worker = threading.Thread(target=sample, daemon=True)
        worker.start()
        worker.join(timeout_s)
        return values[0] if values else None

    def check_ground_map(self, targets, names, start_odom, *, guard, ground_check=None,
                         skip_if_no_planner=True, defer_unknown_targets=True):
        if not self.use_planner and skip_if_no_planner:
            self._say('无规划器底座模式（--attach-base）：跳过 /drone_nav/check_trajectory 体素预检，保留边界/限高/绞盘/着地守卫')
            if self.journal.flight is not None:
                self.journal.flight['preflight_checks'] = []
                self.journal.flight['planner_map_check_skipped'] = True
                self.journal.save()
            return
        timeout = _nav_full.PREFLIGHT_MAP_TIMEOUT
        retry = _nav_full.PREFLIGHT_MAP_RETRY
        started = self._clock.monotonic()
        self.map_deadline = started + timeout
        attempt = 0
        last_detail = '地图覆盖检查未完成'
        try:
            while True:
                attempt += 1
                for index, (target, name) in enumerate(zip(targets, names)):
                    guard()
                    if self.s.fcu.armed or not self.fc.on_ground():
                        raise MissionAbort('地图预检等待期间必须保持地面上锁')
                    current_pos = ground_check() if ground_check is not None else self.s.pose()[0]
                    if current_pos is None and self.scan_run_seq is not None:
                        self.pause(retry, guard=guard)
                        self.map_deadline = self._clock.monotonic() + timeout
                        break
                    if np.linalg.norm(current_pos - start_odom) > LIMITS['readiness']['ground_motion_m']:
                        raise MissionAbort('地图预检等待期间机体移动超过%g cm，重新放置后启动' %
                                           (100 * LIMITS['readiness']['ground_motion_m']))
                    if self._clock.monotonic() >= self.map_deadline:
                        if self.scan_run_seq is not None and self.on_request_blocked is not None:
                            self.s.record_state('D19', last_detail, metric='coverage_wait', actual=timeout, unit='s')
                            started = self._clock.monotonic()
                            self.map_deadline = started + timeout
                        else:
                            raise MissionAbort('起飞终点/路线目标包络预检等待%g s仍未通过：%s' % (timeout, last_detail))
                    reply = self.service_call('check_trajectory', self._check_srv, path_of([target]), guard=guard)
                    reason = getattr(reply, 'reason', 'clear' if reply.valid else 'unknown/occupied')
                    unknown = reason.startswith(('unknown footprint', 'unknown path center'))
                    deferred = defer_unknown_targets and index > 0 and not reply.valid and unknown
                    if self.journal.flight is not None:
                        self.journal.flight.setdefault('preflight_checks', []).append(dict(
                            attempt=attempt,
                            target_index=index,
                            target_name=name,
                            target_odom=np.asarray(target, dtype=float).tolist(),
                            valid=bool(reply.valid),
                            reason=reason,
                            deferred_until_leg=deferred,
                            elapsed_s=self._clock.monotonic() - started,
                        ))
                        self.journal.save()
                    if reply.valid or deferred:
                        continue
                    retryable = unknown or reason == 'stale map or invalid frame'
                    elapsed = self._clock.monotonic() - started
                    detail = '目标%d（%s） %s：%s' % (index, name, np.asarray(target, dtype=float).tolist(), reason)
                    last_detail = detail
                    if not retryable:
                        self._scan_request_failed('0776', 'D20', '起飞终点/路线目标包络预检拒绝：' + detail)
                    if elapsed >= timeout and not (self.scan_run_seq is not None and self.on_request_blocked is not None):
                        raise MissionAbort('起飞终点/路线目标包络预检等待%g s仍未通过：%s' % (timeout, detail))
                    self._say('地面上锁等待地图覆盖（%.1f/%g s）：%s' % (elapsed, timeout, detail))
                    self.pause(min(retry, max(0., timeout - elapsed)), guard=guard)
                    break
                else:
                    if self.journal.flight is not None:
                        checks = [x for x in self.journal.flight.get('preflight_checks', []) if x['attempt'] == attempt]
                        self.journal.flight['deferred_ground_targets'] = [x for x in checks if x['deferred_until_leg']]
                        if self.journal.flight['deferred_ground_targets']:
                            self._say('起飞点预检通过；后续目标 %s 地面尚未观测，逐段出发前再核验，不向未知目标发指令' %
                                      ','.join(str(x['target_index']) for x in self.journal.flight['deferred_ground_targets']))
                        self.journal.save()
                    return
        finally:
            self.map_deadline = None

    # ------------------------------------------------------------------ Arm & Takeoff ---

    def wait_arm(self, prompt, *, test_name='mission', guard, ground_check=None):
        self.set_phase('WAIT_ARM', test_name=test_name)
        self._say(prompt)
        while True:
            # Also validate the edge after it arrives. A readiness guard may
            # discard it and require a fresh disarm/arm cycle.
            edge = self.s.arm_at
            guard()
            if ground_check is not None:
                ground_check()
            if edge is not None and self.s.arm_at == edge:
                break
            self._clock.sleep(0.05)
        self.ground_z = float(self.fc.pos()[2])
        if self.journal.flight is not None:
            self.journal.flight.update(arm_wall=self._clock.time(), ground_z=self.ground_z)
            self.journal.save()
        return self.ground_z

    def dispatch_takeoff(self, service=None, *, pre_check=None):
        srv = self._takeoff_srv if service is None else service
        with self.s.lock:
            if pre_check is not None:
                pre_check()
            if not (self.fc.on_ground() and ros_fresh(self.fc.ext, self.fc.landed_at, LIMITS['landing']['feedback_age_s'])
                    and ros_fresh(self.s.est, self.s.est_at, NAV['estimator_s'])
                    and not self.s.ekf_problem()):
                raise MissionAbort('发起飞请求时着地或 EKF 状态无效')
            self.fc.takeoff_transition = TakeoffTransition(self.s.est)
        return srv()

    def takeoff(self, target_height, expected_map_z, **options):
        return takeoff(self, target_height, expected_map_z, **options)

    # ------------------------------------------------------------------ Hover & Route ---

    def pause(self, seconds, *, guard, stopped=False, preparing=False):
        self.holding = bool(stopped) and self.current_leg is not None
        start = self._clock.monotonic()
        end = start + seconds
        try:
            while True:
                guard(stopped=stopped, preparing=preparing)
                now = self._clock.monotonic()
                if now >= end:
                    return now - start
                self._clock.sleep(min(0.05, end - now))
        finally:
            self.holding = False

    def hover(self, seconds, *, test_name='mission', guard, phase_name='HOVER', stopped=False):
        if phase_name:
            self.set_phase(phase_name, test_name=test_name)
        return self.pause(seconds, guard=guard, stopped=stopped)

    def _scan_request_failed(self, code, source, reason):
        if self.scan_run_seq is not None and self.on_request_blocked is not None and not self.recovering_roof:
            self.warn(code, reason, source=source, metric='scan_control_request', actual='未确认')
            self.request_blocked(reason)
        raise MissionAbort(reason)

    def reprepare(self, *, guard):
        until = self._clock.monotonic() + 2.0
        while True:
            guard(stopped=True)
            if (self.s.get('gateway_status') == 'FAULT'
                    and self.s.get('gateway_status', 'reason') == STOP_REASON
                    and (self.scan_run_seq is None or self.s.get('gateway_status', 'scan_arrived') is True)
                    and self.s.get('executor_status') == 'IDLE'):
                break
            if self._clock.monotonic() >= until:
                self._scan_request_failed('0376', 'D25', '未收到正常的任务结束状态，不清除网关状态')
            self._clock.sleep(0.05)
        guard(stopped=True)
        response = self.service_call('prepare', self._prepare_srv, guard=guard, stopped=True, preparing=True)
        if not response.success:
            self._scan_request_failed('0650', 'D25', '下一段 prepare 被拒：' + hint(response.message))
        until, called = self._clock.monotonic() + 3.0, self._clock.monotonic()
        returned_ros = rospy.Time.now().to_sec()
        ready_since = None
        while True:
            gateway = self.s.st.get('gateway_status', {})
            old = gateway.get('_at', 0) <= called or gateway.get('stamp', float('inf')) <= returned_ros
            guard(stopped=old, preparing=True)
            if not old and self.s.get('gateway_status') == 'READY':
                now = self._clock.monotonic()
                ready_since = now if ready_since is None else ready_since
                # Hold briefly (~1.5 gateway ticks at 10 Hz) so waypoint_manager also observes READY.
                if now - ready_since >= 0.15 - 1e-9:
                    return
            else:
                ready_since = None
            if self._clock.monotonic() >= until:
                self._scan_request_failed('0376', 'D25', '下一段 prepare 后网关未 READY')
            self._clock.sleep(0.05)

    def anchor_hold(self, target_xy_odom, yaw_odom=None, *, max_offset_m=LIMITS['roof_landing']['anchor_request_m'], guard):
        guard()
        status = self.s.st.get('gateway_status', {})
        run_seq = status.get('run_seq')
        if status.get('state') != 'READY' or type(run_seq) is not int:
            raise MissionAbort('锚定车顶降落靶心失败：网关未确认本趟 READY')
        if self._anchor_hold_srv is None:
            self._anchor_hold_srv = rospy.ServiceProxy('/drone_nav/anchor_hold', AnchorHold)
        x, y = map(float, target_xy_odom)
        yaw_target = float(yaw_odom) if yaw_odom is not None else None
        reply = self.service_call(
            'anchor_hold', self._anchor_hold_srv, guard=guard, run_seq=run_seq, x_odom=x, y_odom=y,
            yaw_odom=yaw_target if yaw_target is not None else 0., anchor_yaw=yaw_target is not None,
            max_offset_m=float(max_offset_m),
        )
        if not reply.success:
            if self.on_request_blocked is not None and not self.s.land_requested and self.s.get('gateway_status', 'land') != 'PAUSED':
                self.warn(refusal_code(reply.message, ANCHOR_REFUSALS, '0864'), reply.message, source='G19', metric='anchor_hold', actual='拒绝')
                self.request_blocked(reply.message)
            raise MissionAbort('锚定车顶降落靶心失败：' + reply.message)
        offset = float(reply.applied_offset_m)
        if self.journal.flight is not None:
            self.journal.flight.setdefault('landing_anchor', []).append(dict(
                wall=self._clock.time(), run_seq=run_seq, target_xy_odom=[x, y], yaw_odom=yaw_target,
                applied_offset_m=offset,
            ))
            self.journal.save()
        self._say('已将慢降水平靶心锚定至车顶参考点（当前偏心 %.1f mm），等待连续停稳 %g s' %
                  (offset * 1000., LIMITS['roof_landing']['alignment_duration_s']))
        return offset

    def wait_leg_coverage(self, leg_index, goal_odom, *, guard):
        hold = self.s.pose()[0].copy()
        timeout = _nav_full.LEG_COVERAGE_TIMEOUT
        retry = _nav_full.PREFLIGHT_MAP_RETRY
        started, attempt, last_reason = self._clock.monotonic(), 0, '尚未完成检查'
        self.map_deadline = started + timeout
        try:
            while True:
                guard()
                p = self.s.pose()
                if np.linalg.norm(p[0] - hold) > 0.15 or p[2] > 0.15:
                    raise MissionAbort('#%d 等待目标观测期间悬停位置/速度未稳定，本轮终止' % (leg_index + 1))
                if self._clock.monotonic() >= self.map_deadline:
                    if self.scan_run_seq is not None and self.on_request_blocked is not None:
                        self.warn('0826', last_reason, source='D24', metric='coverage_wait', actual=self._clock.monotonic()-started,
                                  limit=timeout, unit='s')
                        self.map_deadline = self._clock.monotonic() + timeout
                    else:
                        raise MissionAbort('#%d 目标包络等待%g s仍未通过：%s；保持当前点，不发本段目标' % (
                            leg_index + 1, timeout, last_reason
                        ))
                attempt += 1
                reply = self.service_call('check_trajectory', self._check_srv, path_of([goal_odom]), guard=guard)
                last_reason = getattr(reply, 'reason', 'clear' if reply.valid else 'unknown/occupied')
                if self.journal.flight is not None:
                    self.journal.flight.setdefault('leg_coverage_checks', []).append(dict(
                        leg=leg_index + 1,
                        attempt=attempt,
                        target_odom=np.asarray(goal_odom, dtype=float).tolist(),
                        hold_odom=hold.tolist(),
                        valid=bool(reply.valid),
                        reason=last_reason,
                        elapsed_s=self._clock.monotonic() - started,
                    ))
                    self.journal.save()
                if reply.valid:
                    return
                if not (last_reason.startswith(('unknown footprint', 'unknown path center'))
                        or last_reason == 'stale map or invalid frame'):
                    raise MissionAbort('#%d 目标包络检查拒绝：%s' % (leg_index + 1, last_reason))
                self._say('#%d 悬停等待目标观测（%.1f/%g s）：%s；尚未发送本段目标' % (
                    leg_index + 1, self._clock.monotonic() - started, timeout, last_reason
                ))
                self.pause(min(retry, max(0.0, self.map_deadline - self._clock.monotonic())), guard=guard)
        finally:
            self.map_deadline = None

    def _check_leg_departure(self, leg_index, goal, check_segment, guard):
        # A long EGO leg may settle at 0.10 m/s, but a new short goal
        # requires <= 0.05 m/s. Recheck the segment after any waiting.
        started = self._clock.monotonic()
        deadline = None
        while True:
            guard()
            position, _, speed = self.s.pose()
            short = self.scan_run_seq is not None and np.linalg.norm(position - goal) < NAV['short_leg_m']
            if not short or speed <= NAV['short_speed_mps']:
                points = [position, goal] if check_segment or short else [goal]
                response = self.check_trajectory(points, guard=guard)
                if not response.valid:
                    raise MissionAbort('#%d %s检查拒绝：%s' % (
                        leg_index + 1, '整段路径' if len(points) > 1 else '目标包络',
                        getattr(response, 'reason', 'unknown/occupied'),
                    ))
                guard()
                if self.scan_run_seq is None:
                    return
                current, _, speed = self.s.pose()
                if np.linalg.norm(current - goal) >= NAV['short_leg_m'] or (short and speed <= NAV['short_speed_mps']):
                    return
            now = self._clock.monotonic()
            if deadline is None:
                deadline = now + LIMITS['readiness']['short_start_s']
            if now >= deadline:
                self.warn('0813', '#%d 短航段已等待 %.2f s' % (leg_index + 1, now - started), source='D24',
                          metric='departure_speed', actual=speed, limit=NAV['short_speed_mps'], unit='m/s',
                          detail=dict(elapsed_s=now-started, timeout_s=LIMITS['readiness']['short_start_s']))
                deadline = now + LIMITS['readiness']['short_start_s']
            self._clock.sleep(min(.04, deadline - now))

    def fly_to(self, goal_odom, yaw_odom, *, name, guard, check_segment=False,
               hold_s=0.0, leg_timeout=None, wait_coverage=True, max_map_z=None,
               roof_alignment=False):
        if not self.use_planner or self.client is None:
            raise MissionAbort('当前为无规划器模式，禁止执行航线飞行')
        goal = np.asarray(goal_odom, dtype=float)
        r, t = self.reference
        goal_map = r @ goal + t
        yaw_map = heading(r, yaw_odom)
        if max_map_z is not None and float(goal_map[2]) > max_map_z:
            self.warn('0522', '预计平移终点超过室内限高', source='P14', metric='map_height',
                      actual=float(goal_map[2]), limit=max_map_z, unit='m')
            self.request_blocked('预计平移终点超过室内限高')
        try:
            self.check_targets_bounds([goal], [name])
        except BoundaryError as exc:
            self.request_blocked(str(exc))
        leg_index = len(self.journal.record['legs']) if self.journal.record is not None else 0
        if wait_coverage:
            self.wait_leg_coverage(leg_index, goal, guard=guard)

        timeout = float(_nav_full.LEG_TIMEOUT if leg_timeout is None else leg_timeout)
        self._last_leg_timeout = timeout
        self.current_leg = leg_index
        self.current_goal = goal
        self.current_yaw = float(yaw_odom)
        self.leg_deadline = self._clock.monotonic() + timeout
        try:
            self._check_leg_departure(leg_index, goal, check_segment, guard)
            ps = PoseStamped()
            ps.header.frame_id = 'drone_map'
            ps.header.stamp = rospy.Time.now()
            ps.pose.position.x, ps.pose.position.y, ps.pose.position.z = map(float, goal_map)
            ps.pose.orientation.z, ps.pose.orientation.w = math.sin(yaw_map / 2.0), math.cos(yaw_map / 2.0)
            leg = dict(
                index=leg_index + 1,
                direction=name,
                goal_yaw_map_deg=math.degrees(yaw_map),
                goal_odom=goal.tolist(),
                goal_map=goal_map.tolist(),
                sent_wall=self._clock.time(),
                sent_ros=rospy.Time.now().to_sec(),
                end='RUNNING',
            )
            if self.journal.record is not None:
                self.journal.record['legs'].append(leg)
                self.journal.save()
            self.active = True
            self.client.send_goal(ExecuteRouteGoal(
                map_id=self.cfg['map_id'], waypoints=[ps], roof_alignment=roof_alignment,
            ))
            start, next_note, stop_at = self._clock.monotonic(), self._clock.monotonic(), None
            self._say('#%d %s，目标航向 %.1f°（drone_map）' % (leg_index + 1, name, math.degrees(yaw_map)))
            while True:
                state = self.client.get_state()
                guard(stopped=True)
                if state == 9:
                    break
                if state in (2, 3, 4, 5, 8):
                    if self.client.get_result() is not None:
                        break
                    stop_at = stop_at or self._clock.monotonic()
                    if self._clock.monotonic() - stop_at > 1.0:
                        self._scan_request_failed('0375', 'D25', '收到任务结束状态，但未收到动作结果')
                elif self.s.get('gateway_status', 'reason') == STOP_REASON:
                    stop_at = stop_at or self._clock.monotonic()
                    if self._clock.monotonic() - stop_at > 0.5:
                        self._scan_request_failed('0375', 'D25', '网关已停止，但未收到单点成功结果')
                if self._clock.monotonic() - start > NAV['segment_timeout_s']:
                    self.warn('0825', '单点任务超时，等待动作结果', source='D26', metric='waypoint_elapsed',
                              actual=self._clock.monotonic() - start, limit=NAV['segment_timeout_s'], unit='s')
                if self._clock.monotonic() >= next_note:
                    p = self.s.pose()
                    self._say('#%d｜%s/%s｜离目标 %.3f m｜速度 %.2f m/s' % (
                        leg_index + 1, self.s.get('executor_status'), self.s.get('gateway_status'),
                        np.linalg.norm(goal - p[0]), p[2],
                    ))
                    next_note = self._clock.monotonic() + 1.0
                self._clock.sleep(0.05)
            result = self.client.get_result()
            self.active = False
            p = self.s.pose()
            leg.update(
                end=ACTION_STATE.get(state, str(state)),
                reason=result.reason if result else '',
                elapsed_s=self._clock.monotonic() - start,
                end_wall=self._clock.time(),
                end_odom=p[0].tolist(),
                end_error_m=float(np.linalg.norm(goal - p[0])),
                end_height_error_m=float(p[0][2] - goal[2]),
                end_yaw_odom_deg=math.degrees(p[1]),
                end_ros=rospy.Time.now().to_sec(),
            )
            self.journal.save()
            if state != 3 or result is None or result.success is not True:
                reason = '#%d 任务 %s：%s' % (leg_index + 1, leg['end'], hint(leg['reason']))
                # A rejected action never ran. Do not replay or mislabel an
                # executor fault, a preemption or an active cancellation as a refusal.
                if state == 5 and not getattr(self.s, 'error_event', None):
                    self._scan_request_failed('0650', 'D25', reason)
                raise MissionAbort(reason)
            self._say('#%d 稳定到点，保持 %g s' % (leg_index + 1, hold_s))
            leg.update(hold_start_wall=self._clock.time(), hold_start_ros=rospy.Time.now().to_sec(), hold_elapsed_s=0.0)
            self.journal.save()
            hold_at = self._clock.monotonic()
            try:
                self.pause(hold_s, guard=guard, stopped=True)
            finally:
                leg['hold_elapsed_s'] = self._clock.monotonic() - hold_at
                leg['hold_end_wall'] = self._clock.time()
                self.journal.save()
            return leg
        finally:
            self.leg_deadline = None
            self.current_leg = None
            self.current_goal = None
            self.current_yaw = None

    def fly_to_map(self, xyz_map, yaw_map_deg, *, name, guard, check_segment=False,
                   hold_s=0.0, leg_timeout=None, wait_coverage=True, max_map_z=None):
        r, t = self.reference
        goal_map = np.asarray(xyz_map, dtype=float)
        goal_odom = (goal_map - t) @ r
        yaw_odom = heading(r.T, math.radians(float(yaw_map_deg)))
        return self.fly_to(
            goal_odom, yaw_odom,
            name=name, guard=guard, check_segment=check_segment,
            hold_s=hold_s, leg_timeout=leg_timeout,
            wait_coverage=wait_coverage, max_map_z=max_map_z,
        )

    def wait_settled(self, target_or_fn, xy_tolerance, *, height_ref_z, target_height,
                     yaw_ref, seconds=NAV['settle_s'], speed_limit=NAV['waypoint_speed_mps'], guard,
                     timeout_s=NAV['alignment_timeout_s'], alignment_code='0828',
                     stopped=True, yaw_limit_deg=NAV['settle_yaw_deg']):
        z_limit = 0.10
        started = self._clock.monotonic()
        until = started + float(timeout_s)
        since = None
        while True:
            guard(stopped=stopped)
            p, yaw, speed = self.s.pose()
            actual = target_or_fn() if callable(target_or_fn) else target_or_fn
            ok = (
                abs(p[2] - height_ref_z - target_height) <= z_limit
                and abs(wrap(yaw - yaw_ref)) <= math.radians(yaw_limit_deg)
                and speed <= speed_limit
                and np.linalg.norm(p[:2] - actual[:2]) <= xy_tolerance + 1e-9
            )
            now = self._clock.monotonic()
            if now >= until:
                held = now - since if ok and since is not None else 0.
                detail = dict(held_s=held, required_s=seconds, xy_mm=float(np.linalg.norm(p[:2] - actual[:2])) * 1000,
                              dz_mm=float(abs(p[2] - height_ref_z - target_height)) * 1000,
                              yaw_deg=math.degrees(abs(wrap(yaw - yaw_ref))), speed_mps=float(speed))
                self.warn(alignment_code, '对准停稳超时，连续 %.2f/%g s，xy=%.1f/%g mm，dz=%.1f/%g mm，偏航=%.1f/%g°，速度=%.3f/%g m/s' %
                          (held, seconds, detail['xy_mm'], xy_tolerance*1000, detail['dz_mm'], z_limit*1000,
                           detail['yaw_deg'], yaw_limit_deg, speed, speed_limit), source='D27',
                          detail=detail, metric='alignment_elapsed', actual=now-started, limit=timeout_s, unit='s')
                until = now + timeout_s
            since = (now if since is None else since) if ok else None
            if since is not None and now - since >= seconds:
                return p.copy()
            self._clock.sleep(0.04)

    # ------------------------------------------------------------------ Land & Cancel ---

    def land(self, **options):
        return land(self, **options)

    abort_error = MissionAbort
    landing_precheck = staticmethod(precheck)

    def warn(self, code, message, detail=None, **kw):
        if self.journal.warnings.record(code, message, self.s.phase, detail, **kw):
            self._say(format_warning(code, message, **kw))

    def cancel_active_goal(self):
        if not self.active or self.client is None:
            return ''
        cancel_error = ''
        try:
            self.client.cancel_goal()
        except Exception as failure:
            cancel_error = '；取消请求异常：' + str(failure)
        self.active = False
        return cancel_error
