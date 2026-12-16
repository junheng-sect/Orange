"""Resident L2 ROS node for M65 motion control, heartbeat stop watchdog and recovery."""
from orange_gates import LIMITS, DIGEST
from orange_gates.policy import ERROR_POLICY_VERSION, PNC_ERROR_CODES
from orange_gates.events import clearance_event, format_error, format_warning, fault_event, measurement
import json
import threading
import time

import actionlib
import rospy
from std_msgs.msg import String
from std_srvs.srv import Trigger, TriggerResponse

from car_bridge import calib
from car_motion.msg import GoToAction, GoToFeedback, GoToResult
from car_motion.srv import PlanCheck, PlanCheckResponse, PrepareMotion, PrepareMotionResponse

from . import scan_track, track, orange_path
from .lease_time import source_age
from .m65_core import (APPROACH_MODES, FIXED_MODES, SCAN_MODES, TRACK_MODES, FLOOR, M65Link, MotionError, CarClearanceStop,
                       prepared_distance, validate_distance)

DEFAULT_HEARTBEAT_TIMEOUT_S = LIMITS['car']['heartbeat_timeout_s']
MIN_HEARTBEAT_TIMEOUT_S = 0.2
MAX_HEARTBEAT_TIMEOUT_S = DEFAULT_HEARTBEAT_TIMEOUT_S
DEFAULT_STATUS_RATE_HZ = 10.0


def normalize_ws_url(endpoint):
    text = str(endpoint or '').strip()
    if not text:
        raise ValueError('car_rosbridge 不能为空')
    if text.startswith(('ws://', 'wss://')):
        return text
    return 'ws://' + text


def _lease_parts(value):
    root, sep, sequence = value.rpartition('#')
    if not sep:
        return value, 0
    if not root or '#' in root or not sequence.isdecimal():
        return '', -1
    return root, int(sequence)


class CarMotionNode:
    clearance_stop = None
    """Manages one M65 connection and exposes /car_motion/{plan_check,stop,go_to,status,heartbeat}."""

    def __init__(self, url=None, map_id=None, connect=None, heartbeat_timeout_s=None,
                 status_rate_hz=None, stop_timeout_s=LIMITS['car']['stop_timeout_s'], reconnect_interval_s=1.0):
        if url is None or map_id is None:
            endpoint = rospy.get_param('~car_rosbridge', 'spirit.local:9090')
            frames = rospy.get_param('~frames', '')
            if map_id is None:
                if not frames:
                    raise ValueError('缺少 ~frames 标定文件路径')
                site = calib.load(frames)
                if site.get('car_map_id') is None:
                    raise ValueError('标定文件未配置 car_map_id')
                map_id = str(site['car_map_id'])
            if url is None:
                url = normalize_ws_url(endpoint)

        self.clearance_stop = None
        self.url = normalize_ws_url(url)
        self.map_id = str(map_id)
        self.default_hb_timeout = float(
            heartbeat_timeout_s if heartbeat_timeout_s is not None
            else rospy.get_param('~heartbeat_timeout_s', DEFAULT_HEARTBEAT_TIMEOUT_S)
        )
        if not MIN_HEARTBEAT_TIMEOUT_S <= self.default_hb_timeout <= MAX_HEARTBEAT_TIMEOUT_S:
            raise ValueError('任务心跳超出全局范围')
        rate = float(
            status_rate_hz if status_rate_hz is not None
            else rospy.get_param('~status_rate_hz', DEFAULT_STATUS_RATE_HZ)
        )
        self.status_period = 1.0 / max(1.0, min(50.0, rate))
        self.stop_timeout_s = float(stop_timeout_s)
        self.reconnect_interval_s = float(reconnect_interval_s)

        self.link = M65Link(self.url, self.map_id, connect=connect)
        self.op_lock = threading.Lock()
        self.state_lock = threading.RLock()
        self.shutdown_event = threading.Event()

        self.state = 'DISCONNECTED'
        self.reason = '等待连接 M65 rosbridge'
        self.stop_confirmed = True
        self.allow_landing = False
        self.lease_active = False
        self.lease_id = ''
        self.lease_last_at = 0.0
        self._scan_heartbeat_stamp = None
        self.lease_timeout_s = self.default_hb_timeout
        self._abort_reason = ''
        self._last_status_key = None
        self.prepared_route = None

        self.status_pub = rospy.Publisher('/car_motion/status', String, queue_size=5, latch=True)
        self.hb_sub = rospy.Subscriber('/car_motion/heartbeat', String, self._on_heartbeat, queue_size=20, tcp_nodelay=True)
        self.plan_srv = rospy.Service('/car_motion/plan_check', PlanCheck, self._on_plan_check)
        self.prepare_srv = rospy.Service('/car_motion/prepare_motion', PrepareMotion, self._prepare_motion)
        self.stop_srv = rospy.Service('/car_motion/stop', Trigger, self._on_stop)
        self.resume_srv = rospy.Service('/car_motion/resume_path', Trigger, self._resume_path)
        self.pnc_services = []
        if connect is None:
            self._register_pnc()
        self.action_server = actionlib.SimpleActionServer(
            '/car_motion/go_to', GoToAction, execute_cb=self._on_go_to, auto_start=False
        )
        self.prepared_server = actionlib.SimpleActionServer(
            '/car_motion/execute_prepared', GoToAction, execute_cb=self._execute_prepared, auto_start=False
        )
        self.action_server.start()
        self.prepared_server.start()

        self._try_initial_connect()
        self.watchdog_thread = threading.Thread(target=self._watchdog_loop, name='car-motion-watchdog', daemon=True)
        self.watchdog_thread.start()
        rospy.on_shutdown(self.shutdown)
        self.publish_status(force=True)

    def _register_pnc(self):
        import sys
        from pathlib import Path
        from .orange_owner import Owner
        package = Path(__file__).resolve().parents[2]
        if (package / 'package.xml').is_file():
            sys.path.insert(0, str(package.parents[2]))
            try:
                from tools.ugv.robot_ssh import RobotSshClient
            finally:
                sys.path.pop(0)
        else:
            from .robot_ssh import RobotSshClient
        self.owner = Owner(self.url, RobotSshClient)
        self.link.pnc_owner = self.owner.path.exists()
        for action in (*orange_path.MODES, 'release', 'vendor'):
            self.pnc_services.append(rospy.Service('/car_motion/pnc_' + action, Trigger,
                                                   lambda _, op=action: self._pnc_control(op)))

    @staticmethod
    def _ground_only(car_only):
        from mavros_msgs.msg import ExtendedState, State
        limit = LIMITS['navigation']['fcu_timeout_s']
        try:
            state = rospy.wait_for_message('/mavros/state', State, timeout=limit)
        except rospy.ROSException:
            if car_only and not rospy.is_shutdown():
                return  # Explicit unloaded workflow also works without an FCU.
            raise MotionError('未确认飞控地面状态')
        if state.armed:
            raise MotionError('飞控已解锁')
        if car_only and not state.connected:
            return
        ext = rospy.wait_for_message('/mavros/extended_state', ExtendedState, timeout=limit)
        now = rospy.Time.now().to_sec()
        if (not state.connected or ext.landed_state != ExtendedState.LANDED_STATE_ON_GROUND or
                not all(0 <= now - m.header.stamp.to_sec() <= limit for m in (state, ext))):
            raise MotionError('未确认飞控着地上锁')

    def _pnc_control(self, action):
        if not self.op_lock.acquire(blocking=False):
            return TriggerResponse(False, '运动控制器忙')
        try:
            if self.lease_active or self.prepared_route or self.link.track_phase or self.link.stop_unconfirmed:
                raise MotionError('任务、停车锚点或行车租约尚未释放')
            release = action == 'release'
            self._ground_only(action in orange_path.CAR_MODES or action == 'vendor'
                              or (release and self.owner.car_only()))
            if self.shutdown_event.is_set():
                raise MotionError('运动控制器正在退出')
            with self.link.lock:
                if not self.link.connected or not self.link.stopped() or not self.stop_confirmed:
                    raise MotionError('停车未确认')
                if release:
                    current = self.link.latest.get(orange_path.STATUS)
                    if current and current[1].get('state') in orange_path.ACTIVE:
                        raise MotionError('车端仍有活动会话')
                elif action == 'vendor':
                    self.link.vendor_verified = False
                    if self.link.pnc_owner or self.owner.path.exists():
                        raise MotionError('请先释放已有 OrangePNC')
                    self.link._stationary_pose()
                else:
                    self.link._stationary_pose()
                    if (self.link.pnc_owner or self.link.map_id != track.MAP_ID or self.link.track_grid_error
                            or str(self.link.get(FLOOR).get('floorId')) != track.FLOOR_ID):
                        raise MotionError('请核对车图或先释放已有进程')
            if action == 'vendor':
                self.link.verify_vendor()
                with self.link.lock:
                    self.link._stationary_pose()
                    self.link.vendor_verified = True
                return TriggerResponse(True, '厂商 PNC 接口已核验，未发车')
            if release:
                self.owner.release()
                with self.link.lock:
                    self.link.orange = None
                    self.link.latest.pop(orange_path.STATUS, None)
                return TriggerResponse(True, '已释放本次 OrangePNC')
            self.link.vendor_verified = False
            session = self.owner.start(action)
            with self.link.lock:
                self.link.latest.pop(orange_path.STATUS, None)
                self.link.orange = session
                self.link.pnc_owner = True
            deadline = time.monotonic() + LIMITS['readiness']['service_wait_s']
            while time.monotonic() < deadline and not self.shutdown_event.is_set():
                status = self.link.pnc_status()
                if status['ready']:
                    return TriggerResponse(True, 'OrangePNC 已就绪，未发车')
                self.shutdown_event.wait(self.status_period)
            raise MotionError('进程已启动，等待复核 ' + self.link.pnc_status()['reason'])
        except Exception as exc:
            return TriggerResponse(False, str(exc))
        finally:
            self.link.pnc_owner = self.owner.path.exists()
            self.op_lock.release()

    def _resume_path(self, _req):
        try:
            # Do not let the active leg change between checking the lease and using its SID.
            with self.link.lock, self.state_lock:
                if (not self.lease_active or self._abort_reason or self.link.track_phase not in FIXED_MODES
                        or time.monotonic() - self.lease_last_at > self.lease_timeout_s):
                    raise MotionError('无有效行车租约')
                self.link.resume_path()
            return TriggerResponse(True, '已请求本段恢复，等待车端复核')
        except Exception as exc:
            return TriggerResponse(False, str(exc))

    def _try_initial_connect(self):
        try:
            self.link.connect(timeout=1.0)
            with self.state_lock:
                self.state = 'IDLE'
                self.reason = ''
                self.stop_confirmed = True
        except Exception as exc:
            with self.state_lock:
                self.state = 'DISCONNECTED'
                self.reason = 'M65 连接失败：%s' % exc

    def _on_heartbeat(self, msg):
        now = time.monotonic()
        try:
            data = json.loads(msg.data)
        except (ValueError, TypeError):
            return
        if not isinstance(data, dict):
            return
        lease_id = str(data.get('lease_id') or '').strip()
        with self.state_lock:
            if (not self.lease_active or (self.lease_id and lease_id != self.lease_id)
                    or now - self.lease_last_at > self.lease_timeout_s):
                return
            if self._scan_heartbeat_stamp is None:
                self.lease_last_at = now
                return
            # The client stamps heartbeats with time.time(). Retain the source
            # age in the monotonic watchdog so a queue cannot buy more time.
            age = source_age(data.get('stamp'), time.time(), self._scan_heartbeat_stamp)
            if age is None or age > self.lease_timeout_s or self._abort_reason:
                return
            self._scan_heartbeat_stamp = data['stamp']
            self.lease_last_at = max(self.lease_last_at, now - age)

    def _release_lease(self):
        with self.state_lock:
            self.lease_active = False
            self.lease_id = ''
            self.lease_fault = None
            self._scan_heartbeat_stamp = None
            self._abort_reason = ''

    def _reserve_track(self, lease_id):
        # The caller owns op_lock. Replace a parked watch atomically when
        # renewing the same trip for its next phase.
        with self.state_lock:
            now = time.monotonic()
            if self.lease_active and (self._abort_reason or now - self.lease_last_at > self.lease_timeout_s):
                raise MotionError(self._abort_reason or '预检心跳超时')
            self.lease_active = True
            self.lease_id = lease_id
            self._scan_heartbeat_stamp = time.time() if self.link.track_phase in SCAN_MODES else None
            self.lease_last_at = now
            self.lease_timeout_s = self.default_hb_timeout

    def _set_state(self, state, reason='', *, stop_confirmed=None, allow_landing=None):
        with self.state_lock:
            self.state = state
            self.reason = reason
            if stop_confirmed is not None:
                self.stop_confirmed = bool(stop_confirmed)
            if allow_landing is not None:
                self.allow_landing = bool(allow_landing)
        self.publish_status(force=True)

    def _compute_status_dict(self):
        stamp = rospy.Time.now().to_sec() if not rospy.is_shutdown() else time.time()
        snap = self.link.snapshot()
        with self.state_lock:
            # A heartbeat may arrive while snapshot() holds the link lock.
            # Read the clock under the same lock as lease_last_at, never clamp an old sample.
            now = time.monotonic()
            state = self.state
            reason = snap['error'] or self.reason
            stop_unconfirmed = snap['stop_unconfirmed'] or state == 'STOP_UNCONFIRMED'
            if stop_unconfirmed:
                state = 'STOP_UNCONFIRMED'
                stop_confirmed = False
                allow_landing = False
            elif snap['online'] and snap['error']:
                # An external goal can precede the first nonzero odometry sample.
                state = 'FAULT'
                stop_confirmed = False
                allow_landing = False
            elif state in ('PLANNING', 'MOVING', 'SETTLING', 'STOPPING'):
                stop_confirmed = False
                allow_landing = False
            elif not snap['online']:
                state = 'DISCONNECTED'
                stop_confirmed = self.stop_confirmed
                allow_landing = False
            else:
                if state == 'DISCONNECTED':
                    state = 'IDLE'
                stop_confirmed = self.stop_confirmed
                if state in ('IDLE', 'READY', 'STOPPED'):
                    scan_parked = (snap['scan_complete'] and self.lease_active and state == 'STOPPED'
                                   and not self._abort_reason and now - self.lease_last_at <= self.lease_timeout_s)
                    allow_landing = bool(stop_confirmed and snap['stopped'] and snap['map_ok'] and snap['localized']
                                         and (not snap['track_phase'] or snap['lap_complete'] or scan_parked))
                    if allow_landing and state == 'IDLE':
                        state = 'READY'
                else:
                    allow_landing = False
            lease_age = (now - self.lease_last_at) if (self.lease_active and self.lease_last_at > 0.0) else None
            return dict(
                state=state,
                online=snap['online'],
                path_backend=snap['path_backend'], pnc=snap['pnc'],
                pnc_fault=snap.get('pnc_fault') if self.lease_active else None,
                track_id=snap['track_id'],
                track_phase=snap['track_phase'],
                segment=snap['segment'],
                progress=snap['progress'],
                lap_leg=snap['lap_leg'],
                correcting=snap['correcting'],
                lap_owner=snap['lap_owner'],
                lap_complete=snap['lap_complete'], scan_complete=snap['scan_complete'],
                stop_confirmed=bool(stop_confirmed and not stop_unconfirmed),
                allow_landing=bool(allow_landing and not stop_unconfirmed and not self.clearance_stop),
                clearance_stop=self.clearance_stop, thresholds_sha256=DIGEST,
                error_policy_version=ERROR_POLICY_VERSION,
                waiting_clearance_hit=snap.get('waiting_clearance_hit'),
                warnings=snap.get('warnings', []),
                lease_active=bool(self.lease_active),
                lease_id=self.lease_id,
                lease_age_s=round(lease_age, 3) if lease_age is not None else None,
                drive_mode_ok=snap['drive_mode_ok'],
                stopped=snap['stopped'],
                pose_xyyaw=snap['pose_xyyaw'],
                speed_mps=snap['speed_mps'],
                map_ok=snap['map_ok'],
                map_id=snap['map_id'],
                localized=snap['localized'],
                error=snap['error'],
                reason=reason,
                stamp=stamp,
            )

    def publish_status(self, force=False):
        if rospy.is_shutdown():
            return
        payload = self._compute_status_dict()
        key = (
            payload['state'],
            payload['online'],
            payload['stop_confirmed'],
            payload['allow_landing'],
            payload['drive_mode_ok'],
            payload['stopped'],
            payload['reason'],
        )
        if force or key != self._last_status_key:
            self._last_status_key = key
        try:
            self.status_pub.publish(String(data=json.dumps(payload, ensure_ascii=False)))
        except rospy.ROSException:
            pass

    def _perform_stop_locked(self, reason):
        """Must be called with self.op_lock held."""
        self._set_state('STOPPING', reason, stop_confirmed=False, allow_landing=False)
        confirmed, detail = self.link.stop_and_verify(timeout_s=self.stop_timeout_s)
        if confirmed:
            # If the stop succeeded via a stop-only recovery socket, re-open the resident link
            # without replaying any goal.
            if not self.link.connected and not self.shutdown_event.is_set():
                try:
                    self.link.connect(timeout=1.0)
                except Exception as exc:
                    self._set_state('STOPPED', detail + '（监听重连待命：%s）' % exc,
                                    stop_confirmed=True, allow_landing=False)
                    return True, detail
            self._set_state('STOPPED', detail, stop_confirmed=True, allow_landing=True)
            return True, detail
        self._set_state('STOP_UNCONFIRMED', detail, stop_confirmed=False, allow_landing=False)
        return False, detail

    def _on_plan_check(self, req):
        if not self.op_lock.acquire(blocking=False):
            return PlanCheckResponse(
                success=False, message='小车运动控制器正忙（正在执行移动或停车复核）',
                start_xyyaw=[0.0, 0.0, 0.0], goal_xyyaw=[0.0, 0.0, 0.0], report_json='{}',
            )
        try:
            if self.lease_active:
                return PlanCheckResponse(success=False, message='小车正在等待跑道发车')
            self.prepared_route = None
            if self.link.stop_unconfirmed or self.state == 'STOP_UNCONFIRMED':
                raise MotionError('小车处于 STOP_UNCONFIRMED 状态，请先确认停稳后再规划')
            if not self.link.connected:
                self.link.connect(timeout=1.0)
            distance = validate_distance(req.distance)
            stage = (req.stage or 'preflight').strip() or 'preflight'
            self._set_state('PLANNING', '执行 M65 路径与净空校验（%s）' % stage,
                            stop_confirmed=False, allow_landing=False)
            if (req.capture_start or self.link.track_phase or self.link.start is None
                    or self.link.sent or self.link.parked is not None):
                self.link.reset_trip()
                start_p, goal_p = self.link.capture(distance, require_drive=bool(req.require_drive_mode))
            else:
                if req.require_drive_mode:
                    self.link.require_drive_mode()
                start_p = self.link.start.copy()
                goal_p = self.link.goal.copy()

            def _guard():
                if self.shutdown_event.is_set() or rospy.is_shutdown():
                    raise MotionError('节点正在退出')

            self.link.checked_plan(_guard, stage=stage)
            self._set_state('READY', '路径及净空校验通过', stop_confirmed=True, allow_landing=True)
            return PlanCheckResponse(
                success=True,
                message='M65 路径及净空校验通过',
                start_xyyaw=[float(start_p[0]), float(start_p[1]), float(start_p[2])],
                goal_xyyaw=[float(goal_p[0]), float(goal_p[1]), float(goal_p[2])],
                report_json=json.dumps(dict(self.link.report, error_policy_version=ERROR_POLICY_VERSION), ensure_ascii=False),
            )
        except Exception as exc:
            if self.link.stop_unconfirmed:
                self._set_state('STOP_UNCONFIRMED', str(exc), stop_confirmed=False, allow_landing=False)
            else:
                self._set_state('READY' if self.link.connected else 'DISCONNECTED', str(exc))
            return PlanCheckResponse(
                success=False,
                message=str(exc),
                start_xyyaw=[0.0, 0.0, 0.0],
                goal_xyyaw=[0.0, 0.0, 0.0],
                report_json=json.dumps(dict(self.link.report, error_policy_version=ERROR_POLICY_VERSION), ensure_ascii=False),
            )
        finally:
            self.op_lock.release()

    def _release_parked_lap(self, req):
        # Retain the parked pose guard until the owning flight has landed.
        with self.link.lock:
            if (self.lease_active or self.state != 'STOPPED' or self.link.error
                    or self.link.track_phase != 'track_lap' or not req.lease_id
                    or self.link.report.get('lap_owner') != req.lease_id
                    or req.distance != track.LENGTH or not self.link.stopped()
                    or not self.link.snapshot()['lap_complete']):
                return PrepareMotionResponse(success=False, message='未确认本趟停车，拒绝释放车顶锚点')
            self.link.reset_trip()
        self._set_state('IDLE', '本趟跑道已结束', stop_confirmed=True)
        return PrepareMotionResponse(success=True, message='已释放本趟车顶锚点')

    def _release_parked_scan(self, req):
        # P2 belongs to the flight through the last scan and landing. The
        # caller sends release only after confirming touchdown and disarm.
        with self.link.lock, self.state_lock:
            snap = self.link.snapshot()
            if (req.distance != scan_track.LENGTH or not self.lease_active or not req.lease_id
                    or req.lease_id != self.lease_id or self._abort_reason
                    or time.monotonic() - self.lease_last_at > self.lease_timeout_s
                    or self.state != 'STOPPED' or not self.stop_confirmed or not snap['scan_complete']
                    or not snap['stopped'] or not snap['localized'] or not snap['map_ok'] or snap['error']):
                return PrepareMotionResponse(success=False, message='未确认本趟 P2 停车或租约，拒绝释放')
            self.link.reset_trip()
            self._release_lease()
        self._set_state('IDLE', '本趟扫码已结束', stop_confirmed=True)
        return PrepareMotionResponse(success=True, message='已释放本趟 P2 车顶锚点')

    def _scan_preparation(self, req):
        """Return (error, preview_only). A scan transfer cannot start a new trip."""
        root, seq = _lease_parts(req.lease_id)
        if not root or seq < 1:
            return '扫码租约格式错误', False
        if req.mode == 'scan_start':
            return ('小车已有活动租约' if self.lease_active else ''), False
        with self.link.lock, self.state_lock:
            owner, old_seq = _lease_parts(self.lease_id)
            if (not self.lease_active or root != owner or seq <= old_seq or self._abort_reason
                    or time.monotonic() - self.lease_last_at > self.lease_timeout_s):
                return 'P1 租约无效或续备序号不匹配', False
            phase = self.link.track_phase
            if (phase not in SCAN_MODES or self.link.error or not self.stop_confirmed
                    or self.state not in ('READY', 'STOPPED') or not self.link.stopped()
                    or (phase == 'scan_start' and not self.link.report.get('already_at_start')
                        and self.link.parked is None)
                    or (phase == 'scan_transfer' and self.link.sent)):
                return '未确认本趟 P1 已停稳或转场已执行', False
            return '', phase == 'scan_start'

    def _require_route_pnc(self, mode, lease_id):
        unloaded = lease_id.startswith('tether_test7_car-' if mode in SCAN_MODES else 'tether_test6_car-')
        self.link.require_pnc(unloaded)
        if mode in SCAN_MODES and self.link.orange and self.link.orange.version != orange_path.VERSION:
            raise MotionError('车端尚未安装本版 test7 控制器')

    def _prepare_motion(self, req):
        if not self.op_lock.acquire(blocking=False):
            return PrepareMotionResponse(success=False, message='小车运动控制器正忙')
        try:
            if req.mode == 'track_release':
                return self._release_parked_lap(req)
            if req.mode == 'scan_release':
                return self._release_parked_scan(req)
            if (not req.lease_id.strip() or req.lease_id.strip() != req.lease_id
                    or req.mode not in ('path', 'goal') + TRACK_MODES
                    or req.distance != prepared_distance(req.mode)):
                return PrepareMotionResponse(success=False, message='小车预检模式、距离或租约不匹配')
            preview = False
            if req.mode in SCAN_MODES:
                error, preview = self._scan_preparation(req)
                if error:
                    return PrepareMotionResponse(success=False, message=error)
            elif req.mode == 'track_lap':
                root, seq = _lease_parts(req.lease_id)
                if not root:
                    return PrepareMotionResponse(success=False, message='跑道租约格式错误')
                if self.lease_active:
                    owner, old_seq = _lease_parts(self.lease_id)
                    if self.link.track_phase != 'track_lap' or owner != root or seq <= old_seq:
                        return PrepareMotionResponse(success=False, message='跑道租约归属或续备序号不匹配')
            elif self.lease_active:
                return PrepareMotionResponse(success=False, message='小车正在等待跑道发车')
            if self.link.stop_unconfirmed or not self.link.connected:
                return PrepareMotionResponse(success=False, message='M65 未连接或停车未确认')
            if req.mode in TRACK_MODES:
                try:
                    self._require_route_pnc(req.mode, req.lease_id)
                except MotionError as exc:
                    return PrepareMotionResponse(success=False, message=str(exc))
            self.prepared_route = None
            self._set_state('PLANNING', '检查本趟行车走廊', stop_confirmed=False, allow_landing=False)

            def guard():
                if self.shutdown_event.is_set() or rospy.is_shutdown():
                    raise MotionError('节点正在退出')

            points = self.link.prepare_route(req.mode, req.distance, guard)
            if req.mode == 'track_lap' or req.mode in SCAN_MODES:
                self._reserve_track(req.lease_id)
            if req.mode in SCAN_MODES:
                self.link.report['preview_only'] = preview
            if not preview and (req.mode not in APPROACH_MODES or not self.link.report['already_at_start']):
                self.prepared_route = (req.lease_id, time.monotonic() + 10., req.mode, points)
            self._set_state('READY', '行车走廊已校验', stop_confirmed=True)
            return PrepareMotionResponse(True, '行车走廊已校验', self.link.start.tolist(),
                                         self.link.goal.tolist(), json.dumps(self.link.report))
        except Exception as exc:
            self._set_state('IDLE', str(exc), stop_confirmed=False)
            # No action is sent on refusal. Return only this request's hit, never a previous trip's report.
            report = ''
            if isinstance(exc, CarClearanceStop):
                report = json.dumps(dict(lease_id=req.lease_id, mode=req.mode, clearance_hit=exc.report['hit']))
            return PrepareMotionResponse(success=False, message=str(exc), report_json=report)
        finally:
            self.op_lock.release()

    def _on_stop(self, _req):
        with self.state_lock:
            if self.lease_active:
                self._abort_reason = '收到 /car_motion/stop 停车指令'
        with self.op_lock:
            self._release_lease()
            self.prepared_route = None
            confirmed, detail = self._perform_stop_locked('执行外部 /car_motion/stop 停车复核')
            return TriggerResponse(success=confirmed, message=detail)

    def _on_go_to(self, goal):
        self._run_action(goal, self.action_server)

    def _execute_prepared(self, goal):
        self._run_action(goal, self.prepared_server, use_prepared=True)

    def _run_action(self, goal, server, *, use_prepared=False):
        if not self.op_lock.acquire(blocking=False):
            server.set_aborted(GoToResult(
                success=False, state='ABORTED', message='小车运动控制器正忙',
                parked_xyyaw=[0.0, 0.0, 0.0], report_json='{}',
            ))
            return
        release_lease = False
        mode = None
        try:
            prepared = self.prepared_route
            if self.lease_active and (not use_prepared or goal.lease_id != self.lease_id):
                server.set_aborted(GoToResult(success=False, state='ABORTED', message='跑道发车租约不匹配'))
                return
            if use_prepared and (prepared is None or prepared[0] != goal.lease_id
                                 or time.monotonic() > prepared[1]
                                 or goal.distance != prepared_distance(prepared[2])
                                 or not self.link.connected):
                server.set_aborted(GoToResult(success=False, state='ABORTED', message='本趟路线预检缺失或过期'))
                return
            if self.link.stop_unconfirmed or self.state == 'STOP_UNCONFIRMED':
                server.set_aborted(GoToResult(
                    success=False, state='STOP_UNCONFIRMED', message='小车停车未确认，禁止发车',
                    parked_xyyaw=[0.0, 0.0, 0.0], report_json='{}',
                ))
                return
            distance = validate_distance(goal.distance)
            hb_timeout = float(goal.heartbeat_timeout_s or self.default_hb_timeout)
            if not (MIN_HEARTBEAT_TIMEOUT_S <= hb_timeout <= MAX_HEARTBEAT_TIMEOUT_S):
                server.set_aborted(GoToResult(
                    success=False, state='ABORTED', message='heartbeat_timeout_s 必须在 [%g, %g] 秒内'
                    % (MIN_HEARTBEAT_TIMEOUT_S, MAX_HEARTBEAT_TIMEOUT_S)))
                return
            if use_prepared and prepared[2] in TRACK_MODES:
                try:
                    self._require_route_pnc(prepared[2], goal.lease_id)
                except MotionError as exc:
                    self.prepared_route = None
                    server.set_aborted(GoToResult(success=False, state='ABORTED', message=str(exc)))
                    return
            self.prepared_route = None
            lease_id = str(goal.lease_id or '').strip()
            release_lease = True
            with self.state_lock:
                if use_prepared and (prepared[2] == 'track_lap' or prepared[2] in SCAN_MODES):
                    if (not self.lease_active or self._abort_reason
                            or time.monotonic() - self.lease_last_at > self.lease_timeout_s):
                        raise MotionError(self._abort_reason or '预检心跳超时，禁止发车')
                self.lease_active = True
                self.lease_id = lease_id
                self.lease_timeout_s = hb_timeout
                if self._scan_heartbeat_stamp is None:
                    self.lease_last_at = time.monotonic()
                self._abort_reason = ''

            if not self.link.connected:
                self.link.connect(timeout=1.0)

            mode = prepared[2] if use_prepared else ''
            reason = {'track_start': '小车正前往固定起点', 'track_lap': '小车正沿固定跑道行驶',
                      'scan_start': '小车正前往 P1', 'scan_transfer': '小车正从 P1 驶向 P2'}.get(
                mode, '小车单目标跟进中（%.2f m）' % distance)
            self.clearance_stop = None
            self._set_state('MOVING', reason, stop_confirmed=False, allow_landing=False)

            def _guard():
                if self.shutdown_event.is_set() or rospy.is_shutdown():
                    raise MotionError('节点退出，中止导航')
                if server.is_preempt_requested():
                    raise MotionError('任务取消 go_to，触发安全停车')
                with self.state_lock:
                    if self._abort_reason:
                        raise MotionError(self._abort_reason)
                    age = time.monotonic() - self.lease_last_at
                    if age > self.lease_timeout_s:
                        raise MotionError('任务心跳超时（%.2f s > %.2f s），触发兜底停车' % (age, self.lease_timeout_s))

            def _feedback(phase, pose, speed):
                server.publish_feedback(GoToFeedback(
                    state=phase,
                    current_xyyaw=[float(pose[0]), float(pose[1]), float(pose[2])],
                    speed_mps=float(speed),
                    message={'MOVING': '小车移动中', 'HELD': '遇障停等，须明确恢复'}.get(phase, '小车到点停稳复核中'),
                ))

            kwargs = dict(prepared=prepared[2:]) if use_prepared else {}
            parked = self.link.navigate(distance, _guard, on_feedback=_feedback, **kwargs)
            if mode in SCAN_MODES or mode == 'track_lap':
                _guard()
            if mode == 'scan_transfer' and not self.link.snapshot()['scan_complete']:
                raise MotionError('未确认本趟在 P2 停稳')
            if mode == 'track_lap':
                with self.link.lock:
                    if not self.link.snapshot()['lap_complete']:
                        raise MotionError('未确认本趟在 Q、P 依次停稳')
                    self.link.report['lap_owner'] = lease_id
            self._set_state('STOPPED', '小车已到达并复核停稳', stop_confirmed=True,
                            allow_landing=mode not in APPROACH_MODES)
            server.set_succeeded(GoToResult(
                success=True,
                state='ARRIVED',
                message='小车已到达并复核停稳' if mode in TRACK_MODES else '小车单目标跟进完成并停稳',
                parked_xyyaw=[float(parked[0]), float(parked[1]), float(parked[2])],
                report_json=json.dumps(dict(self.link.report, error_policy_version=ERROR_POLICY_VERSION), ensure_ascii=False),
            ))
            if mode in SCAN_MODES:
                # The same client must keep sending heartbeats at P1 and P2.
                release_lease = False
        except Exception as exc:
            err_msg = str(exc)
            preempted = server.is_preempt_requested()
            release_lease = True  # Release the lease even for failures before activation.
            if getattr(self, 'lease_fault', None):
                self.link.report['lease_fault'] = dict(self.lease_fault, lease_id=self.lease_id)
                rospy.logerr('%s', format_error(self.lease_fault))
            fault = self.link.report.get('pnc_fault')
            if fault and mode in FIXED_MODES and fault.get('code') in PNC_ERROR_CODES:
                self.link.report['pnc_lease'] = lease_id
                rospy.logerr('%s', format_error(fault))
            if isinstance(exc, CarClearanceStop):
                self.clearance_stop = dict(code=clearance_event(exc, mode)['code'], lease_id=lease_id, confirmed=False, reason=err_msg,
                                           hit=exc.report.get('hit') or self.link.report.get('clearance_hit'))
                self.link.report['clearance_stop'] = self.clearance_stop
            confirmed, stop_msg = self._perform_stop_locked(err_msg)
            if isinstance(exc, CarClearanceStop):
                self.clearance_stop = dict(self.clearance_stop, confirmed=confirmed)
                self.link.report['clearance_stop'] = self.clearance_stop
                self.publish_status(force=True)
                event = clearance_event(exc, self.link.report.get('mode', 'motion'))
                if event['level'] == 'ERROR':
                    rospy.logerr('%s', format_error(event))
                else:
                    rospy.logwarn('%s', format_warning(event['code'], err_msg, source=event['source'],
                                                       actual=event.get('actual'), limit=event.get('limit'),
                                                       unit=event.get('unit', '')))
            if not confirmed:
                rospy.logwarn('%s', format_warning('0875', stop_msg, source='M28', actual='停车未确认'))
            else:
                rospy.loginfo('car_motion 已复核停车，动作结果 %s', err_msg)
            final_state = 'STOPPED' if confirmed else 'STOP_UNCONFIRMED'
            result = GoToResult(
                success=False,
                state='CAR_CLEARANCE_STOP' if isinstance(exc, CarClearanceStop) else final_state,
                message='%s；%s' % (err_msg, stop_msg),
                parked_xyyaw=[0.0, 0.0, 0.0],
                report_json=json.dumps(dict(self.link.report, error_policy_version=ERROR_POLICY_VERSION), ensure_ascii=False),
            )
            if preempted:
                server.set_preempted(result)
            else:
                server.set_aborted(result)
        finally:
            if release_lease:
                self._release_lease()
            self.op_lock.release()

    def _watch_waiting_lap(self):
        with self.state_lock:
            if not self.lease_active:
                return
            expired = time.monotonic() - self.lease_last_at > self.lease_timeout_s
        if not expired:
            self.link.check_waiting_lap()
            return
        # Actions hold op_lock throughout motion. Never stop a new action or
        # a refreshed preflight based on a stale watchdog observation.
        if not self.op_lock.acquire(blocking=False):
            return
        try:
            with self.state_lock:
                if not self.lease_active or time.monotonic() - self.lease_last_at <= self.lease_timeout_s:
                    return
                self._release_lease()
                self.prepared_route = None
            self._perform_stop_locked('等待发车时任务心跳超时')
        finally:
            self.op_lock.release()

    def _watchdog_loop(self):
        last_reconnect = last_lap_check = last_publish = 0.0
        while not self.shutdown_event.wait(min(self.status_period, .1)):
            if rospy.is_shutdown():
                return
            now = time.monotonic()
            # 1. Monitor active lease heartbeat even if main loop is blocked in a call.
            with self.state_lock:
                if self.lease_active and not self._abort_reason:
                    age = now - self.lease_last_at
                    if age > self.lease_timeout_s:
                        self.lease_fault = fault_event('0306', '小车任务监护心跳中断', 'car_motion', 'M25',
                                                      None, [measurement('lease_gap', '任务租约间隔', age,
                                                                         self.lease_timeout_s, 's')])
                        self._abort_reason = '任务心跳超时（%.2f s > %.2f s），触发兜底停车' % (age, self.lease_timeout_s)
            if now - last_lap_check >= .1:
                self._watch_waiting_lap()
                last_lap_check = now
            # 2. Periodic background recovery when STOP_UNCONFIRMED or disconnected.
            if now - last_reconnect >= self.reconnect_interval_s and self.op_lock.acquire(blocking=False):
                try:
                    if self.link.stop_unconfirmed or self.state == 'STOP_UNCONFIRMED':
                        last_reconnect = now
                        if self.link.recover_stop_once(timeout_s=self.stop_timeout_s):
                            try:
                                self.link.connect(timeout=1.0)
                            except Exception:
                                pass
                            self._set_state('STOPPED', '重连后已补发 /navi_stop 并复核停稳',
                                            stop_confirmed=True, allow_landing=True)
                        else:
                            self._set_state('STOP_UNCONFIRMED', '停车未确认，等待重连补停复核',
                                            stop_confirmed=False, allow_landing=False)
                    elif not self.link.connected:
                        last_reconnect = now
                        try:
                            self.link.connect(timeout=1.0)
                            self._set_state('IDLE', '', stop_confirmed=True)
                        except Exception as exc:
                            with self.state_lock:
                                self.state = 'DISCONNECTED'
                                self.reason = '等待 M65 重连：%s' % exc
                finally:
                    self.op_lock.release()
            if now - last_publish >= self.status_period:
                self.publish_status()
                last_publish = now

    def shutdown(self):
        if self.shutdown_event.is_set():
            return
        self.shutdown_event.set()
        with self.state_lock:
            if self.lease_active:
                self._abort_reason = '节点关闭，安全停车'
        if self.op_lock.acquire(timeout=2.0):
            try:
                if self.link.sent and self.link.parked is None and self.link.connected:
                    self.link.stop_and_verify(timeout_s=2.0)
            finally:
                self.op_lock.release()
        self.link.close()
        if threading.current_thread() is not self.watchdog_thread and self.watchdog_thread.is_alive():
            self.watchdog_thread.join(timeout=1.0)


def main():
    rospy.init_node('car_motion')
    node = CarMotionNode()
    try:
        rospy.spin()
    finally:
        node.shutdown()
