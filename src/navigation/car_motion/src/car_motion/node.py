"""Resident L2 ROS node for M65 motion control, heartbeat stop watchdog and recovery."""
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

from .m65_core import M65Link, MotionError, validate_distance

DEFAULT_HEARTBEAT_TIMEOUT_S = 0.8
MIN_HEARTBEAT_TIMEOUT_S = 0.2
MAX_HEARTBEAT_TIMEOUT_S = 5.0
DEFAULT_STATUS_RATE_HZ = 10.0


def normalize_ws_url(endpoint):
    text = str(endpoint or '').strip()
    if not text:
        raise ValueError('car_rosbridge 不能为空')
    if text.startswith(('ws://', 'wss://')):
        return text
    return 'ws://' + text


class CarMotionNode:
    """Manages one M65 connection and exposes /car_motion/{plan_check,stop,go_to,status,heartbeat}."""

    def __init__(self, url=None, map_id=None, connect=None, heartbeat_timeout_s=None,
                 status_rate_hz=None, stop_timeout_s=4.0, reconnect_interval_s=1.0):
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

        self.url = normalize_ws_url(url)
        self.map_id = str(map_id)
        self.default_hb_timeout = float(
            heartbeat_timeout_s if heartbeat_timeout_s is not None
            else rospy.get_param('~heartbeat_timeout_s', DEFAULT_HEARTBEAT_TIMEOUT_S)
        )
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
        self.lease_timeout_s = self.default_hb_timeout
        self._abort_reason = ''
        self._last_status_key = None
        self.prepared_route = None

        self.status_pub = rospy.Publisher('/car_motion/status', String, queue_size=5, latch=True)
        self.hb_sub = rospy.Subscriber('/car_motion/heartbeat', String, self._on_heartbeat, queue_size=20, tcp_nodelay=True)
        self.plan_srv = rospy.Service('/car_motion/plan_check', PlanCheck, self._on_plan_check)
        self.prepare_srv = rospy.Service('/car_motion/prepare_motion', PrepareMotion, self._prepare_motion)
        self.stop_srv = rospy.Service('/car_motion/stop', Trigger, self._on_stop)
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
        lease_id = str(data.get('lease_id') or '').strip()
        with self.state_lock:
            if not self.lease_active:
                return
            if not self.lease_id or lease_id == self.lease_id:
                self.lease_last_at = now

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
        now = time.monotonic()
        snap = self.link.snapshot()
        with self.state_lock:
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
                    allow_landing = bool(stop_confirmed and snap['stopped'] and snap['map_ok'] and snap['localized'])
                    if allow_landing and state == 'IDLE':
                        state = 'READY'
                else:
                    allow_landing = False
            lease_age = (now - self.lease_last_at) if (self.lease_active and self.lease_last_at > 0.0) else None
            return dict(
                state=state,
                online=snap['online'],
                stop_confirmed=bool(stop_confirmed and not stop_unconfirmed),
                allow_landing=bool(allow_landing and not stop_unconfirmed),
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
                stamp=rospy.Time.now().to_sec() if not rospy.is_shutdown() else time.time(),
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
            self.prepared_route = None
            if self.link.stop_unconfirmed or self.state == 'STOP_UNCONFIRMED':
                raise MotionError('小车处于 STOP_UNCONFIRMED 状态，请先确认停稳后再规划')
            if not self.link.connected:
                self.link.connect(timeout=1.0)
            distance = validate_distance(req.distance)
            stage = (req.stage or 'preflight').strip() or 'preflight'
            self._set_state('PLANNING', '执行 M65 路径与净空校验（%s）' % stage,
                            stop_confirmed=False, allow_landing=False)
            if req.capture_start or self.link.start is None or self.link.sent or self.link.parked is not None:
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
                report_json=json.dumps(self.link.report, ensure_ascii=False),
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
                report_json=json.dumps(self.link.report, ensure_ascii=False),
            )
        finally:
            self.op_lock.release()

    def _prepare_motion(self, req):
        if not self.op_lock.acquire(blocking=False):
            return PrepareMotionResponse(success=False, message='小车运动控制器正忙')
        try:
            self.prepared_route = None
            if req.mode not in ('path', 'goal') or req.distance != 1.0 or not req.lease_id:
                raise MotionError('仅支持带任务租约的 1 m path 或 goal')
            if self.link.stop_unconfirmed or not self.link.connected:
                raise MotionError('M65 未连接或停车未确认')
            self._set_state('PLANNING', '检查本趟行车走廊', stop_confirmed=False, allow_landing=False)

            def guard():
                if self.shutdown_event.is_set() or rospy.is_shutdown():
                    raise MotionError('节点正在退出')

            points = self.link.prepare_route(req.mode, req.distance, guard)
            self.prepared_route = (req.lease_id, time.monotonic() + 10., req.mode, points)
            self._set_state('READY', '行车走廊已校验', stop_confirmed=True)
            return PrepareMotionResponse(True, '行车走廊已校验', self.link.start.tolist(),
                                         self.link.goal.tolist(), json.dumps(self.link.report))
        except Exception as exc:
            self._set_state('IDLE', str(exc), stop_confirmed=False)
            return PrepareMotionResponse(success=False, message=str(exc))
        finally:
            self.op_lock.release()

    def _on_stop(self, _req):
        with self.state_lock:
            if self.lease_active:
                self._abort_reason = '收到 /car_motion/stop 停车指令'
        with self.op_lock:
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
        try:
            prepared = self.prepared_route
            self.prepared_route = None
            if use_prepared and (prepared is None or prepared[0] != goal.lease_id
                                 or time.monotonic() > prepared[1] or goal.distance != 1.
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
            hb_timeout = float(goal.heartbeat_timeout_s) if goal.heartbeat_timeout_s > 0 else self.default_hb_timeout
            if not (MIN_HEARTBEAT_TIMEOUT_S <= hb_timeout <= MAX_HEARTBEAT_TIMEOUT_S):
                raise MotionError('heartbeat_timeout_s 必须在 [%g, %g] 秒内' % (MIN_HEARTBEAT_TIMEOUT_S, MAX_HEARTBEAT_TIMEOUT_S))
            lease_id = str(goal.lease_id or '').strip()
            with self.state_lock:
                self.lease_active = True
                self.lease_id = lease_id
                self.lease_timeout_s = hb_timeout
                self.lease_last_at = time.monotonic()
                self._abort_reason = ''

            if not self.link.connected:
                self.link.connect(timeout=1.0)

            self._set_state('MOVING', '小车单目标跟进中（%.2f m）' % distance,
                            stop_confirmed=False, allow_landing=False)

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
                    message='小车移动中' if phase == 'MOVING' else '小车到点停稳复核中',
                ))

            kwargs = dict(prepared=prepared[2:]) if use_prepared else {}
            parked = self.link.navigate(distance, _guard, on_feedback=_feedback, **kwargs)
            self._set_state('STOPPED', '小车已到达并复核停稳', stop_confirmed=True, allow_landing=True)
            server.set_succeeded(GoToResult(
                success=True,
                state='ARRIVED',
                message='小车单目标跟进完成并停稳',
                parked_xyyaw=[float(parked[0]), float(parked[1]), float(parked[2])],
                report_json=json.dumps(self.link.report, ensure_ascii=False),
            ))
        except Exception as exc:
            err_msg = str(exc)
            rospy.logwarn('car_motion go_to 中止：%s，立即执行停车复核', err_msg)
            preempted = server.is_preempt_requested()
            confirmed, stop_msg = self._perform_stop_locked(err_msg)
            rospy.logwarn('car_motion 停车复核结果（confirmed=%s）：%s', confirmed, stop_msg)
            final_state = 'STOPPED' if confirmed else 'STOP_UNCONFIRMED'
            result = GoToResult(
                success=False,
                state=final_state,
                message='%s；%s' % (err_msg, stop_msg),
                parked_xyyaw=[0.0, 0.0, 0.0],
                report_json=json.dumps(self.link.report, ensure_ascii=False),
            )
            if preempted:
                server.set_preempted(result)
            else:
                server.set_aborted(result)
        finally:
            with self.state_lock:
                self.lease_active = False
                self.lease_id = ''
                self._abort_reason = ''
            self.op_lock.release()

    def _watchdog_loop(self):
        last_reconnect = 0.0
        while not self.shutdown_event.wait(self.status_period):
            if rospy.is_shutdown():
                return
            now = time.monotonic()
            # 1. Monitor active lease heartbeat even if main loop is blocked in a call.
            with self.state_lock:
                if self.lease_active and not self._abort_reason:
                    age = now - self.lease_last_at
                    if age > self.lease_timeout_s:
                        self._abort_reason = '任务心跳超时（%.2f s > %.2f s），触发兜底停车' % (age, self.lease_timeout_s)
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
            self.publish_status()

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
