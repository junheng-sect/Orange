"""ROS adapter. Wall-clock watchdog keeps running when /clock stops."""
from orange_gates import LIMITS
from orange_gates.events import refusal
WINCH = LIMITS['winch']
from contextlib import nullcontext
import json
import math
from pathlib import Path
import threading
import time

import rospy
from geometry_msgs.msg import Pose, PoseArray, PoseStamped
from mavros_msgs.msg import ExtendedState, State as MavrosState
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage
from nav_msgs.msg import Odometry
from std_srvs.srv import SetBool, SetBoolResponse
from tether_winch_control.msg import WinchStatus
from tether_winch_control.srv import Prewind, PrewindResponse

from .car_controller import CarConfig, CarController
from .controller import Config, Controller, finite_number, validate_duty
from .transport import AuthorityLostError, make_transport
from .ownership import Authority

PREWIND_DEFAULT_DUTY = 220
PREWIND_DEFAULT_DURATION_S = 2.5
PREWIND_DEFAULT_SETTLE_S = 0.5
PREWIND_RESEND_S = 0.8
PREWIND_POLL_S = 0.05


class WinchNode:
    def __init__(self, transport_name, authority):
        params = dict(rospy.get_param('~controller', {}))
        mode = rospy.get_param('~anchor_mode', 'fixed')
        if mode not in ('fixed', 'car'):
            raise ValueError('anchor_mode must be fixed or car')
        self.moving = mode == 'car'
        self.controller = CarController(CarConfig(**params)) if self.moving else Controller(Config(**params))
        auto_enable = rospy.get_param('~auto_enable', True)
        if not isinstance(auto_enable, bool):
            raise ValueError('auto_enable must be a boolean')
        self.passive_only = rospy.get_param('~passive_only', False)
        if not isinstance(self.passive_only, bool) or (self.passive_only and
                (auto_enable or self.controller.config.fallback_duty != 0)):
            raise ValueError('passive_only must be boolean; passive operation requires auto_enable=false and zero fallback')
        # One startup attempt, retried until inputs and TCP are ready. Once enabled
        # (or explicitly disabled), runtime faults must never re-arm automatically.
        self.auto_enable_pending = auto_enable
        self.lock = threading.RLock()
        self._prewind_lock = threading.Lock()
        self._prewind_active = False
        self._prewind_reason = ''
        self._fcu_state = None
        self._fcu_state_at = 0.0
        self._fcu_ext = None
        self._fcu_ext_at = 0.0
        self._car_motion_status = None
        self._car_motion_at = 0.0
        self.stop_event = threading.Event()
        self.authority = authority
        self.manual = bool(self.authority and self.authority.read()['mode'] != 'auto')
        self.transport = make_transport(
            transport_name, authority=self.authority,
            fallback_duty=self.controller.config.fallback_duty,
            on_error=self.on_transport_error, **dict({'timeout_sec': WINCH['tcp_timeout_s']}, **rospy.get_param('~tcp', {})))
        rate = finite_number(rospy.get_param('~status_rate_hz', 20.0), 'status_rate_hz')
        if not 1 <= rate <= WINCH['max_status_hz']:
            raise ValueError('status_rate_hz must be between 1 and 100')
        self.period = 1.0 / rate
        self.last_mode = None
        self.publisher = rospy.Publisher('~status', WinchStatus, queue_size=1, headers={'anchor_mode': mode})
        if self.moving:
            self.endpoint_pub = rospy.Publisher('~endpoints', PoseArray, queue_size=4)
            self.subscribers = []
            for side, prefix in (('car', '/car'), ('drone', '/drone_reloc')):
                for kind, message, callback in (('pose', PoseStamped, self.on_pose),
                                                ('status', String, self.on_status)):
                    topic = rospy.get_param('~%s_%s_topic' % (side, kind), prefix+'/'+kind)
                    self.subscribers.append(rospy.Subscriber(
                        topic, message, callback, callback_args=side, queue_size=8, tcp_nodelay=True))
            self.subscribers.append(rospy.Subscriber('/tf_static', TFMessage, self.on_static, queue_size=20))
        else:
            self.subscriber = rospy.Subscriber(
                rospy.get_param('~odom_topic', '/fastlio/odom_world'),
                Odometry, self.on_odometry, queue_size=1, tcp_nodelay=True)
        self._aux_subs = [
            rospy.Subscriber('/mavros/state', MavrosState, self._on_fcu_state, queue_size=1, tcp_nodelay=True),
            rospy.Subscriber('/mavros/extended_state', ExtendedState, self._on_fcu_ext, queue_size=1, tcp_nodelay=True),
            rospy.Subscriber('/car_motion/status', String, self._on_car_motion_status, queue_size=4, tcp_nodelay=True),
        ]
        self.service = rospy.Service('~set_enabled', SetBool, self.on_enabled)
        self.prewind_service = rospy.Service('~prewind', Prewind, self.on_prewind)
        self.thread = threading.Thread(target=self.watchdog, name='winch-watchdog', daemon=True)
        rospy.on_shutdown(self.shutdown)
        self.transport.start()
        self.thread.start()
        rospy.loginfo('Winch %s: auto_enable=%s; waiting output DUTY=%d; '
                      'no hardware feedback.', self.transport.name, auto_enable,
                      self.controller.config.fallback_duty)

    def _on_fcu_state(self, message):
        with self.lock:
            self._fcu_state = message
            self._fcu_state_at = time.monotonic()

    def _on_fcu_ext(self, message):
        with self.lock:
            self._fcu_ext = message
            self._fcu_ext_at = time.monotonic()

    def _on_car_motion_status(self, message):
        try:
            data = json.loads(message.data)
        except (ValueError, TypeError):
            data = None
        with self.lock:
            self._car_motion_status = data
            self._car_motion_at = time.monotonic()

    @staticmethod
    def _guard_rejection(message):
        error = RuntimeError(message)
        error.fault_code = '0947'
        return error

    def _check_prewind_guards(self, check_car_stopped, epoch):
        now = time.monotonic()
        if self.stop_event.is_set() or rospy.is_shutdown():
            raise RuntimeError('绞盘节点正在退出')
        if self.authority is not None:
            auth = self.authority.read()
            if auth['mode'] != 'auto' or auth.get('handoffs', 0) != epoch:
                raise AuthorityLostError('绞盘已被桌面手动接管')
        if self._fcu_state is None or now - self._fcu_state_at > WINCH['prewind_fcu_s']:
            raise self._guard_rejection('缺少新鲜的 /mavros/state，拒绝预收')
        if not self._fcu_state.connected:
            raise self._guard_rejection('飞控未连接，拒绝预收')
        if self._fcu_state.armed:
            raise self._guard_rejection('飞控已解锁，禁止预收')
        if self._fcu_ext is None or now - self._fcu_ext_at > WINCH['prewind_landed_s']:
            raise self._guard_rejection('缺少新鲜的 /mavros/extended_state，拒绝预收')
        if self._fcu_ext.landed_state != ExtendedState.LANDED_STATE_ON_GROUND:
            raise self._guard_rejection('飞控未确认着地，禁止预收')
        if check_car_stopped:
            if not isinstance(self._car_motion_status, dict) or now - self._car_motion_at > WINCH['prewind_car_s']:
                raise self._guard_rejection('缺少新鲜的 /car_motion/status，拒绝预收')
            car = self._car_motion_status
            if not car.get('online'):
                raise self._guard_rejection('小车未在线，拒绝预收')
            if car.get('state') == 'STOP_UNCONFIRMED' or not car.get('allow_landing', False):
                raise self._guard_rejection('小车停车未确认，禁止预收')
            if not car.get('drive_mode_ok'):
                raise self._guard_rejection('M65 电机锁未关闭或状态异常，拒绝预收')
            if not car.get('stopped'):
                raise self._guard_rejection('M65 小车未满足连续停稳条件，拒绝预收')

    def on_prewind(self, request):
        if self.passive_only:
            return PrewindResponse(success=False, message=refusal('0942', '被动调试绞盘禁止预收'), writes_sent=0)
        if not self._prewind_lock.acquire(blocking=False):
            return PrewindResponse(success=False, message=refusal('0942', '已有预收正在执行'), writes_sent=0)
        writes = 0
        was_enabled = False
        authority_lost = False
        paused = False
        zero_sent = False
        try:
            duty = int(request.duty) if request.duty else PREWIND_DEFAULT_DUTY
            validate_duty(duty, 'prewind.duty')
            if duty <= 0:
                raise ValueError('prewind duty 必须大于 0')
            duration = float(request.duration_sec) if request.duration_sec else PREWIND_DEFAULT_DURATION_S
            if not (0.0 < duration <= WINCH['prewind_duration_s']):
                raise ValueError('prewind duration_sec 必须在 (0, 10] 秒内')
            settle = float(request.settle_sec) if request.settle_sec > 0 else (
                PREWIND_DEFAULT_SETTLE_S if request.settle_sec == 0 else -1.0)
            if not (0.0 <= settle <= WINCH['prewind_settle_s']):
                raise ValueError('prewind settle_sec 必须在 [0, 5] 秒内')
            check_car = self.moving or bool(request.check_car_stopped)

            with self.lock:
                epoch = self.authority.read().get('handoffs', 0) if self.authority is not None else 0
                self._check_prewind_guards(check_car, epoch)
                cur = self.controller.status()
                if cur.mode == 'FAULT':
                    raise RuntimeError('绞盘处于 FAULT 锁存状态，禁止预收：' + cur.reason)
                if cur.mode in ('MID', 'HIGH'):
                    raise RuntimeError('绞盘正在自动收线，禁止预收')
                was_enabled = bool(cur.enabled)
                if was_enabled:
                    self.controller.disable()
                self._prewind_active = True
                self._prewind_reason = 'prewind active (DUTY=%d)' % duty
                self.publish_status()

            self.transport.pause_auto()
            paused = True

            end_at = time.monotonic() + duration
            next_send = 0.0
            while True:
                now = time.monotonic()
                with self.lock:
                    self._check_prewind_guards(check_car, epoch)
                if now >= end_at:
                    break
                if now >= next_send:
                    self.transport.send_prewind_duty(duty, self.authority, epoch)
                    writes += 1
                    next_send = now + PREWIND_RESEND_S
                remaining = min(PREWIND_POLL_S, end_at - time.monotonic())
                if remaining > 0:
                    time.sleep(remaining)

            with self.lock:
                self._check_prewind_guards(check_car, epoch)
            self.transport.send_prewind_duty(self.controller.config.fallback_duty, self.authority, epoch)
            writes += 1
            zero_sent = True

            settle_end = time.monotonic() + settle
            while time.monotonic() < settle_end:
                with self.lock:
                    self._check_prewind_guards(check_car, epoch)
                remaining = min(PREWIND_POLL_S, settle_end - time.monotonic())
                if remaining > 0:
                    time.sleep(remaining)

            return PrewindResponse(
                success=True,
                message='预收完成（DUTY=%d，持续 %.2fs，已回零并静置 %.2fs）' % (duty, duration, settle),
                writes_sent=writes,
            )
        except AuthorityLostError as exc:
            authority_lost = True
            return PrewindResponse(success=False, message=refusal('0960', str(exc)), writes_sent=writes)
        except (ValueError, RuntimeError, OSError) as exc:
            code = ('0961' if isinstance(exc, OSError) else
                    '0942' if isinstance(exc, ValueError) else getattr(exc, 'fault_code', '0957'))
            return PrewindResponse(success=False, message=refusal(code, str(exc)), writes_sent=writes)
        finally:
            if paused and not authority_lost and not zero_sent:
                try:
                    cur_auth = self.authority.read() if self.authority is not None else None
                    if cur_auth is None or cur_auth['mode'] == 'auto':
                        self.transport.send_prewind_duty(
                            self.controller.config.fallback_duty, self.authority,
                            cur_auth.get('handoffs', 0) if cur_auth is not None else None)
                except (AuthorityLostError, OSError):
                    pass
            with self.lock:
                self._prewind_active = False
                self._prewind_reason = ''
                if paused:
                    self.transport.resume_auto()
                if was_enabled and not authority_lost and not self.manual and not self.stop_event.is_set():
                    if self.transport.prepare_enable():
                        self.controller.enable(time.monotonic(), rospy.get_time())
                if not self.stop_event.is_set():
                    self.transport.update(self.controller.status(), time.monotonic())
                    self.publish_status()
            self._prewind_lock.release()

    def try_startup_enable(self, now, source_now):
        if self.manual or self._prewind_active or not self.auto_enable_pending or not self.controller.status().input_valid:
            return
        if not self.transport.prepare_enable():
            if self.moving and self.controller.mode == 'DISABLED':
                self.controller.reason = 'waiting for successful TCP fallback send'
            return
        success, reason = self.controller.enable(now, source_now)
        if success:
            self.auto_enable_pending = False
            rospy.loginfo('Winch startup automatic control enabled: %s', reason)

    def on_transport_error(self, reason):
        with self.lock:
            if not self.stop_event.is_set():
                if self.moving and self.auto_enable_pending and self.controller.mode == 'DISABLED':
                    self.controller.reason = 'waiting for TCP fallback send: ' + reason
                    rospy.logwarn('%s', self.controller.reason)
                else:
                    self.controller.trip(reason)
                    rospy.logerr('%s; automatic control latched FAULT', reason)
                self.transport.update(self.controller.status(), time.monotonic())

    def on_pose(self, msg, side):
        with self.lock:
            if self.stop_event.is_set():
                return
            p, q = msg.pose.position, msg.pose.orientation
            now = time.monotonic()
            pairs = self.controller.observe_pose(
                side, msg.header.stamp.to_sec(), (p.x, p.y, p.z), (q.x, q.y, q.z, q.w),
                msg.header.frame_id, now, rospy.get_time())
            self.transport.update(self.controller.status(), now)
            for stamp, anchor, attach in pairs or ():
                endpoints = PoseArray()
                endpoints.header.stamp = rospy.Time.from_sec(stamp)
                endpoints.header.frame_id = 'map'
                for point in (anchor, attach):
                    pose = Pose()
                    pose.position.x, pose.position.y, pose.position.z = point
                    pose.orientation.w = 1.
                    endpoints.poses.append(pose)
                self.endpoint_pub.publish(endpoints)

    def on_status(self, msg, side):
        with self.lock:
            if self.stop_event.is_set():
                return
            try:
                data = json.loads(msg.data)
            except ValueError:
                data = {}
            now = time.monotonic()
            self.controller.observe_status(side, data, now, rospy.get_time())
            self.transport.update(self.controller.status(), now)

    def on_static(self, msg):
        with self.lock:
            if self.stop_event.is_set():
                return
            for edge in msg.transforms:
                if edge.header.frame_id == 'map':
                    t,q = edge.transform.translation,edge.transform.rotation
                    self.controller.transform(edge.child_frame_id,(t.x,t.y,t.z),(q.x,q.y,q.z,q.w))
            self.transport.update(self.controller.status(), time.monotonic())

    def on_odometry(self, message):
        with self.lock:
            if self.stop_event.is_set():
                return
            p, q = message.pose.pose.position, message.pose.pose.orientation
            now = time.monotonic()
            status = self.controller.observe(
                message.header.stamp.to_sec(), (p.x, p.y, p.z), (q.x, q.y, q.z, q.w),
                message.header.frame_id, message.child_frame_id, now, rospy.get_time())
            self.transport.update(status, now)

    def on_enabled(self, request):
        if self.passive_only and request.data:
            return SetBoolResponse(success=False, message='被动调试绞盘禁止使能')
        with self.lock:
            if self.stop_event.is_set():
                return SetBoolResponse(success=False, message='node is shutting down')
            if self._prewind_active:
                return SetBoolResponse(success=False, message='绞盘正在执行预收')
            now, source_now = time.monotonic(), rospy.get_time()
            if self.authority and self.authority.read()['mode'] != 'auto':
                return SetBoolResponse(success=False, message='绞盘已交给手动控制')
            if request.data:
                if not self.transport.prepare_enable():
                    return SetBoolResponse(success=False,
                                           message='need successful TCP fallback send before enable')
                success, reason = self.controller.enable(now, source_now)
                if success:
                    self.auto_enable_pending = False
            else:
                self.auto_enable_pending = False
                self.controller.disable()
                success, reason = True, 'disabled; fallback queued, hardware execution unconfirmed'
            self.transport.update(self.controller.status(), now)
            self.publish_status()
            return SetBoolResponse(success=success, message=reason)

    def publish_status(self):
        state = self.controller.status()
        message = WinchStatus()
        message.header.stamp = rospy.Time.now()
        message.header.frame_id = self.controller.config.frame_id
        message.mode, message.enabled = state.mode, state.enabled
        message.input_valid, message.reason = state.input_valid, state.reason
        message.distance_m = state.distance_m if state.distance_m is not None else math.nan
        message.radial_velocity_mps = (state.radial_velocity_mps
                                       if state.radial_velocity_mps is not None else math.nan)
        message.command_valid = state.target_duty is not None
        message.target_duty = state.target_duty if message.command_valid else math.nan
        if self.manual:
            message.mode, message.reason = 'MANUAL', '绞盘已手动接管，请飞手接管'
            message.enabled = message.command_valid = False
            message.target_duty = math.nan
        elif self._prewind_active:
            message.mode = 'PREWIND'
            message.reason = self._prewind_reason or 'prewind in progress'
            message.enabled = message.command_valid = False
            message.target_duty = math.nan
        message.transport = self.transport.name
        message.hardware_feedback_valid = False
        message.applied_duty = math.nan
        network = self.transport.snapshot()
        message.last_sent_duty = network['last_sent_duty']
        message.last_send_time = rospy.Time.from_sec(network['last_send_time'])
        message.communication_error = network['communication_error']
        self.publisher.publish(message)
        if state.mode != self.last_mode:
            rospy.loginfo('Winch %s: %s (target duty: %s)', state.mode, state.reason,
                          state.target_duty)
            self.last_mode = state.mode

    def check_authority(self):
        if not self.authority:
            return
        state = self.authority.read()
        self.manual = state['mode'] != 'auto'
        if not self.manual:
            return
        self.auto_enable_pending = False
        self.controller.disable()
        if state['mode'] != 'restoring':
            return
        with self.authority.locked(exclusive=True) as current:
            if current != state:
                return
            try:
                if (time.monotonic() >= current['until'] or
                        Path('/proc/sys/kernel/random/boot_id').read_text().strip() != current['boot']):
                    raise ValueError('恢复请求已过期')
                if current.get('endpoint') and tuple(current['endpoint']) != self.transport.address:
                    raise ValueError('自动节点与手动绞盘地址不同')
                if self.passive_only:
                    raise ValueError('被动调试绞盘禁止恢复自动收线')
                if not self.controller.status().input_valid:
                    raise ValueError('定位或锚点输入未就绪：' + self.controller.status().reason)
                self.transport.restore_zero()
                if not self.transport.prepare_enable():
                    raise ValueError('板端 TCP 尚未就绪')
                ok, reason = self.controller.enable(time.monotonic(), rospy.get_time())
                if not ok:
                    raise ValueError(reason)
            except (ValueError, OSError) as error:
                self.controller.disable()
                self.authority.change(current, 'manual', current['token'], str(error))
                return
            self.authority.change(current, 'auto', '')
            self.manual = False

    def watchdog(self):
        while not self.stop_event.wait(self.period):
            if rospy.is_shutdown():
                return
            with self.lock:
                now = time.monotonic()
                source_now = rospy.get_time()
                self.controller.tick(now, source_now)
                self.check_authority()
                self.try_startup_enable(now, source_now)
                self.transport.update(self.controller.status(), now)
                self.publish_status()

    def shutdown(self):
        with self.lock:
            if self.stop_event.is_set():
                return
            self.stop_event.set()
        with self.lock:
            self.controller.disable()
            self.transport.update(self.controller.status(), time.monotonic())
        self.transport.close()
        if self.transport.name == 'tcp':
            result = self.transport.snapshot()
            if result['communication_error']:
                rospy.logerr('Final fallback TCP write unconfirmed: %s', result['communication_error'])
            elif self.transport.final_written:
                rospy.loginfo('Final TCP write DUTY=%s (no hardware feedback)', result['last_sent_duty'])
        if threading.current_thread() is not self.thread:
            self.thread.join(timeout=1.0)


def main():
    rospy.init_node('tether_winch_control')
    transport = rospy.get_param('~transport', 'tcp')
    authority = Authority() if transport == 'tcp' else None
    with authority.controller_session() if authority else nullcontext():
        try:
            node = WinchNode(transport, authority)
        except (ValueError, TypeError) as error:
            rospy.logfatal('Invalid winch configuration: %s', error)
            raise SystemExit(2)
        try:
            rospy.spin()
        finally:
            node.shutdown()
