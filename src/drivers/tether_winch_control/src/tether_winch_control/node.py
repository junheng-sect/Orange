"""ROS adapter. Wall-clock watchdog keeps running when /clock stops."""
from contextlib import nullcontext
import json
import math
from pathlib import Path
import threading
import time

import rospy
from geometry_msgs.msg import Pose, PoseArray, PoseStamped
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage
from nav_msgs.msg import Odometry
from std_srvs.srv import SetBool, SetBoolResponse
from tether_winch_control.msg import WinchStatus

from .car_controller import CarConfig, CarController
from .controller import Config, Controller, finite_number
from .transport import make_transport
from .ownership import Authority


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
        # One startup attempt, retried until inputs and TCP are ready. Once enabled
        # (or explicitly disabled), runtime faults must never re-arm automatically.
        self.auto_enable_pending = auto_enable
        self.lock = threading.RLock()
        self.stop_event = threading.Event()
        self.authority = authority
        self.manual = bool(self.authority and self.authority.read()['mode'] != 'auto')
        self.transport = make_transport(
            transport_name, authority=self.authority,
            fallback_duty=self.controller.config.fallback_duty,
            on_error=self.on_transport_error, **dict(rospy.get_param('~tcp', {})))
        rate = finite_number(rospy.get_param('~status_rate_hz', 20.0), 'status_rate_hz')
        if not 1 <= rate <= 100:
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
        self.service = rospy.Service('~set_enabled', SetBool, self.on_enabled)
        self.thread = threading.Thread(target=self.watchdog, name='winch-watchdog', daemon=True)
        rospy.on_shutdown(self.shutdown)
        self.transport.start()
        self.thread.start()
        rospy.loginfo('Winch %s: auto_enable=%s; waiting output DUTY=%d; '
                      'no hardware feedback.', self.transport.name, auto_enable,
                      self.controller.config.fallback_duty)

    def try_startup_enable(self, now, source_now):
        if self.manual or not self.auto_enable_pending or not self.controller.status().input_valid:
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
        with self.lock:
            if self.stop_event.is_set():
                return SetBoolResponse(success=False, message='node is shutting down')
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
