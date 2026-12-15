"""L3 WinchSkill: resident winch serial prewind, authority/status guard and vertical permit."""
from orange_gates import LIMITS
from orange_gates.events import refusal_code
import math
import threading
import time

import rospy
from std_msgs.msg import Bool

from .runtime import MissionAbort, is_msg_fresh


class PrewindError(RuntimeError):
    def __init__(self, code, reason):
        super().__init__(reason)
        self.code = code


def trigger_winch_prewind(duty=220, duration_sec=2.5, settle_sec=0.5,
                          check_car_stopped=True, timeout_s=LIMITS['winch']['prewind_timeout_s']):
    """Call resident /tether_winch_control/prewind serial service."""
    from tether_winch_control.srv import Prewind
    try:
        rospy.wait_for_service('/tether_winch_control/prewind', timeout=timeout_s)
    except rospy.ROSException as exc:
        raise PrewindError('0908', str(exc)) from exc
    srv = rospy.ServiceProxy('/tether_winch_control/prewind', Prewind)
    resp = srv(
        duty=int(duty),
        duration_sec=float(duration_sec),
        settle_sec=float(settle_sec),
        check_car_stopped=bool(check_car_stopped),
    )
    if not resp.success:
        code = refusal_code(resp.message, ('0910', '0911', '0912', '0913', '0914'), '0909')
        raise PrewindError(code, '绞盘串行预收失败：%s' % resp.message)
    return dict(message=resp.message, writes_sent=int(resp.writes_sent))


class WinchSkill:
    """Composable L3 client for resident tether_winch_control (never stops or disables winch)."""

    def __init__(self, anchor_mode='fixed', *, enabled=True, state=None,
                 clock=time, permit_topic='/drone_nav/vertical_test_permit',
                 subscribe=True):
        if anchor_mode not in ('fixed', 'car'):
            raise ValueError('不支持的绞盘锚点模式：%r' % (anchor_mode,))
        self.anchor_mode = anchor_mode
        self.anchor_label = '固定锚点' if anchor_mode == 'fixed' else '移动锚点'
        self.enabled = bool(enabled or anchor_mode == 'car')
        self._state = state
        self._lock = state.lock if state is not None else threading.RLock()
        self._clock = clock
        self.permit = rospy.Publisher(permit_topic, Bool, queue_size=1) if permit_topic else None

        self.status = None
        self.status_at = None
        self.owner = None
        self.start_handoffs = 0
        self.manual_recorded = False
        self.supervised_arm_wait = False
        self._sub = None

        if self.enabled:
            from tether_winch_control.ownership import Authority
            self.owner = Authority()
            self.start_handoffs = self.owner.read().get('handoffs', 0)
            if subscribe:
                from tether_winch_control.msg import WinchStatus
                self._sub = rospy.Subscriber(
                    '/tether_winch_control/status',
                    WinchStatus,
                    self.on_status,
                    queue_size=10,
                    tcp_nodelay=True,
                )

    def prewind(self, *, duty=220, duration_sec=2.5, settle_sec=0.5,
                check_car_stopped=None, timeout_s=LIMITS['winch']['prewind_timeout_s']):
        if check_car_stopped is None:
            check_car_stopped = (self.anchor_mode == 'car')
        try:
            return trigger_winch_prewind(duty=duty, duration_sec=duration_sec, settle_sec=settle_sec,
                                          check_car_stopped=check_car_stopped, timeout_s=timeout_s)
        except (RuntimeError, rospy.ROSException, rospy.ServiceException) as exc:
            callback = getattr(self._state, 'record_warning', None)
            if callback:
                callback(getattr(exc, 'code', '0909'), str(exc), source='J05', metric='prewind', actual='未确认')
            raise  # Do not assume prewind succeeded or repeat an uncertain request.

    def publish_permit(self, allow):
        if self.permit is not None:
            try:
                self.permit.publish(bool(allow))
            except rospy.ROSException:
                pass

    def _airborne(self):
        return self._state is not None and getattr(self._state, 'phase', '') in (
            'TAKEOFF', 'ROUTE', 'HOVER', 'LAND_REQUEST', 'LANDING')

    def report_problem(self, reason, gap=None):
        if self._manual():
            callback = getattr(self._state, 'record_state', None)
            if callback and not self.manual_recorded:
                callback('J17', '绞盘已手动接管')
                self.manual_recorded = True
            return
        callback = getattr(self._state, 'record_warning', None)
        if not callback:
            return
        if gap is not None or not is_msg_fresh(self.status, self.status_at, LIMITS['winch']['status_s'], clock=self._clock):
            if gap is None and self.status_at is not None:
                gap = max(self._clock.monotonic() - self.status_at,
                          rospy.Time.now().to_sec() - self.status.header.stamp.to_sec())
            callback('0902', reason, source='J15', metric='winch_status_gap', actual=gap, limit=LIMITS['winch']['status_s'], unit='s')
        else:
            msg = self.status
            fault = getattr(msg, 'fault_reason', '') or msg.communication_error or msg.reason or msg.mode
            if msg.communication_error:
                code = '0901'
            elif msg._connection_header.get('anchor_mode') != self.anchor_mode or msg.transport != 'tcp':
                code = '0903'
            elif msg.mode == 'FAULT':
                code = '0907'
            elif not msg.input_valid:
                code = '0906'
            elif not msg.enabled or msg.mode not in ('LOW', 'MID', 'HIGH'):
                code = '0904'
            else:
                code = '0905'
            callback(code, reason, source='J14' if msg.communication_error else 'J16',
                     metric='winch_controller', actual=fault,
                     detail=dict(fault_reason=fault, mode=msg.mode))

    def problem(self):
        reason = self._problem()
        if reason and self._airborne():
            self.report_problem(reason)
            return ''
        return reason

    def _manual(self):
        owner = self.owner.read()
        return owner['mode'] != 'auto' or owner.get('handoffs', 0) != self.start_handoffs

    def _problem(self):
        if not self.enabled:
            return ''
        owner = self.owner.read()
        if owner['mode'] != 'auto' or owner.get('handoffs', 0) != self.start_handoffs:
            return '绞盘已手动接管'
        msg = self.status
        if not is_msg_fresh(msg, self.status_at, LIMITS['winch']['status_s'], clock=self._clock):
            return self.anchor_label + '绞盘状态未收到、已过期或断流（%g s）' % LIMITS['winch']['status_s']
        if msg._connection_header.get('anchor_mode') != self.anchor_mode or msg.transport != 'tcp':
            return '绞盘状态来源与%s TCP 配置不一致' % self.anchor_label
        if (not msg.enabled or not msg.command_valid or not msg.input_valid
                or msg.mode not in ('LOW', 'MID', 'HIGH') or msg.communication_error
                or msg.last_send_time.to_sec() <= 0 or not math.isfinite(msg.last_sent_duty)):
            return self.anchor_label + '绞盘未就绪：%s，%s' % (msg.mode, msg.communication_error or msg.reason)
        return ''

    def on_status(self, message):
        with self._lock:
            now = self._clock.monotonic()
            elapsed = now - self.status_at if self.status_at is not None else 0.
            gap = elapsed > LIMITS['winch']['status_s']
            self.status, self.status_at = message, now
            if self._state is not None and self._state.monitor:
                why = self._problem() or (self.anchor_label + '绞盘状态曾断流' if gap else '')
                if why and (self._airborne() or self.supervised_arm_wait):
                    self.report_problem(why, elapsed if gap else None)
                elif why:
                    self._state.stop(why)
                    self.publish_permit(False)

    def require_ready(self):
        """Must be called with self._lock held when synchronized with DroneSkill state."""
        issue = self._state.issue if self._state is not None else ''
        why = issue or self._problem()
        if why:
            self.publish_permit(False)
            raise MissionAbort(why)

    def guard(self):
        with self._lock:
            if not self._airborne():
                if self.supervised_arm_wait and self._state.phase == 'WAIT_ARM' and self._problem():
                    # No authorization for a new arm edge. Do not actively revoke
                    # an in-flight permit while only waiting on the ground.
                    return
                self.require_ready()
            # This heartbeat supervises the flight loop only. It grants no winch authority.
            self.publish_permit(True)

    def close(self):
        if self._sub is not None:
            try:
                self._sub.unregister()
            except Exception:
                pass
            self._sub = None
