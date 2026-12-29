"""底座被动遥测，独立于自动任务。"""
import time
from orange_gates import LIMITS

NAV = LIMITS["navigation"]
# 仅四站子进程在已核实空中接管时使用，底座不从显示日志推断控线权限。
PILOT_TAKEOVER_EXIT = 42


def require(ok, reason):
    if not ok:
        raise RuntimeError(reason)


class FeedbackUnavailable(RuntimeError):
    """只表示话题样本缺失或已过期，不表示设备回报了异常状态。"""
    def __init__(self, topic, reason='缺少反馈'):
        self.topic = topic
        super().__init__(topic + reason)


def fresh_feedback(name, msg, at, limit):
    if msg is None:
        raise FeedbackUnavailable(name)
    age = time.monotonic()-at
    if age > limit:
        raise FeedbackUnavailable(name, f'反馈过期，接收龄 {age:.4g} s，门限 {limit:g} s')
    return msg


class ReadySamples:
    """准备期一次读数。先查其余有效反馈中的明确故障，最后报告缺帧。"""
    def __init__(self, inputs):
        self.latest = inputs.latest.copy()
        self.ttl = inputs.ttl
        self.missing = None

    def get(self, name):
        at, msg = self.latest.get(name, (0., None))
        try:
            return fresh_feedback(name, msg, at, self.ttl[name])
        except FeedbackUnavailable as exc:
            if self.missing is None:
                self.missing = exc
            return None


def localized(msg, mapping):
    import json
    s = json.loads(msg.data)
    return s.get('valid') and s.get('state') == 'LOCALIZED' and s.get('map') == mapping.name


class Inputs:
    """手飞底座和 UAV 的被动反馈。飞控状态以本机接收时刻计时。"""
    def __init__(self, mapping):
        import rospy
        from geometry_msgs.msg import PoseStamped, TwistStamped
        from mavros_msgs.msg import State, ExtendedState
        from nav_msgs.msg import Odometry
        from std_msgs.msg import String, Float32, Int32
        self.mapping = mapping
        self.latest = {}
        self.subs = []
        self.ttl = {}
        self.posctl_after_offboard = False
        for name, kind, ttl in (
                ('/mavros/state', State, NAV['fcu_timeout_s']),
                ('/mavros/extended_state', ExtendedState, LIMITS['landing']['feedback_age_s']),
                ('/uav/odom', Odometry, LIMITS['localization']['odom_timeout_s']),
                ('/ugv/pose_map', PoseStamped, LIMITS['localization']['odom_timeout_s']),
                ('/ugv/twist_map', TwistStamped, LIMITS['localization']['odom_timeout_s']),
                ('/uav_reloc/status', String, LIMITS['localization']['reloc_status_s']),
                ('/rc_record/status', String, LIMITS['readiness']['connect_s']),
                ('/winch/state', String, LIMITS['winch']['status_s']),
                ('/winch/duty', Int32, LIMITS['winch']['status_s']),
                ('/winch/distance', Float32, LIMITS['winch']['status_s'])):
            if mapping is None and name.startswith(('/ugv/', '/uav_reloc/')):
                continue
            self.ttl[name] = ttl
            self.subs.append(rospy.Subscriber(name, kind, self.save, callback_args=name, queue_size=1))

    def save(self, msg, key):
        now = time.monotonic()
        if key == '/mavros/state':
            at, previous = self.latest.get(key, (0., None))
            self.posctl_after_offboard = bool(
                previous and now-at <= self.ttl[key] and previous.connected and previous.armed
                and msg.connected and msg.armed and msg.mode == 'POSCTL'
                and (previous.mode == 'OFFBOARD' or
                     (previous.mode == 'POSCTL' and self.posctl_after_offboard)))
        self.latest[key] = now, msg

    def airborne_takeover(self):
        state = self.get('/mavros/state')
        return (self.posctl_after_offboard and state.connected and state.armed and state.mode == 'POSCTL'
                and self.get('/mavros/extended_state').landed_state == 2)

    def get(self, name):
        at, msg = self.latest.get(name, (0., None))
        return fresh_feedback(name, msg, at, self.ttl[name])

    def localized(self):
        return localized(self.get('/uav_reloc/status'), self.mapping)

    def grounded(self, after):
        try:
            # 状态和接收时刻必须来自同一个样本，避免回调恰好在两次读取之间更新。
            snapshot = self.latest.copy()
            at, state = snapshot['/mavros/state']
            et, ext = snapshot['/mavros/extended_state']
        except KeyError:
            return False
        now = time.monotonic()
        return (min(at, et) > after and now-at <= self.ttl['/mavros/state']
                and now-et <= self.ttl['/mavros/extended_state']
                and state.connected and not state.armed and ext.landed_state == 1)
