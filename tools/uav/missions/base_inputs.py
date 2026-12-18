"""底座被动遥测，独立于自动任务。"""
import time
from orange_gates import LIMITS

NAV = LIMITS["navigation"]


def require(ok, reason):
    if not ok:
        raise RuntimeError(reason)


def fresh_feedback(name, msg, at, limit):
    require(msg is not None, name + '缺少反馈')
    age = time.monotonic()-at
    if age > limit:
        raise RuntimeError(f'{name}反馈过期，接收龄 {age:.4g} s，门限 {limit:g} s')
    return msg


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
        def save(m, key):
            self.latest[key] = time.monotonic(), m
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
            self.subs.append(rospy.Subscriber(name, kind, save, callback_args=name, queue_size=1))

    def get(self, name):
        at, msg = self.latest.get(name, (0., None))
        return fresh_feedback(name, msg, at, self.ttl[name])

    def localized(self):
        import json
        s = json.loads(self.get('/uav_reloc/status').data)
        return s.get('valid') and s.get('state') == 'LOCALIZED' and s.get('map') == self.mapping.name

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
