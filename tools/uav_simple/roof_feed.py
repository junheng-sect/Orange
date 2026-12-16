"""test5、test6 车顶随动。car_bridge_simple 的车姿、线速度和转轴均在 map，戳为板端接收时刻。"""
from collections import deque
from math import expm1

import numpy as np

from math_util import rotation, rz, xyz, yaw
from roof_trip import OFFSET as TEST6_OFFSET
from orange_gates import LIMITS
from orange_gates.events import WarnTracker, format_warning

FOLLOW = LIMITS['follow']
OFFSET_TOPIC = '/uav/_test5/roof_offset'


class RoofFeed:
    def __init__(self, warn):
        self.warn, self.warnings = warn, WarnTracker()
        self.offset = self.pose = self.frame = None
        self.wheels = deque(maxlen=64)
        self.skew_since = None
        self.blocked = False
        self.reset()

    def reset(self):
        self.position = self.stamp = None
        self.remaining = np.zeros(2)

    def warn_sample(self, code, reason, source, **values):
        if self.warnings.record(code, reason, 'FOLLOWING', source=source, **values):
            self.warn(format_warning(code, reason, source=source, **values))

    def receive(self, msg, key, now):
        stamp = msg.header.stamp.to_sec()
        try:
            if key in (OFFSET_TOPIC, TEST6_OFFSET):
                if msg.header.frame_id == 'car_base' and self.offset is None:
                    self.offset = xyz(msg.vector)[:2]
                return
            if msg.header.frame_id != 'map' or not self.fresh(now, stamp):
                return
            if key == '/car/pose':
                if self.pose is None or stamp > self.pose[0]:
                    self.pose = stamp, xyz(msg.pose.position)[:2], yaw(rotation(msg.pose.orientation))
            elif msg.child_frame_id == 'map' and (not self.wheels or stamp > self.wheels[-1][0]):
                twist = msg.twist.twist
                self.wheels.append((stamp, xyz(twist.linear)[:2], xyz(twist.angular)[2]))
            if self.pose and self.wheels:
                if abs(self.pose[0]-self.wheels[-1][0]) <= FOLLOW['head_skew_s']:
                    self.skew_since = None
                elif self.skew_since is None:
                    self.skew_since = now
        except ValueError as exc:
            self.warn_sample('0132', key + ' ' + str(exc), 'F24')

    @staticmethod
    def fresh(now, stamp):
        return (stamp > 0 and -LIMITS['localization']['future_s'] <= now-stamp
                <= FOLLOW['pose_age_s'])

    def predict(self, now):
        if self.offset is None or not self.pose or not self.wheels:
            return None
        stamp, xy, heading = self.pose
        last, velocity, omega = self.wheels[-1]
        for name, at in (('pose', stamp), ('odom', last)):
            if not self.fresh(now, at):
                self.warn_sample('0128', '车桥反馈过期', 'F21', metric=name+'_age',
                                 actual=now-at, limit=FOLLOW['pose_age_s'], unit='s')
                return None
        if self.skew_since is not None and now-self.skew_since >= FOLLOW['head_skew_duration_s']:
            self.warn_sample('0131', '最新车姿与轮速持续错时', 'F23', metric='head_skew_duration',
                             actual=now-self.skew_since, limit=FOLLOW['head_skew_duration_s'], unit='s')
            return None
        # 在车姿时刻找历史轮速。不能拿最新轮速回填整段，尤其在刚停车时。
        paired = min(self.wheels, key=lambda row: abs(row[0]-stamp))
        skew = abs(paired[0]-stamp)
        if skew > FOLLOW['pose_twist_skew_s']:
            self.warn_sample('0130', '车姿与轮速配对失败', 'F22', metric='pose_twist_skew',
                             actual=skew, limit=FOLLOW['pose_twist_skew_s'], unit='s')
            return None
        cursor = stamp
        _, v, w = paired
        for at, speed, rate in self.wheels:
            if at <= stamp:
                if stamp-at <= FOLLOW['pose_twist_skew_s']:
                    v, w = speed, rate
                continue
            if at > now:
                break
            xy, heading = xy + v*(at-cursor), heading + w*(at-cursor)
            cursor, v, w = at, speed, rate
        xy, heading = xy + v*(now-cursor), heading + w*(now-cursor)
        arm = rz(heading)[:2, :2] @ self.offset
        # 基座速度已经在 map，只有车体系偏置需要旋转。
        return stamp, xy+arm, velocity + omega*np.array([-arm[1], arm[0]])

    def sample(self, now, dt):
        live = self.predict(now)
        if live is None or self.frame is None:
            self.reset()
            return None
        stamp, xy, speed = live
        # 与旧 shaped-pva 的 RoofEstimate 相同，每个车姿只注入一次位置修正。
        if self.position is None:
            self.position = xy
        else:
            self.position = self.position + speed*dt
            if stamp != self.stamp:
                self.remaining = xy-self.position
            correction = -expm1(-dt/.10)*self.remaining
            self.remaining -= correction
            self.position += correction
        self.stamp = stamp
        r, t, height = self.frame
        target, feed = r @ np.array([*self.position, height])+t, r[:, :2] @ speed
        if not np.isfinite(target).all() or not np.isfinite(feed).all():
            self.warn_sample('0132', '车顶位置或前馈变换非有限', 'F24')
            self.reset()
            return None
        return target, feed
