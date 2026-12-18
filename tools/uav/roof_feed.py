"""车顶随动。car_bridge_simple 的车姿、线速度和转轴均在 map，戳为板端接收时刻。"""
from collections import deque
from math import expm1

import numpy as np

from math_util import rotation, rz, xyz, yaw
from roof_trip import OFFSET as TEST6_OFFSET
from orange_gates import LIMITS
from trip_progress import WarningLog

FOLLOW = LIMITS['follow']
OFFSET_TOPIC = '/uav/_test5/roof_offset'


class RoofFeed:
    def __init__(self, warn):
        self.warnings = WarningLog(warn)
        self.offset = self.pose = self.frame = self.car_z = None
        self.wheels = deque(maxlen=64)
        self.skew_since = None
        self.blocked = False
        self.reset()

    def reset(self):
        self.position = self.stamp = None
        self.remaining = np.zeros(2)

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
                    position = xyz(msg.pose.position)
                    self.pose = stamp, position[:2], yaw(rotation(msg.pose.orientation))
                    self.car_z = position[2]
            elif msg.child_frame_id == 'map' and (not self.wheels or stamp > self.wheels[-1][0]):
                twist = msg.twist.twist
                self.wheels.append((stamp, xyz(twist.linear)[:2], xyz(twist.angular)[2]))
            if self.pose and self.wheels:
                if abs(self.pose[0]-self.wheels[-1][0]) <= FOLLOW['head_skew_s']:
                    self.skew_since = None
                elif self.skew_since is None:
                    self.skew_since = now
        except ValueError as exc:
            self.warnings.warn(key + ' ' + str(exc), 'FOLLOWING')

    @staticmethod
    def fresh(now, stamp):
        return (stamp > 0 and -LIMITS['localization']['future_s'] <= now-stamp
                <= FOLLOW['pose_age_s'])

    def _pair(self, now, warn):
        if not self.pose or not self.wheels:
            return None
        stamp, last = self.pose[0], self.wheels[-1][0]
        for name, at in (('pose', stamp), ('odom', last)):
            if not self.fresh(now, at):
                if not warn:
                    return None
                label = '车姿反馈过期' if name == 'pose' else '轮速反馈过期'
                self.warnings.warn(label, 'FOLLOWING', metric=name+'_age',
                                   actual=now-at, limit=FOLLOW['pose_age_s'], unit='s')
                return None
        if self.skew_since is not None and now-self.skew_since >= FOLLOW['head_skew_duration_s']:
            if not warn:
                return None
            self.warnings.warn('最新车姿与轮速持续错时', 'FOLLOWING', metric='head_skew_duration',
                               actual=now-self.skew_since, limit=FOLLOW['head_skew_duration_s'], unit='s')
            return None
        # 在车姿时刻找历史轮速。不能拿最新轮速回填整段，尤其在刚停车时。
        paired = min(self.wheels, key=lambda row: abs(row[0]-stamp))
        skew = abs(paired[0]-stamp)
        if skew > FOLLOW['pose_twist_skew_s']:
            if not warn:
                return None
            self.warnings.warn('车姿与轮速配对失败', 'FOLLOWING', metric='pose_twist_skew',
                               actual=skew, limit=FOLLOW['pose_twist_skew_s'], unit='s')
            return None
        return paired

    def ready(self, now):
        return self.car_z is not None and self._pair(now, warn=False) is not None

    def predict(self, now, offset_xy=None):
        live = self._prediction(now, self.offset if offset_xy is None else offset_xy)
        return None if live is None else live[:3]

    def _prediction(self, now, offset):
        paired = self._pair(now, warn=True) if offset is not None else None
        if paired is None:
            return None
        stamp, xy, heading = self.pose
        _, velocity, omega = self.wheels[-1]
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
        arm = rz(heading)[:2, :2] @ offset
        # 基座速度已经在 map，只有车体系偏置需要旋转。
        return stamp, xy+arm, velocity + omega*np.array([-arm[1], arm[0]]), heading

    def sample(self, now, dt):
        live = self.predict(now)
        if live is None or self.frame is None:
            self.reset()
            return None
        sample = self._sample(dt, *live, *self.frame)
        return None if sample is None else sample[:2]

    def sample_relative(self, now, dt, offset_xyz, odom_from_map):
        live = self._prediction(now, offset_xyz[:2])
        if live is None or self.car_z is None:
            self.reset()
            return None
        sample = self._sample(dt, *live[:3], *odom_from_map, self.car_z + offset_xyz[2])
        return None if sample is None else (*sample, live[3])

    def _sample(self, dt, stamp, xy, speed, r, t, height):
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
        target_map = np.array([*self.position, height])
        target, feed = r @ target_map+t, r[:, :2] @ speed
        if not np.isfinite(target).all() or not np.isfinite(feed).all():
            self.warnings.warn('车顶位置或前馈变换非有限', 'FOLLOWING')
            self.reset()
            return None
        return target, feed, target_map
