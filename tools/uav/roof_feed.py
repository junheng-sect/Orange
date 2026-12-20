"""车顶随动。tf_bridge 的车姿、线速度和转轴均在 map，戳为板端接收时刻。"""
from collections import deque
from math import expm1

import numpy as np

from math_util import odom_vertical, rotation, rz, xyz, yaw
from orange_gates import LIMITS
from trip_progress import WarningLog

FOLLOW = LIMITS['follow']


class RoofFeed:
    def __init__(self, warn):
        self.warnings = WarningLog(warn)
        self.clear()

    def clear(self):
        self.pose = self.ugv_z = None
        self.wheels = deque(maxlen=64)
        self.skew_since = None
        self.reset()

    def reset(self):
        self.position = self.stamp = None
        self.remaining = np.zeros(2)

    def receive(self, msg, key, now):
        stamp = msg.header.stamp.to_sec()
        try:
            if msg.header.frame_id != 'map' or not self.fresh(now, stamp):
                return
            if key == '/ugv/pose_map':
                if self.pose is None or stamp > self.pose[0]:
                    position = xyz(msg.pose.position)
                    self.pose = stamp, position[:2], yaw(rotation(msg.pose.orientation))
                    self.ugv_z = position[2]
            elif key == '/ugv/twist_map' and (not self.wheels or stamp > self.wheels[-1][0]):
                twist = msg.twist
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
        return self.ugv_z is not None and self._pair(now, warn=False) is not None

    def predict(self, now, offset):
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

    def project(self, xy, target_z, roof_z, odom_from_map):
        # 只有车顶偏置随车头旋转。里程计竖直方向的投影不计入转动臂和切向速度。
        r, t = odom_from_map
        roof = np.array([*xy, self.ugv_z + roof_z])
        target_map = roof + (target_z-roof_z) * odom_vertical(r)
        return r @ target_map + t, target_map

    def sample_relative(self, now, dt, offset_xyz, roof_z, odom_from_map):
        live = self.predict(now, offset_xyz[:2])
        if live is None or self.ugv_z is None:
            self.reset()
            return None
        stamp, xy, speed, heading = live
        self._sample(dt, stamp, xy, speed)
        target, target_map = self.project(self.position, offset_xyz[2], roof_z, odom_from_map)
        feed = odom_from_map[0][:, :2] @ speed
        if not np.isfinite(target).all() or not np.isfinite(feed).all():
            self.warnings.warn('车顶位置或前馈变换非有限', 'FOLLOWING')
            self.reset()
            return None
        return target, feed, target_map, heading

    def _sample(self, dt, stamp, xy, speed):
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
