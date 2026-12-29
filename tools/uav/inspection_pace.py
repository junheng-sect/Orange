"""MN 普通巡检段的参数核对和旁路计时。与 ROS 时钟、设备解耦。"""
import math


def inspection_actions(pace):
    """任务客户端与控制器必须使用同一组专用动作，T 档不启用首次进点转向。"""
    if pace.d05s2c3t:
        return ('row', 'row_timed', 'entry')
    if pace.motion:
        return ('row', 'first', 'entry')
    return ('row',) if pace.mode != 'standard' else ()


class RowEvidence:
    """以新的定位样本累计。重规划、失效或时间不连续时丢弃旧证据。"""

    def __init__(self):
        self.reset()

    def reset(self):
        self.first = self.last = None

    def update(self, stamp, valid, max_gap_s):
        if not valid or not math.isfinite(stamp) or stamp <= 0:
            self.reset()
            return
        if self.last is not None:
            if stamp == self.last:
                return
            if stamp < self.last or stamp-self.last > max_gap_s:
                self.reset()
        if self.first is None:
            self.first = stamp
        self.last = stamp

    @property
    def elapsed(self):
        return 0. if self.first is None else self.last-self.first


def pace_profile(pace, cfg=None):
    profile = dict(mode=pace.mode, level=pace.uav_level, velocity_only=pace.velocity_only, ugv_level=pace.ugv_level)
    if cfg is not None:
        profile.update(follow_max_vel=cfg.follow_max_vel, follow_max_acc=cfg.follow_max_acc)
    return profile


def row_profile(c, pace):
    """先按原 launch 折算单轴上限，再按动作缩放。"""
    v, a = c.max_vel/math.sqrt(3), c.max_acc/math.sqrt(3)
    vs, acs = pace.uav_scale, 1. if pace.velocity_only else pace.uav_scale
    profile = dict(enabled=pace.mode != 'standard', level=pace.uav_level, velocity_only=pace.velocity_only,
                   max_vel=v*vs, max_acc=a*acs, max_vel_z=min(v,c.max_vel_z)*vs, max_acc_z=min(a,c.max_acc_z)*acs)
    if pace.d05s2c3:
        # 旧规划器没有分轴档位标志。仅本实验要求显式回读，原有任务仍兼容旧版。
        profile.update(z_only=True, max_vel=v, max_acc=a)
    return profile


def verify_profiles(c, pace, get_param):
    if pace.mode == 'standard':
        return
    for key, expected in (('/uav/pace_profile', pace_profile(pace, c)),
                          ('/uav_ego/row_profile', row_profile(c, pace))):
        actual = get_param(key, {})
        if not isinstance(actual, dict) or any(type(actual.get(k)) is not type(v) or
                (not math.isclose(actual[k], v) if isinstance(v, float) else actual[k] != v)
                for k, v in expected.items()):
            raise RuntimeError(f'MN 升降档位与本趟配置不符，核对 {key}')
