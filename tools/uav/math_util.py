"""ENU 位置、FLU 杠杆，四元数按 xyzw 排列。"""
from math import atan2, cos, expm1, sin, sqrt, radians
import numpy as np


def finite(a):
    a = np.asarray(a, float)
    if not np.isfinite(a).all():
        raise ValueError("非有限值")
    return a


def xyz(p):
    return finite([p.x, p.y, p.z])


def wrap(a):
    return atan2(sin(a), cos(a))


def rz(a):
    return np.array([[cos(a), -sin(a), 0.], [sin(a), cos(a), 0.], [0., 0., 1.]])


def odom_vertical(odom_from_map_r):
    """沿 uav_odom +Z 每升高 1 m 地图高度，在 map 中的位移。"""
    up = odom_from_map_r[2]  # 逆旋转的第三列
    if not up[2] > 0:
        raise ValueError('地图与里程计竖直方向不一致')
    return finite(up / up[2])


def yaw(r):
    return atan2(r[1, 0], r[0, 0])


def rotation(q):
    if hasattr(q, 'w'):
        q = (q.x, q.y, q.z, q.w)
    q = finite(q)
    if np.linalg.norm(q) < 1e-8:
        raise ValueError("零四元数")
    x, y, z, w = q / np.linalg.norm(q)
    k = np.array([[0., -z, y], [z, 0., -x], [-y, x, 0.]])
    return np.eye(3) + 2 * (w * k + k @ k)


def reference(p, v, r, omega, lever):
    return p + r @ lever, v + r @ np.cross(omega, lever)


class Alignment:
    """同轴 ENU，仅锁定地面静止窗口的 PX4 原点补偿。航向只用于检验静止。"""
    def __init__(self, c):
        self.c, self.samples, self.t = c, [], None

    def add(self, stamp, p, a, px, ax, stationary=True):
        if self.t is not None:
            return
        c, s = self.c, self.samples
        if not stationary or (s and not 0 < stamp - s[-1][0] <= c.odom_timeout_s):
            s.clear()
        if not stationary:
            return
        s.append((stamp, p, a, px, ax))
        while len(s) > 1 and stamp - s[1][0] >= c.alignment_s:
            s.pop(0)
        if stamp - s[0][0] < c.alignment_s:
            return
        for i in (1, 3):
            points = np.array([x[i] for x in s])
            angles = np.unwrap([x[i+1] for x in s])
            if (max(np.linalg.norm(points - points.mean(0), axis=1)) > c.alignment_scatter_m
                    or np.ptp(angles) > radians(c.alignment_scatter_deg)):
                return
        self.t = np.median([x[3] - x[1] for x in s], axis=0)


class Spline:
    """非均匀三次 B 样条。用导数控制点求速度与加速度。"""
    def __init__(self, points, knots):
        p, k = finite(points), finite(knots)
        if (p.ndim != 2 or p.shape[1] != 3 or len(p) < 4 or k.shape != (len(p)+4,)
                or np.any(np.diff(k) < 0) or k[-4] <= k[3]):
            raise ValueError("无效样条")
        self.start, self.duration = k[3], k[-4] - k[3]
        self.curves = [(p, k, 3)]
        for d in (3, 2):
            span = k[d+1:-1] - k[1:-d-1]
            if np.any(span <= 0):
                raise ValueError("退化节点")
            p, k = d * np.diff(p, axis=0) / span[:, None], k[1:-1]
            self.curves.append((p, k, d-1))

    def __call__(self, elapsed):
        t = self.start + min(self.duration, max(0., elapsed))
        result = []
        for p, k, d in self.curves:
            i = min(len(p)-1, np.searchsorted(k, t, side="right")-1)
            row = p[i-d:i+1]
            for j in range(d):
                lo = k[i-d+j+1:i+1]
                w = ((t-lo) / (k[i+1:i+d-j+1]-lo))[:, None]
                row = (1-w)*row[:-1] + w*row[1:]
            result.append(row[0])
        return tuple(result)


def climb_profile(t, h, v, a):
    """非负距离的梯形或三角形速度曲线。"""
    peak = min(v, sqrt(h*a))
    if peak == 0:
        return h, 0., 0.
    ramp, coast_end = peak/a, h/peak
    left = coast_end + ramp - t
    if t < ramp:
        return a*t*t/2, a*t, a
    if t < coast_end:
        return peak*(t-ramp/2), peak, 0.
    if left > 0:
        return h-a*left*left/2, a*left, -a
    return h, 0., 0.


def limit(v, total, vertical):
    return v / max(1., np.linalg.norm(v)/total, abs(v[2])/vertical)


def brake_step(p, v, dt, c):
    new = v - limit(v, c.max_acc*dt, c.max_acc_z*dt)
    return p + (v+new)*dt/2, new


def turn(a, goal, dt, c):
    step = radians(c.yaw_rate_deg)*dt
    return wrap(a + np.clip(wrap(goal-a), -step, step))


class FollowFeed:
    """只在收到新目标时差分，断流后从零重新估速。"""
    def __init__(self, c):
        self.c, self.at, self.v = c, None, np.zeros(3)

    def update(self, now, target):
        c = self.c
        if self.at is None or not self.at < now <= self.at+c.follow_feed_gap_s:
            self.v = np.zeros(3)
        else:
            dt = now-self.at
            raw = limit((target-self.prev)/dt, c.follow_max_vel, c.max_vel_z)
            self.v = self.v - expm1(-dt/c.follow_tau_s)*(raw-self.v)
        self.prev, self.at = target.copy(), now
        return self.v


def follow_step(p, v, acc, a, target, feed, heading, dt, c):
    """对线性变化的引导速度 u，解析积分 tau * v' = u - v。"""
    tau = c.follow_tau_s
    desired = limit(feed + 2*(target-p), c.follow_max_vel, c.max_vel_z)
    guide = v + tau*acc
    slope = limit((desired-guide)/max(tau, dt), c.follow_max_acc, c.max_acc_z)
    blend, diff = -expm1(-dt/tau), acc-slope
    p = p + v*dt + .5*slope*dt**2 + diff*tau*(dt-tau*blend)
    v = v + slope*dt + diff*tau*blend
    return p, v, acc-diff*blend, turn(a, a+blend*wrap(heading-a), dt, c)


def cloud_xyz(msg, a, t, p, r, half):
    """按字段偏移、行跨度读取有填充的 PointCloud2，输出连续小端 XYZ。"""
    offsets = {f.name: f.offset for f in msg.fields if f.datatype == 7 and f.count == 1}
    keys = ['x', 'y', 'z']
    dtype = np.dtype(dict(names=keys, formats=['>f4' if msg.is_bigendian else '<f4']*3,
                          offsets=[offsets[k] for k in keys], itemsize=msg.point_step))
    data = np.ndarray((msg.height, msg.width), dtype, msg.data, strides=(msg.row_step, msg.point_step))
    points = np.column_stack([data[k].ravel() for k in keys])
    points = points[np.isfinite(points).all(axis=1)] @ a.T + t
    return np.asarray(points[np.any(np.abs((points-p) @ r) > half, axis=1)], dtype='<f4')


SHORT_LINE_MIN_S = 0.8
SHORT_LINE_MAX_VEL = 0.20
SHORT_LINE_MAX_VEL_Z = 0.15
SHORT_LINE_MAX_ACC = 0.20
SHORT_LINE_MAX_ACC_Z = 0.15


def short_line_duration(length, dz, c, *, trim=False):
    """零速端点五次曲线的时长。预估和执行共用限幅，执行按实际起点重算。"""
    if length == 0.:
        return 0.
    # s=10u³-15u⁴+6u⁵；一、二阶导数绝对值峰值为 15/8、10/√3。
    # 短段采用更温和的速度与加速度尺度并拉长最短时长，避免极短位移急推急停。
    vel, vel_z = min(c.max_vel, SHORT_LINE_MAX_VEL), min(c.max_vel_z, SHORT_LINE_MAX_VEL_Z)
    acc, acc_z = min(c.max_acc, SHORT_LINE_MAX_ACC), min(c.max_acc_z, SHORT_LINE_MAX_ACC_Z)
    # 仅通过交接核验的进点可按真实位移计算，保留最短时长与全部导数限幅。
    return max(SHORT_LINE_MIN_S, (length if trim else c.short_leg_m)/vel,
               15/8 * max(length/vel, dz/vel_z),
               sqrt(10/sqrt(3) * max(length/acc, dz/acc_z)))


def line_step(t, start, end, c, *, trim=False):
    delta = end-start
    length = np.linalg.norm(delta)
    if not length:
        return end, np.zeros(3), np.zeros(3)
    if length < c.short_leg_m:
        duration = short_line_duration(length, abs(delta[2]), c, trim=trim)
        if t >= duration:
            return end, np.zeros(3), np.zeros(3)
        u = max(0., t/duration)
        s = u**3 * (10 + u*(6*u-15))
        v = 30*u**2*(1-u)**2 / duration
        a = 60*u*(1-u)*(1-2*u) / duration**2
        return start+s*delta, v*delta, a*delta
    direction = delta/length
    z = max(abs(direction[2]), 1e-9)
    d, v, a = climb_profile(t, length, min(c.max_vel, c.max_vel_z/z),
                            min(c.max_acc, c.max_acc_z/z))
    return start+d*direction, v*direction, a*direction


def validate(c):
    c.press_policy = getattr(c, 'press_policy', 'standard')
    if c.press_policy not in ('standard', 'fast_depth'):
        raise ValueError('未知下压策略')
    if hasattr(c, 'warehouse_min_m') or hasattr(c, 'warehouse_max_m'):
        if (not hasattr(c, 'warehouse_min_m') or not hasattr(c, 'warehouse_max_m')
                or np.any(np.array(c.warehouse_min_m) >= c.warehouse_max_m)):
            raise ValueError('仓库边界无效')
    # 旧配置缺少分路下压、随动或停稳参数时，在启动时报告。
    for key in ('press_max_vz_mps', 'press_xy_mps', 'press_fast_height_m', 'press_fast_vz_mps',
                'press_fast_hold_s', 'press_slow_height_m', 'press_slow_vz_mps', 'press_slow_hold_s',
                'follow_max_vel', 'follow_max_acc', 'follow_tau_s', 'follow_feed_gap_s', 'settle_s'):
        if type(getattr(c, key, None)) not in (int, float):
            raise ValueError(f'配置项 {key} 缺失或不是数值')
    for key, val in vars(c).items():
        if key == 'press_policy':
            continue
        values = finite(val)
        if values.ndim == 0:
            if values <= 0:
                raise ValueError('配置值应为正数 ' + key)
        elif values.shape != (3,):
            raise ValueError('外参或边界需要三维向量 ' + key)
    if np.any(np.array(c.bounds_min) >= c.bounds_max) or min(c.body_half_extent) <= 0:
        raise ValueError('活动边界或机身尺寸无效')
    return c
