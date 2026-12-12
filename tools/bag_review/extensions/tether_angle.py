"""Directional tilt of the endpoint chord reported by the moving-anchor node."""
import math

import numpy as np

ENDPOINTS = '/tether_winch_control/endpoints'
STATUS = '/tether_winch_control/status'


def _stamped(msg):
    # read_bag uses record time as a fallback. Only compare two actual headers.
    stamp = getattr(getattr(msg, 'header', None), 'stamp', None)
    return bool(getattr(stamp, 'sec', 0) or getattr(stamp, 'nanosec', 0))


def _delta(msg):
    # tether_winch_control/node.py publishes (car anchor, drone attachment)
    # after car interpolation to the drone stamp. Poses carry no rope attitude.
    poses = getattr(msg, 'poses', ())
    if poses and len(poses) == 2 and getattr(getattr(msg, 'header', None), 'frame_id', '') == 'map':
        anchor, attach = (p.position for p in poses)
        return attach.x-anchor.x, attach.y-anchor.y, attach.z-anchor.z
    return math.nan, math.nan, math.nan


def _match_status(report, group, status, t, distance):
    # car_controller._pair records the same math.dist as is recoverable from
    # the two poses. WinchStatus has a publication stamp, no source sequence.
    stamps, ages = [], []
    for stamp, msg in status:
        if not math.isfinite(stamp):
            continue
        stamps.append(stamp)
        ages.append(math.nan)
        value = getattr(msg, 'distance_m', math.nan)
        if (not getattr(msg, 'input_valid', False) or not _stamped(msg)
                or getattr(msg.header, 'frame_id', '') != 'map' or not math.isfinite(value) or value <= 0):
            continue
        left = np.searchsorted(t, stamp-.5)
        right = np.searchsorted(t, stamp, side='right')
        matches = np.flatnonzero(abs(distance[left:right]-value) <= 1e-9)
        if len(matches) == 1:
            ages[-1] = (stamp - t[left+matches[0]]) * 1000
    count = int(np.isfinite(ages).sum())
    report.metric(group, '启发式唯一关联的状态帧 / 全部状态帧', f'{count} / {len(stamps)}')
    if not count:
        return
    key = report.add('tether_angle.age', stamps, ages, '状态发布时间 − 端点源时间', 'ms',
                     STATUS + '.distance_m ↔ ' + ENDPOINTS)
    report.plot(group, '绞盘状态与端点的时间差', [key], unit='ms',
                note='启发式关联。对输入有效的状态，在此前 0.5 s 内查找几何距离相差 ≤10⁻⁹ m 的唯一端点帧。'
                     '缺失、多解或无源时间戳时留空。两者同源，时间差包含配对等待和发布周期，不能据此测量链路延迟。')
    report.metric(group, '关联时间差 P95', float(np.nanpercentile(ages, 95)), 'ms')


def analyze(report, rows, spec):
    """Use the shared reader's sorted timestamps in seconds from primary bag start."""
    samples = [(stamp, msg) for stamp, msg in rows.get(ENDPOINTS, ()) if math.isfinite(stamp)]
    if not samples:
        return
    group = spec['groups'][0]
    t = np.array([stamp for stamp, _ in samples])
    x, y, z = np.asarray([_delta(msg) for _, msg in samples], dtype=float).T
    horizontal = np.hypot(x, y)
    distance = np.hypot(horizontal, z)
    valid = np.isfinite(distance) & (distance > 0)
    if not valid.any():
        return
    tilt = np.where(valid, np.degrees(np.arctan2(horizontal, z)), np.nan)
    keys = [report.add('tether_angle.tilt', t, tilt, '相对 +Z 总倾角', '°', ENDPOINTS, frame='map')]
    above = valid & (z > 0)
    if above.any():
        for axis, component in (('X', x), ('Y', y)):
            angle = np.where(above, np.degrees(np.arctan2(component, z)), np.nan)
            keys.append(report.add('tether_angle.' + axis.lower() + 'z', t, angle,
                                   axis + 'Z 投影', '°', ENDPOINTS, frame='map'))
    report.plot(group, '车端出线口至机端挂点 · 总倾角与分向投影', keys, unit='°',
                note='map 系 +Z 竖直向上。机端高于车端时，XZ、YZ 投影分别向 +X、+Y 偏斜为正。'
                     '仅描述两端连线，无法推断真实绳姿、垂度或张力。')
    report.metric(group, '有效端点帧 / 全部端点帧', f'{valid.sum()} / {len(t)}')
    for p in (50, 95):
        report.metric(group, f'总倾角 P{p}', float(np.nanpercentile(tilt, p)), '°')
    report.metric(group, '总倾角峰值', float(np.nanmax(tilt)), '°')
    report.metric(group, '总倾角首次达到峰值的时刻', float(t[np.nanargmax(tilt)]), 's')
    if rows.get(STATUS):
        stamped = np.array([_stamped(msg) for _, msg in samples])
        _match_status(report, group, rows[STATUS], t, np.where(stamped & valid, distance, np.nan))
