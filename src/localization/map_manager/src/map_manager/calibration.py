"""Stationary SE(2) ugv-map registration. Pose rows are x,y,z,yaw (radians)."""

import argparse
import fcntl
import json
import math
import os
from pathlib import Path
import tempfile
import threading
import time

import numpy as np
import yaml

from . import calib
from .site import ROOT, load_site
from .validator import extrinsic
from ugv_bridge.telemetry import Bridge, location_ok


def stationary_mean(rows):
    a = np.asarray(rows, dtype=float)
    if a.ndim != 2 or a.shape[1] != 4 or len(a) < 5 or not np.isfinite(a).all():
        raise ValueError('至少需要 5 个有效位姿样本')
    angles = a[:, 3]
    yaw = math.atan2(np.sin(angles).mean(), np.cos(angles).mean())
    residual = np.arctan2(np.sin(angles - yaw), np.cos(angles - yaw))
    span = float(np.linalg.norm(np.ptp(a[:, :3], axis=0)))
    span_deg = float(np.degrees(np.ptp(residual)))
    if span >= 0.03 or span_deg >= 2.0:
        raise ValueError('静止窗口抖动过大 %.4f m / %.2f deg' % (span, span_deg))
    xy = a[:, :2].mean(axis=0)
    return calib.se2(*xy, 0.0, math.degrees(yaw)), dict(
        samples=len(a),
        span_m=span,
        yaw_span_deg=span_deg,
        xyz_std_m=a[:, :3].std(axis=0, ddof=1).tolist(),
        yaw_std_deg=float(np.degrees(residual.std(ddof=1))),
    )


def solve_map_from_ugv_map(map_uav, uavs, ugvs, relative_xy=(0.0, 0.0), relative_yaw_deg=0.0):
    uav, dq = stationary_mean(uavs)
    ugv, cq = stationary_mean(ugvs)
    offset = calib.se2(*relative_xy, 0.0, relative_yaw_deg)
    result = map_uav @ uav @ np.linalg.inv(ugv @ offset)
    if not np.isfinite(result).all():
        raise ValueError('外参包含非有限数值')
    return dict(
        x=float(result[0, 3]), y=float(result[1, 3]), z=0.0, yaw_deg=math.degrees(calib.yaw(result))
    ), dict(uav=dq, ugv=cq)


def write_frames(path, original, ugv_id, transform):
    path = Path(path)
    data = yaml.safe_load(original)
    if not data.get('ugv') or str(data['ugv']['map_id']) != str(ugv_id):
        raise ValueError('拒绝写入不同车图')
    data['ugv']['map_from_ugv_map'] = extrinsic(transform)
    with tempfile.NamedTemporaryFile(dir=str(path.parent), mode='w', delete=False) as f:
        name = f.name
    try:
        with open(name, 'w') as f:
            yaml.safe_dump(data, f, allow_unicode=True, sort_keys=False)
            f.flush()
            os.fsync(f.fileno())
        os.chmod(name, path.stat().st_mode)
        directory = os.open(str(path.parent), os.O_RDONLY | os.O_DIRECTORY)
        try:
            fcntl.flock(directory, fcntl.LOCK_EX)
            if path.read_bytes() != original:
                raise ValueError('采集期间配置文件已变更，请重新采集')
            os.replace(name, path)
            os.fsync(directory)
        finally:
            os.close(directory)
    finally:
        if os.path.exists(name):
            os.unlink(name)


def row(p, q):
    p = [float(p[k]) for k in 'xyz']
    q = np.array([q[k] for k in 'xyzw'], dtype=float)
    norm = np.linalg.norm(q)
    if not np.isfinite(p).all() or not np.isfinite(norm) or norm < 1e-9:
        raise ValueError('位姿包含无效数值')
    x, y, z, w = q / norm
    return p + [math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))]


def collect(expected, url, duration, timeout, identity):
    import rospy
    from geometry_msgs.msg import PoseStamped
    from std_msgs.msg import String

    lock = threading.RLock()
    health, samples, last = {}, {'ugv': [], 'uav': []}, {}
    start = ugv_id = None
    failure = []

    def invalidate(reason):
        if start is not None:
            failure.append(reason)

    def check():
        now = time.monotonic()
        status = health.get('uav', {})
        if (
            status.get('valid') is not True
            or status.get('state') != 'LOCALIZED'
            or status.get('map') != expected
            or not -0.05 <= rospy.get_time() - status.get('stamp', 0) <= 2.5
            or now - health.get('receipt', 0) > 2.5
        ):
            return '等待当前无人机地图的有效重定位'
        if health.get('map_pair') != identity or health.get('floor') is None or (ugv_id is not None and health['floor'] != ugv_id):
            return '车图未知或已切换'
        if not location_ok(health.get('loc'), health.get('android_loc')):
            return '等待小车定位正常'
        return ''

    def append(side, stamp, value):
        now = time.monotonic()
        if start is None:
            return
        if not math.isfinite(stamp) or stamp <= last.get(side, 0):
            raise ValueError(side + ' 位姿时间戳异常')
        last[side] = stamp
        samples[side].append((now, value))

    def uav_status(msg):
        with lock:
            try:
                health['uav'] = json.loads(msg.data)
                health['receipt'] = time.monotonic()
                why = check()
                if why:
                    invalidate(why)
            except (ValueError, TypeError, AttributeError):
                health.pop('uav', None)
                invalidate('无人机状态异常')

    def uav_pose(msg):
        with lock:
            try:
                stamp = msg.header.stamp.to_sec()
                if msg.header.frame_id != 'uav_map' or not -0.05 <= rospy.get_time() - stamp <= 0.5:
                    raise ValueError('无人机位姿坐标系或时间异常')
                p, q = msg.pose.position, msg.pose.orientation
                append(
                    'uav',
                    stamp,
                    row({k: getattr(p, k) for k in 'xyz'}, {k: getattr(q, k) for k in 'xyzw'}),
                )
            except (TypeError, ValueError) as exc:
                invalidate(str(exc))

    def ugv_message(topic, msg, received):
        with lock:
            try:
                if topic == '/tracked_pose':
                    s = msg['header']['stamp']
                    if msg['header']['frame_id'].lstrip('/') not in ('map', 'ugv_map'):
                        raise ValueError('小车位姿坐标系异常')
                    append(
                        'ugv',
                        s['secs'] + 1e-9 * s['nsecs'],
                        row(msg['pose']['position'], msg['pose']['orientation']),
                    )
                elif topic == '/current_floormap':
                    health['map_pair'] = str(msg['mapId']), str(msg['floorId'])
                    health['floor'] = int(msg['mapId'])
                    if health['floor'] <= 0:
                        health['floor'] = None
                        raise ValueError('车图 ID 无效')
                elif topic == '/location_status':
                    health['loc'] = msg['data']
                elif topic == '/androidmsg_locationstatus':
                    health['android_loc'] = msg['data']
                elif topic == 'disconnect':
                    health.pop('floor', None)
                    health.pop('loc', None)
                    health.pop('android_loc', None)
                why = check()
                if why:
                    invalidate(why)
            except (ValueError, KeyError, TypeError) as exc:
                invalidate(str(exc))

    subs = [
        rospy.Subscriber('/uav_reloc/status', String, uav_status),
        rospy.Subscriber('/uav_reloc/pose', PoseStamped, uav_pose),
    ]
    bridge = Bridge(url, ugv_message)
    bridge.start()
    deadline = time.monotonic() + timeout
    try:
        while not rospy.is_shutdown():
            with lock:
                why = check()
                now = time.monotonic()
                if failure:
                    raise ValueError(failure[0])
                if now >= deadline:
                    raise ValueError(bridge.last_error or why or '采样超时')
                if not why and start is None:
                    start, ugv_id = now, health['floor']
                if start is not None and now - start >= duration:
                    for side, values in samples.items():
                        times = [start] + [t for t, _ in values] + [now]
                        if len(values) < 5 or max(np.diff(times)) > 0.25:
                            raise ValueError(side + ' 静止窗口中数据覆盖不足')
                    return ugv_id, {k: [v for _, v in items] for k, items in samples.items()}
            time.sleep(0.02)
        raise ValueError('标定中断')
    finally:
        bridge.stop.set()
        for sub in subs:
            sub.unregister()


def main():
    import rospy

    parser = argparse.ArgumentParser(description='车机静止同位标定，默认只预览')
    parser.add_argument('--site')
    parser.add_argument('--ugv', default=os.environ.get('UGV_HOST', 'spirit.local') + ':9090')
    parser.add_argument('--duration', type=float, default=1.0)
    parser.add_argument('--timeout', type=float, default=30.0)
    parser.add_argument('--relative-xy', nargs=2, type=float, default=(0.0, 0.0))
    parser.add_argument('--relative-yaw-deg', type=float, default=0.0)
    parser.add_argument('--write', action='store_true')
    args = parser.parse_args(rospy.myargv()[1:])
    if not (
        math.isfinite(args.duration)
        and math.isfinite(args.timeout)
        and 0 < args.duration < args.timeout
    ):
        parser.error('需要 0 < duration < timeout')
    rospy.init_node('calibrate_ugv_map', anonymous=True)
    cfg = load_site(args.site, validate_routes=False)
    if not cfg.ugv:
        parser.error('需要配置 UGV 图号和楼层')
    args.frames = ROOT / 'config/sites' / (cfg.site_id+'.yaml')
    original = args.frames.read_bytes()
    site = dict(uav_map=cfg.uav['map_id'], map_uav=calib.se2(**cfg.uav['map_from_uav_map']))
    ugv_id, samples = collect(site['uav_map'], 'ws://' + args.ugv, args.duration, args.timeout,
                              (cfg.ugv['map_id'], cfg.ugv['floor_id']))
    value, quality = solve_map_from_ugv_map(
        site['map_uav'], samples['uav'], samples['ugv'], args.relative_xy, args.relative_yaw_deg
    )
    old = cfg.ugv['map_from_ugv_map']
    delta = {k: value[k] - old[k] for k in value} if old else None
    if delta:
        delta['yaw_deg'] = (delta['yaw_deg'] + 180) % 360 - 180
    print(
        json.dumps(
            dict(
                uav_map=site['uav_map'],
                ugv_map_id=ugv_id,
                old=old,
                new=value,
                delta=delta,
                quality=quality,
            ),
            ensure_ascii=False,
            indent=2,
        )
    )
    if args.write:
        write_frames(args.frames, original, ugv_id, value)
        print('已保存。需重新校验车轨标定指纹后在地面重启底座。')
