"""Reusable M65 map-frame link and motion safety checks for the resident car_motion node."""
from orange_gates import LIMITS, DIGEST
from orange_gates.events import ClearanceStop, WarnTracker, fault_event, format_warning, measurement, record_state
from orange_gates.policy import PNC_FAULTS, PNC_HOLDS
import json
import logging
import math
import threading
import time

import numpy as np

from car_bridge.calib import pose_xyyaw
from car_bridge.node import location_ok

from . import orange_path, scan_track, track

POSE, ODOM, NAV = '/tracked_pose', '/raw_odom', '/navigation_status'
GOAL, STOP, PLAN = '/move_base_simple/goal', '/navi_stop', '/get_plan_movebase'
CUSTOM_PATH = '/custom_path'
PATH_SPEED_MPS = 0.15
PATH_YAW_RADPS = 0.40
SCAN, GRID, FLOOR = '/scan', '/map', '/current_floormap'
LOC, ANDROID_LOC = '/location_status', '/androidmsg_locationstatus'
TASK = '/androidmsg_navigationstatus'
DRIVER = '/driver_info'
MAX_GAP = LIMITS['car']['feedback_gap_s']
SCAN_GAP = LIMITS['car']['scan_timeout_s']
REST_S = LIMITS['car']['stopped_s']
YAW_LIMIT = math.radians(LIMITS['car']['yaw_deg'])
CORRIDOR_X_PAD = LIMITS['car']['corridor_pad_m']
CORRIDOR_Y_LIMIT = LIMITS['car']['corridor_y_m']
PLAN_LATERAL_LIMIT = LIMITS['car']['plan_lateral_m']
PLAN_REVERSE_LIMIT = LIMITS['car']['plan_reverse_m']
PLAN_LENGTH_RATIO = LIMITS['car']['plan_length_ratio']
PLAN_LENGTH_SLACK = LIMITS['car']['plan_length_slack_m']
PLAN_CHORD_MIN = LIMITS['car']['plan_chord_m']
MIN_DISTANCE_M = LIMITS['car']['min_distance_m']
APPROACH_MODES = ('track_start', 'scan_start')
FIXED_MODES = ('track_lap', 'scan_transfer')
SCAN_MODES = ('scan_start', 'scan_transfer')
TRACK_MODES = APPROACH_MODES + FIXED_MODES
LAP_TIMEOUT_S = LIMITS['car']['lap_timeout_s']
LAP_CROSS_LIMIT = LIMITS['car']['lap_cross_m']
LAP_YAW_LIMIT = math.radians(LIMITS['car']['lap_yaw_deg'])
CORRECTION_TIMEOUT_S = LIMITS['car']['correction_timeout_s']


class MotionError(RuntimeError):
    pass


class CarClearanceStop(MotionError, ClearanceStop):
    """A verified obstacle in the swept volume. Distinct from missing input."""


def track_for_mode(mode):
    return scan_track if mode in SCAN_MODES else track


def prepared_distance(mode):
    return track_for_mode(mode).LENGTH if mode in TRACK_MODES else 1.


def require(ok, reason):
    if not ok:
        raise MotionError(reason)


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def rotate(xy, yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return np.asarray(xy) @ np.array([[c, s], [-s, c]])


def forward(start, distance):
    return (*tuple(start[:2] + rotate([distance, 0.0], start[2])), start[2])


def pose_msg(p):
    return dict(
        header=dict(frame_id='map'),
        pose=dict(
            position=dict(x=float(p[0]), y=float(p[1]), z=0.0),
            orientation=dict(x=0.0, y=0.0, z=math.sin(p[2] / 2.0), w=math.cos(p[2] / 2.0)),
        ),
    )


def straight_path(start, goal):
    return np.linspace(start[:2], goal[:2], 31)


def custom_path_msg(points, yaw):
    headings = np.broadcast_to(yaw, (len(points),))
    return dict(poseEntrys=[
        dict(position=dict(x=float(x), y=float(y), z=0.), orientation=pose_msg((x, y, a))['pose']['orientation'],
             point_id='', session_id='', point_name='',
             point_line_speed=PATH_SPEED_MPS, point_angular_speed=PATH_YAW_RADPS)
        for (x, y), a in zip(points, headings)
    ])


def same_path(expected, actual):
    fields = (('position', 'xyz'), ('orientation', 'xyzw'))
    a, b = expected['poseEntrys'], actual.get('poseEntrys', [])
    if len(a) != len(b):
        return False
    try:
        for one, two in zip(a, b):
            for group, axes in fields:
                if any(not math.isclose(one[group][axis], two[group][axis], abs_tol=1e-7) for axis in axes):
                    return False
            if any(not math.isclose(one[key], two[key], abs_tol=1e-7)
                   for key in ('point_line_speed', 'point_angular_speed')):
                return False
            if any(one[key] != two[key] for key in ('point_id', 'session_id', 'point_name')):
                return False
    except (TypeError, KeyError):
        return False
    return True


def validate_distance(distance):
    if isinstance(distance, bool) or not isinstance(distance, (int, float)) or not math.isfinite(distance):
        raise MotionError('前进距离须为有限数值')
    if float(distance) < MIN_DISTANCE_M:
        raise MotionError('前进距离须不小于 %g m' % MIN_DISTANCE_M)
    return float(distance)


def check_corridor(start, pose, distance):
    x, y = rotate(np.subtract(pose[:2], start[:2]), -start[2])
    require(
        -CORRIDOR_X_PAD <= x <= distance + CORRIDOR_X_PAD
        and abs(y) <= CORRIDOR_Y_LIMIT
        and abs(wrap(pose[2] - start[2])) <= YAW_LIMIT,
        '小车偏离已核验的 %g m 走廊或车头方向' % distance,
    )
    return x


def path_points(reply, start, goal, record=None):
    raw = reply.get('path') if isinstance(reply, dict) else None
    require(
        isinstance(raw, list)
        and 2 <= len(raw) <= LIMITS['car']['path_points']
        and all(p.get('header', {}).get('frame_id', '').strip('/') in ('', 'map') for p in raw),
        '厂家未返回 map 直达路径',
    )
    for item in raw:
        q = item['pose'].get('orientation', {})
        if any(q.get(k, 0.0) for k in ('x', 'y', 'z')):
            require(abs(wrap(pose_xyyaw(item)[2] - start[2])) <= YAW_LIMIT, '厂家规划姿态需要明显转向')
    pts = np.array([[p['pose']['position'][k] for k in ('x', 'y')] for p in raw], float)
    if record is not None and np.isfinite(pts).all():
        record['path_map_xy'] = pts.tolist()
    require(
        np.isfinite(pts).all()
        and np.linalg.norm(pts[0] - start[:2]) <= LIMITS['car']['path_endpoint_m']
        and np.linalg.norm(pts[-1] - goal[:2]) <= LIMITS['car']['path_endpoint_m'],
        '规划端点与起终点不匹配',
    )
    pts = np.vstack([start[:2], pts, goal[:2]])
    local = rotate(pts - start[:2], -start[2])
    ds = np.linalg.norm(np.diff(pts, axis=0), axis=1)
    direct_length = np.linalg.norm(np.subtract(goal[:2], start[:2]))
    length = float(ds.sum())
    lateral = float(np.max(np.abs(local[:, 1])))
    reverse = float((np.maximum.accumulate(local[:, 0]) - local[:, 0]).max())
    if record is not None:
        record.update(length_m=length, direct_m=float(direct_length), lateral_m=lateral, backtrack_m=reverse)
    length_limit = max(PLAN_LENGTH_RATIO * direct_length, direct_length + PLAN_LENGTH_SLACK)
    require(
        length <= length_limit and lateral <= PLAN_LATERAL_LIMIT and reverse <= PLAN_REVERSE_LIMIT,
        '厂家路径绕行或折返（路径 %.3f/%.3f m，横偏 %.3f/%.3f m，倒退 %.3f/%.3f m，实测/上限）'
        % (length, length_limit, lateral, PLAN_LATERAL_LIMIT, reverse, PLAN_REVERSE_LIMIT),
    )
    for i in range(len(pts) - 1):
        delta = local[i + 1:] - local[i]
        far = np.flatnonzero(np.linalg.norm(delta, axis=1) >= PLAN_CHORD_MIN)
        if far.size:
            d = delta[far[0]]
            require(abs(math.atan2(d[1], d[0])) <= YAW_LIMIT, '厂家路径需要明显转向')
    return pts


def approach_points(reply, start, goal):
    """The car may turn en route to A. Keep the vendor's actual path for clearance."""
    raw = reply.get('path') if isinstance(reply, dict) else None
    require(isinstance(raw, list) and 2 <= len(raw) <= LIMITS['car']['path_points']
            and all(p.get('header', {}).get('frame_id', '').strip('/') in ('', 'map') for p in raw),
            '厂家未返回到起点的 map 路径')
    points = np.array([[p['pose']['position'][k] for k in ('x', 'y')] for p in raw], float)
    require(np.isfinite(points).all() and np.linalg.norm(points[0] - start[:2]) <= LIMITS['car']['path_endpoint_m']
            and np.linalg.norm(points[-1] - goal[:2]) <= LIMITS['car']['path_endpoint_m'], '归位规划端点与起终点不匹配')
    points = np.vstack([start[:2], points, goal[:2]])
    # Coalesce coincident endpoints before deriving tangents.
    return points[np.r_[True, np.linalg.norm(np.diff(points, axis=0), axis=1) > 1e-8]]


class TrackProgress:
    """Project locally on the active leg. Clearance always covers the remaining lap."""

    def __init__(self, points, lap, route=track):
        self.points = points
        self.fixed = route if lap else None
        self.delta = np.diff(points, axis=0)
        self.ds = np.linalg.norm(self.delta, axis=1)
        self.arc = np.r_[0., self.ds.cumsum()]
        self.length = float(self.arc[-1])
        self.s = 0.
        self.begin, self.end = 0, len(points) - 1

    @property
    def to_goal(self):
        return float(self.arc[self.end] - self.s)

    @property
    def segment(self):
        if not self.fixed:
            return ''
        if self.fixed is scan_track:
            return 'P1P2'
        boundaries = self.arc[list(track.BREAKS[1:-1])]
        index = np.searchsorted(boundaries, self.s, side='right')
        if self.end == track.Q_INDEX:
            index = min(index, track.BREAKS.index(track.Q_INDEX) - 1)
        return track.SEGMENTS[index]

    @property
    def progress(self):
        return self.s / self.length if self.length else 0.

    def update(self, pose):
        # A same-position approach may consist of turning in place only.
        if self.length < 1e-8:
            require(np.linalg.norm(pose[:2] - self.points[0]) <= LIMITS['car']['station_xy_m'], '原地对向时车身偏移')
            return
        # Restrict even the projection onto long straight segments to the local window.
        back, ahead = (.10, .22) if self.fixed else (.25, .45)
        lo, hi = max(self.arc[self.begin], self.s - back), min(self.arc[self.end], self.s + ahead)
        indices = np.flatnonzero((self.arc[1:] >= lo) & (self.arc[:-1] <= hi) & (self.ds > 0.))
        indices = indices[(indices >= self.begin) & (indices < self.end)]
        starts, delta = self.points[indices], self.delta[indices]
        lengths, s0 = self.ds[indices], self.arc[indices]
        u = np.einsum('ij,ij->i', pose[:2] - starts, delta) / lengths**2
        fraction = np.clip(u, np.maximum(0., (lo - s0) / lengths), np.minimum(1., (hi - s0) / lengths))
        distances = np.linalg.norm(pose[:2] - (starts + fraction[:, None] * delta), axis=1)
        k = int(np.argmin(distances))
        i = int(indices[k])
        if self.fixed:
            angles = self.fixed.POINTS[:, 2]
            yaw = angles[i] + fraction[k] * wrap(angles[i + 1] - angles[i])
            yaw_error = wrap(pose[2] - yaw)
            require(distances[k] <= LAP_CROSS_LIMIT and abs(yaw_error) <= LAP_YAW_LIMIT,
                    '小车偏离固定跑道或切向航向超限 (%.3f m, %+.2f°)' % (distances[k], math.degrees(yaw_error)))
        else:
            require(distances[k] <= CORRIDOR_Y_LIMIT, '小车偏离已核验的归位路线')
        self.s = min(self.arc[self.end], max(self.s, float(s0[k] + fraction[k] * lengths[k])))

    def remaining(self, pose):
        # Include the actual body centre and the rest of the curved polyline.
        i = min(len(self.delta) - 1, max(0, np.searchsorted(self.arc, self.s, side='right') - 1))
        foot = self.points[i] + self.delta[i] * ((self.s - self.arc[i]) / max(self.ds[i], 1e-12))
        return np.vstack((pose[:2], foot, self.points[i + 1:]))


def map_obstacles(m):
    info = m['info']
    r, w, h = info['resolution'], info['width'], info['height']
    ox, oy, a = pose_xyyaw({'pose': info['origin']})
    frame = m['header']['frame_id']
    require(frame in ('', 'map', '/map'), '小车 /map 坐标系 %r 与 map 不符' % frame)
    require(0 < r <= LIMITS['car']['max_grid_resolution_m'] and abs(a) < 0.001, '小车 /map 分辨率或原点朝向无效 (r=%g, yaw=%g)' % (r, a))
    data = np.asarray(m['data'])
    require(type(w) is int and type(h) is int and w > 0 and h > 0 and data.shape == (w * h,),
            '小车 /map 尺寸与栅格数据不符')
    require(np.issubdtype(data.dtype, np.integer) and data.min() >= -1 and data.max() <= 100,
            '小车 /map 占用值无效')
    cells = data.reshape(h, w)
    rows, cols = np.where((cells < 0) | (cells >= 50))
    return np.column_stack([ox + (cols + 0.5) * r, oy + (rows + 0.5) * r]), r, (ox, oy, ox + w * r, oy + h * r)


def scan_points(m):
    ranges = np.asarray(m['ranges'], float)
    a = m['angle_min'] + np.arange(len(ranges)) * m['angle_increment']
    with np.errstate(invalid='ignore'):
        valid = np.isfinite(ranges) & (ranges > m['range_min']) & (ranges < m['range_max'])
    require(m['header']['frame_id'].strip('/') == 'scan' and valid.sum() >= LIMITS['car']['scan_min_points'], '车端激光无效')
    return np.column_stack([ranges[valid] * np.cos(a[valid]), ranges[valid] * np.sin(a[valid])])


def clearance(pts, grid, scan, car, record=None):
    """Count static occupancy separately. Never let it mask a live scan or boundary hit."""
    obs, res, bounds = grid
    radius = math.hypot(0.325, 0.275) + LIMITS['car']['clearance_m']
    bounds = np.asarray(bounds)
    if not (np.all(pts >= bounds[:2] + radius) and np.all(pts <= bounds[2:] - radius)):
        gaps = np.c_[pts - bounds[:2], bounds[2:] - pts]
        point, face = np.unravel_index(np.argmin(gaps), gaps.shape)
        hit = dict(source='boundary', wall=time.time(), face=('x_min', 'y_min', 'x_max', 'y_max')[face],
                   min_dist_m=float(gaps[point, face]), threshold_m=radius)
        if record is not None:
            record['clearance_hit'] = hit
        raise CarClearanceStop('车身净空越出已知地图，边界 ' + hit['face'], report=dict(hit=hit))
    laser = rotate(scan, car[2]) + car[:2]
    for source, points, pad in (('grid', obs, res / math.sqrt(2)), ('scan', laser, 0.0)):
        near = points[np.all((points >= pts.min(axis=0) - radius - pad) &
                             (points <= pts.max(axis=0) + radius + pad), axis=1)]
        if not len(near):
            continue
        min_dists = np.full(len(near), np.inf)
        for a, b in zip(pts, pts[1:]):
            d = b - a
            v = near - a
            u = np.clip((v @ d) / max(1e-12, d @ d), 0.0, 1.0)
            min_dists = np.minimum(min_dists, np.linalg.norm(v - u[:, None] * d, axis=1))
        thresh = radius + pad
        hit_mask = min_dists <= thresh
        if np.any(hit_mask):
            idx = int(np.argmin(min_dists))
            pt_map = near[idx]
            pt_car = rotate(pt_map - car[:2], -car[2])
            car_range = float(np.hypot(pt_car[0], pt_car[1]))
            car_angle_deg = float(math.degrees(math.atan2(pt_car[1], pt_car[0])))
            hits = int(np.count_nonzero(hit_mask))
            min_d = float(min_dists[idx])
            hit = dict(source=source, hits=hits, min_dist_m=min_d, threshold_m=float(thresh), wall=time.time())
            if record is not None:
                hit.update(
                    nearest_map_xy=[round(float(pt_map[0]), 4), round(float(pt_map[1]), 4)],
                    nearest_car_forward_left_m=[round(float(pt_car[0]), 4), round(float(pt_car[1]), 4)],
                    nearest_car_range_m=round(car_range, 4),
                    nearest_car_angle_deg=round(car_angle_deg, 1),
                    car_map_xyyaw=[round(float(car[0]), 4), round(float(car[1]), 4), round(float(car[2]), 4)],
                    path_endpoints_xy=[pts[0].tolist(), pts[-1].tolist()],
                )
            if source == 'grid':
                if record is not None:
                    record['grid_observation'] = hit
                continue
            if record is not None:
                record['clearance_hit'] = hit
            raise CarClearanceStop(
                '车身扫过区域内存在实时激光障碍，净空不足（%d 点，最近 %.3f/%.3f m，车体前 %+.2f m 左 %+.2f m，距车 %.2f m / %+.1f°）'
                % (hits, min_d, thresh, pt_car[0], pt_car[1], car_range, car_angle_deg), report=dict(hit=hit)
            )


def _new_report():
    return dict(
        goal_attempts=0,
        events=[],
        samples=[],
        sample_fields=['s_since_goal', 'speed_mps', 'abs_yaw_rate_radps', 'pose_map_xyyaw',
                       'odom_source_s', 'pose_source_s'],
    )


class M65Link:
    """Resident M65 rosbridge link supporting multi-trip reuse and stop-only recovery."""

    def __init__(self, url, map_id, connect=None, *, lap_backend='orange'):
        # Only the historical vendor replay opts out. Both resident fixed routes use OrangePNC.
        if lap_backend not in ('orange', 'vendor'):
            raise ValueError('unknown lap backend')
        self.lap_backend = lap_backend
        self.orange = None
        self.vendor_verified = False
        self.pnc_owner = False
        self.pnc_wake = threading.Event()
        self.url = url
        self.map_id = str(map_id)
        self._connect_fn = connect
        self.lock = threading.RLock()
        self.ws = None
        self.reader = None
        self.connected = False
        self.closed = threading.Event()

        self.latest = {}
        self.stamps = {}
        self.offsets = {}
        self.error = ''
        self.link_error = ''

        self.start = None
        self.goal = None
        self.distance = None
        self.rest_pose = None
        self.parked = None
        self.quiet = None
        self.last_odom = None
        self.last_pose = None
        self.pose_since = None
        self.plan = None
        self.plan_id = None
        self.sent = False
        self.active = False
        self.arrived = False
        self.motion_at = None
        self.sent_at = None
        self.command_at = None
        self.leg = None
        self.path_command = None
        self.peak = 0.0
        self.cancelled = False
        self.stop_unconfirmed = False
        self.track_phase = ''
        self.route_progress = None
        self.track_grid_error = '未收到跑道地图'
        self.station_since = {}
        self.trip_seq = 0
        self.report = _new_report()
        self.warnings = WarnTracker()
        self._grid_episode = None

    def _ws_connect(self, timeout):
        if self._connect_fn is not None:
            return self._connect_fn(self.url, timeout=timeout)
        import websocket
        return websocket.create_connection(self.url, timeout=timeout)

    def _timeout_exception(self):
        try:
            import websocket
            return (websocket.WebSocketTimeoutException, TimeoutError)
        except ImportError:
            return (TimeoutError,)

    def connect(self, timeout=1.0):
        """Establish or re-establish the main M65 rosbridge connection (never replays any goal)."""
        self.disconnect()
        ws = self._ws_connect(timeout=timeout)
        try:
            for topic in (orange_path.STATUS, orange_path.PATH, POSE, ODOM, DRIVER, NAV, SCAN, GRID,
                          FLOOR, LOC, ANDROID_LOC, TASK, GOAL,
                          CUSTOM_PATH, STOP, '/task_op'):
                # rosbridge cannot infer these types before the first controller starts.
                sub = dict(op='subscribe', topic=topic, queue_length=1,
                           throttle_rate=100 if topic == SCAN else 0)
                if topic == orange_path.STATUS:
                    sub['type'] = 'std_msgs/String'
                elif topic == orange_path.PATH:
                    sub['type'] = 'map_msgs/PoseEntryList'
                ws.send(json.dumps(sub))
            for topic, kind in ((GOAL, 'geometry_msgs/PoseStamped'), (STOP, 'std_msgs/Int16'),
                                (CUSTOM_PATH, 'map_msgs/PoseEntryList'), *orange_path.PUBLICATIONS):
                ws.send(json.dumps(dict(op='advertise', topic=topic, type=kind)))
        except BaseException:
            try:
                ws.close()
            except Exception:
                pass
            raise
        with self.lock:
            self.ws = ws
            self.connected = True
            self.link_error = ''
            self.latest.clear()
            self.track_grid_error = '未收到跑道地图'
            self.station_since.clear()
            self.stamps.clear()
            self.offsets.clear()
            self.quiet = self.pose_since = self.last_pose = self.last_odom = self.rest_pose = None
        reader = threading.Thread(target=self._receive_loop, args=(ws,), name='car-motion-rx', daemon=True)
        with self.lock:
            self.reader = reader
        reader.start()

    def disconnect(self):
        with self.lock:
            ws = self.ws
            reader = self.reader
            self.ws = None
            self.reader = None
            self.connected = False
            self.vendor_verified = False
        if ws is not None:
            try:
                ws.close()
            except Exception:
                pass
        if reader is not None and reader.is_alive() and threading.current_thread() is not reader:
            reader.join(timeout=1.0)

    def close(self):
        self.closed.set()
        self.disconnect()

    def _send(self, frame):
        with self.lock:
            ws = self.ws
            require(ws is not None and self.connected, 'M65 rosbridge 未连接')
        ws.send(json.dumps(frame, allow_nan=False))

    def _receive_loop(self, ws):
        timeout_exc = self._timeout_exception()
        try:
            while not self.closed.is_set():
                with self.lock:
                    if self.ws is not ws:
                        return
                try:
                    raw = ws.recv()
                    if raw is None or raw == '':
                        raise ConnectionError('socket closed')
                    packet = json.loads(raw)
                except timeout_exc:
                    continue
                with self.lock:
                    if self.ws is not ws:
                        return
                    if packet.get('op') == 'publish':
                        self.observe(packet['topic'], packet['msg'], time.monotonic())
                    elif (packet.get('op') == 'service_response' and self.plan_id is not None
                          and packet.get('id') == self.plan_id):
                        self.plan = packet['values'] if packet.get('result') is True else {}
        except Exception as exc:
            with self.lock:
                if self.ws is not ws:
                    return
                self.connected = False
                reason = 'M65 反馈校验失败' if isinstance(exc, MotionError) else 'M65 通信或反馈中断'
                self.link_error = '%s：%s' % (reason, exc)
                if self.sent and self.parked is None:
                    self.stop_unconfirmed = True
                    self.link_error += '。停车未确认'

    def observe(self, topic, m, now):
        if topic in (POSE, ODOM, SCAN):
            stamp = m['header']['stamp']
            stamp = stamp['secs'] + stamp['nsecs'] / 1e9
            previous = self.stamps.get(topic)
            require(stamp > 0 and math.isfinite(stamp), '车端时间戳无效')
            if previous == stamp:
                return
            if topic == POSE and previous is not None and topic in self.latest:
                receipt = self.latest[topic][0]
                gap = now-receipt
                warn_at = LIMITS['localization']['odom_warn_s']
                if gap > warn_at:
                    self.warn('0125', '小车定位间隔异常', source='L02', metric='pose_gap', actual=gap, limit=warn_at,
                              unit='s', episode=receipt, duration_s=gap-warn_at)
            offset = now - stamp
            self.offsets[topic] = min(offset, self.offsets.get(topic, offset))
            if previous is not None and (
                stamp < previous
                or offset - self.offsets[topic] > MAX_GAP
                or now - self.latest[topic][0] > MAX_GAP
                or stamp - previous > MAX_GAP
            ):
                self.quiet = self.pose_since = None
                if self.start is not None:
                    self.error = '车端反馈过期、断流或时间回跳'
            self.stamps[topic] = stamp
        if topic == POSE:
            require(m['header']['frame_id'].strip('/') == 'map', '车姿不在 M65 map 帧')
            m = np.array(pose_xyyaw(m))
            # After the final P or P2 stop, never qualify a displaced landing target
            # by waiting there. An explicit stop must still verify rest anywhere.
            fixed = self.track_phase in FIXED_MODES and self.parked is not None and not self.cancelled
            ref = self.parked if fixed else self.rest_pose
            if (ref is None or np.linalg.norm(m[:2] - ref[:2]) > LIMITS['car']['rest_pose_m']
                    or abs(wrap(m[2] - ref[2])) > math.radians(LIMITS['car']['rest_yaw_deg'])):
                if fixed:
                    self.pose_since = None
                else:
                    self.rest_pose, self.pose_since = m, now
            elif self.pose_since is None:
                self.pose_since = now
            self.last_pose = now
            for station in (track.at_start, track.at_q):
                if station(m):
                    self.station_since.setdefault(station, now)
                else:
                    self.station_since.pop(station, None)
            if self.start is not None:
                try:
                    self.check_pose(m)
                except MotionError as exc:
                    if not self.sent or self.parked is not None or self.track_phase == 'scan_transfer':
                        self.error = str(exc)
        elif topic == ODOM:
            tw = m['twist']['twist']
            v, w = math.hypot(tw['linear']['x'], tw['linear']['y']), abs(tw['angular']['z'])
            require(math.isfinite(v + w), '车端里程计数值无效')
            still = v <= LIMITS['car']['rest_speed_mps'] and w <= LIMITS['car']['rest_yaw_rate_radps']
            self.quiet = (now if self.quiet is None else self.quiet) if still else None
            self.last_odom = now
            if self.start is not None and (not self.sent or self.parked is not None) and not still:
                self.error = '小车在静止阶段发生运动'
            if self.sent:
                turning = self.track_phase in APPROACH_MODES or self._correction is not None
                if self.motion_at is None and (v > LIMITS['car']['rest_speed_mps']
                                               or (turning and w > LIMITS['car']['rest_yaw_rate_radps'])):
                    self.motion_at = now
                    if self.leg is not None:
                        self._command_record['motion_s'] = now - self.sent_at
                self.peak = max(self.peak, v)
                self.report['peak_mps'] = self.peak
                if self.leg is not None and self.leg.get('path_backend') == 'orange':
                    self.leg['peak_yaw_rate_radps'] = max(self.leg.get('peak_yaw_rate_radps', 0.), w)
                pose = self.latest.get(POSE)
                self.report['samples'].append([
                    now - self.sent_at, v, w, pose[1].tolist() if pose else None,
                    self.stamps[ODOM], self.stamps.get(POSE),
                ])
            m = (v, w)
        elif topic == SCAN:
            m = scan_points(m)
            if self.sent and self.leg and self.leg.get('path_backend') == 'orange' and len(m):
                nearest = float(np.linalg.norm(m, axis=1).min())
                self.leg['min_scan_range_m'] = min(self.leg.get('min_scan_range_m', nearest), nearest)
        elif topic == GRID:
            try:
                track.check_grid(m)
                self.track_grid_error = ''
            except ValueError as exc:
                self.track_grid_error = str(exc) or '跑道地图不匹配'
                if self.track_phase:
                    self.error = self.track_grid_error
            m = map_obstacles(m)
        elif topic == FLOOR and FLOOR in self.latest:
            previous = self.latest[FLOOR][1]
            if any(m.get(key) != previous.get(key) for key in ('floorId', 'mapId')):
                self.error = '车端楼层或地图切换'
        elif topic == orange_path.STATUS:
            try:
                m = json.loads(m['data'])
                if not isinstance(m, dict):
                    raise ValueError('OrangePNC 状态格式错误')
                prior = self.latest.get(orange_path.STATUS)
                if type(m.get('seq')) is not int:
                    raise ValueError('OrangePNC 缺少状态序号')
                if prior and m['seq'] <= prior[1]['seq']:
                    return
                if self.orange and self.orange.sid and not self.cancelled:
                    # Wake the guarded route loop. Never feed the watchdog from the receiver.
                    self.pnc_wake.set()
                    why = m.get('reason')
                    if m.get('id') == self.orange.sid and m.get('thresholds_sha256') != DIGEST:
                        raise ValueError('OrangePNC 门限摘要不一致')
                    if (m.get('id') == self.orange.sid and m.get('state') == 'FAULT'
                            and why in PNC_FAULTS and 'pnc_fault' not in self.report):
                        code, source = PNC_FAULTS[why]
                        sample = m.get('trigger') if isinstance(m.get('trigger'), dict) else {}
                        if sample.get('reason') != why:
                            sample = {}
                        key = sample.get('metric')
                        labels = {'path_gap': '剩余路径净距', 'brake_gap': '制动净距', 'scan_0_gap': '主激光帧龄',
                                  'scan_1_gap': '下深度有效帧龄', 'settle_elapsed': '对准耗时'}
                        metrics = []
                        if key in labels:
                            dist = key in ('path_gap', 'brake_gap')
                            metrics.append(measurement(key, labels[key], sample.get('actual'), sample.get('limit'),
                                                       'm' if dist else 's', minimum=dist))
                        event = fault_event(code, 'OrangePNC ' + why, 'car_motion', source, None, metrics)
                        if sample:
                            event['trigger'] = sample
                        self.report['pnc_fault'] = event
                    if m.get('id') == self.orange.sid:
                        if m.get('path_grid_observed') is True and not self.leg.get('path_grid_observed'):
                            self.leg['path_grid_observed'] = True
                            self.warn('0707', '车端固定路径命中静态栅格', source='M10',
                                      metric='path_grid_observed', cause='pnc_grid', actual=True)
                        count = m.get('loop_warn_count', 0)
                        if type(count) is int and count > self.leg.get('loop_warn_count', 0):
                            elapsed = m.get('loop_duration_s', 0.)
                            self.warn('0316', 'OrangePNC 控制循环延迟', source='G14',
                                      metric='control_gap', actual=m.get('loop_peak_s'),
                                      limit=LIMITS['car']['loop_warn_s'], unit='s',
                                      duration_s=elapsed-self.leg.get('loop_duration_s', 0.),
                                      occurrences=count-self.leg.get('loop_warn_count', 0))
                            self.leg.update(loop_warn_count=count, loop_duration_s=elapsed)
                        if m.get('motion_overdue') is True:
                            self.warn('0817', 'OrangePNC 行车等待超时', source='M24', metric='leg_elapsed_s',
                                      actual=m.get('leg_elapsed_s'), limit=LIMITS['car']['move_timeout_s'], unit='s')
                        if m.get('settle_overdue') is True:
                            self.warn('0877', '车端到站对准超时（继续对准，仅计数）', source='M24',
                                      metric='settle_elapsed', actual=m.get('settle_elapsed_s'),
                                      limit=LIMITS['follow']['park_timeout_s'], unit='s')
                        lower_depth = m.get('lower_depth')
                        if isinstance(lower_depth, dict):
                            self.leg['lower_depth'] = lower_depth
                            sparse = lower_depth.get('sparse_count', 0)
                            if type(sparse) is int and sparse > self.leg.get('lower_sparse_count', 0):
                                self.warn('0723', '下深度空扫描覆盖稀疏（宽限内仅计数）', source='M11',
                                          metric='lower_min_bin_points',
                                          actual=lower_depth.get('sparse_min_bin_points'),
                                          limit=LIMITS['car']['lower_min_bin_points'], unit='点',
                                          minimum=True, cause='sparse_cloud',
                                          occurrences=sparse - self.leg.get('lower_sparse_count', 0))
                                self.leg['lower_sparse_count'] = sparse
                        scan_warns = m.get('scan_warns')
                        if isinstance(scan_warns, dict):
                            prev_warns = self.leg.setdefault('scan_warns', {})
                            for sw_why, sw_count in scan_warns.items():
                                if type(sw_count) is int and sw_count > prev_warns.get(sw_why, 0):
                                    sw_code = PNC_HOLDS.get(sw_why, '0724')
                                    self.warn(sw_code, '车端单帧扫描异常已丢弃（仅计数）', source='M11',
                                              metric='scan_status', cause=sw_why,
                                              occurrences=sw_count - prev_warns.get(sw_why, 0))
                                    prev_warns[sw_why] = sw_count
                        scan_limit = LIMITS['car']['scan_timeout_s']
                        for i, age in enumerate(m.get('scan_gap_s') or []):
                            if type(age) in (int, float) and age > scan_limit:
                                self.warn('0722' if i == 0 else '0723', 'OrangePNC 扫描间隔超限', source='M11', metric='scan_%d_gap' % i,
                                          actual=age, limit=scan_limit, unit='s',
                                          episode=round(m.get('stamp', now)-age, 3), duration_s=age-scan_limit)
                        gap = m.get('pose_gap_s')
                        if type(gap) in (int, float) and gap > LIMITS['localization']['odom_warn_s']:
                            self.warn('0125', '小车定位更新间隔异常', source='L02', metric='pose_gap',
                                      actual=gap, limit=LIMITS['localization']['odom_warn_s'], unit='s')
                        if m.get('state') == 'HELD' and self.orange.state != 'HELD':
                            sample = m.get('trigger') if isinstance(m.get('trigger'), dict) else {}
                            if sample.get('reason') != why:
                                sample = {}
                            code = PNC_HOLDS.get(why)
                            if code == '0877':
                                self.warn(code, '车端到站对准超时', source='M24',
                                          metric='settle_elapsed', actual=m.get('settle_elapsed_s'),
                                          limit=LIMITS['follow']['park_timeout_s'], unit='s')
                            elif code == '0709':
                                actual_gap = sample.get('actual')
                                metric_name = sample.get('metric') or 'obstacle'
                                self.warn(code, 'OrangePNC 遇障自动停等', source='M10', metric=metric_name,
                                          actual=actual_gap,
                                          limit=LIMITS['car']['obstacle_gap_m'] if actual_gap is not None else None,
                                          unit='m' if actual_gap is not None else '',
                                          minimum=actual_gap is not None,
                                          cause=why, detail=dict(leg_min_gap_m=m.get('min_gap_m')))
                            elif code:
                                actual_val = sample.get('actual')
                                limit_val = sample.get('limit')
                                self.warn(code, '车端避障数据过期，自动停等恢复', source='M11',
                                          metric=sample.get('metric') or 'scan_status', cause=why,
                                          actual=actual_val if actual_val is not None else why,
                                          limit=limit_val, unit='s' if actual_val is not None else '')
                            now_wall = time.time()
                            self._held_since = now_wall
                            self._held_reason = str(why or 'obstacle')
                            extra = dict(kind='hold', cause=self._held_reason, leg=self.leg.get('name', ''))
                            if sample:
                                extra['trigger'] = sample
                            record_state(self.report, 'M28', 'OrangePNC 停等：' + self._held_reason,
                                         self.track_phase or 'motion', now_wall, **extra)
                        elif m.get('state') == 'TRACKING' and self.orange.state == 'HELD':
                            now_wall = time.time()
                            elapsed = round(max(0., now_wall - self._held_since), 3) if getattr(self, '_held_since', None) else None
                            for ev in reversed(self.report.get('state_events') or []):
                                if ev.get('kind') == 'hold' and 'duration_s' not in ev:
                                    ev['last_wall'] = now_wall
                                    if elapsed is not None:
                                        ev['duration_s'] = elapsed
                                    break
                            auto_resumes = m.get('auto_resume_count', 0)
                            if type(auto_resumes) is int and auto_resumes > self.leg.get('auto_resume_count', 0):
                                record_state(self.report, 'M28', '清障或扫描恢复满 2 s，OrangePNC 自动续跑',
                                             self.track_phase or 'motion', now_wall, kind='resume',
                                             cause=getattr(self, '_held_reason', ''), leg=self.leg.get('name', ''),
                                             hold_duration_s=elapsed)
                                self.leg['auto_resume_count'] = auto_resumes
                            self._held_since = None
                            self._held_reason = ''
                        if why == 'no_heartbeat':
                            self.warn('0330', 'OrangePNC 首次应答超时，禁止起步', source='M27', metric='first_ack',
                                      actual=m.get('leg_elapsed_s'), limit=LIMITS['car']['action_sync_s'], unit='s')
                    self.orange.observe(m, now)
                    self.active |= self.orange.state == 'TRACKING'
                    if m.get('id') == self.orange.sid:
                        self.leg.update(pnc_state=self.orange.state, min_gap_m=m.get('min_gap_m'),
                                        max_loop_ms=m.get('max_ms'))
                        for field, key in (('v', 'peak_cmd_mps'), ('w', 'peak_cmd_radps')):
                            value = m.get(field)
                            if type(value) in (int, float) and math.isfinite(value):
                                self.leg[key] = max(self.leg.get(key, 0.), abs(value))
                        cross = m.get('cross')
                        if type(cross) in (int, float) and math.isfinite(cross):
                            self.leg['peak_cross_m'] = max(self.leg.get('peak_cross_m', 0.), abs(cross))
            except (KeyError, TypeError, ValueError) as exc:
                self.latest.pop(topic, None)
                if self.orange and self.orange.sid:
                    self.error = 'OrangePNC 状态异常' if isinstance(exc, json.JSONDecodeError) else str(exc)
                return
        elif topic == orange_path.PATH and self.start is not None:
            if (self.orange and self.orange.sid and self.sent and self.path_command
                    and not self._command_record.get('path_echo') and same_path(self.path_command, m)):
                self._command_record['path_echo'] = True
            else:
                self.error = '检测到其他或重复的 OrangePNC 路径'
            return
        elif topic == NAV and self.orange and self.orange.sid:
            if m['status'] == 1:
                self.error = 'OrangePNC 运行期间出现厂家导航活动'
        elif topic == NAV:
            status = m['status']
            if self.sent:
                event = {k: value for k, value in m.items()
                         if k in ('status', 'x', 'y', 'z') and type(value) in (int, float) and math.isfinite(value)}
                self.report['events'].append([now - self.sent_at, topic, event])
                if status == 1:
                    if self.arrived:
                        self.error = '到达后出现新的导航活动'
                    self.active = True
                elif status == 2:
                    self._observe_arrival(m, now)
                else:
                    self.error = '厂家导航异常：%s' % status
            elif self.start is not None and status == 1:
                self.error = '发目标前已有导航活动'
        elif topic in (STOP, '/task_op') and self.start is not None and not self.cancelled:
            self.error = '小车收到外部任务控制：' + topic
        elif topic == GOAL and self.start is not None:
            target = self._correction['target'] if self._correction else self.goal
            own = (self.sent and self.path_command is None and m.get('header', {}).get('frame_id') == 'map'
                   and np.allclose(pose_xyyaw(m), target, atol=1e-5, rtol=0))
            if not own or self._command_record.get('goal_echo'):
                self.error = '检测到其他导航目标'
            self._command_record['goal_echo'] = own
        elif topic == CUSTOM_PATH and self.start is not None:
            own = (self.sent and not (self.orange and self.orange.sid) and self.path_command is not None
                   and not self._command_record.get('path_echo')
                   and same_path(self.path_command, m))
            if not own:
                self.error = '检测到其他自定义路径'
            self._command_record['path_echo'] = own
        elif topic == TASK and self.sent and m['data'] in (3, 51, 52, 84, 87):
            self.error = '厂家导航失败：%s' % m['data']
        self.latest[topic] = (now, m)
        if topic in (LOC, ANDROID_LOC) and self.start is not None and not self.localized():
            self.error = '小车定位失效'

    def _observe_arrival(self, message, now):
        pose = self.latest.get(POSE)
        limit = LIMITS['car']['arrival_distance_m']
        if not self.active or self.motion_at is None or not pose or now - pose[0] > MAX_GAP:
            if self.track_phase:
                if pose and now - pose[0] > MAX_GAP:
                    self.warn('0866', '报到时车姿过期', source='M21', metric='arrival_pose_age',
                              actual=now - pose[0], limit=MAX_GAP, unit='s')
                else:
                    why = '未确认导航激活' if not self.active else ('未确认实际运动' if self.motion_at is None else '缺少车姿')
                    self.warn('0868' if self.active and self.motion_at is not None else '0867', '厂家报到未通过复核，' + why, source='M21', metric='arrival_state',
                              cause='inactive' if not self.active else 'no_motion' if self.motion_at is None else 'no_pose')
            return
        distance = float(np.linalg.norm(pose[1][:2] - self.goal[:2]))
        if self.track_phase:
            remaining = self.route_progress.to_goal
            if distance > limit or remaining > limit:
                for name, label, value in (('arrival_distance', '距目标', distance),
                                           ('arrival_remaining', '剩余路径', remaining)):
                    if value > limit:
                        self.warn('0863' if name == 'arrival_distance' else '0864', '厂家提前报到，' + label, source='M21', metric=name, actual=value, limit=limit, unit='m')
                return
        if not distance <= limit:
            return
        if self.path_command is None:
            target = self._correction['target'] if self._correction else self.goal
            deviation = math.hypot(message['x'] - target[0], message['y'] - target[1])
            if not deviation <= LIMITS['car']['arrival_target_m']:
                if self.track_phase:
                    self.warn('0865', '到达回报与下发目标不符', source='M21', metric='arrival_target', actual=deviation,
                              limit=LIMITS['car']['arrival_target_m'], unit='m')
                return
        self.arrived = True

    @property
    def _correction(self):
        return self.leg.get('correction') if self.leg is not None else None

    @property
    def _command_record(self):
        return self._correction or self.leg or self.report

    def localized(self):
        return location_ok(*(self.latest.get(k, (None, None))[1] for k in (LOC, ANDROID_LOC)))

    def get(self, topic, max_age=None):
        item = self.latest.get(topic)
        require(item and (max_age is None or time.monotonic() - item[0] <= max_age), topic + ' 缺失或过期')
        return item[1]

    def stopped(self, after=None, *, rest_s=REST_S):
        if any(v is None for v in (self.last_odom, self.quiet, self.last_pose, self.pose_since)):
            return False
        now = time.monotonic()
        if now - min(self.last_pose, self.last_odom) > MAX_GAP:
            return False
        if min(self.last_odom, self.last_pose) - max(self.quiet, self.pose_since, after or 0.0) < rest_s:
            return False
        if after is not None:
            nav = self.latest.get(NAV)
            if nav is not None and nav[0] >= after and nav[1].get('status') == 1:
                return False
        return True

    def warn(self, code, message, **kw):
        if self.warnings.record(code, message, self.track_phase or 'motion', **kw):
            logging.getLogger('rosout').warning(format_warning(code, message, **kw))
        self.report['warnings'] = self.warnings.summary()

    def _observe_grid(self, hit):
        # One continuous encounter per phase, including repeated checks before dispatch.
        if hit is None:
            self._grid_episode = None
            return
        code = '0707' if self.sent else '0729'
        now = hit['wall']
        key = (code, self.track_phase)
        if self._grid_episode is None or self._grid_episode[0] != key:
            self._grid_episode = (key, now)
        self.report['grid_observation'] = hit
        self.warn(code, '静态地图占用或未知栅格与路径相交', source='M10', cause='grid',
                  metric='clearance', minimum=True, actual=hit['min_dist_m'],
                  limit=hit['threshold_m'], unit='m', detail=hit,
                  episode=self._grid_episode, duration_s=now - self._grid_episode[1])

    def _check_clearance(self, pts, car):
        observation = {}
        try:
            clearance(pts, self.get(GRID), self.get(SCAN, SCAN_GAP), car, observation)
        finally:
            self.report.update(observation)
            self._observe_grid(observation.get('grid_observation'))

    def check_pose(self, p):
        if self.sent:
            fix = self._correction
            if fix:
                if fix['move_xy']:
                    require(np.linalg.norm(p[:2] - self.goal[:2]) <= track.CORRECTION_LIMIT,
                            '超出 %g cm 补位范围' % (track.CORRECTION_LIMIT * 100))
                else:
                    require(np.linalg.norm(p[:2] - fix['before'][:2]) <= track.XY_TOL,
                            '对向时离开原地超过 %g cm' % (track.XY_TOL * 100))
            if self.route_progress is not None:
                self.route_progress.update(p)
            else:
                check_corridor(self.start, p, self.distance)
        anchor = self.parked if self.parked is not None else (None if self.sent else self.start)
        if anchor is not None:
            require(
                np.linalg.norm(p[:2] - anchor[:2]) <= LIMITS['car']['rest_pose_m']
                and abs(wrap(p[2] - anchor[2])) <= math.radians(LIMITS['car']['rest_yaw_deg']),
                '小车在静止阶段偏移',
            )

    def stopped_at(self, station):
        return station in self.station_since and self.stopped(self.station_since[station])

    def drive_mode_ok(self):
        with self.lock:
            feedback = self.latest.get(DRIVER)
            if not feedback or time.monotonic() - feedback[0] > MAX_GAP:
                return False, '预检不通过：M65 电机锁反馈 /driver_info 缺失或过期'
            value = feedback[1].get('MotorEnabled')
            if type(value) is not int or value not in (0, 1):
                return False, '预检不通过：M65 电机锁反馈 MotorEnabled 无效：%r' % value
            if value != 0:
                return False, '预检不通过：M65 电机锁已打开，当前为自由手推；请关闭电机锁后重试'
            return True, ''

    def require_drive_mode(self):
        ok, reason = self.drive_mode_ok()
        require(ok, reason)

    def check(self):
        with self.lock:
            require(not self.stop_unconfirmed, '小车停车未确认，禁止继续运动')
            require(self.connected and not self.link_error and not self.error and not self.cancelled,
                    self.link_error or self.error or ('M65 未连接' if not self.connected else '本趟已中止'))
            map_id = self.get(FLOOR)['mapId']
            require(str(map_id) == self.map_id, 'M65 地图 ID %s 与标定 ID %s 不符' % (map_id, self.map_id))
            if self.track_phase:
                require(self.map_id == track.MAP_ID and str(self.get(FLOOR).get('floorId')) == track.FLOOR_ID,
                        'M65 当前车图或楼层与固定跑道不符')
                require(not self.track_grid_error, self.track_grid_error)
            require(self.localized(), 'M65 定位未就绪')
            self.get(GRID)
            self.get(ODOM, MAX_GAP)
            return self.get(POSE, MAX_GAP)

    def reset_trip(self):
        with self.lock:
            require(not self.stop_unconfirmed, '停车未确认，禁止重置新趟')
            self.start = self.goal = self.parked = None
            self.track_phase = ''
            self.route_progress = None
            self.distance = None
            self.plan = self.plan_id = None
            self.sent = self.active = self.arrived = False
            self.motion_at = self.sent_at = None
            self.command_at = self.leg = None
            self.path_command = None
            self.peak = 0.0
            self.cancelled = False
            self.error = ''
            if self.orange:
                self.orange.reset()
            self.trip_seq += 1
            self.report = _new_report()
            self.warnings = WarnTracker()
            self._grid_episode = None

    def _stationary_pose(self, require_drive=True):
        if require_drive:
            self.require_drive_mode()
        p = self.check()
        require(self.stopped(), '起始车姿及 /raw_odom 尚未连续停稳 %g s' % REST_S)
        nav = self.latest.get(NAV)
        require(not nav or nav[1]['status'] != 1 or time.monotonic() - nav[0] > 3.0, '小车已有活动导航')
        return p

    def capture(self, distance, require_drive=True):
        with self.lock:
            p = self._stationary_pose(require_drive)
            self.distance = validate_distance(distance)
            self.start = p.copy()
            self.goal = np.array(forward(p, self.distance))
            self.report.update(distance_m=self.distance, start_map=p.tolist(), goal_map=self.goal.tolist())
            return p.copy(), self.goal.copy()

    def checked_plan(self, guard, *, stage='preflight'):
        guard()
        with self.lock:
            self.check()
            require(self.start is not None and not self.sent and self.plan_id is None, '本趟目标未就绪或已使用')
            require(self.stopped(), '请求规划前小车未停稳')
            self.plan_id = 'car-motion-%d-%s' % (self.trip_seq, stage)
            self.plan = None
            record = dict(start_map=self.start.tolist(), goal_map=self.goal.tolist())
            self.report.setdefault('plans', {})[stage] = record
            self._send(dict(
                op='call_service',
                id=self.plan_id,
                service=PLAN,
                args=dict(start=pose_msg(self.start), goal=pose_msg(self.goal)),
            ))
        deadline = time.monotonic() + 8.0
        while self.plan is None:
            guard()
            self.check()
            require(time.monotonic() < deadline, 'M65 直达规划超时')
            time.sleep(0.04)
        if self.track_phase in APPROACH_MODES:
            pts = approach_points(self.plan, self.start, self.goal)
            record['path_map_xy'] = pts.tolist()
        else:
            pts = path_points(self.plan, self.start, self.goal, record)
        with self.lock:
            self._check_clearance(pts, self.check())
            if stage == 'preflight':
                self.plan_id = None
        return pts

    def _prepare_track(self, mode, guard):
        guard()
        route = track_for_mode(mode)
        with self.lock:
            self.track_phase = mode
            self.start = self._stationary_pose().copy()
            self.goal = (scan_track.END if mode == 'scan_transfer' else route.START).copy()
            near = np.linalg.norm(self.start[:2] - self.goal[:2]) <= track.XY_TOL
            aligned = route.at_start(self.start)
            if aligned and mode not in SCAN_MODES:
                require(self.stopped_at(route.at_start), '尚未在固定起点连续对准并停稳 %g s' % REST_S)
            if mode in FIXED_MODES:
                if mode != 'scan_transfer':
                    require(aligned, '小车不在固定起点或航向未对齐')
                path = route.POINTS
            elif near:
                # A pure rotation may have no vendor plan, but must still be checked
                # against the circumscribed vehicle footprint.
                path = np.vstack((self.start, self.goal))
            else:
                path = None
        if path is None:
            xy = self.checked_plan(guard, stage=mode)
            tangents = np.diff(xy, axis=0)
            yaw = np.r_[np.arctan2(tangents[:, 1], tangents[:, 0]), self.goal[2]]
            path = np.column_stack((xy, yaw))
        with self.lock:
            pose = self._stationary_pose()
            points = path[:, :2]
            self.route_progress = TrackProgress(points, mode in FIXED_MODES, route)
            if mode == 'scan_transfer':
                # Validate the unchanged corridor, independently of station accuracy.
                self.route_progress.update(pose)
            self.distance = self.route_progress.length
            self._check_clearance(np.vstack((pose[:2], points)), pose)
            self.report.update(mode=mode, track_id=route.TRACK_ID, already_at_start=aligned,
                               start_map=self.start.tolist(), goal_map=self.goal.tolist(),
                               distance_m=self.distance, plan_xyyaw=path.tolist(), plan_map=points.tolist())
            self.report['path_backend'] = self.lap_backend if mode in FIXED_MODES else 'vendor'
            if self.lap_backend == 'orange':
                # The node checks the client role. Capture the prepared session here,
                # including the approach to P or P1 which still goes to the vendor.
                status = self.pnc_status()
                require(status['owned'] and status['ready'], 'OrangePNC ' + status['reason'])
                if mode in SCAN_MODES:
                    require(scan_track.TRACK_ID in status['supported_track_ids'], '车端尚未安装本版 test7 控制器')
                self.report.update(laser_only=self.orange.laser_only, pnc_mode=self.orange.mode,
                                   pnc_version=self.orange.version)
            return points

    def check_waiting_lap(self):
        """Watch the parked vehicle, and the entire route until dispatch.

        The one-shot dispatch token can expire while the operator is deciding to
        arm. A fresh preparation is required before sending, but the watch stays
        active until dispatch, explicit stop, or replacement by another plan.
        """
        record = {}
        with self.lock:
            route = self.route_progress
            phase = self.track_phase
            parked = self.parked is not None
            if (phase not in ('track_lap',) + SCAN_MODES or route is None
                    or (self.sent and (not parked or phase == 'track_lap')) or self.cancelled or self.error):
                return
            try:
                pose = self._stationary_pose()
                if phase == 'track_lap':
                    require(track.at_start(pose), '等待发车时偏离固定起点或朝向')
                grid, scan = self.get(GRID), self.get(SCAN, SCAN_GAP)
            except MotionError as exc:
                self.error = str(exc)
                return
        # Telemetry replaces arrays, never mutates them. Keep the receive and
        # status locks free while testing each arc against the latest scan.
        problem = ''
        try:
            points = pose[:2] if parked else route.points
            clearance(np.vstack((pose[:2], points)), grid, scan, pose, record)
        except MotionError as exc:
            problem = str(exc)
        with self.lock:
            if self.route_progress is route and (not self.sent or parked) and not self.cancelled and not self.error:
                self.report.update(record)
                self._observe_grid(record.get('grid_observation'))
                if problem:
                    self.error = problem

    def prepare_route(self, mode, distance, guard):
        with self.lock:
            if mode in FIXED_MODES and self.error and (
                    (self.track_phase == mode and not self.sent)
                    or (mode == 'scan_transfer' and self.track_phase in SCAN_MODES)):
                raise MotionError(self.error)
            self.reset_trip()
        if mode in TRACK_MODES:
            require(distance == prepared_distance(mode), '固定路线长度不符')
            return self._prepare_track(mode, guard)
        self.capture(distance)
        if mode == 'goal':
            points = self.checked_plan(guard)
        else:
            points = straight_path(self.start, self.goal)
            with self.lock:
                self._check_clearance(points, self.check())
        self.report.update(mode=mode, plan_map=points.tolist())
        return points

    def navigate(self, distance, guard, on_feedback=None, *, prepared=None):
        if prepared is not None:
            mode, points = prepared
            return self._execute_route(mode, points, guard, on_feedback, recheck=True)
        with self.lock:
            if self.track_phase or self.start is None or self.sent or self.parked is not None:
                self.reset_trip()
                self.capture(distance, require_drive=True)
            else:
                self.require_drive_mode()
                if abs(self.distance - validate_distance(distance)) > 1e-6:
                    self.capture(distance, require_drive=True)
        pts = self.checked_plan(guard, stage='navigation')
        return self._execute_route('goal', pts, guard, on_feedback)

    def verify_vendor(self):
        """Read the M65 graph on a separate socket. No goal, plan or velocity is sent."""
        timeout = LIMITS['readiness']['service_wait_s']
        probe = self._ws_connect(timeout)
        try:
            checks = (('subscribers', 'topic', GOAL), ('subscribers', 'topic', CUSTOM_PATH),
                      ('publishers', 'topic', NAV), ('service_node', 'service', PLAN),
                      ('publishers', 'topic', orange_path.STATUS))
            for index, (method, key, resource) in enumerate(checks):
                identity = 'pnc-probe-%d' % index
                probe.send(json.dumps(dict(op='call_service', id=identity,
                                           service='/rosapi/' + method, args={key: resource})))
                reply = json.loads(probe.recv())
                require(reply.get('id') == identity and reply.get('result') is True,
                        '厂商 PNC 接口查询未确认')
                values = reply.get('values') or {}
                if resource == orange_path.STATUS:
                    require(values.get(method) == [], '检测到未释放的 OrangePNC 进程')
                else:
                    nodes = [values.get('node')] if method == 'service_node' else values.get(method)
                    require(isinstance(nodes, list) and '/clean_pnc' in nodes,
                            '厂商 PNC 接口不可用 ' + resource)
        finally:
            probe.close()

    def pnc_status(self):
        with self.lock:
            session = self.orange
            status = dict(owned=self.pnc_owner, backend='orange' if self.pnc_owner else None,
                          ready=False, state='OFF', reason='尚未准备',
                          version=orange_path.VERSION, mode=None, laser_only=None,
                          supported_track_ids=[track.TRACK_ID, scan_track.TRACK_ID],
                          track_id=track_for_mode(self.track_phase).TRACK_ID if self.track_phase else '')
            if not session:
                if self.pnc_owner:
                    status.update(state='UNKNOWN', reason='进程待复核，请释放后重新准备')
                elif self.vendor_verified and self.connected and not self.link_error:
                    status.update(backend='vendor', state='VERIFIED', reason='', ready=True,
                                  version=None, supported_track_ids=[])
                return status
            status.update(mode=session.mode, laser_only=session.laser_only, version=session.version)
            if session.version != orange_path.VERSION:
                status['supported_track_ids'] = [track.TRACK_ID]
            try:
                item = self.get(orange_path.STATUS, MAX_GAP)
            except MotionError:
                return dict(status, state='STALE', reason='等待车端新鲜状态')
            reason = session.blocked(item)
            floor = self.latest.get(FLOOR)
            if (not self.connected or self.link_error or self.track_grid_error or not floor
                    or str(floor[1].get('floorId')) != track.FLOOR_ID
                    or str(floor[1].get('mapId')) != track.MAP_ID):
                reason = '车图或连接未就绪'
            return dict(status, state=item.get('state', 'UNKNOWN'), ready=not reason, reason=reason,
                        lower_depth=item.get('lower_depth'),
                        held=session.state == 'HELD' and self.sent and not self.cancelled)

    def require_pnc(self, car_only):
        status = self.pnc_status()
        require(status['backend'] != 'vendor', '固定路线须在底座区切换为 OrangePNC')
        require(status['owned'] and status['ready'], 'OrangePNC ' + status['reason'])
        if car_only:
            require(status['mode'] in orange_path.CAR_MODES, '空车验收须选择空车模式')
        else:
            require(status['mode'] in orange_path.FLIGHT_MODES, '空车会话不能联飞，请释放后选择载机模式')

    def resume_path(self):
        with self.lock:
            session = self.orange
            item = self.get(orange_path.STATUS, MAX_GAP)
            require(session and session.sid and self.sent and not self.cancelled and self.stopped()
                    and session.state == 'HELD' and item.get('state') == 'HELD'
                    and item.get('id') == session.sid and item.get('ready') == '', '未处于本趟停稳待恢复状态')
            p = self.check()
            self.require_drive_mode()
            self._check_clearance(self.route_progress.remaining(p), p)
            self._send(dict(op='publish', topic=orange_path.RESUME, msg=dict(data=session.sid)))
            record_state(self.report, 'D14', '人工确认并请求恢复 OrangePNC 停等',
                         self.track_phase or 'motion', time.time(), kind='manual',
                         action='resume_path', cause=str(item.get('reason') or ''),
                         leg=self.leg.get('name', '') if isinstance(self.leg, dict) else '')

    def _send_fixed_command(self, guard, topic, msg):
        """Start a new command without releasing the route lease or watchdog."""
        guard()
        self.active = self.arrived = False
        self.motion_at = None
        self.command_at = time.monotonic()
        self.path_command = msg if topic == CUSTOM_PATH else None
        self._command_record.update(wall=time.time(), event_start=len(self.report['events']))
        self.report['goal_attempts'] += 1
        if self.lap_backend == 'orange':
            require(topic == CUSTOM_PATH and self.orange, '未准备 OrangePNC，禁止厂家补位')
            require(self.orange.mode == self.report['pnc_mode'], 'OrangePNC 本趟传感器模式已变化')
            self.orange.start(msg, self.get(orange_path.STATUS, MAX_GAP), self.command_at)
            topic = orange_path.PATH
            self.leg.update(path_backend='orange', session=self.orange.sid.split('-')[-1])
        self._send(dict(op='publish', topic=topic, msg=msg))

    def _start_leg(self, returning, guard):
        p = self._stationary_pose()
        station = track.at_q if returning else track.at_start
        require(station(p) and self.stopped_at(station), '分段发车前尚未在本站对准并停稳 %g s' % REST_S)
        route = self.route_progress
        begin, end = ((track.Q_INDEX, len(track.POINTS) - 1) if returning else (0, track.Q_INDEX))
        if returning:
            # Q is a mandatory stop, never a landing point. Recheck the complete
            # next leg against the latest scan before issuing a second path.
            self._check_clearance(np.vstack((p[:2], route.points[begin:])), p)
        route.begin, route.end = begin, end
        route.s = float(route.arc[begin])
        self.goal = track.POINTS[end].copy()
        self.leg = dict(name='QDAP' if returning else 'PBCQ', start_map=p.tolist(),
                        goal_map=self.goal.tolist(), indices=[begin, end], length_m=route.to_goal)
        self.report['legs'].append(self.leg)
        points = track.POINTS[begin:end + 1]
        self._send_fixed_command(guard, CUSTOM_PATH, custom_path_msg(points[:, :2], points[:, 2]))

    def _correct_station(self, guard):
        p = self._stationary_pose()
        remaining = self.route_progress.to_goal
        error = float(np.linalg.norm(p[:2] - self.goal[:2]))
        yaw = wrap(self.goal[2])
        diff = wrap(p[2] - yaw)
        require(error <= track.CORRECTION_LIMIT and remaining <= track.CORRECTION_LIMIT,
                '停车位置或剩余路径超过 %g cm，不补位 (%.3f m, %.3f m)' %
                (track.CORRECTION_LIMIT * 100, error, remaining))
        require(abs(diff) <= LAP_YAW_LIMIT, '停车航向超出跑道保护范围 (%.2f° / %g°)' %
                (math.degrees(abs(diff)), LIMITS['car']['lap_yaw_deg']))
        self._check_clearance(np.vstack((p[:2], self.goal[:2])), p)
        move_xy = error > track.XY_TOL
        xy = self.goal[:2] if move_xy else p[:2]
        target = [float(xy[0]), float(xy[1]), yaw]
        self.leg['correction'] = dict(before=p.tolist(), before_position_m=error, remaining_m=remaining,
                                      before_yaw_deg=math.degrees(diff), move_xy=move_xy, target=target)
        self._send_fixed_command(guard, GOAL, pose_msg(target))

    def _station_ready(self, p, guard):
        """Called only after active navigation, motion, vendor arrival and fresh rest."""
        require(self.leg.get('path_echo'), '分段路径未收到一致回显')
        station = track.at_q if self.route_progress.end == track.Q_INDEX else track.at_start
        if self._correction:
            require(self._correction.get('goal_echo'), '补位对向未收到一致回显')
        elif not station(p):
            require(self.lap_backend == 'vendor', 'OrangePNC 禁止厂家补位，' + self._station_error(p))
            self._correct_station(guard)
            return False
        require(station(p), '补位对向后' + self._station_error(p))
        require(self.route_progress.to_goal <= track.XY_TOL + 1e-6, '未走完本段，禁止确认到达')
        if not self.stopped_at(station):
            return False
        if station is track.at_q and self.lap_backend == 'orange':
            # Q is still owned by the outbound session. A timer expiring between
            # two status frames cannot authorize a new path. Keep checking the
            # lease, pose, full remaining sweep and stop in the outer loop.
            status = self.get(orange_path.STATUS, MAX_GAP)
            require(status.get('id') == self.orange.sid and status.get('state') == 'ARRIVED'
                    and status.get('seq') == self.orange.last_seq, 'OrangePNC Q 点到站会话不符')
            if self.orange.received - self.orange.arrival < REST_S:
                return False
            if status.get('ready') == 'other_activity':
                self.warn('0410', 'Q 点已停稳，等待 OrangePNC 确认控制权，尚未发送返程', source='M27',
                          metric='pnc_return_ready', actual='other_activity')
                return False
            require(self.orange.mode == self.report['pnc_mode'], 'OrangePNC 本趟传感器模式已变化')
            self.require_pnc(self.report['pnc_mode'] in orange_path.CAR_MODES)
            self.leg['return_ready_seq'] = self.orange.last_seq
        self.leg.update(parked_map=p.tolist(), confirmed_wall=time.time(),
                        stop_error_m=float(np.linalg.norm(p[:2] - self.goal[:2])),
                        stop_yaw_error_deg=math.degrees(wrap(p[2] - self.goal[2])))
        if station is track.at_q:
            self._start_leg(True, guard)
            return False
        return True

    def _station_error(self, pose):
        return '停车误差超限 (%.2f / %g cm，%.2f / %g°)' % (
            100 * np.linalg.norm(pose[:2] - self.goal[:2]), 100 * track.XY_TOL,
            math.degrees(abs(wrap(pose[2] - self.goal[2]))), LIMITS['car']['station_yaw_deg'])

    def _execute_route(self, mode, pts, guard, on_feedback, *, recheck=False):
        with self.lock:
            p = self.check()
            require(self.stopped(), '发目标前小车未停稳')
            if recheck:
                self.require_drive_mode()
                if mode in TRACK_MODES:
                    route = track_for_mode(mode)
                    require(mode == self.track_phase and self.route_progress is not None
                            and not self.sent and np.array_equal(pts, self.route_progress.points),
                            '固定路线预检不匹配或已使用')
                    if mode == 'scan_transfer':
                        self.route_progress.update(p)
                    elif mode in FIXED_MODES:
                        require(route.at_start(p) and self.stopped_at(route.at_start), '发车前未在起点对准并停稳 %g s' % REST_S)
                    else:
                        require(not self.report['already_at_start'] and not route.at_start(p),
                                '小车已在起点，不重复发车')
                self._check_clearance(np.vstack((p[:2], pts)), p)
            guard()
            self.sent, self.sent_at = True, time.monotonic()
            self.command_at = self.sent_at
            self.report.update(goal_attempts=1, goal_wall=time.time(), plan_map=pts.tolist())
            if mode in FIXED_MODES:
                self.report.update(legs=[], goal_attempts=0)
                if mode == 'track_lap':
                    self._start_leg(False, guard)
                else:
                    self.leg = dict(name='P1P2', start_map=p.tolist(), goal_map=self.goal.tolist(),
                                    indices=[0, len(pts) - 1], length_m=self.route_progress.length)
                    self.report['legs'].append(self.leg)
                    message = custom_path_msg(pts, scan_track.POINTS[:, 2])
                    if self.lap_backend == 'orange':
                        for entry in message['poseEntrys']:
                            entry['point_name'] = scan_track.TRACK_ID
                    self._send_fixed_command(guard, CUSTOM_PATH, message)
            elif mode == 'path':
                self.path_command = custom_path_msg(pts, self.start[2])
                self._send(dict(op='publish', topic=CUSTOM_PATH, msg=self.path_command))
            else:
                self._send(dict(op='publish', topic=GOAL, msg=pose_msg(self.goal)))
        orange_fixed = mode in FIXED_MODES and self.lap_backend == 'orange'
        while True:
            guard()
            with self.lock:
                if orange_fixed:
                    self.pnc_wake.clear()
                fault = self.report.get('pnc_fault')
                if fault and fault['code'] == '0703':
                    raise CarClearanceStop('OrangePNC 制动轨迹命中地图障碍或越界',
                                           report=dict(hit=dict(source='brake_map', wall=fault['wall'])))
                p = self.check()
                odom = self.latest.get(ODOM)
                speed = float(odom[1][0]) if odom else 0.0
                timeout = LAP_TIMEOUT_S if mode == 'track_lap' else LIMITS['car']['move_timeout_s']
                if time.monotonic() - self.sent_at >= timeout:
                    self.warn('0817', '小车导航或停车确认超时', source='M24', metric='motion_elapsed', cause=mode,
                              actual=time.monotonic()-self.sent_at, limit=timeout, unit='s')
                if self._correction and time.monotonic() - self.command_at >= CORRECTION_TIMEOUT_S:
                    self.warn('0822', '补位对向超时', source='M24', metric='correction_elapsed',
                              actual=time.monotonic()-self.command_at, limit=CORRECTION_TIMEOUT_S, unit='s')
                if recheck:
                    self.require_drive_mode()
                    if not self.active and time.monotonic() - self.command_at >= LIMITS['car']['activation_timeout_s']:
                        source = 'OrangePNC' if orange_fixed else '厂家'
                        self.warn('0816', source + ' 未确认本趟导航正在运行', source='M24', metric='activation_elapsed',
                              actual=time.monotonic()-self.command_at, limit=LIMITS['car']['activation_timeout_s'], unit='s')
                remaining = (self.route_progress.remaining(p) if self.route_progress is not None
                             else np.array([p[:2], self.goal[:2]]))
                # During a confirmed sensor hold the car is already outputting zero.
                # Keep supervising the session and rest; do not use an expired scan for clearance.
                scan = self.latest.get(SCAN)
                held = orange_fixed and self.orange and self.orange.state == 'HELD'
                if scan and time.monotonic()-scan[0] > SCAN_GAP:
                    age = time.monotonic()-scan[0]
                    self.warn('0722', '小车激光扫描断流', source='M11', metric='scan_age', actual=age, limit=SCAN_GAP,
                              unit='s', duration_s=age-SCAN_GAP, episode=scan[0])
                if not held or (scan and time.monotonic()-scan[0] <= SCAN_GAP):
                    self._check_clearance(remaining, p)
                if orange_fixed:
                    require(self.orange and self.orange.sid, 'OrangePNC 会话失效')
                    if self.leg.get('path_echo'):
                        self.arrived = self.orange.tick(time.monotonic(), self._send, self.leg)
                    else:
                        require(time.monotonic()-self.command_at < LIMITS['car']['action_sync_s'],
                                'OrangePNC 路径未收到完整回显')
                    if self.arrived:
                        require(self.active and self.motion_at is not None, 'OrangePNC 缺少本段行驶证据')
                arrived_now = self.arrived and self.stopped(self.command_at) and self.motion_at is not None
                if arrived_now and mode == 'track_lap':
                    arrived_now = self._station_ready(p, guard)
                elif arrived_now and mode in SCAN_MODES:
                    # Actual rest and the current command's arrival are mandatory.
                    # M23 is a measurement, not a second station acknowledgement.
                    self.report['remaining_m'] = float(self.route_progress.to_goal)
                elif arrived_now and mode == 'track_start':
                    station = track.at_start
                    require(station(p), '目标点' + self._station_error(p))
                    require(self.route_progress.length - self.route_progress.s <= track.XY_TOL + 1e-6,
                            '未走完整条路线，禁止确认到达')
                    arrived_now = self.stopped_at(station)
                if arrived_now and mode == 'scan_transfer' and orange_fixed:
                    final = self.get(orange_path.STATUS, MAX_GAP)
                    require(final.get('id') == self.orange.sid and final.get('state') == 'ARRIVED'
                            and final.get('seq') == self.orange.last_seq and final.get('stopped') is True,
                            'OrangePNC P2 到站会话不符')
                if arrived_now:
                    error = float(np.linalg.norm(p[:2] - self.goal[:2]))
                    self.report.update(
                        peak_mps=self.peak,
                        motion_to_rest_s=max(self.quiet, self.pose_since) - self.motion_at,
                        stop_error_m=error,
                        parked_map=p.tolist(),
                        confirmed_wall=time.time(),
                    )
                    if self.route_progress is not None:
                        self.report.update(stop_yaw_error_deg=math.degrees(wrap(p[2] - self.goal[2])),
                                           progress=1., segment=self.route_progress.segment)
                    self.parked = p.copy()
                    if mode == 'track_lap':
                        self.report['motion_to_rest_s'] = (max(self.quiet, self.pose_since) - self.sent_at
                                                          - self.report['legs'][0]['motion_s'])
                    if mode == 'scan_transfer':
                        require(self.leg.get('path_echo'), '转场路径未收到一致回显')
                        self.leg.update({key: self.report[key] for key in
                                         ('parked_map', 'confirmed_wall', 'stop_error_m', 'stop_yaw_error_deg', 'remaining_m')})
                    if mode in FIXED_MODES:
                        self.report['path_echo'] = all(leg['path_echo'] for leg in self.report['legs'])
                        # Carry the confirmed P or P2 reference through release without
                        # discarding the fresh rest window just verified above.
                        self.rest_pose = self.parked
                    return self.parked.copy()
            if on_feedback is not None:
                held = orange_fixed and self.orange and self.orange.state == 'HELD'
                on_feedback('HELD' if held else ('SETTLING' if self.arrived else 'MOVING'), p, speed)
            if orange_fixed:
                self.pnc_wake.wait(0.04)
            else:
                time.sleep(0.04)

    def stop_and_verify(self, timeout_s=LIMITS['car']['stop_timeout_s']):
        """Send /navi_stop and require fresh post-stop feedback; reconnect stop-only on link loss."""
        with self.lock:
            self.cancelled = True
        try:
            with self.lock:
                require(self.connected and not self.link_error, self.link_error or 'M65 连接已断开')
                after = time.monotonic()
                if self.orange and self.orange.sid:
                    self._send(dict(op='publish', topic=orange_path.STOP, msg=dict(data=self.orange.sid)))
                    self.orange.reset()
                # Clear pre-stop rest windows so only post-stop samples can confirm rest.
                self.quiet = self.pose_since = None
                self._send(dict(op='publish', topic=STOP, msg=dict(data=5)))
            while time.monotonic() < after + timeout_s:
                with self.lock:
                    require(self.connected and not self.link_error, self.link_error or 'M65 连接已断开')
                    if self.stopped(after):
                        self.stop_unconfirmed = False
                        self.track_phase = ''
                        self.route_progress = None
                        self.sent = False
                        self.active = False
                        self.arrived = False
                        self.start = self.goal = None
                        self.plan = self.plan_id = None
                        self.error = ''
                        self.cancelled = False
                        return True, '已发 /navi_stop，已复核停车'
                time.sleep(0.05)
        except Exception:
            pass
        # Primary socket failed or timed out: mark unconfirmed first, then try a stop-only socket.
        with self.lock:
            self.stop_unconfirmed = True
        self.disconnect()
        if self.recover_stop_once(timeout_s=timeout_s):
            return True, '重连后已发 /navi_stop，已复核停车'
        return False, '停车未确认，请现场急停并复核'

    def recover_stop_once(self, timeout_s=LIMITS['car']['stop_timeout_s']):
        """Reconnect with STOP only (never advertises or sends GOAL) and confirm fresh rest."""
        ws = None
        timeout_exc = self._timeout_exception()
        try:
            ws = self._ws_connect(timeout=0.8)
            for topic in (POSE, ODOM, NAV):
                ws.send(json.dumps(dict(op='subscribe', topic=topic, queue_length=1)))
            ws.send(json.dumps(dict(op='advertise', topic=STOP, type='std_msgs/Int16')))
            ws.send(json.dumps(dict(op='publish', topic=STOP, msg=dict(data=5))))
            with self.lock:
                self.quiet = self.pose_since = self.last_pose = self.last_odom = self.rest_pose = None
                self.stamps.clear()
                self.offsets.clear()
                self.latest.pop(NAV, None)
            since = time.monotonic()
            while time.monotonic() < since + timeout_s and not self.closed.is_set():
                try:
                    raw = ws.recv()
                    if raw is None or raw == '':
                        return False
                    packet = json.loads(raw)
                except timeout_exc:
                    continue
                if packet.get('op') == 'publish' and packet.get('topic') in (POSE, ODOM, NAV):
                    with self.lock:
                        # Clear start/sent during recovery observation so old corridor/goal errors do not interfere.
                        self.start = self.goal = None
                        self.sent = self.active = self.arrived = False
                        if self.orange:
                            self.orange.reset()
                        self.observe(packet['topic'], packet['msg'], time.monotonic())
                        if self.stopped(since):
                            self.stop_unconfirmed = False
                            self.track_phase = ''
                            self.route_progress = None
                            self.error = ''
                            self.link_error = ''
                            self.cancelled = False
                            self.plan = self.plan_id = None
                            return True
        except Exception:
            return False
        finally:
            if ws is not None:
                try:
                    ws.close()
                except Exception:
                    pass
        return False

    def snapshot(self):
        now = time.monotonic()
        with self.lock:
            pose_item = self.latest.get(POSE)
            odom_item = self.latest.get(ODOM)
            floor_item = self.latest.get(FLOOR)
            pose_gap = now-pose_item[0] if pose_item is not None else None
            pose_fresh = pose_item is not None and now - pose_item[0] <= MAX_GAP
            odom_fresh = odom_item is not None and now - odom_item[0] <= MAX_GAP
            drive_ok, drive_reason = self.drive_mode_ok()
            map_id = str(floor_item[1].get('mapId')) if floor_item and isinstance(floor_item[1], dict) else ''
            map_ok = bool(map_id) and map_id == self.map_id
            if self.track_phase:
                map_ok = (map_ok and map_id == track.MAP_ID and not self.track_grid_error
                          and str(floor_item[1].get('floorId')) == track.FLOOR_ID)
            route = self.route_progress
            progress = route.progress if route else 0.
            leg = self.leg if self.track_phase in FIXED_MODES and self.sent else None
            if route and (self.parked is not None or (not route.fixed and self.report.get('already_at_start'))):
                progress = 1.
            return dict(
                path_backend=self.lap_backend if self.track_phase in FIXED_MODES else 'vendor',
                pnc=self.pnc_status(),
                pnc_fault=self.report.get('pnc_fault') if leg and self.error else None,
                track_id=track_for_mode(self.track_phase).TRACK_ID if self.track_phase else '',
                track_phase=self.track_phase,
                waiting_clearance_hit=(self.report.get('clearance_hit')
                                       if self.track_phase in FIXED_MODES and not self.sent and self.error else None),
                warnings=self.report.get('warnings', []),
                segment=route.segment if route else '',
                progress=progress,
                lap_leg=leg['name'] if leg else '',
                correcting=bool(leg and self._correction and self.parked is None),
                lap_owner=self.report.get('lap_owner', '') if leg else '',
                lap_complete=bool(self.track_phase == 'track_lap' and self.arrived and self.parked is not None
                                  and self.leg and self.leg['name'] == 'QDAP' and pose_fresh
                                  and self.stopped_at(track.at_start) and drive_ok),
                scan_complete=bool(self.track_phase == 'scan_transfer' and self.arrived and self.parked is not None
                                   and self.leg and self.leg.get('path_echo') and not self.error
                                   and pose_fresh and self.stopped() and drive_ok),
                online=bool(self.connected and not self.link_error),
                stop_unconfirmed=bool(self.stop_unconfirmed),
                drive_mode_ok=drive_ok,
                drive_reason=drive_reason,
                stopped=bool(self.connected and not self.link_error and self.stopped()),
                pose_gap_s=pose_gap,
                pose_xyyaw=pose_item[1].tolist() if pose_fresh else None,
                speed_mps=float(odom_item[1][0]) if odom_fresh else None,
                map_ok=map_ok,
                map_id=map_id,
                localized=bool(self.connected and self.localized()),
                error=self.link_error or self.error,
            )
