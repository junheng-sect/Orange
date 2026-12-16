"""One M65 map-frame navigation transaction, shared by the car-only and flight entries."""
import json
import math
from pathlib import Path
import sys
import threading
import time

import numpy as np

from vertical_profile import FOLLOW_PARAMETERS, validate_value
sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from tools.ugv.clearance import (TripError, YAW_LIMIT, check_corridor, clearance, map_obstacles,
                                 require, rotate, scan_points, wrap)
from car_bridge.calib import pose_xyyaw
from car_bridge.node import location_ok

POSE, ODOM, NAV = '/tracked_pose', '/raw_odom', '/navigation_status'
GOAL, STOP, PLAN = '/move_base_simple/goal', '/navi_stop', '/get_plan_movebase'
SCAN, GRID, FLOOR = '/scan', '/map', '/current_floormap'
LOC, ANDROID_LOC = '/location_status', '/androidmsg_locationstatus'
TASK = '/androidmsg_navigationstatus'
DRIVER = '/driver_info'
MAX_GAP = .5
REST_S = 2.
PLAN_LATERAL_LIMIT = .25
PLAN_REVERSE_LIMIT = .10
PLAN_LENGTH_RATIO = 1.35
PLAN_LENGTH_SLACK = .35
PLAN_CHORD_MIN = .25


def forward(start, distance):
    return (*tuple(start[:2] + rotate([distance, 0.], start[2])), start[2])


def pose_msg(p):
    return dict(header=dict(frame_id='map'), pose=dict(position=dict(x=p[0], y=p[1], z=0.),
                orientation=dict(x=0., y=0., z=math.sin(p[2]/2), w=math.cos(p[2]/2))))


def path_points(reply, start, goal, record=None):
    # The vendor path contains grid-snapped positions; coarse chords guard against large detours/turns.
    raw = reply['path']
    require(2 <= len(raw) <= 512 and all(p.get('header', {}).get('frame_id', '').strip('/') in ('', 'map')
                                 for p in raw), '厂家未返回 map 直达路径')
    # M65 may leave orientation empty/default in its grid samples. Honor explicit rotations.
    for item in raw:
        q = item['pose'].get('orientation', {})
        if any(q.get(k, 0.) for k in ('x', 'y', 'z')):
            require(abs(wrap(pose_xyyaw(item)[2]-start[2])) <= YAW_LIMIT,
                    '厂家规划姿态需要明显转向')
    pts = np.array([[p['pose']['position'][k] for k in ('x', 'y')] for p in raw], float)
    if record is not None and np.isfinite(pts).all():
        record['path_map_xy'] = pts.tolist()
    require(np.isfinite(pts).all() and np.linalg.norm(pts[0]-start[:2]) <= .08
            and np.linalg.norm(pts[-1]-goal[:2]) <= .08, '规划端点与起终点不匹配')
    pts = np.vstack([start[:2], pts, goal[:2]])
    local = rotate(pts-start[:2], -start[2])
    ds = np.linalg.norm(np.diff(pts, axis=0), axis=1)
    direct_length = np.linalg.norm(np.subtract(goal[:2], start[:2]))
    length = float(ds.sum())
    lateral = float(np.max(np.abs(local[:, 1])))
    reverse = float((np.maximum.accumulate(local[:, 0])-local[:, 0]).max())
    if record is not None:
        record.update(length_m=length, direct_m=float(direct_length), lateral_m=lateral, backtrack_m=reverse)
    length_limit = max(PLAN_LENGTH_RATIO * direct_length, direct_length + PLAN_LENGTH_SLACK)
    require(length <= length_limit and lateral <= PLAN_LATERAL_LIMIT and reverse <= PLAN_REVERSE_LIMIT,
            '厂家路径绕行或折返（路径 %.3f/%.3f m，横偏 %.3f/%.3f m，倒退 %.3f/%.3f m，实测/上限）'
            % (length, length_limit, lateral, PLAN_LATERAL_LIMIT, reverse, PLAN_REVERSE_LIMIT))
    for i in range(len(pts)-1):
        # Inspect headings over a coarse chord to ignore 5 cm grid kinks while rejecting sharp turns.
        delta = local[i+1:] - local[i]
        far = np.flatnonzero(np.linalg.norm(delta, axis=1) >= PLAN_CHORD_MIN)
        if far.size:
            d = delta[far[0]]
            require(abs(math.atan2(d[1], d[0])) <= YAW_LIMIT, '厂家路径需要明显转向')
    return pts


class CarTrip:
    """One socket lifetime per mission. A failed or ambiguous send consumes the single goal."""
    def __init__(self, url, map_id, connect=None):
        import websocket
        self.url, self.map_id = url, str(map_id)
        self.connect = connect or websocket.create_connection
        self.lock = threading.RLock()
        self.ws = self.connect(url, timeout=1.)
        self.latest, self.stamps, self.offsets = {}, {}, {}
        self.error = self.link_error = ''
        self.closed = threading.Event()
        self.start = self.goal = self.rest_pose = self.parked = None
        self.quiet = self.last_odom = self.last_pose = self.pose_since = None
        self.plan = self.plan_id = None
        self.sent = self.active = self.arrived = False
        self.motion_at = self.sent_at = None
        self.peak = 0.
        self.cancelled = False
        self.report = dict(goal_attempts=0, events=[], samples=[],
                           sample_fields=['s_since_goal', 'speed_mps', 'abs_yaw_rate_radps', 'pose_map_xyyaw',
                                          'odom_source_s', 'pose_source_s'])
        try:
            for topic in (POSE, ODOM, DRIVER, NAV, SCAN, GRID, FLOOR, LOC, ANDROID_LOC, TASK, GOAL, STOP, '/task_op'):
                self.send(dict(op='subscribe', topic=topic, queue_length=1,
                               throttle_rate=100 if topic == SCAN else 0))
            for topic, kind in ((GOAL, 'geometry_msgs/PoseStamped'), (STOP, 'std_msgs/Int16')):
                self.send(dict(op='advertise', topic=topic, type=kind))
        except BaseException:
            self.ws.close()
            raise
        self.reader = threading.Thread(target=self.receive, daemon=True)
        self.reader.start()

    def send(self, frame):
        self.ws.send(json.dumps(frame, allow_nan=False))

    def receive(self):
        import websocket
        try:
            while not self.closed.is_set():
                try:
                    packet = json.loads(self.ws.recv())
                except websocket.WebSocketTimeoutException:
                    continue
                with self.lock:
                    if packet.get('op') == 'publish':
                        self.observe(packet['topic'], packet['msg'], time.monotonic())
                    elif (packet.get('op') == 'service_response' and self.plan_id is not None
                          and packet.get('id') == self.plan_id):
                        self.plan = packet['values'] if packet.get('result') is True else {}
        except Exception as exc:
            with self.lock:
                reason = 'M65 反馈校验失败' if isinstance(exc, TripError) else 'M65 通信或反馈中断'
                self.link_error = '%s：%s' % (reason, exc)
                if self.sent:
                    self.link_error += '。停车未确认'

    def observe(self, topic, m, now):
        if topic in (POSE, ODOM, SCAN):
            stamp = m['header']['stamp']
            stamp = stamp['secs'] + stamp['nsecs'] / 1e9
            previous = self.stamps.get(topic)
            require(stamp > 0 and math.isfinite(stamp), '车端时间戳无效')
            if previous == stamp:
                return
            offset = now-stamp
            self.offsets[topic] = min(offset, self.offsets.get(topic, offset))
            if previous is not None and (stamp < previous or offset-self.offsets[topic] > MAX_GAP
                                         or now-self.latest[topic][0] > MAX_GAP or stamp-previous > MAX_GAP):
                self.quiet = self.pose_since = None
                if self.start is not None:
                    self.error = '车端反馈过期、断流或时间回跳'
            self.stamps[topic] = stamp
        if topic == POSE:
            require(m['header']['frame_id'].strip('/') == 'map', '车姿不在 M65 map 帧')
            m = np.array(pose_xyyaw(m))
            if (self.rest_pose is None or np.linalg.norm(m[:2]-self.rest_pose[:2]) > .015
                    or abs(wrap(m[2]-self.rest_pose[2])) > math.radians(2)):
                self.rest_pose, self.pose_since = m, now
            if self.pose_since is None:
                self.pose_since = now
            self.last_pose = now
            if self.start is not None:
                try:
                    self.check_pose(m)
                except TripError as exc:
                    self.error = str(exc)
        elif topic == ODOM:
            tw = m['twist']['twist']
            v, w = math.hypot(tw['linear']['x'], tw['linear']['y']), abs(tw['angular']['z'])
            require(math.isfinite(v+w), '车端里程计数值无效')
            still = v <= .01 and w <= .05
            self.quiet = (now if self.quiet is None else self.quiet) if still else None
            self.last_odom = now
            if self.start is not None and (not self.sent or self.parked is not None) and not still:
                self.error = '小车在静止阶段发生运动'
            if self.sent:
                if v > .01 and self.motion_at is None:
                    self.motion_at = now
                self.peak = max(self.peak, v)
                self.report['peak_mps'] = self.peak
                pose = self.latest.get(POSE)
                self.report['samples'].append([now-self.sent_at, v, w, pose[1].tolist() if pose else None,
                                               self.stamps[ODOM], self.stamps.get(POSE)])
            m = (v,w)
        elif topic == SCAN:
            m = scan_points(m)
        elif topic == GRID:
            m = map_obstacles(m)
        elif topic == FLOOR and FLOOR in self.latest:
            previous = self.latest[FLOOR][1]
            if any(m.get(key) != previous.get(key) for key in ('floorId', 'mapId')):
                self.error = '车端楼层或地图切换'
        elif topic == NAV:
            status = m['status']
            if self.sent:
                event = {k: value for k, value in m.items()
                         if k in ('status', 'x', 'y', 'z') and type(value) in (int, float) and math.isfinite(value)}
                self.report['events'].append([now-self.sent_at, topic, event])
                if status == 1:
                    if self.arrived:
                        self.error = '到达后出现新的导航活动'
                    self.active = True
                elif status == 2:
                    pose = self.latest.get(POSE)
                    if (self.active and self.motion_at is not None and pose and now-pose[0] <= MAX_GAP
                            and np.linalg.norm(pose[1][:2]-self.goal[:2]) <= .18
                            and math.hypot(m['x']-self.goal[0], m['y']-self.goal[1]) <= .10):
                        self.arrived = True
                else:
                    self.error = '厂家导航异常：%s' % status
            elif self.start is not None and status == 1:
                self.error = '发目标前已有导航活动'
        elif topic in (STOP, '/task_op') and self.start is not None and not self.cancelled:
            self.error = '小车收到外部任务控制：' + topic
        elif topic == GOAL and self.start is not None:
            own = self.sent and m.get('header', {}).get('frame_id') == 'map' and np.allclose(
                pose_xyyaw(m), self.goal, atol=1e-5, rtol=0)
            if not own or self.report.get('goal_echo'):
                self.error = '检测到其他导航目标'
            self.report['goal_echo'] = own
        elif topic == TASK and self.sent and m['data'] in (3, 51, 52, 84, 87):
            self.error = '厂家导航失败：%s' % m['data']
        self.latest[topic] = now, m
        if topic in (LOC, ANDROID_LOC) and self.start is not None and not self.localized():
            self.error = '小车定位失效'

    def localized(self):
        return location_ok(*(self.latest.get(k, (None, None))[1] for k in (LOC, ANDROID_LOC)))

    def get(self, topic, max_age=None):
        item = self.latest.get(topic)
        require(item and (max_age is None or time.monotonic()-item[0] <= max_age), topic+' 缺失或过期')
        return item[1]

    def stopped(self, after=None):
        if any(v is None for v in (self.last_odom, self.quiet, self.last_pose, self.pose_since)):
            return False
        return (time.monotonic()-min(self.last_pose, self.last_odom) <= MAX_GAP
                and min(self.last_odom, self.last_pose)-max(self.quiet, self.pose_since, after or 0.) >= REST_S)

    def check_pose(self, p):
        if self.sent:
            check_corridor(self.start, p, self.distance)
        anchor = self.parked if self.parked is not None else (None if self.sent else self.start)
        if anchor is not None:
            require(np.linalg.norm(p[:2]-anchor[:2]) <= .02 and abs(wrap(p[2]-anchor[2])) <= math.radians(2),
                    '小车在静止阶段偏移')

    def check(self):
        with self.lock:
            require(not self.link_error and not self.error and not self.cancelled, self.link_error or self.error or "本趟已中止")
            map_id = self.get(FLOOR)['mapId']
            require(str(map_id) == self.map_id, 'M65 地图 ID %s 与标定 ID %s 不符' % (map_id, self.map_id))
            require(self.localized(), 'M65 定位未就绪')
            self.get(GRID)
            self.get(ODOM, MAX_GAP)
            return self.get(POSE, MAX_GAP)

    def require_drive_mode(self):
        with self.lock:
            feedback = self.latest.get(DRIVER)
            require(feedback and time.monotonic() - feedback[0] <= MAX_GAP,
                    '预检不通过：M65 电机锁反馈 /driver_info 缺失或过期')
            value = feedback[1].get('MotorEnabled')
            # On the M65, 1 is freewheel; autonomous driving reports 0.
            require(type(value) is int and value in (0, 1),
                    '预检不通过：M65 电机锁反馈 MotorEnabled 无效：%r' % value)
            require(value == 0, '预检不通过：M65 电机锁已打开，当前为自由手推；请关闭电机锁后重试')

    def capture(self, distance=FOLLOW_PARAMETERS['distance']['default']):
        with self.lock:
            self.require_drive_mode()
            p = self.check()
            require(not self.sent and self.plan_id is None, '目标已规划，禁止重设起点')
            require(self.stopped(), '起始车姿及 /raw_odom 尚未连续停稳 2 s')
            nav = self.latest.get(NAV)
            require(not nav or nav[1]['status'] != 1 or time.monotonic()-nav[0] > 3., '小车已有活动导航')
            self.distance = validate_value('distance', distance, FOLLOW_PARAMETERS)
            self.start = p.copy()
            self.goal = np.array(forward(p, self.distance))
            self.report.update(distance_m=self.distance, start_map=p.tolist(), goal_map=self.goal.tolist())
            return p

    def checked_plan(self, guard, *, preflight):
        stage = 'preflight' if preflight else 'navigation'
        guard()
        with self.lock:
            self.check()
            require(self.start is not None and not self.sent and self.plan_id is None, '本趟目标已使用')
            require(self.stopped(), '请求规划前小车未停稳')
            self.plan_id = 'test2-plan-' + stage
            self.plan = None
            record = dict(start_map=self.start.tolist(), goal_map=self.goal.tolist())
            self.report.setdefault('plans', {})[stage] = record
            self.send(dict(op='call_service', id=self.plan_id, service=PLAN,
                           args=dict(start=pose_msg(self.start), goal=pose_msg(self.goal))))
        deadline = time.monotonic()+8.
        while self.plan is None:
            guard()
            self.check()
            require(time.monotonic()<deadline, 'M65 直达规划超时')
            time.sleep(.04)
        pts = path_points(self.plan, self.start, self.goal, record)
        with self.lock:
            clearance(pts, self.get(GRID), self.get(SCAN, MAX_GAP), self.check(), record=self.report)
            if preflight:
                # The armed takeoff re-samples the start. Never reuse this plan to move.
                self.plan_id = None
        return pts

    def navigate(self, guard):
        pts = self.checked_plan(guard, preflight=False)
        guard()
        with self.lock:
            self.check()
            require(self.stopped(), '发目标前小车未停稳')
            self.sent, self.sent_at = True, time.monotonic()
            self.report.update(goal_attempts=1, goal_wall=time.time(), plan_map=pts.tolist())
            self.send(dict(op='publish', topic=GOAL, msg=pose_msg(self.goal)))
        while True:
            guard()
            with self.lock:
                p = self.check()
                require(time.monotonic()-self.sent_at < 40., '小车导航或停车确认超时')
                # Recheck the remaining straight segment against current laser returns.
                remaining = np.array([p[:2], self.goal[:2]])
                clearance(remaining, self.get(GRID), self.get(SCAN, MAX_GAP), p, record=self.report)
                if self.arrived and self.stopped(self.sent_at) and self.motion_at is not None:
                    error = float(np.linalg.norm(p[:2]-self.goal[:2]))
                    self.report.update(peak_mps=self.peak, motion_to_rest_s=max(self.quiet, self.pose_since)-self.motion_at,
                                       stop_error_m=error, parked_map=p.tolist(), confirmed_wall=time.time())
                    require(error <= .10+1e-9, '停车位置误差 %.3f m 超过 10 cm' % error)
                    self.parked = p.copy()
                    return self.parked
            time.sleep(.04)

    def stop_and_verify(self):
        # Even after localization/failure latches, confirm stop from new, distinct feedback.
        self.cancelled = True
        try:
            with self.lock:
                require(not self.link_error, self.link_error)
                after = time.monotonic()
                self.send(dict(op='publish', topic=STOP, msg=dict(data=5)))
            while time.monotonic() < after+4.:
                with self.lock:
                    require(not self.link_error, self.link_error)
                    if self.stopped(after):
                        return '已发 /navi_stop，已复核停车'
                time.sleep(.05)
        except Exception:
            print('M65 通信中断，停车未确认；尝试重连停车', flush=True)
            self.close()
            if self.stop_on_new_connection():
                return '重连后已发 /navi_stop，已复核停车'
        return '停车未确认，请现场急停并复核'

    def stop_on_new_connection(self):
        import websocket
        # A recovery socket has no goal publisher and its own feedback window.
        ws = None
        try:
            ws = self.connect(self.url, timeout=.8)
            for topic in (POSE, ODOM):
                ws.send(json.dumps(dict(op='subscribe', topic=topic, queue_length=1)))
            ws.send(json.dumps(dict(op='advertise', topic=STOP, type='std_msgs/Int16')))
            ws.send(json.dumps(dict(op='publish', topic=STOP, msg=dict(data=5))))
            with self.lock:
                self.quiet = self.pose_since = self.last_pose = self.last_odom = self.rest_pose = None
                self.stamps.clear()
                self.offsets.clear()
            since = time.monotonic()
            while time.monotonic() < since+4.:
                try:
                    packet = json.loads(ws.recv())
                except websocket.WebSocketTimeoutException:
                    continue
                if packet.get('op') == 'publish' and packet.get('topic') in (POSE, ODOM):
                    with self.lock:
                        self.observe(packet['topic'], packet['msg'], time.monotonic())
                        if self.stopped(since):
                            return True
        except Exception:
            return False
        finally:
            if ws is not None:
                ws.close()
        return False

    def close(self):
        self.closed.set()
        self.ws.close()
        if self.reader.is_alive():
            self.reader.join(timeout=1.)
