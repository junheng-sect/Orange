#!/usr/bin/env python3
"""静止车顶起飞，沿当前车头方向跟随 1 m，停稳对准后降落。单次运行。"""
import argparse
import math
import os
from pathlib import Path
import signal
import sys
import time

import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
sys.path[:0] = [str(HERE), str(HERE.parent), str(ROOT)]
from scripts.flight_profile import MAP, TETHER_SYNC_VALUES as PLAN
from orange_gates import LIMITS
from orange_gates.events import WarnTracker, fault_event, format_error, format_warning, measurement, record_state
from math_util import rotation, wrap, xyz
from roof_feed import OFFSET_TOPIC
from mission_test6 import Roof
from trip_progress import report
from test5_grid import Corridor
from tools.ugv.ugv_client import UGVClient

CAR, FOLLOW, ROOF = LIMITS['car'], LIMITS['follow'], LIMITS['roof_landing']
NAV, READY = LIMITS['navigation'], LIMITS['readiness']
PERIOD = 1 / 15  # 与精简版 test6 同频


def line(start):
    """车端原生 map，米、弧度。联合 map 的标定平移和偏航不参与下发。"""
    x, y, yaw = start
    if not all(map(math.isfinite, start)):
        raise ValueError('车端起点非有限')
    return [(x+s*math.cos(yaw), y+s*math.sin(yaw), yaw)
            for s in np.linspace(0., PLAN['distance'], 31).tolist()]


def require(ok, reason, code='0305', *metrics):
    if not ok:
        event = fault_event(code, reason, 'simple_test5', 'test5', None, metrics)
        raise RuntimeError(format_error(event))


def preflight(mapping):
    import rosgraph
    import roslib.packages
    from drone_mapping.prior_grid import verify
    require(mapping.name == MAP, '室内地图与任务不匹配', '0115')
    verify(mapping)
    require(roslib.packages.find_node('plan_env', 'tether_trip_grid'), '缺少专属净空程序', '0601')
    publishers = dict(rosgraph.Master('/test5_session').getSystemState()[0])
    require(not publishers.get('/mavros/setpoint_raw/local'), '飞控输出已被占用', '0404')


def at_rest(twist):
    return (math.hypot(twist['linear']['x'], twist['linear']['y']) <= CAR['rest_speed_mps']
            and abs(twist['angular']['z']) <= CAR['rest_yaw_rate_radps'])


def close_to(pose, anchor, xy, angle):
    return (math.dist(pose[:2], anchor[:2]) <= xy
            and abs(math.degrees(wrap(pose[2]-anchor[2]))) <= angle)


class Arrival:
    """必须见到本段 MOVING、运动反馈、有效 ARRIVED 和连续静止，旧报到不能放行。"""
    def __init__(self, goal):
        self.goal = goal
        self.moving = self.motion = False
        self.since = self.anchor = None

    def update(self, state, p, still, now, confirmed):
        require(not (self.moving and state == 'IDLE'), '行驶任务已中断', '0405')
        self.moving |= state == 'MOVING'
        self.motion |= state == 'MOVING' and not still
        if state != 'ARRIVED' or not confirmed or not still or not self.moving or not self.motion:
            self.since = None
            return False
        require(math.dist(p[:2], self.goal[:2]) <= CAR['arrival_distance_m'], '到站回报与目标不符')
        if self.since is None or not close_to(p, self.anchor, CAR['rest_pose_m'], CAR['rest_yaw_deg']):
            self.since, self.anchor = now, p
        return now-self.since >= CAR['stopped_s']


class StraightFollow:
    def __init__(self, uav, car, bridge, site, grid, check, banner, inputs):
        self.uav, self.car, self.bridge, self.site = uav, car, bridge, site
        self.grid, self.check, self.banner = grid, check, banner
        self.seen = {}
        self.sent = self.takeoff_requested = False
        self.phase = ''
        self.journal = dict(task='simple_test5', parameters=PLAN, map_id=MAP)
        self.warnings = WarnTracker()
        self.inputs = inputs
        self.parked = self.home = None

    def phase_change(self, phase, text):
        self.phase = phase
        report(phase, text)
        record_state(self.journal, 'test5', text, phase, time.time(), kind='phase')
        self.banner('test5 | ' + text)
        print('[test5]', text, flush=True)

    def recent(self, name, msg, ttl):
        last, at = self.seen.get(name, (None, 0.))
        if msg is not last:
            self.seen[name] = msg, time.monotonic()
            at = self.seen[name][1]
        require(msg is not None and time.monotonic()-at <= ttl, name + ' 缺失或过期', '0102')
        return msg

    def telemetry(self):
        from car_bridge.calib import pose_xyyaw
        from car_bridge.node import location_ok
        b, car = self.bridge, self.car
        self.check()
        require(not car._closed, '小车连接已断开，停车未确认', '0309')
        floor = b.get('/current_floormap') or {}
        require(str(floor.get('mapId')) == str(self.site['car_map_id']), '车图与标定不符', '0115')
        require(location_ok(b.get('/location_status'), b.get('/androidmsg_locationstatus')),
                '小车须重新定位', '0118')
        driver = b.get('/driver_info', CAR['feedback_gap_s']) or {}
        require(driver.get('MotorEnabled') == 0, '缺少 M65 驱动反馈或处于手推模式', '0309')
        require(b.get('/scan', CAR['scan_timeout_s']), '未收到新鲜车端激光', '0701')
        state = (b.get('/ugv/state', CAR['feedback_gap_s']) or {}).get('data')
        require(state in ('MOVING', 'IDLE', 'ARRIVED'), '未收到小车控制器反馈', '0309')
        require((b.get('/navigation_status', CAR['activation_timeout_s']) or {}).get('status') != 1,
                '检测到其他导航任务', '0405')
        raw = self.recent('车姿', car.pose, FOLLOW['pose_age_s'])
        od = self.recent('轮速', car.odom, FOLLOW['pose_age_s'])
        require(raw['header']['frame_id'].strip('/') == 'map', '小车路径需使用车端 map', '0105')
        pose = pose_xyyaw(raw)
        still = at_rest(od['twist']['twist'])
        self.drive_state = state
        if not self.sent or self.parked is not None:
            require(state in ('IDLE', 'ARRIVED') and still, '小车在驻车阶段发生运动', '0405')
            anchor = self.parked if self.parked is not None else self.home
            if anchor is not None:
                require(close_to(pose, anchor, CAR['rest_pose_m'], CAR['rest_yaw_deg']),
                        '车位相对驻车参考发生偏移', '0405')
        else:
            from tools.ugv.clearance import check_corridor
            check_corridor(self.home, pose, PLAN['distance'])
        return pose, still

    def drive_clear(self):
        from tools.ugv.clearance import map_obstacles, scan_points, clearance
        p, _ = self.telemetry()
        require(close_to(p, self.home, FOLLOW['departure_m'], FOLLOW['departure_deg']),
                '小车已离开预检起点', '0405')
        grid = self.bridge.get('/map')
        require(grid is not None, '没有车端地图', '0701')
        scan = self.bridge.get('/scan', CAR['scan_timeout_s'])
        require(scan is not None, '车端激光过期', '0701')
        clearance(np.array(self.path)[:, :2], map_obstacles(grid), scan_points(scan), np.array(p))

    def prepare(self):
        import rospy
        from geometry_msgs.msg import Vector3Stamped, Vector3
        from std_msgs.msg import Header
        u = self.uav
        self.phase_change('PREFLIGHT', '保持上锁，检查起始车位与 1 m 走廊')
        self.home, _ = self.telemetry()
        self.path = line(self.home)
        self.roof = Roof(u)
        self.roof.z = u.pose('map')[2]+PLAN['height']
        self.initial = np.array(u.pose('drone_odom')[:3])
        # M65 投影与既有车顶任务一致。保留实测起飞偏置，不假设飞机在车中心。
        require(abs(self.roof.offset[0]) <= .325 and abs(self.roof.offset[1]) <= .275,
                '起飞点不在 M65 车顶投影内')
        require(abs(math.degrees(wrap(math.radians(self.roof.yaw_offset)))) <= FOLLOW['initial_yaw_deg'],
                '请将飞机与车头同向摆放')
        tf = u.buf.lookup_transform('drone_odom', 'map', rospy.Time()).transform
        self.r, self.t = rotation(tf.rotation), xyz(tf.translation)
        heading = math.radians(u.pose('map', car=True)[3])
        a = self.to_odom(self.roof.point())
        b = a + self.r @ np.array([math.cos(heading), math.sin(heading), 0.])*PLAN['distance']
        self.route = [a,b]
        for p in self.route:
            require(np.all(p >= u.c.bounds_min) and np.all(p <= u.c.bounds_max),
                    '预计飞行走廊越界', '0505')
        require(u.pose()[2]+PLAN['height'] <= u.c.max_map_z, '车顶起飞将超出地图限高', '0503')
        self.drive_clear()
        u.pub['roof_offset'].publish(Vector3Stamped(
            Header(stamp=rospy.Time.now(), frame_id='car_base'), Vector3(*self.roof.offset)))
        print('车端 map 起终点（m、rad）', self.path[0], self.path[-1], flush=True)
        self.journal.update(path=self.path, roof_offset=self.roof.offset.tolist(), follow_profile='shaped-pva',
                            corridor=[p.tolist() for p in self.route])

    def to_odom(self, p):
        return self.r @ np.asarray(p[:3]) + self.t

    def sample(self):
        u = self.uav
        pose, still = self.telemetry()
        self.monitor()
        actual, target = u.pose('map'), self.roof.point()
        error = math.dist(actual[:2], target[:2])
        angle = abs(math.degrees(wrap(math.radians(actual[3]-target[3]))))
        require(math.isfinite(error + angle), '随动参考无效', '0311')
        # F25 为质量告警。发车和降落分别需要连续对准，下降偏心另行保护。
        for code, key, value, unit in (('0842', 'xy_error_m', error, 'm'),
                                       ('0843', 'yaw_error_deg', angle, '°')):
            if value > FOLLOW[key]:
                metrics = dict(source='F25', metric=key, actual=value, limit=FOLLOW[key], unit=unit)
                if self.warnings.record(code, '机车随动偏差', self.phase, **metrics):
                    print(format_warning(code, '机车随动偏差', **metrics), flush=True)
        if self.phase == 'LANDING':
            require(error <= ROOF['descent_xy_m'], '下降偏心，请接管', '0848',
                    measurement('xy', '降落偏差', error, ROOF['descent_xy_m'], 'm'))
        aligned = (error <= ROOF['alignment_xy_m'] and angle <= ROOF['alignment_yaw_deg']
                   and abs(actual[2]-target[2]) <= LIMITS['takeoff']['stable_position_m']
                   and self.speed <= ROOF['alignment_speed_mps'])
        return pose, still, target, aligned

    def ground_clear(self, armed):
        u = self.uav
        self.sample()
        u.guard('IDLE')
        require(u.ext.landed_state == 1, '起飞请求前离地', '0403')
        require(u.fcu.connected and u.fcu.mode == 'POSCTL'
                and (armed is None or u.fcu.armed == armed), '需保持地面 POSCTL 和预期解锁状态')
        require(self.speed <= FOLLOW['ground_speed_mps'] and
                math.dist(u.pose('drone_odom')[:3], self.initial) <= READY['ground_motion_m'],
                '地面飞机未静止或已离开起飞点')
        return self.grid.check('entry', self.route)

    def wait_arm(self):
        u = self.uav
        start = time.monotonic()
        last = ''
        while True:
            issue = self.ground_clear(False)
            if not issue and time.monotonic()-start >= CAR['stopped_s']:
                break
            if issue and issue != last:
                print('地面等待净空', issue, flush=True)
                last = issue
            require(time.monotonic()-start < READY['startup_s'], issue or '地面检查超时', '0701')
            time.sleep(PERIOD)
        self.drive_clear()
        require(not u.fcu.armed, '就绪前已解锁，取消本趟')
        self.phase_change('WAIT_ARM', '走廊通过 | CH6 拨高录包 | POSCTL 人工解锁')
        while not u.fcu.armed:
            issue = self.ground_clear(None)
            require(not issue, issue, '0701')
            time.sleep(PERIOD)
        self.phase_change('COUNTDOWN', '已解锁，倒计时 3 s 后自动起飞')
        end = time.monotonic()+PLAN['delay']
        while time.monotonic() < end:
            issue = self.ground_clear(True)
            require(not issue, issue, '0701')
            time.sleep(PERIOD)
        self.drive_clear()
        issue = self.ground_clear(True)
        require(not issue, issue, '0701')

    def flying(self, state):
        self.uav.guard(state)
        require(self.uav.fcu.armed and self.uav.ext.landed_state == 2, '未确认在空', '0801')
        pose, still, target, aligned = self.sample()
        actual = np.array(self.uav.pose('drone_odom')[:3])
        # 当前制动段、机位到车顶参考点、余下直行走廊一起复核。
        speed = np.linalg.norm(self.velocity)
        stop = actual + self.velocity * (NAV['clearance_lease_s']+speed/(2*self.uav.c.follow_max_acc))
        why = self.grid.check('trajectory', [stop, actual, self.to_odom(target), self.route[-1]])
        require(not why, why, '0701')
        if state == 'FOLLOWING':
            self.uav.send_follow(*target)
        return pose, still, aligned

    def follow(self):
        u = self.uav
        self.phase_change('HOVER', '悬停 3 s，复核走廊')
        start = time.monotonic()
        while self.grid.check('trajectory', self.route):
            self.sample()
            u.guard('HOVER')
            require(time.monotonic()-start < READY['grid_warmup_s'], '空中走廊复核未通过', '0701')
            time.sleep(PERIOD)
        while time.monotonic()-start < PLAN['hover']:
            self.flying('HOVER')
            time.sleep(PERIOD)
        self.drive_clear()
        self.flying('HOVER')
        self.phase_change('ALIGN', '等随动接管及车顶对准，小车仍驻车')
        u.send_follow(*self.roof.point())
        u.wait(lambda: u.state == 'FOLLOWING', FOLLOW['handoff_timeout_s'], 'HOVER')
        since = None
        while True:
            p, _, aligned = self.flying('FOLLOWING')
            now = time.monotonic()
            since = (since or now) if aligned else None
            if since and now-since >= FOLLOW['dispatch_settle_s']:
                break
            time.sleep(PERIOD)
        self.phase_change('ROUTE', '小车沿车头直行 1 m | 飞机随动')
        self.drive_clear()
        require(self.flying('FOLLOWING')[2], '发车前未保持对准，小车不发车')
        arrival = Arrival(self.path[-1])
        self.sent = True
        self.car.send_path(self.path)
        end = time.monotonic()+NAV['path_timeout_s']
        while True:
            p, still, _ = self.flying('FOLLOWING')
            now = time.monotonic()
            require(now < end, '行驶未完成，申请停车')
            # 直连客户端与独立监测连接都必须看到 ARRIVED，防止沿用旧报到。
            if arrival.update(self.car.state, p, still, now, self.drive_state == 'ARRIVED'):
                self.parked = p
                break
            time.sleep(PERIOD)
        self.phase_change('PARK', '到站停稳，复核车顶降落位置')
        self.journal['parked'] = list(self.parked)
        since = None
        while True:
            _, _, aligned = self.flying('FOLLOWING')
            now = time.monotonic()
            since = (since or now) if aligned else None
            if since and now-since >= ROOF['alignment_duration_s']:
                break
            time.sleep(PERIOD)
        u.stop()
        u.wait(lambda: u.state == 'HOVER', FOLLOW['handoff_timeout_s'], 'FOLLOWING')

    def execute(self):
        self.prepare()
        self.wait_arm()
        self.phase_change('TAKEOFF', '自动起飞至车顶上方 0.70 m')
        issue = self.ground_clear(True)
        require(not issue, issue, '0701')
        self.takeoff_requested = True
        self.uav.takeoff(PLAN['height'])
        self.follow()
        self.phase_change('LANDING', '已对准，按 0.10 m/s 下降')
        require(self.flying('HOVER')[2], '退出随动后未对准车顶，请接管', '0849')
        self.uav.land(PLAN['land_vel'])
        self.phase_change('DONE', '已着地上锁 | CH6 拨低或按 Ctrl+C 关包退出')

    def monitor(self):
        s = self.inputs
        # 独立直连的轮速正常也不能代替控制节点实际依赖的车桥输入。
        if self.phase in ('PREFLIGHT', 'HOVER', 'ALIGN', 'ROUTE', 'PARK'):
            s.get('/car/odom')
            s.get('/car/pose')
        require(s.get('/winch/state').data in ('LOW', 'MID', 'HIGH')
                and s.get('/winch/duty').data >= 0
                and math.isfinite(s.get('/winch/distance').data), '绕线器或车机端点反馈失效')
        require(s.localized(), '无人机重定位失效', '0114')
        require(s.get('/mavros/state').connected, '飞控已断连', '0201')
        s.get('/mavros/extended_state')
        o = s.get('/uav/odom')
        v = o.twist.twist.linear
        self.velocity = rotation(o.pose.pose.orientation) @ xyz(v)
        self.speed = float(np.linalg.norm(self.velocity))
        require(math.isfinite(self.speed), '无人机速度非有限', '0109')
        self.uav.pose('map', car=True)
        self.uav.pose('map')

    def abort(self):
        # 车端无失联自停保证。停车请求与飞机刹停并行，不能拿请求已发代替实测停稳。
        import threading
        if self.sent:
            def stop_car():
                try:
                    self.car.stop()
                except Exception as exc:
                    print(format_error(fault_event('0309', str(exc), 'simple_test5', 'M29', None)), flush=True)
            threading.Thread(target=stop_car, daemon=True).start()
        if self.takeoff_requested:
            self.uav.stop()
        if self.sent:
            since = None
            end = time.monotonic()+CAR['stop_wait_s']
            while time.monotonic() < end:
                now = time.monotonic()
                try:
                    od = self.recent('轮速', self.car.odom, CAR['feedback_gap_s'])
                    stopped = not self.car._closed and self.car.state == 'IDLE' and at_rest(od['twist']['twist'])
                except (RuntimeError, TypeError, KeyError):
                    stopped = False
                since = (since or now) if stopped else None
                if since and now-since >= CAR['stopped_s']:
                    self.phase_change('STOP', '小车已回报 IDLE 并停稳，核对飞机状态')
                    return
                time.sleep(PERIOD)
            self.phase_change('STOP_UNKNOWN', '停车未确认！现场急停，飞手接管')


class Inputs:
    """手飞底座和 UAV 的被动反馈。飞控状态以本机接收时刻计时。"""
    def __init__(self, mapping):
        import rospy
        from geometry_msgs.msg import PoseStamped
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
                ('/car/pose', PoseStamped, LIMITS['localization']['odom_timeout_s']),
                ('/car/odom', Odometry, LIMITS['localization']['odom_timeout_s']),
                ('/drone_reloc/status', String, LIMITS['localization']['reloc_status_s']),
                ('/rc_record/status', String, LIMITS['readiness']['connect_s']),
                ('/winch/state', String, LIMITS['winch']['status_s']),
                ('/winch/duty', Int32, LIMITS['winch']['status_s']),
                ('/winch/distance', Float32, LIMITS['winch']['status_s'])):
            self.ttl[name] = ttl
            self.subs.append(rospy.Subscriber(name, kind, save, callback_args=name, queue_size=1))

    def get(self, name):
        at, msg = self.latest.get(name, (0., None))
        age, limit = time.monotonic()-at, self.ttl[name]
        if msg is None or age > limit:
            code = '0202' if name == '/mavros/state' else '0113'
            metrics = () if msg is None else (measurement('age', '接收龄', age, limit, 's'),)
            require(False, name+' 未收到有效反馈', '0102' if name.startswith('/car/') else code, *metrics)
        return msg

    def localized(self):
        import json
        s = json.loads(self.get('/drone_reloc/status').data)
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


class Shutdown:
    """收尾期间信号只记请求，不能打断停车或跳过飞控确认。"""
    def __init__(self, inputs, banner):
        self.inputs, self.banner = inputs, banner
        self.requested = False

    def request(self, signum, frame):
        self.requested = True

    def protect(self):
        for sig in (signal.SIGINT, signal.SIGHUP, signal.SIGTERM):
            signal.signal(sig, self.request)

    def wait_ground(self):
        self.after = time.monotonic()
        self.banner('test5 | 等待飞控重新确认着地上锁，保持定位')
        while not self.inputs.grounded(self.after):
            time.sleep(.1)

    def wait_recording(self):
        shown = False
        while True:
            if not self.inputs.grounded(self.after):
                self.wait_ground()
                shown = False
                continue
            if self.requested:
                # fusion.sh 正常停止录包节点，由 rospy.on_shutdown 写尾帧和索引。
                return
            try:
                if 'state=REC ' not in self.inputs.get('/rc_record/status').data:
                    return
            except RuntimeError:
                print(format_warning('1004', '关包反馈不可用，退出时核对索引', source='O07'), flush=True)
                return
            if not shown:
                self.banner('test5 | 已上锁，CH6 拨低或按 Ctrl+C 关包退出')
                shown = True
            time.sleep(.2)


def run_test5(mapping, site, launch, check, banner, mode, *, attached=False):
    import json
    import rospy
    import rosgraph
    import tempfile
    from car_bridge.node import Bridge
    from geometry_msgs.msg import Vector3Stamped
    from tools.ugv.robot_ssh import parse_car_endpoint
    from uav_client import UAVClient

    class MonitoredUAV(UAVClient):
        watch = None
        def wait(self, predicate, timeout=None, during=None):
            def guarded():
                if self.watch:
                    self.watch()
                return predicate()
            super().wait(guarded, timeout, during)

    logdir = Path(os.environ['ORANGE_TRIP_FOLDER']) if attached else Path(tempfile.mkdtemp(prefix=time.strftime('%Y%m%d_%H%M%S_test5_'),
                                   dir=str(Path.home()/'test_data')))
    print('test5 日志', logdir, flush=True)
    banner('test5 | 等待地面检查，保持上锁')
    inputs = Inputs(mapping)
    shutdown = Shutdown(inputs, banner)
    grid = Corridor()
    url = 'ws://%s:%d' % parse_car_endpoint(os.environ['CAR_HOST'])
    bridge = Bridge(url, topics=[(k, 0) for k in ('/driver_info','/ugv/state','/map','/current_floormap',
                                                 '/location_status','/androidmsg_locationstatus',
                                                 '/navigation_status')] + [('/scan', 100)])
    bridge.start()
    mission = car = None
    try:
        os.environ['ROS_PACKAGE_PATH'] = str(HERE.parent)+':'+os.environ['ROS_PACKAGE_PATH']
        if not attached:
            launch('无人机控制', 'roslaunch', '--wait', str(HERE.parent/'uav.launch'),
                   'map_dir:='+str(mapping), 'roof_follow:=true', 'enable_output:=true')
        end = time.monotonic()+READY['startup_s']
        while ('/uav/odom' not in inputs.latest or not rospy.has_param('/uav_ego/grid_map/prior_grid_file')
               or not inputs.grounded(0)):
            check()
            require(time.monotonic() < end, '等待地面状态或 EGO 参数超时')
            time.sleep(.1)
        uav = MonitoredUAV()
        uav.pub['roof_offset'] = rospy.Publisher(OFFSET_TOPIC, Vector3Stamped, queue_size=1, latch=True)
        car = UGVClient()
        mission = StraightFollow(uav, car, bridge, site, grid, check, banner, inputs)
        grid.start(mapping, logdir)
        while time.monotonic() < end:
            check()
            require(inputs.grounded(0), '请保持着地上锁')
            if (uav.ready and uav.state == 'IDLE' and uav.current and uav.car and
                    all(p.get_num_connections() for p in uav.pub.values()) and
                    car.pose and car.odom and car.state and bridge.get('/map')
                    and set(inputs.ttl) <= inputs.latest.keys() and
                    uav.buf.can_transform('drone_odom', 'map', rospy.Time())):
                break
            time.sleep(.1)
        else:
            raise RuntimeError('UAV 或小车遥测未就绪')
        pubs = dict(rosgraph.Master('/test5_session').getSystemState()[0])
        require(pubs.get('/mavros/setpoint_raw/local') == ['/uav'], '飞控输出不独占', '0404')
        uav.watch = mission.sample
        mission.execute()
    except BaseException as exc:
        shutdown.protect()
        if isinstance(exc, KeyboardInterrupt):
            shutdown.requested = True
        banner('test5 中止 | 核对停车，飞手接管')
        print('test5 中止', str(exc) or type(exc).__name__, flush=True)
        if mission:
            mission.journal['interrupted'] = str(exc) or type(exc).__name__
            mission.abort()
        raise
    finally:
        shutdown.protect()
        shutdown.wait_ground()
        mode.publish('OFF')
        grid.close()
        bridge.stop.set()
        if car:
            car.__exit__(None, None, None)
        if mission:
            mission.journal['warnings'] = mission.warnings.summary()
            (logdir/'mission.json').write_text(json.dumps(mission.journal, ensure_ascii=False, indent=2))
        shutdown.wait_recording()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument('--dry-run', action='store_true', help='仅打印离线预览（默认）')
    mode.add_argument('--run', action='store_true', help='实机单趟，人工解锁触发')
    if parser.parse_args().run:
        os.execv('/bin/bash', ['bash', str(HERE/'manual_car.sh'), '--test5'])
    print('test5 离线预览 | 不连接设备、不发指令')
    print('当前位置，沿车头直行 %.2f m，%d 点，不归位、不返回' %
          (PLAN['distance'], len(line((0., 0., 0.)))))
    print('自动收线 → 地面净空 → POSCTL 人工解锁 → %.1f s 后请求 OFFBOARD'
          ' → 相对起飞 %.2f m → 悬停 %.1f s → 对准随动 → 到站停稳 → %.2f m/s 慢降' %
          (PLAN['delay'], PLAN['height'], PLAN['hover'], PLAN['land_vel']))


if __name__ == '__main__':
    main()
