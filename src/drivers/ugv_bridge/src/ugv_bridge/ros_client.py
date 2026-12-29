"""车载随动与空车验证的本地 ROS 控车客户端。断联后本次实例永久失效。"""
import math
import threading
import time
from xmlrpc.client import ServerProxy

from orange_gates import DIGEST, LIMITS
from .pace import decode_pace, RestWindow

STALE = LIMITS['bridge']['stale_s']
FRESH = LIMITS['localization']['odom_timeout_s']
UGV = LIMITS['ugv']


class RoofObstacle(RuntimeError):
    """只由本趟行车命令的专用回执触发。"""


def roof_result(data, token=None, *, mn_obstacles=False):
    parts = (data or '').split()
    if mn_obstacles:
        # mn1 车段号 状态 确认帧数 门限指纹 当前连续命中数 首次命中戳 最新有效扫描戳
        frames = UGV['mn_obstacle_frames']
        if (len(parts) != 8 or parts[0] != 'mn1' or parts[3:5] != [str(frames), DIGEST]
                or not all(s.isascii() and s.isdigit() and len(s) <= 20 for s in parts[5:])):
            raise RuntimeError('右排激光策略或门限指纹不匹配，请核对车桥和车端版本')
        count, first, last = map(int, parts[5:])
        if (count > frames or (parts[2] == 'OBSTACLE') != (count == frames)
                or bool(first) != bool(count) or first > last or (count > 1 and first == last)
                or (parts[2] == 'ARRIVED' and not last)):
            raise RuntimeError('右排激光计数与车端回执不一致')
    elif len(parts) != 3 or parts[0] != 'v1':
        raise RuntimeError('未收到支持遇障取消的车端回执')
    if (not parts[1].isdigit()
            or parts[2] not in {'READY','REJECTED','MOVING','OBSTACLE','CANCELLED','ARRIVED'}):
        raise RuntimeError('未收到支持遇障取消的车端回执')
    if token is None:
        return parts[2]
    if parts[1] != str(token):
        return None
    if parts[2] == 'OBSTACLE':
        if mn_obstacles:
            raise RoofObstacle(f'小车 {token} 激光连续命中 {count}/{frames} 帧，'
                               f'首末时间 {first} 至 {last} ns，已取消剩余路线')
        raise RoofObstacle('小车遇障，已取消剩余路线')
    if parts[2] not in ('MOVING','ARRIVED'):
        raise RuntimeError('小车拒绝或取消了本趟随动')
    return parts[2]


def xyyaw(msg):
    p, q = msg.pose.position, msg.pose.orientation
    norm = math.hypot(q.x, q.y, q.z, q.w)
    if not norm or not all(map(math.isfinite, (p.x, p.y, p.z, norm))):
        raise ValueError('无效车姿')
    return p.x, p.y, math.atan2(2*(q.w*q.z+q.x*q.y), norm*norm-2*(q.y*q.y+q.z*q.z))


def check_status(status, map_id, floor_id=None):
    if not status.ws_connected:
        raise RuntimeError('车桥未连接，请检查小车电源、网络和 ugv_bridge.service')
    if not status.map_id or status.map_id != str(map_id):
        raise RuntimeError('车图与标定或路线不一致')
    if floor_id is not None and status.floor_id != str(floor_id):
        raise RuntimeError('小车楼层与路线不一致')
    if not status.location_ok:
        raise RuntimeError('请核对小车重定位')


class Arrival:
    def __init__(self, pnc):
        self.pnc = pnc
        self.reset(None)

    def reset(self, home, *, car_token=None):
        self.home = home
        self.moving = self.done = False
        self.since = self.last = None
        self.window = None
        self.shadow_credit = self.applied_credit = None
        # 仅 D05S2C3T 空中车令启用。每次发车清除上段到站、轮速及站位证据。
        self.car_token = car_token
        self.mn_moving = self.station_ok = False
        self.arrived_ns = self.odom_ns = None

    def observe_rest(self, token, max_credit, *, apply):
        self.window = RestWindow(token, self.pnc['rest_hold_s'], max_credit, FRESH)
        self.apply = apply

    def on_state(self, state):
        self.moving |= state == 'MOVING'
        if state != 'ARRIVED':
            if self.window and (state != 'MOVING' or self.since is not None or self.window.arrived is not None):
                self.window.clear()
                self.shadow_credit = self.applied_credit = None
            self.since, self.done = None, False

    def at_home(self, pose):
        if self.home is None or pose is None:
            return False
        x, y, a = xyyaw(pose)
        u, v, b = self.home
        return (math.hypot(x-u, y-v) <= self.pnc['goal_xy_tol'] and
                abs(math.degrees(math.atan2(math.sin(a-b), math.cos(a-b)))) <= self.pnc['goal_yaw_tol_deg'])

    def update(self, now, state, pose, twist):
        low = (abs(twist.linear.x) <= UGV['rest_speed_mps']
               and abs(twist.angular.z) <= UGV['rest_yaw_rate_radps'])
        gap = self.last is None or now-self.last > FRESH
        if gap:
            self.since, self.done = None, False
        if self.window and (gap or not low or state not in ('MOVING', 'ARRIVED') or not self.moving):
            self.window.clear()
            self.shadow_credit = self.applied_credit = None
        self.last = now
        if state == 'ARRIVED' and (self.moving or self.at_home(pose)) and low:
            if self.since is None:
                self.since = now
            if self.window and not self.done:
                amount = self.window.eligible(now, self.since)
                if amount > 0:
                    self.shadow_credit = amount
                    if self.apply and now-self.since + amount >= self.pnc['rest_hold_s']:
                        self.applied_credit = amount
                        self.done = True
            self.done = (self.done and self.window is not None) or now-self.since >= self.pnc['rest_hold_s']
        else:
            self.since, self.done = None, False


class UGVRosClient:
    recorder_node = '/rc_bag_recorder'

    def __init__(self, route, pnc, *, mn_obstacles=False, pace=None):
        import rospy
        from geometry_msgs.msg import PoseStamped
        from nav_msgs.msg import Odometry, Path
        from std_msgs.msg import Empty, Float32, String
        from .msg import UGVStatus
        self.cv = threading.Condition()
        self.pose = self.odom = self.state = self.loc_score = self.status = None
        self.dead = False
        self.route = route
        self.pnc = pnc
        self.at = {}
        self.arrival = Arrival(pnc)
        self.roof = 'height_map_m' in route or 'stations' in route or route.get('roundtrip') is True
        self.roof_state = self.roof_token = self.sent_at = None
        self.mn_obstacles = mn_obstacles
        self.pace = pace if mn_obstacles else None
        self.pace_receipt = None
        code = route.get('terminal_aisle')
        self.d05c3t = code == 'D05S2C3T'
        self.d05c3 = self.d05c3t or code == 'D05S2C3'
        if self.d05c3 or (pace and pace.car_profile in ('d05c3','d05c3t')):
            if not (self.d05c3 and self.roof and route.get('imported') and not route.get('home_profile')
                    and self.pace and self.pace.car_profile == ('d05c3t' if self.d05c3t else 'd05c3')
                    and self.pace.mode == code.lower()
                    and not self.pace.motion and not self.pace.timing):
                raise ValueError('D05 C3 仅接受本趟签名任务的普通分段车令')
        self.pace_fault = None
        self.previous_token = 0
        self.roof_path = 'mn_roof_path' if mn_obstacles else 'roof_path'
        self.receipt = 'mn_roof_state' if mn_obstacles else 'roof_state'
        if self.roof:
            self.arrival.pnc = dict(pnc, rest_hold_s=UGV['stopped_s'])
        # 同步发布，异常退出时 /ugv/stop 写入连接后才能注销发布者。
        self.pub = {k: rospy.Publisher('/ugv/'+k, kind, queue_size=None, tcp_nodelay=True)
                    for k, kind in [('goal', PoseStamped), ('path', Path), ('stop', Empty)]}
        self.subs = [rospy.Subscriber('/ugv/'+k, kind, self.receive, k, queue_size=1)
                     for k, kind in [('status', UGVStatus), ('state', String), ('pose', PoseStamped),
                                     ('odom', Odometry), ('loc_score', Float32)]]
        if self.roof:
            self.pub[self.roof_path] = rospy.Publisher('/ugv/'+self.roof_path, Path, queue_size=None, tcp_nodelay=True)
            self.subs.append(rospy.Subscriber('/ugv/'+self.receipt, String, self.receive, 'roof_state', queue_size=1))
            if self.pace and (self.pace.mode != 'standard' or route.get('home_profile')):
                self.subs.append(rospy.Subscriber('/ugv/mn_pace_state', String, self.receive, 'pace_receipt',
                                                 queue_size=10))
                if self.pace.motion:
                    self.pub['mn_transfer_path'] = rospy.Publisher('/ugv/mn_transfer_path', Path,
                                                                   queue_size=None, tcp_nodelay=True)

    @property
    def pace_metrics(self):
        if not self.arrival.window:
            return {}
        return dict(ugv_rest_shadow_s=self.arrival.shadow_credit,
                    ugv_rest_credit_s=self.arrival.applied_credit)

    def __enter__(self):
        import rospy
        try:
            deadline = time.monotonic()+LIMITS['readiness']['connect_s']
            while not rospy.is_shutdown() and time.monotonic() < deadline:
                if self.dead:
                    break
                if (self.status and self.status.pose_fresh and self.status.odom_fresh
                        and self.state and self.pose and self.odom and (not self.roof or self.roof_state)
                        and (not getattr(self, 'pace', None) or not (self.pace.motion or self.d05c3 or self.route.get('home_profile'))
                             or self.fresh('pace_receipt', time.monotonic()))
                        and self.connected(recorder=True)):
                    self.check_ready()
                    return self
                time.sleep(.05)
            raise RuntimeError('等待常驻 ugv_bridge.service、录包器订阅车控话题或小车反馈失败')
        except BaseException:
            self.__exit__()
            raise

    def __exit__(self, *args):
        for handle in self.subs + list(self.pub.values()):
            handle.unregister()

    def connected(self, recorder=False):
        # 录包器也会订阅指令话题，单看连接数可能误认车桥已就绪。
        import rospy
        with ServerProxy(rospy.get_node_uri()) as api:
            code, _, rows = api.getBusInfo(rospy.get_name())
        peers = {(r[1], r[4]) for r in rows if r[2] == 'o' and r[5]}
        required = ['/ugv_bridge', self.recorder_node] if recorder else ['/ugv_bridge']
        return code == 1 and all((peer, '/ugv/'+k) in peers for peer in required for k in self.pub)

    @property
    def _closed(self):
        with self.cv:
            if self.status is not None and time.monotonic()-self.at['status'] > STALE:
                self.dead = True
            return self.dead

    def receive(self, msg, key):
        with self.cv:
            now = time.monotonic()
            car_sample = key in ('state','roof_state','pace_receipt','odom','pose') and self.arrival.car_token
            if car_sample and key in self.at and now-self.at[key] > FRESH:
                # 主循环若恰好跨过断流，后续一帧正常回执不能复活旧的停稳证据。
                self.pace_fault = f'D05 C3T {key} 反馈过期，间隔 {now-self.at[key]:.3f} s，门限 {FRESH:g} s'
            if key == 'status':
                if (self._closed or not msg.ws_connected or not msg.ugv_alive
                        or (self.status and msg.connection_gen != self.status.connection_gen)):
                    self.dead = True
                self.status = msg
            elif key == 'state':
                self.state = msg.data
                if self.arrival.car_token and self.arrival.done and self.state != 'ARRIVED':
                    self.pace_fault = 'D05 C3T 到站后车端状态已变化'
                self.arrival.on_state(self.state)
            elif key == 'roof_state':
                self.roof_state = msg.data
                if self.arrival.car_token:
                    self._observe_car_result()
            elif key == 'pace_receipt':
                receipt = decode_pace(msg.data, DIGEST, self.route.get('home_profile') or self.pace.car_profile)
                if self.d05c3:
                    last = self.pace_receipt
                    if not receipt:
                        self.pace_fault = 'D05 C3 车端实际档位或门限指纹不符'
                    elif last and (receipt[1] < last[1] or receipt[2] < last[2]):
                        self.pace_fault = 'D05 C3 车端轮速时间或回执序号倒退'
                    elif last and (receipt[1] == last[1] or receipt[2] == last[2]):
                        return  # 重复轮速帧不能续期
                    elif receipt[0] != (self.roof_token or 0) and not (
                            last and receipt[0] == last[0] == self.previous_token):
                        self.pace_fault = 'D05 C3 车端回执车令号不符'
                    elif self.arrival.car_token and self.arrival.done and receipt[-1] != 'ARRIVED':
                        self.pace_fault = 'D05 C3T 到站后停稳回执失效'
                self.pace_receipt = receipt
                if self.arrival.window:
                    if self.pace_receipt and not self.dead:
                        self.arrival.window.feed(now, *self.pace_receipt)
                    else:
                        self.arrival.window.clear()
            elif key == 'loc_score':
                self.loc_score = msg.data if math.isfinite(msg.data) else None
            elif key == 'pose':
                self.pose = msg
            elif key == 'odom':
                if self.arrival.car_token and self.arrival.arrived_ns is not None:
                    if not self._observe_car_odom(msg):
                        return  # 到站前的旧轮速、重复及倒序的轮速均不能续期
                self.odom = msg
                if self.arrival.window:
                    # 可选通道不是到站许可。车桥重新连接、正式回执缺失或换段时不得复用。
                    try:
                        result = roof_result(self.fresh('roof_state', now), self.roof_token, mn_obstacles=True)
                    except RuntimeError:
                        result = None
                    if (self.dead or not result or self.fresh('pose', now) is None
                            or (self.fresh('state', now) == 'ARRIVED' and result != 'ARRIVED')):
                        self.arrival.window.clear()
                if self.arrival.car_token is None:
                    self.arrival.update(now, self.fresh('state', now), self.fresh('pose', now), msg.twist.twist)
            self.at[key] = now
            if car_sample:
                self._confirm_car_arrival(now)
            self.cv.notify_all()

    def _observe_car_result(self):
        import rospy
        a = self.arrival
        try:
            result = roof_result(self.roof_state, a.car_token, mn_obstacles=True)
        except RuntimeError as exc:
            # check_ride 保持遇障等正式回执的异常类型，后续好帧不能掩盖本次拒绝。
            self.pace_fault = str(exc)
            return
        if a.arrived_ns is not None and result != 'ARRIVED':
            self.pace_fault = 'D05 C3T 到站后本段回执失效'
        elif result == 'MOVING':
            a.mn_moving = True
        elif result == 'ARRIVED' and a.arrived_ns is None:
            if not a.mn_moving:
                self.pace_fault = 'D05 C3T 缺少同号行进回执'
                return
            # 车姿和里程计的 header 都由板端车桥用 ROS 时间重标，不能用 M65 时钟比较。
            a.arrived_ns = round(rospy.get_time()*1e9)

    def _observe_car_odom(self, msg):
        import rospy
        a = self.arrival
        stamp = msg.header.stamp.to_nsec()
        if stamp < a.arrived_ns or (a.odom_ns is not None and stamp <= a.odom_ns):
            return False
        v = msg.twist.twist
        if not (-LIMITS['localization']['future_s'] <= rospy.get_time()-stamp*1e-9 <= FRESH
                and abs(v.linear.x) <= UGV['rest_speed_mps'] and abs(v.angular.z) <= UGV['rest_yaw_rate_radps']):
            self.pace_fault = 'D05 C3T 到站后轮速过期或小车重新移动'
            return
        a.odom_ns = stamp
        return True

    def _confirm_car_arrival(self, now):
        # 不重启板端停稳计时。三路回执顺序可不同，必须都对应本车段，且有到站后的新车姿与轮速。
        a = self.arrival
        if a.done or not (a.moving and a.station_ok and a.odom_ns and not self.pace_fault):
            return
        pace = self.fresh('pace_receipt', now)
        if (pace and pace[0] == a.car_token and pace[-1] == 'ARRIVED'
                and self.fresh('state', now) == 'ARRIVED' and self.fresh('roof_state', now) is not None
                and self.fresh('pose', now) is not None and self.fresh('odom', now) is not None
                and not self._closed and self.status and self.status.pose_fresh and self.status.odom_fresh):
            a.done = True

    def fresh(self, key, now):
        if now-self.at.get(key, -math.inf) <= FRESH:
            return getattr(self, key)

    def _check_c3(self, now, *, waiting=False):
        if self.pace_fault:
            raise RuntimeError(self.pace_fault)
        receipt = self.fresh('pace_receipt', now)
        if not receipt:
            raise RuntimeError(f'D05 C3 车速档回执缺失或过期，门限 {FRESH:g} s')
        if receipt[0] == (self.roof_token or 0):
            return True
        # 两个话题独立传输。新车令发出后可以短暂等候同号回执，旧号不能用于到站。
        if waiting and receipt[0] == self.previous_token and now-self.sent_at <= FRESH:
            return False
        raise RuntimeError(f'D05 C3 车速档回执车令号 {receipt[0]} 与本段 {self.roof_token or 0} 不符')

    def check_ready(self):
        with self.cv:
            if self._closed or not self.status:
                raise RuntimeError('车桥已断开或连接已变化，取消本趟')
            check_status(self.status, self.route['map_id'], self.route['floor_id'])
            now = time.monotonic()
            if (not self.status.pose_fresh or not self.status.odom_fresh or
                    self.fresh('pose', now) is None or self.fresh('odom', now) is None or
                    self.fresh('state', now) not in ('IDLE', 'ARRIVED')):
                raise RuntimeError('小车未空闲或反馈不完整')
            if self.roof:
                roof_result(self.fresh('roof_state', now), mn_obstacles=self.mn_obstacles)
                if self.d05c3:
                    self._check_c3(now)

    def check_ride(self):
        with self.cv:
            now = time.monotonic()
            if self._closed:
                raise RuntimeError('车桥失联，请核实停车并接管')
            check_status(self.status, self.route['map_id'], self.route['floor_id'])
            for key in ('odom','pose','state','roof_state'):
                if self.fresh(key, now) is None:
                    at = self.at.get(key)
                    detail = '缺少反馈' if at is None else f'反馈过期，龄期 {now-at:.3f} s，门限 {FRESH:g} s'
                    topic = self.receipt if key == 'roof_state' else key
                    raise RuntimeError(f'/ugv/{topic} {detail}，请核实停车并接管')
            result = roof_result(self.fresh('roof_state', now), self.roof_token, mn_obstacles=self.mn_obstacles)
            if self.d05c3 and not self._check_c3(now, waiting=True):
                return None
            if self.route.get('home_profile') and self.leg == 2:
                receipt = self.fresh('pace_receipt', now)
                if not receipt or (receipt[0] != self.roof_token and now-self.sent_at > FRESH):
                    raise RuntimeError('D06 进站速度档回执过期或车令号不符')
            if result is None and now-self.sent_at > FRESH:
                raise RuntimeError('本趟行车回执缺失或已被替换')
            return result

    def _check_roof_leg(self, points, stamp):
        if self.roof_token:
            raise RuntimeError('短程任务仅允许一次直线发车')

    def _send(self, points, home):
        import rospy
        from geometry_msgs.msg import PoseStamped
        from nav_msgs.msg import Path
        if not self.connected(recorder=True):
            raise RuntimeError('车桥或录包器未连接车控话题')
        with self.cv:
            self.check_ready()
            msg = Path()
            msg.header.stamp, msg.header.frame_id = rospy.Time.now(), 'ugv_map'
            for x, y, a in points:
                if not all(map(math.isfinite, (x, y, a))):
                    raise ValueError('目标含非有限数值')
                p = PoseStamped(header=msg.header)
                p.pose.position.x, p.pose.position.y = x, y
                p.pose.orientation.z, p.pose.orientation.w = math.sin(a/2), math.cos(a/2)
                msg.poses.append(p)
            if not msg.poses:
                raise ValueError('空路径')
            if self.roof:
                motion = self.pace and self.pace.motion
                continuous = not self.roof_token and (motion or self.route.get('home_profile'))
                if continuous and not self.fresh('pace_receipt', time.monotonic()):
                    raise RuntimeError('连续进站和换列需要同版本的 MN 车端与车桥')
                if home is not None or len(points) != (3 if continuous else 2):
                    raise RuntimeError('车顶任务车轨格式或阶段不符')
                stamp = msg.header.stamp.to_nsec()
                observe = self._check_roof_leg(points, stamp)
                if self.d05c3:
                    self._check_c3(time.monotonic())
            self.arrival.reset(home, car_token=stamp if self.d05c3t and observe else None)
            if self.roof:
                # 首次检查可能早于车端回调。保留最新实测值和原始接收时间，
                # 仅凭本趟 token 对应的回执及重置后的停稳证据确认到站。
                self.previous_token = self.roof_token or 0
                self.roof_token = stamp
                self.sent_at = time.monotonic()
                if observe and self.pace and (self.pace.shadow or self.pace.timing):
                    self.arrival.observe_rest(stamp, self.pnc['rest_hold_s'], apply=self.pace.timing)
                channel = 'mn_transfer_path' if motion and len(points) == 2 else self.roof_path
                self.pub[channel].publish(msg)
            else:
                self.state = None
                if home is None:
                    self.pub['path'].publish(msg)
                else:
                    self.pub['goal'].publish(msg.poses[0])

    def send_goal(self, x, y, yaw):
        self._send([(x, y, yaw)], (x, y, yaw))

    def send_path(self, points):
        self._send(points, None)

    def stop(self):
        from std_msgs.msg import Empty
        self.pub['stop'].publish(Empty())

    def wait_arrived(self, timeout=None):
        end = math.inf if timeout is None else time.monotonic()+timeout
        with self.cv:
            while not self._closed:
                now = time.monotonic()
                if (self.arrival.done and (not self.roof or self.check_ride() == 'ARRIVED')
                        and self.fresh('state', now) == 'ARRIVED'
                        and self.fresh('odom', now) is not None):
                    return True
                if now >= end:
                    return False
                self.cv.wait(min(end-now, STALE))
            return False
