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

    def reset(self, home):
        self.home = home
        self.moving = self.done = False
        self.since = self.last = None
        self.window = None
        self.shadow_credit = self.applied_credit = None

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
                        and (not getattr(self, 'pace', None) or not (self.pace.motion or self.route.get('home_profile'))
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
            if key == 'status':
                if (self._closed or not msg.ws_connected or not msg.ugv_alive
                        or (self.status and msg.connection_gen != self.status.connection_gen)):
                    self.dead = True
                self.status = msg
            elif key == 'state':
                self.state = msg.data
                self.arrival.on_state(self.state)
            elif key == 'roof_state':
                self.roof_state = msg.data
            elif key == 'pace_receipt':
                self.pace_receipt = decode_pace(msg.data, DIGEST, self.route.get('home_profile') or self.pace.car_profile)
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
                self.arrival.update(now, self.fresh('state', now), self.fresh('pose', now), msg.twist.twist)
            self.at[key] = now
            self.cv.notify_all()

    def fresh(self, key, now):
        if now-self.at.get(key, -math.inf) <= FRESH:
            return getattr(self, key)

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

    def check_ride(self):
        with self.cv:
            now = time.monotonic()
            if self._closed or not self.status:
                raise RuntimeError('车桥失联，请核实停车并接管')
            check_status(self.status, self.route['map_id'], self.route['floor_id'])
            for key in ('odom','pose','state','roof_state'):
                if self.fresh(key, now) is None:
                    at = self.at.get(key)
                    detail = '缺少反馈' if at is None else f'反馈过期，龄期 {now-at:.3f} s，门限 {FRESH:g} s'
                    topic = self.receipt if key == 'roof_state' else key
                    raise RuntimeError(f'/ugv/{topic} {detail}，请核实停车并接管')
            result = roof_result(self.roof_state, self.roof_token, mn_obstacles=self.mn_obstacles)
            if self.route.get('home_profile') and self.leg == 2:
                receipt = self.fresh('pace_receipt', now)
                if not receipt or (receipt[0] != self.roof_token and now-self.sent_at > FRESH):
                    raise RuntimeError('D06 进站速度档回执过期或车令号不符')
            if result is None and now-self.sent_at > FRESH:
                raise RuntimeError('本趟行车回执缺失或已被替换')
            return result

    def stationary_pose(self, *, arrived=False):
        """同一把锁内核对车桥、回执、停稳证据和当前轮速，只返回这一轮的车姿。"""
        with self.cv:
            if arrived:
                # check_ride 已核对连接、地图、定位、各路时效和本段专用回执。
                if self.roof_token is None or self.check_ride() != 'ARRIVED' or self.state != 'ARRIVED':
                    raise RuntimeError('本趟到站回执失效，禁止继续')
                if not self.arrival.done:
                    raise RuntimeError('小车连续停稳证据失效，禁止继续')
                if not self.status.pose_fresh or not self.status.odom_fresh:
                    raise RuntimeError('小车未空闲或反馈不完整')
            else:
                self.check_ready()
            twist = self.odom.twist.twist
            speed = (math.hypot(twist.linear.x, twist.linear.y) if self.route.get('roundtrip')
                     else abs(twist.linear.x))
            if not (speed <= UGV['rest_speed_mps'] and abs(twist.angular.z) <= UGV['rest_yaw_rate_radps']):
                raise RuntimeError('小车未停稳')
            return xyyaw(self.pose)

    def _check_roof_leg(self, points, stamp):
        self.check_ready()
        if self.roof_token:
            raise RuntimeError('短程任务仅允许一次直线发车')

    def _send(self, points, home):
        import rospy
        from geometry_msgs.msg import PoseStamped
        from nav_msgs.msg import Path
        if not self.connected(recorder=True):
            raise RuntimeError('车桥或录包器未连接车控话题')
        with self.cv:
            # 车顶任务在 _check_roof_leg 内按本段阶段核验出发前空闲或上一段到站。
            if not self.roof:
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
            self.arrival.reset(home)
            if self.roof:
                # 首次检查可能早于车端回调。保留最新实测值和原始接收时间，
                # 仅凭本趟 token 对应的回执及重置后的停稳证据确认到站。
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
