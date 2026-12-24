"""车载随动与空车验证的本地 ROS 控车客户端。断联后本次实例永久失效。"""
import math
import threading
import time
from xmlrpc.client import ServerProxy

from orange_gates import DIGEST, LIMITS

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

    def on_state(self, state):
        self.moving |= state == 'MOVING'
        if state != 'ARRIVED':
            self.since, self.done = None, False

    def at_home(self, pose):
        if self.home is None or pose is None:
            return False
        x, y, a = xyyaw(pose)
        u, v, b = self.home
        return (math.hypot(x-u, y-v) <= self.pnc['goal_xy_tol'] and
                abs(math.degrees(math.atan2(math.sin(a-b), math.cos(a-b)))) <= self.pnc['goal_yaw_tol_deg'])

    def update(self, now, state, pose, twist):
        if self.last is None or now-self.last > FRESH:
            self.since = None
        self.last = now
        if (state == 'ARRIVED' and (self.moving or self.at_home(pose))
                and abs(twist.linear.x) <= UGV['rest_speed_mps']
                and abs(twist.angular.z) <= UGV['rest_yaw_rate_radps']):
            if self.since is None:
                self.since = now
            self.done = now-self.since >= self.pnc['rest_hold_s']
        else:
            self.since, self.done = None, False


class UGVRosClient:
    recorder_node = '/rc_bag_recorder'

    def __init__(self, route, pnc, *, mn_obstacles=False):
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

    def __enter__(self):
        import rospy
        try:
            deadline = time.monotonic()+LIMITS['readiness']['connect_s']
            while not rospy.is_shutdown() and time.monotonic() < deadline:
                if self.dead:
                    break
                if (self.status and self.status.pose_fresh and self.status.odom_fresh
                        and self.state and self.pose and self.odom and (not self.roof or self.roof_state)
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
            elif key == 'loc_score':
                self.loc_score = msg.data if math.isfinite(msg.data) else None
            elif key == 'pose':
                self.pose = msg
            elif key == 'odom':
                self.odom = msg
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
                if home is not None or len(points) != 2:
                    raise RuntimeError('车顶任务只能发送带起终点的专用路线')
                stamp = msg.header.stamp.to_nsec()
                self._check_roof_leg(points, stamp)
            self.arrival.reset(home)
            if self.roof:
                # 首次检查可能早于车端回调。保留最新实测值和原始接收时间，
                # 仅凭本趟 token 对应的回执及重置后的停稳证据确认到站。
                self.roof_token = stamp
                self.sent_at = time.monotonic()
                self.pub[self.roof_path].publish(msg)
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
