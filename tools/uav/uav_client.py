"""任务客户端。位姿用 (x, y, z, yaw_deg)，航向单位为度。"""
from math import radians, degrees, cos, sin
from pathlib import Path
import time
from trip_progress import report
from types import SimpleNamespace
import numpy as np
import rospy
import tf2_ros
from tf2_geometry_msgs import do_transform_pose
import yaml
from geometry_msgs.msg import PoseStamped, Pose, Point, Quaternion
from std_msgs.msg import Header, Bool, Empty, Float32, String
from mavros_msgs.msg import State, ExtendedState
from math_util import xyz, rotation, yaw, wrap, validate


def target(x, y, z, yaw_deg, frame):
    a = radians(yaw_deg)/2
    return PoseStamped(Header(stamp=rospy.Time.now(), frame_id=frame),
                       Pose(Point(x, y, z), Quaternion(0, 0, sin(a), cos(a))))


class UAVClient:
    def __init__(self, *, roof_follow=False, test6=False):
        cfg = rospy.get_param('/uav/_ego/config', yaml.safe_load(Path(__file__).with_name('uav.yaml').read_text()))
        cfg.pop('map_id', None)  # 仅规划器使用的地图路径，不参与数值配置校验。
        self.c = validate(SimpleNamespace(**cfg))
        self.buf = tf2_ros.Buffer(debug=False)
        self.listener = tf2_ros.TransformListener(self.buf)
        self.state, self.last, self.ready = None, 0., False
        self.fcu, self.ext, self.current, self.car = State(), ExtendedState(), None, None
        self.roof_trip = None
        if roof_follow or test6:  # 兼容旧任务客户端的 test6=True 调用
            from roof_trip import RoofTrip
            self.roof_trip = RoofTrip()
        self.pub = {k: rospy.Publisher('/uav/'+k, typ, queue_size=1, tcp_nodelay=True,
                    headers=self.roof_trip.headers if self.roof_trip and k in ('takeoff', 'follow_target') else None)
                    for k, typ in (
            ('takeoff', Float32), ('goal', PoseStamped), ('follow_target', PoseStamped),
            ('land', Float32), ('stop', Empty))}
        for topic, typ, attr in [('/uav/pose', PoseStamped, 'current'), ('/car/pose', PoseStamped, 'car'),
                                 ('/mavros/state', State, 'fcu'), ('/mavros/extended_state', ExtendedState, 'ext')]:
            rospy.Subscriber(topic, typ, lambda m, k=attr: setattr(self, k, m), queue_size=1)
        rospy.Subscriber('/uav/ready', Bool, lambda m: setattr(self, 'ready', m.data), queue_size=1)
        rospy.Subscriber('/uav/state', String, self.status, queue_size=1)

    def status(self, msg):
        self.state, self.last = msg.data, time.monotonic()

    def wait(self, check, timeout=None, during=None):
        start = time.monotonic()
        while not rospy.is_shutdown():
            if check():
                return
            if timeout and time.monotonic()-start > timeout:
                raise TimeoutError('等待超时，当前状态 '+str(self.state))
            if during:
                self.guard(during)
            time.sleep(.02)
        raise InterruptedError('ROS 结束')

    def guard(self, state):
        if (not self.ready or self.state != state or time.monotonic()-self.last > self.c.odom_timeout_s
                or (state in ('HOVER', 'FOLLOWING') and self.fcu.mode != 'OFFBOARD')):
            raise RuntimeError('控制未就绪或任务已中止，当前状态 '+str(self.state))
        if state == 'IDLE' and self.roof_trip and not self.roof_trip.confirmed(state, self.c.odom_timeout_s):
            raise RuntimeError('本趟车顶随动就绪确认已失效')

    def prepare_roof(self, offset):
        if self.fcu.armed or not self.fcu.connected or self.ext.landed_state != 1:
            raise RuntimeError('确认车顶偏置前请保持着地上锁')
        self.roof_trip.bind(offset)
        self.confirm_roof('IDLE')

    def confirm_roof(self, state):
        if self.roof_trip:
            from roof_feed import FOLLOW
            try:
                self.wait(lambda: self.roof_trip.confirmed(state, self.c.odom_timeout_s),
                          FOLLOW['handoff_timeout_s'])
            except TimeoutError as exc:
                raise TimeoutError(f'本趟 shaped-pva 未确认 ({state})，请检查控制节点、车姿和轮速') from exc
            self.guard(state)

    def wait_ready(self):
        self.wait(lambda: self.ready and self.state == 'IDLE' and self.current is not None
                  and all(p.get_num_connections() for p in self.pub.values()))

    def wait_arm(self, prompt='请拨高 CH6 录包，在 POSCTL 人工解锁'):
        self.wait_ready()
        if self.fcu.armed:
            raise RuntimeError('任务开始前请保持上锁')
        report('WAIT_ARM', prompt)
        print('等待地面 POSCTL 人工解锁', flush=True)
        self.wait(lambda: self.fcu.armed, during='IDLE')
        end = time.monotonic()+self.c.takeoff_delay_s
        report('COUNTDOWN', '人工解锁，起飞倒计时')
        print(f'解锁，{self.c.takeoff_delay_s:g} 秒后请求 OFFBOARD，切模式或上锁可取消', flush=True)
        while not rospy.is_shutdown():
            self.guard('IDLE')
            if not self.fcu.armed or self.fcu.mode != 'POSCTL' or self.ext.landed_state != 1:
                raise RuntimeError('已取消起飞')
            if time.monotonic() >= end:
                return
            time.sleep(.02)
        raise InterruptedError()

    def pose(self, frame='drone_map', car=False):
        m = self.car if car else self.current
        if m is None or not -self.c.future_tolerance_s <= rospy.get_time()-m.header.stamp.to_sec() <= self.c.odom_timeout_s:
            raise RuntimeError('车机位姿缺失或过期')
        if m.header.frame_id != frame:
            m = do_transform_pose(m, self.buf.lookup_transform(frame, m.header.frame_id, rospy.Time()))
        return (*xyz(m.pose.position), degrees(yaw(rotation(m.pose.orientation))))

    def takeoff(self, h):
        self.guard('IDLE')
        z = self.pose('drone_odom')[2]
        report('TAKEOFF', '起飞')
        self.pub['takeoff'].publish(h)
        self.wait(lambda: self.state == 'MOVING', 2)
        self.wait(lambda: self.state == 'HOVER', 20, 'MOVING')
        if abs(self.pose('drone_odom')[2]-z-h) > self.c.arrival_m:
            raise RuntimeError('起飞未到目标高度')

    def goto(self, x, y, z, yaw_deg, frame='drone_map'):
        self.guard('HOVER')
        report('ROUTE', '飞往目标点')
        self.pub['goal'].publish(target(x, y, z, yaw_deg, frame))
        def arrived():
            *p, a = self.pose(frame)
            return (np.linalg.norm(np.array(p)-[x,y,z]) <= self.c.arrival_m
                    and abs(degrees(wrap(radians(a-yaw_deg)))) <= self.c.arrival_deg)
        self.wait(lambda: self.state == 'MOVING', 2, 'HOVER')
        self.wait(lambda: self.state == 'HOVER', 125, 'MOVING')
        if not arrived():
            raise RuntimeError('已悬停，未到目标点')

    def send_follow(self, x, y, z, yaw_deg, frame='map'):
        self.pub['follow_target'].publish(target(x, y, z, yaw_deg, frame))

    def land(self, vel=.10):
        self.guard('HOVER')
        report('LANDING', '返顶慢降')
        self.pub['land'].publish(vel)
        self.wait(lambda: self.state == 'LANDING', 2)
        self.wait(lambda: self.state == 'IDLE', 60, 'LANDING')
        self.wait(lambda: not self.fcu.armed and self.ext.landed_state == 1 and self.fcu.mode == 'POSCTL', 5)

    def stop(self):
        self.pub['stop'].publish(Empty())
        # 任务异常退出前留出一次状态回报的时间。
        end = time.monotonic()+self.c.odom_timeout_s
        sent = time.monotonic()
        while not rospy.is_shutdown() and time.monotonic() < end:
            if self.last > sent and self.state in ('HOVER', 'IDLE'):
                break
            time.sleep(.02)
