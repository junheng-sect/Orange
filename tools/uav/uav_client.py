"""任务客户端。位姿用 (x, y, z, yaw_deg)，航向单位为度。"""
from math import radians, degrees, cos, sin
from pathlib import Path
import time
import threading
import uuid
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
from math_util import finite, rz, xyz, rotation, yaw, wrap, validate
from p2_landing import return_target
from roof_feed import FOLLOW


def target(x, y, z, yaw_deg, frame):
    a = radians(yaw_deg)/2
    return PoseStamped(Header(stamp=rospy.Time.now(), frame_id=frame),
                       Pose(Point(x, y, z), Quaternion(0, 0, sin(a), cos(a))))


class FollowSession:
    """一次随动一把租约。只有前台检查产生的新时间戳可以发出一次保活。"""

    def __init__(self, uav, msg):
        self.uav, self.msg = uav, msg
        self.done = threading.Event()
        self.authorized = self.error = None

    def authorize(self):
        if self.error:
            raise RuntimeError('随动发送失败') from self.error
        self.authorized = rospy.Time.now()

    def _send(self):
        last = None
        try:
            while not self.done.is_set() and not rospy.is_shutdown():
                at = self.authorized
                if at is not None and at != last:
                    # 沿用主循环确认时刻。线程调度延迟或前台卡死不能延长租约。
                    self.msg.header.stamp = last = at
                    self.uav.pub['follow'].publish(self.msg)
                self.done.wait(.1)
        except Exception as exc:
            self.error = exc

    def __enter__(self):
        uav = self.uav
        if uav.session is not None or self.done.is_set():
            raise RuntimeError('随动会话已经使用')
        uav.guard('HOVER')
        self.lease_id = self.msg.lease_id = uuid.uuid4().hex
        self.authorize()
        self.thread = threading.Thread(target=self._send, daemon=True)

        def acknowledged():
            status = uav.follow_receipt()
            if status and status.active and status.lease_id != self.lease_id:
                raise RuntimeError('已有其他随动会话')
            if uav.state == 'FOLLOWING':
                if status and status.active and status.feed_ready:
                    uav.guard('FOLLOWING')
                    return True
            else:
                uav.guard('HOVER')
                if status and status.feed_ready:
                    self.authorize()
            return False

        try:
            uav.session = self
            self.thread.start()
            uav.wait(acknowledged, FOLLOW['handoff_timeout_s'])
        except BaseException:
            self.close(suppress_errors=True)
            raise
        return self

    def close(self, suppress_errors=False):
        self.done.set()
        if self.thread.is_alive():
            self.thread.join()
        uav = self.uav
        uav.session = None
        try:
            status = uav.follow_receipt()
            if not status or not status.active or status.lease_id == self.lease_id:
                uav.stop()
        except Exception as exc:
            if not suppress_errors:
                raise
            print(f'随动停止请求失败，请现场核实 {exc}', flush=True)

    def __exit__(self, kind, value, traceback):
        if kind is not None:
            self.close(suppress_errors=True)
            return
        try:
            # 业务阻塞期间若租约已失效，不能把自动制动误判为正常完成。
            self.uav.guard('FOLLOWING')
        except BaseException:
            self.close(suppress_errors=True)
            raise
        self.close()
        self.uav.wait(lambda: self.uav.state == 'HOVER' and self.uav.follow_idle(),
                      FOLLOW['handoff_timeout_s'])
        self.uav.guard('HOVER')


class UAVClient:
    def __init__(self, *, roof_follow=False, test6=False, relative_follow=False,
                 feedback=report, check_cancel=lambda: None):
        if relative_follow and (roof_follow or test6):
            raise ValueError('不能同时使用两种随动协议')
        self.feedback, self.check_cancel = feedback, check_cancel
        self.relative = relative_follow
        self.session = self.receipt = None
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
        commands = dict(takeoff=Float32, goal=PoseStamped, land=Float32, stop=Empty,
                        align_goal=PoseStamped, align_land=Float32)
        if relative_follow:
            from uav_msgs.msg import FollowCommand, FollowStatus
            commands['follow'] = FollowCommand
            self.follow_sub = rospy.Subscriber('/uav/follow_status', FollowStatus,
                lambda m: setattr(self, 'receipt', m), queue_size=1, tcp_nodelay=True)
        else:
            commands['follow_target'] = PoseStamped
        self.pub = {k: rospy.Publisher('/uav/'+k, typ, queue_size=1, tcp_nodelay=True,
                    headers=self.roof_trip.headers if self.roof_trip and k in ('takeoff', 'follow_target') else None)
                    for k, typ in commands.items()}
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
            self.check_cancel()
            if check():
                return
            if timeout and time.monotonic()-start > timeout:
                raise TimeoutError('等待超时，当前状态 '+str(self.state))
            if during:
                self.guard(during)
            time.sleep(.02)
        raise InterruptedError('ROS 结束')

    def guard(self, state):
        self.check_cancel()
        if (not self.ready or self.state != state or time.monotonic()-self.last > self.c.odom_timeout_s
                or (state in ('HOVER', 'FOLLOWING') and self.fcu.mode != 'OFFBOARD')):
            raise RuntimeError('控制未就绪或任务已中止，当前状态 '+str(self.state))
        if state == 'IDLE' and self.roof_trip and not self.roof_trip.confirmed(state, self.c.odom_timeout_s):
            raise RuntimeError('本趟车顶随动就绪确认已失效')

        if self.relative and state == 'IDLE' and not self.follow_idle():
            raise RuntimeError('随动就绪回执失效')
        if self.relative and state == 'FOLLOWING':
            status = self.follow_receipt()
            if not (self.session and status and status.active and status.lease_id == self.session.lease_id):
                raise RuntimeError('随动会话回执失效')
            self.session.authorize()

    def follow_receipt(self):
        msg = self.receipt
        if msg and msg.header.stamp.to_sec() > 0 and (
                -self.c.future_tolerance_s <= rospy.get_time()-msg.header.stamp.to_sec() <= self.c.odom_timeout_s):
            return msg

    def follow_idle(self):
        status = self.follow_receipt()
        return bool(status and status.feed_ready and not status.active)

    def wait_follow_ready(self, timeout=None):
        self.wait(self.follow_idle, timeout or FOLLOW['handoff_timeout_s'])

    def measure_roof_offset(self):
        *p, a = self.pose('map')
        *car, heading = self.pose('map', car=True)
        return rz(-radians(heading)) @ np.subtract(p, car), a-heading

    def transform(self, parent, child):
        tf = self.buf.lookup_transform(parent, child, rospy.Time()).transform
        return rotation(tf.rotation), xyz(tf.translation)

    def roof_goal(self, offset_xy, height, *, height_frame, yaw_mode, yaw_deg, yaw_frame):
        """同一套转换用于扫码排序终点、转场前回顶和随动首帧。"""
        *car, angle = self.pose('map', car=True)
        dx, dy = finite(offset_xy)[:2]
        point = np.array(car) + rz(radians(angle)) @ [dx, dy, 0.]
        if height_frame == 'car_base':
            point[2] += height
        elif height_frame == 'drone_map':
            r, t = self.transform('drone_map', 'map')
            if not r[2, 2] > 0:
                raise ValueError('地图竖直方向不一致')
            point[2] += (height - (r @ point + t)[2]) / r[2, 2]
        else:
            raise ValueError('未知随动高度坐标系')
        if yaw_mode == 'car_relative':
            heading = angle+yaw_deg
        elif yaw_mode == 'map_fixed' and yaw_frame in ('map', 'drone_map'):
            heading = yaw_deg
            if yaw_frame != 'map':
                heading = degrees(yaw(self.transform('map', yaw_frame)[0] @ rz(radians(yaw_deg))))
        else:
            raise ValueError('未知随动航向策略或坐标系')
        return (*finite(point), degrees(wrap(radians(heading)))), point[2]-car[2]

    def follow_car(self, offset_xy, height, *, height_frame='car_base',
                   yaw_mode='car_relative', yaw_deg=0., yaw_frame='map'):
        from uav_msgs.msg import FollowCommand
        if not self.relative:
            raise RuntimeError('客户端未开启相对随动')
        self.wait_follow_ready()
        point, dz = self.roof_goal(offset_xy, height, height_frame=height_frame,
                                   yaw_mode=yaw_mode, yaw_deg=yaw_deg, yaw_frame=yaw_frame)
        msg = FollowCommand()
        msg.header.frame_id = 'car_base'
        msg.offset.x, msg.offset.y, msg.offset.z = finite([*offset_xy[:2], dz])
        fixed = yaw_mode == 'map_fixed'
        msg.yaw_mode = msg.YAW_MAP_FIXED if fixed else msg.YAW_CAR_RELATIVE
        msg.yaw_rad = radians(point[3] if fixed else yaw_deg)
        if not np.isfinite(msg.yaw_rad):
            raise ValueError('随动航向非有限')
        return FollowSession(self, msg)

    def return_to_roof(self, offset, yaw_offset_deg, height, *, height_frame='drone_map', precision=True):
        car = self.pose('map', car=True)
        if height_frame == 'car_base':
            height += car[2]
            height_frame = 'map'
        if height_frame not in ('map', 'drone_map'):
            raise ValueError('未知返顶高度坐标系')
        goal = return_target(car, offset, yaw_offset_deg, self.transform('drone_odom', 'map'),
                             self.transform(height_frame, 'drone_odom'), height)
        self.goto(*goal, frame='drone_odom', precision=precision)
        return goal

    def prepare_roof(self, offset):
        if self.fcu.armed or not self.fcu.connected or self.ext.landed_state != 1:
            raise RuntimeError('确认车顶偏置前请保持着地上锁')
        self.roof_trip.bind(offset)
        self.confirm_roof('IDLE')

    def confirm_roof(self, state):
        if self.roof_trip:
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
        self.feedback('WAIT_ARM', prompt)
        print('等待地面 POSCTL 人工解锁', flush=True)
        self.wait(lambda: self.fcu.armed, during='IDLE')
        end = time.monotonic()+self.c.takeoff_delay_s
        self.feedback('COUNTDOWN', '人工解锁，起飞倒计时')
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
        self.feedback('TAKEOFF', '起飞')
        self.pub['takeoff'].publish(h)
        self.wait(lambda: self.state == 'MOVING', 2)
        self.wait(lambda: self.state == 'HOVER', 20, 'MOVING')
        if abs(self.pose('drone_odom')[2]-z-h) > self.c.arrival_m:
            raise RuntimeError('起飞未到目标高度')

    def goto(self, x, y, z, yaw_deg, frame='drone_map', *, precision=False):
        self.guard('HOVER')
        self.feedback('ROUTE', '飞往目标点')
        self.pub['align_goal' if precision else 'goal'].publish(target(x, y, z, yaw_deg, frame))
        def arrived():
            *p, a = self.pose(frame)
            return (np.linalg.norm(np.array(p)-[x,y,z]) <= self.c.arrival_m
                    and abs(degrees(wrap(radians(a-yaw_deg)))) <= self.c.arrival_deg)
        self.wait(lambda: self.state == 'MOVING', 2, 'HOVER')
        self.wait(lambda: self.state == 'HOVER', 125, 'MOVING')
        if not arrived():
            raise RuntimeError('已悬停，未到目标点')

    def hover(self, seconds):
        end = time.monotonic()+seconds
        self.guard('HOVER')
        self.wait(lambda: time.monotonic() >= end, during='HOVER')
        self.guard('HOVER')

    def send_follow(self, x, y, z, yaw_deg, frame='map'):
        self.pub['follow_target'].publish(target(x, y, z, yaw_deg, frame))

    def land(self, vel=.10, *, precision=False):
        self.guard('HOVER')
        self.feedback('LANDING', '返顶慢降')
        self.pub['align_land' if precision else 'land'].publish(vel)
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
