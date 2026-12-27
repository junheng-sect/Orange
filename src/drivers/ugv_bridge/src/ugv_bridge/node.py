"""板端 ROS 接口。所有 ROS 注册均在第一次尝试连接 M65 之前完成。"""
import math
import threading
import time

import rospy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry, Path
from std_msgs.msg import Empty, Float32, String, UInt8

from orange_gates import LIMITS
from .management import Manager
from .msg import UGVStatus
from .protocol import Protocol, numeric_id
from .srv import ManageNode, SetMap


def vector(src, dest, fields='xyz'):
    for name in fields:
        value = src[name]
        if not math.isfinite(value):
            raise ValueError('非有限坐标或速度')
        setattr(dest, name, value)


def pose(src, dest):
    vector(src['position'], dest.position)
    vector(src['orientation'], dest.orientation, 'xyzw')


def covariance(src):
    values = src['covariance']
    if len(values) != 36 or not all(map(math.isfinite, values)):
        raise ValueError('里程计协方差无效')
    return values


def ugv_goal(msg):
    if msg.header.frame_id != 'ugv_map':
        raise ValueError('车控指令必须使用 ugv_map')
    p, q = msg.pose.position, msg.pose.orientation
    if not any((q.x, q.y, q.z, q.w)):
        raise ValueError('目标姿态无效')
    return dict(header=dict(frame_id='map'), pose=dict(position=dict(x=p.x, y=p.y, z=p.z),
                orientation=dict(x=q.x, y=q.y, z=q.z, w=q.w)))


class Node:
    def __init__(self):
        self.logs = {}
        self.status_lock = threading.Lock()
        self.pub = {name: rospy.Publisher('/ugv/' + name, kind, queue_size=2)
                    for name, kind in [('pose', PoseStamped), ('odom', Odometry), ('state', String),
                                       ('roof_state', String), ('mn_roof_state', String), ('mn_pace_state', String),
                                       ('loc_score', Float32), ('status', UGVStatus), ('motor_lock', UInt8)]}
        self.link = Protocol(rospy.get_param('~ugv_host'), LIMITS['bridge']['stale_s'],
                             self.forward, self.warn, self.status,
                             trust_driver=rospy.get_param('~trust_driver_info', False),
                             stamp=lambda: rospy.Time.now().to_nsec())
        self.manager = Manager(self.link)
        self.subs = [rospy.Subscriber('/ugv/' + name, kind, self.command, name, queue_size=1)
                     for name, kind in [('goal', PoseStamped), ('path', Path), ('roof_path', Path),
                                        ('mn_roof_path', Path), ('mn_transfer_path', Path), ('stop', Empty)]]
        self.services = [rospy.Service('/ugv/set_map', SetMap, self.set_map),
                         rospy.Service('/ugv/manage_node', ManageNode, self.manage)]
        hz = rospy.get_param('~status_hz', 2.)
        self.timer = rospy.Timer(rospy.Duration(1./hz), self.status)
        rospy.on_shutdown(self.link.close)
        self.status()
        threading.Thread(target=self.link.run, daemon=True).start()

    def warn(self, reason):
        key = reason.split('：')[0]
        last, count = self.logs.get(key, (-math.inf, 0))
        now = time.monotonic()
        if now-last >= LIMITS['warnings']['print_interval_s']:
            rospy.logwarn('UGV 车桥 | %s（累计 %d 次）', reason, count+1)
            last = now
        self.logs[key] = last, count+1

    def status(self, event=None):
        with self.status_lock:
            if rospy.is_shutdown():
                return
            fields, lock = self.link.snapshot()
            msg = UGVStatus(**fields)
            msg.header.stamp = rospy.Time.now()
            self.pub['status'].publish(msg)
            self.pub['motor_lock'].publish(lock)

    def forward(self, topic, raw):
        now = rospy.Time.now()
        if topic == '/ugv/pose':
            msg = PoseStamped()
            msg.header.stamp, msg.header.frame_id = now, 'ugv_map'
            pose(raw['pose'], msg.pose)
            q = msg.pose.orientation
            if not any((q.x, q.y, q.z, q.w)):
                raise ValueError('车姿四元数无效')
        elif topic == '/ugv/odom':
            msg = Odometry()
            msg.header.stamp, msg.header.frame_id = now, raw['header']['frame_id']
            msg.child_frame_id = raw['child_frame_id']
            pose(raw['pose']['pose'], msg.pose.pose)
            msg.pose.covariance = covariance(raw['pose'])
            msg.twist.covariance = covariance(raw['twist'])
            for field in ('linear', 'angular'):
                vector(raw['twist']['twist'][field], getattr(msg.twist.twist, field))
        else:
            msg = raw['data']
            if topic in ('/ugv/state', '/ugv/roof_state', '/ugv/mn_roof_state', '/ugv/mn_pace_state') and not isinstance(msg, str):
                raise ValueError('运动状态无效')
        self.pub[topic.split('/')[-1]].publish(msg)

    def command(self, msg, name):
        try:
            stamp = 0
            if name == 'stop':
                data = {}
            else:
                stamp = msg.header.stamp.to_nsec()
                if name in ('path', 'roof_path', 'mn_roof_path', 'mn_transfer_path'):
                    if not msg.poses or msg.header.frame_id != 'ugv_map':
                        raise ValueError('路径为空或坐标系无效')
                    data = dict(header=dict(frame_id='map'), poses=[ugv_goal(p) for p in msg.poses])
                    if name in ('roof_path', 'mn_roof_path', 'mn_transfer_path'):
                        if name == 'mn_roof_path' and len(msg.poses) == 3:
                            a, b = (p.pose.position for p in msg.poses[:2])
                            if a.x != b.x or a.y != b.y:
                                raise ValueError('首站进站必须由同点转向开始')
                        elif len(msg.poses) != 2:
                            raise ValueError('短程随动只允许起点和终点')
                        data['header']['stamp'] = dict(secs=msg.header.stamp.secs, nsecs=msg.header.stamp.nsecs)
                else:
                    data = ugv_goal(msg)
            self.link.command('/ugv/' + name, data, stamp)
        except (ValueError, RuntimeError) as exc:
            self.warn('拒绝 %s：%s' % (name, exc))

    def set_map(self, req):
        try:
            args = dict(type=req.map_type, map_id=numeric_id(req.map_id), floor_id=numeric_id(req.floor_id))
            self.link.call('/publish_map', args, LIMITS['readiness']['service_wait_s'])
            return True, '已受理，请核对 /ugv/status 的地图与加载状态'
        except (ValueError, RuntimeError, TimeoutError) as exc:
            return False, str(exc)

    def manage(self, req):
        try:
            self.manager.manage(req.operation, req.owner)
            return True, '车端 UGV 进程操作已确认'
        except (ValueError, TypeError, RuntimeError, TimeoutError) as exc:
            return False, str(exc)


def main():
    rospy.init_node('ugv_bridge')
    Node()
    rospy.spin()
