"""仅供 test_ugv_bridge 使用的环回飞控、定位和随动任务进程。"""
import os
from pathlib import Path
import sys
import time

if (not Path('/.dockerenv').exists() or set(os.listdir('/sys/class/net')) != {'lo'}
        or not os.getenv('ROS_MASTER_URI', '').startswith('http://127.0.0.1:')):
    raise SystemExit('仅在断网 Noetic 容器中运行')
sys.path.insert(0, 'tools/uav')
import rospy
import tf2_ros
import yaml
from geometry_msgs.msg import Point, PoseStamped, TransformStamped
from mavros_msgs.msg import PositionTarget
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool, Float32, String
from uav_client import UAVClient
from uav_msgs.msg import FollowStatus
from skills import MissionContext, RoofBinding, follow_leg


class Preview:
    def __init__(self, signals):
        self.src = dict(signals)
        self.fcu = self.src['/mavros/state']
        self.ext = self.src['/mavros/extended_state']
        self.fcu.mode = 'POSCTL'
        self.lever = yaml.safe_load(Path('tools/uav/uav.yaml').read_text())['lever_body']
        self.px = Odometry()
        signals.append(('/mavros/local_position/odom', self.px))
        self.tf = tf2_ros.StaticTransformBroadcaster()
        chain = []
        for parent, child in [('uav_map', 'uav_odom'), ('uav_odom', 'camera_init')]:
            m = TransformStamped()
            m.header.frame_id, m.child_frame_id = parent, child
            m.transform.rotation.w = 1.
            chain.append(m)
        self.tf.sendTransform(chain)
        self.latest = {}
        for key, typ in [('state', String), ('ready', Bool), ('setpoint_preview', PositionTarget),
                         ('follow_status', FollowStatus), ('follow_pose', PoseStamped)]:
            rospy.Subscriber('/uav/'+key, typ, lambda m, k=key: self.latest.update({k:m}), queue_size=1)

    def emit(self):
        t = rospy.Time.now()
        z = 0.
        target = self.latest.get('setpoint_preview')
        if self.fcu.mode == 'OFFBOARD' and target:
            z = max(0., target.position.z)
            if z > .02:
                self.ext.landed_state = 2
            if self.ext.landed_state == 2 and z <= .01:
                self.ext.landed_state, self.fcu.armed, self.fcu.mode = 1, False, 'POSCTL'
        for msg, frame, p in ((self.px, 'px4_map', (0., 0., z)),
                              (self.src['/fastlio/odom_world'], 'uav_odom',
                               (-self.lever[0], -self.lever[1], z-self.lever[2]))):
            msg.header.frame_id, msg.header.stamp, msg.child_frame_id = frame, t, 'uav_base'
            msg.pose.pose.position = Point(*p)
            msg.pose.pose.orientation.w = 1.
        vel = self.src['/fastlio/velocity']
        vel.header.stamp, vel.header.frame_id = t, 'camera_init'

    def exercise(self, start, wait, ugv, path):
        from rosgraph import Master
        takeoff = rospy.Publisher('/uav/takeoff', Float32, queue_size=1)
        wait(lambda: self.latest.get('ready') and self.latest['ready'].data and
             self.latest.get('follow_status') and self.latest['follow_status'].feed_ready)
        pubs, subs, _ = Master(rospy.get_name()).getSystemState()
        assert '/mavros/setpoint_raw/local' not in dict(pubs)
        assert not any(k.startswith('/uav/_test6/') for k, _ in pubs+subs)
        assert '/uav' not in dict(subs).get('/uav/follow_target', [])
        self.fcu.armed = True
        time.sleep(.3)
        takeoff.publish(.5)
        wait(lambda: self.latest['state'].data == 'MOVING')
        self.fcu.mode = 'OFFBOARD'
        wait(lambda: self.latest['state'].data == 'HOVER')
        # 真实独立任务进程直接被强杀，没有机会调用 __exit__ 或发 /uav/stop。
        child = start(sys.executable, '-uB', __file__)
        wait(lambda: self.latest['follow_status'].active and 'follow_pose' in self.latest)
        old = self.latest['follow_status'].lease_id
        assert self.latest['follow_pose'].header.frame_id == 'map'
        time.sleep(.6)
        assert child.poll() is None and self.latest['state'].data == 'FOLLOWING'
        killed = time.monotonic()
        child.kill()
        child.wait(timeout=3)
        wait(lambda: self.latest['state'].data == 'HOVER' and not self.latest['follow_status'].active, 2)
        print('强杀任务后观察到 HOVER，含状态发布与轮询延迟 %.3f s' % (time.monotonic()-killed),
              self.latest['follow_status'].why)
        uav = UAVClient(relative_follow=True)
        wait(lambda: uav.state == 'HOVER' and uav.fcu.mode == 'OFFBOARD' and uav.ready
             and uav.current and uav.ugv and uav.follow_idle()
             and uav.buf.can_transform('uav_odom', 'map', rospy.Time()))
        # 此处合成车姿、机姿恒定于同一 XY，测试使用静态车桥输入。
        offset, angle = uav.measure_roof_offset()
        try:
            with uav.follow_ugv(offset, .5, height_frame='uav_map') as stalled:
                # 主线程停止 guard，后台发送线程仍存活。
                wait(lambda: uav.state == 'HOVER' and uav.follow_idle(), 2)
                assert '超时' in uav.receipt.why
        except RuntimeError as exc:
            assert '当前状态 HOVER' in str(exc)
            print('主循环停顿，租约超时，客户端拒绝按正常结束交接')
        else:
            raise AssertionError('随动意外退出后继续了任务')
        lease = follow_leg(MissionContext(uav, ugv), RoofBinding(tuple(offset), angle), path,
                           height=.5, yaw_mode='map_fixed', yaw_frame='uav_map', yaw_deg=0.)
        assert len({lease, old, stalled.lease_id}) == 3
        uav.return_to_roof(offset, angle, .5, precision=True)
        uav.land(.10, precision=True)
        assert uav.state == 'IDLE' and not uav.fcu.armed
        print('新租约发车、到站、精准返顶、降落及上锁回执通过')


if __name__ == '__main__':
    rospy.init_node('independent_follow_client')
    uav = UAVClient(relative_follow=True)
    uav.wait(lambda: uav.state == 'HOVER' and uav.fcu.mode == 'OFFBOARD' and uav.ready and uav.current and uav.ugv and
             uav.buf.can_transform('uav_odom', 'map', rospy.Time()) and uav.follow_idle(), 10)
    offset, angle = uav.measure_roof_offset()
    with uav.follow_ugv(offset, .5, height_frame='uav_map', yaw_deg=angle):
        while not rospy.is_shutdown():
            uav.guard('FOLLOWING')
            time.sleep(.04)
