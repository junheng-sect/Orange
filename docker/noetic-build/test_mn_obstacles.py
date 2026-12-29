"""断网容器内，向实际 UGV 节点注入合成激光和车姿，核对指令与回执。"""
from pathlib import Path
import math
import os
import signal
import socket
import subprocess
import sys
import time
from types import SimpleNamespace

if __name__ != '__main__' or not Path('/.dockerenv').exists() or set(os.listdir('/sys/class/net')) != {'lo'}:
    raise SystemExit('仅限断网 Docker')
with socket.socket() as sock:
    sock.bind(('127.0.0.1', 0))
    port = sock.getsockname()[1]
os.environ.update(ROS_MASTER_URI=f'http://127.0.0.1:{port}', ROS_IP='127.0.0.1')
os.environ.pop('ROS_HOSTNAME', None)

import genpy
import rospy
import rosgraph
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry, Path as CarPath
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Empty, String
from orange_gates import DIGEST, LIMITS
from ugv_bridge.node import Node
from ugv_bridge.pace import decode_pace
from ugv_bridge.ros_client import RoofObstacle, roof_result


def wait(ok, reason):
    deadline = time.monotonic()+5
    while not ok():
        if time.monotonic() > deadline:
            raise AssertionError(reason() if callable(reason) else reason)
        time.sleep(.01)


def exercise():
    frames = LIMITS['ugv']['mn_obstacle_frames']
    assert frames == 3
    replies, commands, sensors = {}, [], set()
    def receive(msg, key):
        replies[key] = msg.data

    subscriptions = [rospy.Subscriber('/ugv/'+key, String, receive, key, queue_size=10)
                     for key in ('roof_state', 'mn_roof_state', 'mn_pace_state')]
    subscriptions.append(rospy.Subscriber('/cmd_vel', Twist,
                         lambda m: commands.append((m.linear.x, m.angular.z)), queue_size=10))
    subscriptions.extend(rospy.Subscriber('/ugv/'+key, typ, lambda m,k: sensors.add(k), key)
                         for key,typ in [('pose',PoseStamped),('odom',Odometry)])
    pubs = {k: rospy.Publisher(k, kind, queue_size=5) for k,kind in (
        ('/tracked_pose', PoseStamped), ('/raw_odom', Odometry), ('/scan', LaserScan),
        ('/ugv/mn_roof_path', CarPath), ('/ugv/mn_transfer_path', CarPath), ('/ugv/roof_path', CarPath), ('/ugv/stop', Empty))}
    wait(lambda: all(p.get_num_connections() for p in [*pubs.values(), *subscriptions]), '等待车端连接')
    base = PoseStamped()
    base.header.frame_id = 'ugv_map'
    base.pose.orientation.w = 1.
    pubs['/tracked_pose'].publish(base)
    pubs['/raw_odom'].publish(Odometry())
    wait(lambda: 'roof_state' in replies and len(sensors)==2, '等待车端处理初始车姿与轮速')

    def scan(n, *ranges, angle=0.):
        msg = LaserScan(range_min=.05, range_max=10., angle_min=angle, angle_increment=.01,
                        ranges=ranges)
        msg.header.frame_id = 'scan'
        msg.header.stamp = rospy.Time(1,n) if n else rospy.Time()
        pubs['/scan'].publish(msg)
        time.sleep(.05)

    # 使用实际车桥的坐标和车段号转换，只替换 WebSocket 传输。
    def transmit(topic, data, stamp):
        path = CarPath()
        genpy.message.fill_message_args(path, [data])
        assert path.header.frame_id == 'map' and path.header.stamp.to_nsec() == stamp
        pubs[topic].publish(path)
    bridge = SimpleNamespace(link=SimpleNamespace(command=transmit))

    def send(token, turn=False, legacy=False):
        goal = PoseStamped()
        goal.header.frame_id = 'ugv_map'
        goal.pose.position.x = 0. if turn else 1.02
        angle = 1. if turn else 0.
        goal.pose.orientation.w, goal.pose.orientation.z = math.cos(angle/2), math.sin(angle/2)
        path = CarPath(poses=[base,goal])
        path.header.frame_id = 'ugv_map'
        path.header.stamp = rospy.Time(0,token)
        Node.command(bridge,path,'roof_path' if legacy else 'mn_roof_path')

    def expect(token, state, count, first=0, last=0):
        stamp = lambda n: 1000000000+n if n else 0
        raw = f'mn1 {token} {state} {frames} {DIGEST} {count} {stamp(first)} {stamp(last)}'
        wait(lambda: replies.get('mn_roof_state') == raw, lambda: f'等待 {raw}，最近 {replies}')
        assert roof_result(raw,mn_obstacles=True) == state
        if state == 'OBSTACLE':
            try:
                roof_result(raw,token,mn_obstacles=True)
            except RoofObstacle:
                return
            raise AssertionError('未拒绝已遇障的同号回执')

    def velocity(moving=False, turn=False):
        before = len(commands)
        wait(lambda: len(commands) > before, '没有速度反馈')
        v,w = commands[-1]
        assert (w>0 and v==0 if turn else v>0) if moving else (v,w)==(0.,0.), commands[-5:]

    scan(1,math.inf)
    expect(0,'READY',0)
    profile = os.getenv('TEST_MN_PROFILE')
    if profile in ('d05c3', 'd05c3t'):
        def receipt(token, phase=None):
            msg = Odometry()
            msg.header.stamp = rospy.Time.now()
            pubs['/raw_odom'].publish(msg)
            def matched():
                data = decode_pace(replies.get('mn_pace_state'), DIGEST, profile)
                return (data and data[:2] == (token, msg.header.stamp.to_nsec())
                        and (not phase or data[-1] == phase))
            wait(matched, 'D05 C3 车端档位与车令不符')
        receipt(0)
        send(9, legacy=True)
        time.sleep(.08)
        expect(0,'READY',0)
        send(10)
        expect(10,'MOVING',0)
        receipt(10)
        scan(2,math.inf)
        # 合成车姿固定在起点，验证原双姿态通道的直行上限及加速斜率。
        wait(lambda: commands and commands[-1][0] >= .449, '双姿态直行未使用 C3')
        ramp = [v for v, w in commands if v > 0]
        assert max(ramp) == .45 and abs(ramp[0]-.45*.02) < 1e-9, ramp
        for n in (3,4,5):
            scan(n,.4)
            expect(10,'OBSTACLE' if n==5 else 'MOVING',n-2,3,n)
            velocity(n<5)
        scan(6,math.inf)
        expect(10,'OBSTACLE',3,3,5)
        velocity()
        send(11,turn=True)
        expect(11,'MOVING',0)
        receipt(11)
        scan(7,math.inf)
        velocity(True,turn=True)
        assert commands[-1] == (0.,.60)
        pubs['/ugv/stop'].publish(Empty())
        expect(11,'CANCELLED',0,0,7)
        velocity()
        print('D05 C3 双姿态加速度、直行上限、三帧停车锁定、原地转向、回执和取消通过')
        if profile == 'd05c3t':
            send(12)
            expect(12,'MOVING',0)
            scan(8,math.inf)
            velocity(True)
            goal = PoseStamped()
            goal.pose.orientation.w = 1.
            goal.pose.position.x = 1.02
            pubs['/tracked_pose'].publish(goal)
            wait(lambda: commands[-1] == (0.,0.), '等待车端制动')
            receipt(12,'REST')
            until = time.monotonic()+1.3
            while time.monotonic()<until:
                receipt(12)
                time.sleep(.04)
            expect(12,'ARRIVED',0,0,8)
            receipt(12,'ARRIVED')
            print('D05 C3T 停稳、同号正式到站与原始轮速回执通过')
        return
    send(10)
    expect(10,'MOVING',0)
    velocity()
    scan(1,.4)
    velocity()
    scan(2,1.,1.1,1.2)
    expect(10,'MOVING',1,2,2)
    velocity(True)
    for n,ranges in [(2,[math.inf]),(1,[.4]),(0,[.4]),(3,[math.nan]),(4,[]),(5,[.01]),(6,[11.]),(5,[.4])]:
        scan(n,*ranges)
        expect(10,'MOVING',1,2,2)
        velocity(True)
    scan(7,.5,angle=math.pi)
    expect(10,'MOVING',2,2,7)
    velocity(True)
    scan(8,math.inf)
    expect(10,'MOVING',0,0,8)
    velocity(True)
    for n in (9,10,11):
        scan(n,1.)
        expect(10,'OBSTACLE' if n==11 else 'MOVING',n-8,9,n)
        velocity(n<11)
    # 重发和持续净空不能恢复。同一进程的下一车段重新计数。
    stopped = len(commands)
    send(10)
    for n in range(12,55):
        scan(n,math.inf)
    expect(10,'OBSTACLE',3,9,11)
    assert all(v==w==0 for v,w in commands[stopped:])
    send(11,turn=True)
    expect(11,'MOVING',0)
    for n in (55,56,57):
        scan(n,.50,angle=math.pi)
        expect(11,'OBSTACLE' if n==57 else 'MOVING',n-54,55,n)
        velocity(n<57,turn=True)
    send(12)
    expect(12,'MOVING',0)
    scan(58,.4)
    velocity(True)
    pubs['/ugv/stop'].publish(Empty())
    expect(12,'CANCELLED',1,58,58)
    velocity()
    send(13,legacy=True)
    wait(lambda: replies['roof_state']=='v1 13 OBSTACLE', '旧车轨必须单帧取消')
    velocity()
    # 连续进站专用三姿态。起点原地左转，沿 +Y 行驶，终点停车后原地转正。
    def pose(x, y, yaw):
        p = PoseStamped()
        p.header.frame_id = 'ugv_map'
        p.pose.position.x, p.pose.position.y = x, y
        p.pose.orientation.w, p.pose.orientation.z = math.cos(yaw/2), math.sin(yaw/2)
        return p

    def wheels(v=0., w=0.):
        msg = Odometry()
        msg.header.stamp = rospy.Time.now()
        msg.twist.twist.linear.x, msg.twist.twist.angular.z = v,w
        pubs['/raw_odom'].publish(msg)
        return msg.header.stamp.to_nsec()

    def paced(token, poses, topic='mn_roof_path'):
        path = CarPath(poses=poses)
        path.header.frame_id = 'ugv_map'
        path.header.stamp = rospy.Time(0, token)
        Node.command(bridge,path,topic)

    def phase(token, stage):
        receipt = decode_pace(replies.get('mn_pace_state'), DIGEST, os.getenv("TEST_MN_PROFILE",""))
        return receipt and receipt[0] == token and receipt[1] > 0 and receipt[-1] == stage

    turned, goal = pose(0,0,math.pi/2), pose(0,1,0)
    paced(14,[base,base,goal])  # 朝向与第一段不符，不得发车
    expect(14,'REJECTED',0)
    paced(15,[base,turned,goal])
    expect(15,'MOVING',0)
    scan(59,math.inf)
    velocity(True,turn=True)
    pubs['/tracked_pose'].publish(turned)
    wait(lambda: commands[-1] == (0.,0.), '转到位后等待新扫描')
    velocity()
    scan(60,math.inf)
    expect(15,'MOVING',0,0,60)
    velocity(True)
    wheels(.1)
    wait(lambda: phase(15,'MOVING'), '等待新车段原始轮速')
    for y in (.15,.30,.45,.60,.75,.90,1.):
        pubs['/tracked_pose'].publish(pose(0,y,math.pi/2))
        time.sleep(.05)
    wait(lambda: commands[-1] == (0.,0.), '到制动点时先停车')
    velocity()
    wheels()
    wait(lambda: commands[-1][0] == 0 and commands[-1][1] < 0, '停车后才可调航向')
    pubs['/tracked_pose'].publish(goal)
    for _ in range(30):
        wheels()
        time.sleep(.04)
    expect(15,'ARRIVED',0,0,60)
    wheels()
    wait(lambda: phase(15,'ARRIVED'), '等待新车段最终停稳证据')
    paced(16,[goal,pose(1,1,0)],'mn_transfer_path')
    expect(16,'MOVING',0)
    velocity()
    scan(61,math.inf)
    velocity(True)
    for n in (62,63,64):
        scan(n,.4)
    expect(16,'OBSTACLE',3,62,64)
    velocity()
    print('MN 连续进站转后激光、停车再转向、轮速源戳和换列三帧取消通过')
    pubs['/tracked_pose'].publish(base)
    time.sleep(.06)
    send(17)
    expect(17,'MOVING',0)
    scan(65,math.inf)
    velocity(True)
    pubs['/scan'].unregister()
    expect(17,'CANCELLED',0,0,65)
    velocity()
    print('激光有效性、时间戳、三帧停车锁定、转向、外部停止、旧通道和扫描发布者断开检查通过')


master = subprocess.Popen(['roscore','-p',str(port)], stdout=subprocess.DEVNULL)
car = None
try:
    wait(rosgraph.is_master_online, '私有 Master 启动超时')
    rospy.init_node('mn_obstacle_fixture')
    car = subprocess.Popen([sys.argv[1], f"_mn_obstacle_frames:={LIMITS['ugv']['mn_obstacle_frames']}",
                            '_mn_thresholds_sha256:='+DIGEST]+(["--mn-"+os.environ["TEST_MN_PROFILE"]] if os.getenv("TEST_MN_PROFILE") else []))
    exercise()
finally:
    for proc in (car,master):
        if proc and proc.poll() is None:
            proc.send_signal(signal.SIGINT)
            proc.wait(timeout=8)
