"""断网回放专用。入口由 probe.py 校验容器、ROS Master 和禁用输出。"""
import json
import time

import numpy as np
import rospy
from geometry_msgs.msg import PoseArray
from std_msgs.msg import Header, String, Empty
from sensor_msgs.point_cloud2 import create_cloud_xyz32
from math_util import Spline, xyz


def scenarios(pathcheck, pose, send, until, waiting, last, segment, cancel, sensor, cloud):
    reports = {}
    def capture(msg):
        event = json.loads(msg.data)
        reports[(event['sec'],event['nsec'])] = event
    listener = rospy.Subscriber('/uav/_ego/segment_result', String, capture, queue_size=8)

    def request(start, goal):
        last.pop('b', None)
        stamp = rospy.Time.now()
        key = stamp.secs, stamp.nsecs
        segment.publish(PoseArray(Header(stamp=stamp,frame_id='uav_odom'),[pose(start),pose(goal)]))
        until(lambda: key in reports, start)
        return key

    # 单廊第一组实测变换，跨出 16 m 窗口的半宽，按已发布样条模拟理想跟踪。
    x = np.array([2.,0.,2.])
    goal = x + [10.,0.,0.]
    until(lambda: waiting() and listener.get_num_connections() and pathcheck(x).valid, x)
    assert not pathcheck(x,goal).valid
    key = request(x,goal)
    assert reports[key]['code']=='ACCEPTED' and reports[key]['pending_verification'], reports[key]
    deadline = time.monotonic()+75
    ids = set()
    while time.monotonic()<deadline:
        assert reports[key]['code']=='ACCEPTED', reports[key]
        if 'b' in last:
            b = last['b']
            ids.add(b.traj_id)
            curve = Spline([xyz(p).tolist() for p in b.pos_pts], b.knots)
            t = (rospy.Time.now()-b.start_time).to_sec()
            x = curve(t)[0]
            if t>=curve.duration and np.linalg.norm(x-goal)<1.e-5:
                break
        send(x)
        time.sleep(.025)
    else:
        raise RuntimeError(('长航段未到达',x,last['s'].data))
    assert len(ids)>1
    print('长航段 10 m 到达，样条数',len(ids),flush=True)
    cancel.publish(Empty())
    time.sleep(.1)

    # 12.27 缺少同步点云，只复现低位起点一次、低位终点两次的拒绝机制。
    for i,expected in enumerate(('START_OCCUPIED','GOAL_OCCUPIED','GOAL_OCCUPIED')):
        low = np.array([6.+i*2,0.,.35])
        high = low + [0.,0.,.73]
        start,goal = (low,high) if i==0 else (high,low)
        until(lambda: waiting() and pathcheck(low,high).valid, start)
        from nav_msgs.msg import Odometry
        header=Header(stamp=rospy.Time.now(),frame_id='uav_odom')
        od=Odometry(header=header,child_frame_id='lidar')
        od.pose.pose=pose(start)
        sensor.publish(od)
        cloud.publish(create_cloud_xyz32(header,[low+[0.,.25,0.]]))
        until(lambda: not pathcheck(low).valid, start)
        key=request(start,goal)
        event=reports[key]
        assert event['code']==expected and event['source']=='LiveCloud',event
        assert event['dynamic_count'] and 'hit_ns' in event
        print('实时点云拒绝',event,flush=True)
        send(start)
        time.sleep(.12)
        assert 'b' not in last
        cancel.publish(Empty())
        time.sleep(.1)
    # 禁止把未收到新输入解读为空闲，停止发送同步数据并检查原保护。
    until(lambda: waiting(), start)
    time.sleep(rospy.get_param('/uav_ego/grid_map/odom_depth_timeout')+.2)
    assert not pathcheck(high).valid
    assert not last['p'].data
    print('停止定位及同步点云后，prior_ready 撤销',flush=True)
    listener.unregister()
