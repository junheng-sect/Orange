"""断网 EGO 实图预览。每段检查首条样条后取消，不模拟实飞或重规划全程。"""
import csv
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time
from types import SimpleNamespace

import numpy as np
import yaml


def probe(n, mode):
    if (not Path('/.dockerenv').is_file() or os.listdir('/sys/class/net') != ['lo']
            or os.environ.get('ROS_MASTER_URI') != 'http://127.0.0.1:11431'
            or os.environ.get('ROS_IP') != '127.0.0.1' or mode not in ('standard','fast')):
        raise RuntimeError('仅允许隔离容器和回环主机')
    from map_manager.site import load_site
    from map_manager.four_stations import POINT_TASKS, load_four, flight_site
    from uav_mapping.prior_grid import verify
    from tools.uav.missions.four_route import FourCorridor, check_long_flight
    from math_util import Spline, rotation, xyz
    from mn_pace import Pace
    from inspection_pace import verify_profiles
    import rospy
    import tf2_ros
    from geometry_msgs.msg import Pose, PoseArray, Point, Vector3, Quaternion, TransformStamped
    from sensor_msgs.point_cloud2 import create_cloud_xyz32
    from nav_msgs.msg import Odometry
    from std_msgs.msg import Empty, String, Bool, Header
    from sensor_msgs.msg import PointCloud2
    from traj_utils.msg import Bspline

    expected = {15:10, 56:28, 42:28}[n]
    site = load_site('mn_four_level')
    _, track, revision = load_four(site, POINT_TASKS[n])
    site = flight_site(site, track)
    prior = site.verify_map(site.mapping)
    verify(site.mapping, prior)
    corridor = FourCorridor(site, track, prior)
    corridor.check(track['points'][0])
    folder = Path('/out')/str(n)/mode
    folder.mkdir(parents=True, exist_ok=True)
    plan = track['planning']
    pace = Pace("fast", 4, 4) if mode == "fast" else Pace()
    if mode == "fast":
        corridor.cfg = pace.follow_config(corridor.cfg)
        os.environ["ORANGE_MN_PACE"] = json.dumps(pace.as_dict())
    (folder/"uav.yaml").write_text(yaml.safe_dump(corridor.cfg))
    args = ['roslaunch', '--wait', 'tools/uav/uav.launch', 'enable_output:=false', 'relative_follow:=true',
            'config:='+str(folder/'uav.yaml'), 'map_dir:='+str(site.mapping),
            'prior_grid_file:='+str(site.mapping/plan['prior_grid']),
            'ego_ceil_z:='+str(plan['ego_ceil_z_m']), 'mn_pace:='+mode,
            'uav_speed_level:='+str(pace.uav_level)]
    if 'ego_size_x_m' in plan:
        args += ['ego_size_x:='+str(plan['ego_size_x_m']), 'column_inflation:=true']
    if 'ego_size_y_m' in plan:
        args += ['ego_size_y:='+str(plan['ego_size_y_m'])]
    rospy.init_node('mn_pace_probe')
    assert '/mavros/setpoint_raw/local' not in dict(rospy.get_published_topics())
    tf = tf2_ros.TransformBroadcaster()
    tr = TransformStamped()
    tr.header.frame_id, tr.child_frame_id = 'uav_map', 'uav_odom'
    data = json.loads(Path('/out/tf6625b594.json').read_text())['transform']
    tr.transform.translation = Vector3(*data['translation'])
    tr.transform.rotation = Quaternion(*data['q_xyzw'])
    R = rotation(data['q_xyzw'])

    def pos(p):
        return R.T @ (np.asarray(p['uav_map'])-data['translation'])

    channels = [('/uav_reloc/result',String), ('/uav_reloc/status',String), ('/uav/odom',Odometry),
                ('/uav/_ego/sensor_odom',Odometry), ('/uav/_ego/cloud',PointCloud2),
                ('/uav/_ego/segment',PoseArray), ('/uav/_ego/cancel',Empty)]
    pub = [rospy.Publisher(k,v,queue_size=2) for k,v in channels]
    result,status,odom,sensor,cloud,ordinary,cancel = pub
    if mode == 'fast':
        pub.append(rospy.Publisher('/uav/_ego/row_segment', PoseArray, queue_size=2))
    rows, last, stamps = [], {}, []

    def capture(m,key):
        when = time.monotonic()
        if key == 'status':
            stamps.append(when)
        last[key] = (m,when)

    subscriptions = [rospy.Subscriber(k,kind,capture,key) for key,k,kind in (
        ('b','/uav/_ego/bspline',Bspline), ('status','/uav/_ego/status',String),
        ('prior','/uav_ego/grid_map/prior_ready',Bool))]

    def send(x):
        t = rospy.Time.now()
        tr.header.stamp = t
        tf.sendTransform(tr)
        result.publish(json.dumps(dict(confirmed=True,map=str(site.mapping))))
        status.publish(json.dumps(dict(valid=True,state='LOCALIZED')))
        h = Header(stamp=t,frame_id='uav_odom')
        od = Odometry(header=h,child_frame_id='uav_control')
        od.pose.pose.position, od.pose.pose.orientation.w = Point(*x), 1.
        odom.publish(od)
        # 在任务通道外提供合成量测，只刷新地图时钟，沿用哈希校验后的实图先验。
        od = Odometry(header=h,child_frame_id='lidar')
        od.pose.pose.position, od.pose.pose.orientation.w = Point(-7.,-6.,1.), 1.
        sensor.publish(od)
        cloud.publish(create_cloud_xyz32(h,[(-7.,-7.,1.)]))
        time.sleep(.052)

    def until(pred, x, timeout=4.):
        end = time.monotonic()+timeout
        while not pred():
            if process.poll() is not None or rospy.is_shutdown() or time.monotonic() >= end:
                raise RuntimeError((n,mode,len(rows),last.get('status'),last.get('prior')))
            send(x)

    def waiting():
        return ('status' in last and last['status'][0].data == '1' and 'prior' in last and last['prior'][0].data)

    legs = [(a,b) for st in track['stations'] for a,b in zip(st['targets'],st['targets'][1:])]
    assert len(legs) == expected
    if mode == 'fast':
        legs.append(legs[-1])  # 同一进程发普通指令，检查升降档位未污染后续航段。
    with (folder/'launch.log').open('w') as log:
        process = subprocess.Popen(args,stdout=log,stderr=subprocess.STDOUT)
        try:
            for i,(a,b) in enumerate(legs):
                x,y = pos(a),pos(b)
                until(lambda: all(p.get_num_connections() for p in pub) and waiting()
                      and rospy.get_param('/uav/loaded_config',{}).get('path') == str(folder/'uav.yaml')
                      and rospy.has_param('/uav_ego/row_profile'), x, 18.)
                if not i:
                    check_long_flight(site,track,folder,rospy.get_param)
                    verify_profiles(SimpleNamespace(**corridor.cfg),pace,rospy.get_param)
                for _ in range(3):
                    send(x)
                last.pop('b',None)
                fast = mode == 'fast' and i < expected
                t, start = rospy.Time.now(),time.monotonic()
                previous = stamps[-1]
                poses = [Pose(Point(*p),Quaternion(0.,0.,0.,1.)) for p in (x,y)]
                (pub[-1] if fast else ordinary).publish(PoseArray(Header(stamp=t,frame_id='uav_odom'),poses))
                until(lambda:'b' in last and last['b'][0].start_time >= t, x)
                msg,received = last['b']
                age = (rospy.Time.now()-msg.start_time).to_sec()
                gap = max(np.diff([v for v in stamps if v >= previous]+[time.monotonic()]))
                curve = Spline([xyz(p) for p in msg.pos_pts],msg.knots)
                err = max(np.linalg.norm(curve(0)[0]-x),np.linalg.norm(curve(curve.duration)[0]-y))
                cancel.publish(Empty())
                send(x)
                until(waiting,x)
                assert err < 1.e-6 and gap < corridor.cfg['planner_timeout_s'] and age < corridor.cfg['odom_timeout_s']
                rows.append(dict(n=n,mode=mode if i<expected else 'restored',index=i+1,
                                 start=a['name'],end=b['name'],duration_s=curve.duration,
                                 error_m=err,latency_ms=(received-start)*1000,gap_s=gap,age_s=age,revision=revision))
            assert '/mavros/setpoint_raw/local' not in dict(rospy.get_published_topics())
        finally:
            if process.poll() is None:
                process.send_signal(signal.SIGINT)
                process.wait(timeout=15)
    if mode == 'fast':
        with (folder.parent/'standard/segments.csv').open() as f:
            baseline = list(csv.DictReader(f))
        assert len(baseline) == expected and baseline[-1]['end'] == rows[-1]['end']
        assert abs(float(baseline[-1]['duration_s'])-rows[-1]['duration_s']) < 1.e-6
    with (folder/'segments.csv').open('w') as f:
        writer = csv.DictWriter(f,fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    print(n,mode,expected,'段均已核对，最大规划回执延迟 ms',max(v['latency_ms'] for v in rows))


if __name__ == '__main__':
    probe(int(sys.argv[1]),sys.argv[2])
