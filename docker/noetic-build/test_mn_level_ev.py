"""断网容器实测重力桥、重定位与录包器。静止段重放点云，运动及飞控反馈为合成数据。"""
import hashlib
import json
import math
import os
from pathlib import Path
import subprocess
import sys
import time
import uuid

import numpy as np


def require_isolation():
    if (set(os.listdir('/sys/class/net')) != {'lo'} or not Path('/.dockerenv').exists()
            or os.getenv('ROS_MASTER_URI') != 'http://127.0.0.1:11431' or os.getenv('ROS_IP') != '127.0.0.1'):
        raise SystemExit('仅可在断网 Docker 的独立 ROS Master 使用')


def main(bag, output):
    require_isolation()
    import rosbag
    import roslib.message
    import rospy
    import tf2_ros
    from geometry_msgs.msg import TransformStamped, PoseWithCovarianceStamped, Vector3Stamped
    from nav_msgs.msg import Odometry
    from recorder_msgs.srv import SetRecorderSession
    from std_msgs.msg import String
    from tf2_msgs.msg import TFMessage
    from map_manager.site import load_site
    from map_manager.four_stations import POINT_TASKS, load_four
    from map_manager.roundtrip import ROUNDTRIP, load_roundtrip
    from scripts.rc_record.recording_registry import TOPICS, quality_rules
    from uav_relocalization.geometry import unpack, quat_R
    from uav_relocalization.runtime import xyz32_cloud

    rospy.init_node('mn_level_test')
    session = os.environ['TEST_SESSION']
    site = load_site('mn_four_level')
    track, revision = load_roundtrip(site, level_ev=True)
    distance = track['length_m']/2
    folder = Path.home()/'test_data/nav_test'/('synthetic_'+session)
    folder.mkdir(parents=True)
    flight = dict(test=ROUNDTRIP, level_ev=True, synthetic=True, session_id=session, site_id=site.site_id,
                  request_id=uuid.uuid4().hex, start_wall=time.time(), end='SUCCEEDED',
                  site_signature=site.signature, route_revision=revision, map_id=site.uav['map_id'],
                  map_sha256=site.uav['map_sha256'], track={k:track[k] for k in
                      ('sample_s','points','calibration_sha256')})
    (folder/('flight_'+ROUNDTRIP+'.json')).write_text(json.dumps(flight))
    rospy.wait_for_service('/recorder/set_session', timeout=15)
    reply = rospy.ServiceProxy('/recorder/set_session', SetRecorderSession)(str(folder),ROUNDTRIP)
    assert reply.success and not reply.deferred, reply
    required = {k for k,v in quality_rules(ROUNDTRIP).items() if v['required']}
    raw, od, ev, start = ('/fastlio/odom_world_raw','/fastlio/odom_world',
                          '/mavros/vision_pose/pose_cov','/fastlio/level_start')
    topics = (required-{od}) | {'/map/site_config','/mavros/estimator_status'}
    msg = {k:roslib.message.get_message_class(TOPICS[k]['type'])() for k in topics}
    grav, cloud = '/fastlio/gravity_init', '/cloud_registered'
    scans, poses = [], []
    with rosbag.Bag(str(bag)) as src:
        for k,m,_ in src.read_messages(topics=[grav,cloud,'/Odometry']):
            if k == grav:
                msg[k] = m
            elif k == cloud:
                scans.append(m)
            else:
                poses.append(m)
    assert len(scans) == len(poses) and len(scans) > 60
    msg[cloud] = scans[0]
    pub = {k:rospy.Publisher(k,type(m),queue_size=30,latch=k in (grav,'/map/site_config'))
           for k,m in msg.items()}
    received = {}
    def subscribe(k, typ):
        received[k] = []
        return rospy.Subscriber(k,typ,received[k].append,queue_size=100)
    subs = [subscribe(k,typ) for k,typ in [(od,Odometry),(raw,Odometry),(ev,PoseWithCovarianceStamped),
            ('/uav_reloc/result',String),('/fastlio/velocity_world',Vector3Stamped),(start,String),('/tf_static',TFMessage)]]
    rc = msg['/mavros/rc/in']
    rc.channels = [1500]*8
    msg['/mavros/state'].connected = True
    msg['/mavros/state'].mode = 'POSCTL'
    msg['/mavros/extended_state'].landed_state = 1
    msg['/winch/state'].data = 'OFF'
    msg['/ugv/roof_state'].data = 'READY'
    cfg = msg['/map/site_config']
    cfg.session_id, cfg.site_id, cfg.site_signature = session,site.site_id,site.signature
    cfg.ugv_map_id, cfg.ugv_floor_id = site.ugv['map_id'],site.ugv['floor_id']
    cfg.uav_map_id, cfg.uav_map_sha256 = site.uav['map_id'],site.uav['map_sha256']
    pub['/map/site_config'].publish(cfg)
    static = tf2_ros.StaticTransformBroadcaster()
    def edge(child,s):
        t = TransformStamped()
        t.header.frame_id, t.child_frame_id = 'map',child
        t.header.stamp = rospy.Time.now()
        v = t.transform.translation
        v.x,v.y,v.z = s['x'],s['y'],s['z']
        a = math.radians(s['yaw_deg'])/2
        t.transform.rotation.z,t.transform.rotation.w = math.sin(a),math.cos(a)
        return t
    static.sendTransform([edge('uav_map',site.uav['map_from_uav_map']),
                          edge('ugv_map',site.ugv['map_from_ugv_map'])])
    msg[grav].header.stamp = rospy.Time.now()
    pub[grav].publish(msg[grav])
    def sensor(i,x=0.):
        o = poses[i%len(poses)]
        c = scans[i%len(scans)] if not received[od] else xyz32_cloud(scans[0].header, np.zeros((1,3)))
        v = msg['/fastlio/velocity']
        v.header.frame_id = 'camera_init'
        v.vector.x,v.vector.y,v.vector.z = 1.,.1,.2
        o.header.stamp = c.header.stamp = v.header.stamp = rospy.Time.now()
        o.pose.covariance = np.diag([1.,2.,3.,4.,5.,6.]).ravel().tolist()
        o.pose.pose.position.x = x
        pub['/Odometry'].publish(o)
        pub[cloud].publish(c)
        pub['/fastlio/velocity'].publish(v)
    for i in range(80):
        sensor(0)
        time.sleep(.05)
        if received[raw]:
            break
    assert received[raw] and not received[od] and not received[ev]
    # 串入另一个会话的有效时间戳和本会话的错误时间戳，均不能打开出口。
    for name, stamp in [('0'*32,msg[grav].header.stamp),(session,rospy.Time(1))]:
        tr = TransformStamped()
        tr.header.frame_id, tr.child_frame_id, tr.header.stamp = 'uav_odom','uav_odom_raw',stamp
        tr.transform.rotation.w = 1
        bogus = rospy.Publisher('/uav_reloc/level_'+name,TransformStamped,queue_size=1,latch=True)
        bogus.publish(tr)
        time.sleep(.25)
        sensor(0)
        time.sleep(.15)
        bogus.unregister()
        assert not received[od] and not received[ev]
    print('确认前无外部定位，旧会话及错误时间戳未放行')
    node = subprocess.Popen([sys.executable,'scripts/uav_reloc.py',*site.reloc_args(),'--level-session',session])
    try:
        for i in range(500):
            assert node.poll() is None
            sensor(i)
            time.sleep(.1)
            if received[ev] and received[start]:
                break
        assert received[ev] and received[od] and received[start], '等待真实重定位超时'
        result = json.loads(received['/uav_reloc/result'][-1].data)
        info = json.loads(received[start][0].data)
        assert info['session_id'] == session and result['confirmed']
        assert info['first_level_ns'] == received[ev][0].header.stamp.to_nsec()
        assert info['gravity_ns'] == result['level_ev']['gravity_ns'] == msg[grav].header.stamp.to_nsec()
        assert info['first_raw_ns'] < info['first_level_ns']
        R,t = unpack(result)
        Q = quat_R(result['level_ev']['q_xyzw'])
        np.testing.assert_allclose(R @ Q,unpack(dict(transform=result['raw_transform']))[0],atol=1e-10)
        edges = {(t.header.frame_id,t.child_frame_id) for m in received['/tf_static'] for t in m.transforms}
        assert ('uav_odom','uav_odom_raw') in edges and ('uav_odom_raw','camera_init') in edges
        assert ('uav_odom','camera_init') not in edges
        g = next(t.transform.rotation for m in received['/tf_static'] for t in m.transforms
                 if t.header.frame_id=='uav_odom_raw' and t.child_frame_id=='camera_init')
        G = quat_R([g.x,g.y,g.z,g.w])
        # 本次会话后来的不同解也不能导致重锁。
        tr.header.stamp = msg[grav].header.stamp
        late = rospy.Publisher('/uav_reloc/level_'+session,TransformStamped,queue_size=1,latch=True)
        late.publish(tr)
        print('真实重定位确认，首帧',info,'倾角',result['level_ev']['tilt_deg'])
        # 运动段使用合成的 5 个停留和 4 个动作，刻意令 PX4 和里程计相差很大。
        events = []
        def emit(phase,**kw):
            events.append(dict(phase=phase,wall=time.time(),**kw))
        car = msg['/ugv/pose']
        car.header.frame_id = 'ugv_map'
        car.pose.orientation.w = 1.
        px = msg['/mavros/local_position/odom']
        px.header.frame_id = 'px4_map'
        px.pose.pose.orientation.z = 1.
        def stream(seconds,a,b):
            begin = time.monotonic()
            while time.monotonic()-begin < seconds:
                f = a+(b-a)*(time.monotonic()-begin)/seconds
                car.pose.position.x,car.pose.position.y = np.array(track['points'][0][:2])*(1-f)+np.array(track['points'][1][:2])*f
                px.pose.pose.position.x,px.pose.pose.position.z = distance*f, 10*f
                sensor(0,distance*f)
                for k in topics-{'/map/site_config','/Odometry','/fastlio/velocity','/livox/imu'}:
                    m = msg[k]
                    if hasattr(m,'header'):
                        m.header.stamp = rospy.Time.now()
                    pub[k].publish(m)
                for _ in range(7):
                    imu = msg['/livox/imu']
                    imu.header.stamp = rospy.Time.now()
                    pub['/livox/imu'].publish(imu)
                    time.sleep(.004)
        stream(1.,0,0)
        rc.channels[5] = 1900
        stream(2.,0,0)
        pos = [0,1,1,0,0]
        for i,p in enumerate(pos):
            emit('SAMPLE',index=i+1)
            stream(track['sample_s']+.1,p,p)
            emit('SAMPLE_DONE',index=i+1,hold_s=time.time()-events[-1]['wall'])
            if i==0:
                emit('ROUTE',points=track['points'])
            if i<4:
                emit(['OUTBOUND','TURN','INBOUND','RESTORE'][i])
                stream(4 if i%2==0 else 1,p,pos[i+1])
                emit('ARRIVED')
        emit('PARKED')
        (folder/'progress.jsonl').write_text(''.join(json.dumps(row)+'\n' for row in events))
        rc.channels[5] = 1100
        stream(3.,0,0)
        for _ in range(100):
            reports = list(folder.glob('*.recording_quality.json'))
            if reports:
                break
            time.sleep(.1)
        report = json.loads(reports[0].read_text())
        print('录包',report['state'],report['detail'])
        with rosbag.Bag(str(next(folder.glob('*.bag')))) as recorded:
            counts = {k:v.message_count for k,v in recorded.get_type_and_topic_info().topics.items()}
            assert not required-set(counts),required-set(counts)
            assert counts[start]==1 and counts[ev] and counts[raw] and counts['/fastlio/velocity_world']
            assert not {'/mavros/odometry/out','/mavros/setpoint_raw/local','/uav/goal'} & counts.keys()
            print('数据回读',counts)
        assert report['state']!='bad'
        by_stamp = {m.header.stamp:m for m in received[od]}
        raw_by_stamp = {m.header.stamp:m for m in received[raw]}
        for ext in received[ev]:
            m = by_stamp[ext.header.stamp]
            assert m.header.frame_id == ext.header.frame_id == 'uav_odom' and m.pose == ext.pose
            r = raw_by_stamp[ext.header.stamp]
            assert r.header.frame_id == 'uav_odom_raw'
            J = np.kron(np.eye(2),Q)
            np.testing.assert_allclose(np.reshape(m.pose.covariance,(6,6)),
                                       J @ np.reshape(r.pose.covariance,(6,6)) @ J.T,atol=1e-10)
        velocities = received['/fastlio/velocity_world']
        assert velocities
        for v in velocities:
            assert v.header.frame_id == 'uav_odom'
            np.testing.assert_allclose([v.vector.x,v.vector.y,v.vector.z], Q @ G @ [1.,.1,.2],atol=1e-10)
        print('同戳位姿和协方差验证通过',len(received[ev]))
        # 共用已锁定的隔离测试信号源，只切换录包前缀，不派发任务或启动真实控制。
        # 测试话题均为合成数据，本容器无 MAVROS、飞控及服务连接。
        flight_topics = {'/uav/odom','/uav/goal','/uav/state','/uav/setpoint_preview',
                         '/ugv/mn_roof_path','/mavros/setpoint_raw/local','/tf'}
        for task in POINT_TASKS.values():
            flight_topics.update(k for k,v in quality_rules(task).items() if v['required'])
        for k in flight_topics - topics - {od}:
            msg[k] = roslib.message.get_message_class(TOPICS[k]['type'])()
            pub[k] = rospy.Publisher(k,type(msg[k]),queue_size=30)
            topics.add(k)
        for count, task in POINT_TASKS.items():
            _, _, route = load_four(site, task)
            dest = folder / task
            dest.mkdir()
            record = dict(flight, test=task, route_revision=route, start_wall=time.time(),
                          request_id=uuid.uuid4().hex, track={})
            (dest/('flight_'+task+'.json')).write_text(json.dumps(record))
            reply = rospy.ServiceProxy('/recorder/set_session', SetRecorderSession)(str(dest),task)
            assert reply.success and not reply.deferred and reply.active_bag_prefix == task
            stream(.5,0,0)
            rc.channels[5] = 1900
            stream(2.5,0,0)
            rc.channels[5] = 1100
            stream(1.5,0,0)
            for _ in range(80):
                reports = list(dest.glob('*.recording_quality.json'))
                if reports:
                    break
                time.sleep(.1)
            audit = json.loads(reports[0].read_text())
            snapshot = json.loads(next(dest.glob('*.experiment_config.json')).read_text())
            path = next(dest.glob('*.bag'))
            assert audit['state'] != 'bad' and not audit['level_ev_missing'], audit['detail']
            assert snapshot['level_ev']['session_id'] == session
            assert snapshot['level_ev']['request_id'] == record['request_id']
            assert snapshot['level_ev']['route_revision'] == route
            assert snapshot['bag_sha256'] == audit['bag_sha256'] == hashlib.sha256(path.read_bytes()).hexdigest()
            with rosbag.Bag(str(path)) as bagfile:
                counts = {k:v.message_count for k,v in bagfile.get_type_and_topic_info().topics.items()}
            assert counts == audit['write_counts'] and sum(counts.values()) == audit['message_count']
            assert counts[start] == 1 and not (flight_topics - counts.keys())
            assert not audit['write_errors'] and '/mavros/odometry/out' not in counts
            print('巡检合成封包通过', count, '点',len(counts),'话题',sum(counts.values()),audit['state'],audit['detail'])
        # 节点退出后不得切回原始定位。生产任务另由已有地图时效和进程监护处置。
        node.terminate()
        node.wait(timeout=6)
        sensor(0,2.)
        time.sleep(.2)
        assert received[od][-1].header.stamp == poses[0].header.stamp
        last_raw = received[raw][-1].pose.pose.position
        last = received[od][-1].pose.pose.position
        np.testing.assert_allclose([last.x,last.y,last.z], Q @ [last_raw.x,last_raw.y,last_raw.z],atol=1e-10)
        num = len(received[ev])
        pub['/Odometry'].publish(poses[0])
        time.sleep(.1)
        assert len(received[ev])==num
        poses[0].header.stamp = msg[grav].header.stamp
        pub['/Odometry'].publish(poses[0])
        time.sleep(.1)
        sensor(0,3.)
        time.sleep(.15)
        assert len(received[ev])==num
        import shutil
        shutil.copytree(folder,output)
    finally:
        if node.poll() is None:
            node.terminate()
            node.wait(timeout=6)


if __name__=='__main__':
    main(Path(sys.argv[1]),Path(sys.argv[2]))
