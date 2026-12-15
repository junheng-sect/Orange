from orange_gates import LIMITS
LOC = LIMITS['localization']
import copy,threading,time
from collections import deque
import numpy as np
import rospy,tf2_ros,message_filters
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Vector3Stamped
from sensor_msgs.msg import PointCloud2
from sensor_msgs import point_cloud2 as pc
from std_msgs.msg import String
from .core import QuaternionError, reference_state,rotation,finite,shift_pose_covariance
from .ros_common import *

class Inputs:
    def __init__(self):
        self.last_reported = self.error_event = self.warning_run = None
        self.c=config();self.age=odom_timeout(self.c);self.lock=threading.RLock();self.records=deque(maxlen=30);self.last=0.;self.bad='waiting';self.cloud_receipt=0.;self.pose_receipt=0.;self.cloud_issue="";self.pending={};self.state_pending={};self.px_queue=deque(maxlen=30)
        self.buf=tf2_ros.Buffer();self.listener=tf2_ros.TransformListener(self.buf)
        self.odom_pub=rospy.Publisher('/drone_nav/odom',Odometry,queue_size=5)
        self.sensor_pub=rospy.Publisher('/drone_nav/sensor_odom',Odometry,queue_size=5)
        self.cloud_pub=rospy.Publisher('/drone_nav/cloud',PointCloud2,queue_size=1)
        self.stat=rospy.Publisher('/drone_nav/input_status',String,queue_size=1)
        self.subs=[message_filters.Subscriber('/fastlio/odom_world',Odometry),message_filters.Subscriber('/fastlio/velocity',Vector3Stamped)]
        self.sync=message_filters.TimeSynchronizer(self.subs,30);self.sync.registerCallback(self.on_lio)
        rospy.Subscriber('/mavros/local_position/odom',Odometry,self.on_px,queue_size=30)
        rospy.Subscriber('/cloud_registered',PointCloud2,self.on_cloud,queue_size=1,buff_size=16777216)
        rospy.Subscriber('/drone_nav/gateway_status',String,self.on_run,queue_size=1)
        loop(self.tick,10)

    def on_run(self, message):
        run = read_status(message).get('run_seq')
        with self.lock:
            if run is not None and run != self.warning_run:
                self.warning_run = run
                reset_warnings()

    def on_lio(self,o,v):
        with self.lock:
            self.state_pending[o.header.stamp.to_sec()]=(o,v)
            while len(self.state_pending)>LOC['pending_state_count']:self.state_pending.pop(min(self.state_pending))
            self.drain()
    def on_px(self,m):
        with self.lock:
            self.px_queue.append(m);self.drain()
    def drain(self):
        for stamp in sorted(list(self.state_pending)):
            if stamp<=self.last:
                self.state_pending.pop(stamp);continue
            if not self.px_queue:return
            px=min(self.px_queue,key=lambda m:abs(m.header.stamp.to_sec()-stamp))
            if abs(px.header.stamp.to_sec()-stamp)<=LOC['pairing_s']:
                o,v=self.state_pending.pop(stamp);self.on_state(o,v,px)
    def fail(self, e, code='0114', metrics=(), source='P02'):
        if code in WARNS:
            record_warning_metrics(code, e, metrics, source=source, phase='INPUTS')
            return
        with self.lock:
            self.bad = str(e)
            self.records.clear()
            self.error_event = fault_event(code, self.bad, 'inputs', source, rospy.Time.now().to_sec(), metrics)

    def on_state(self,o,v,px):
        metrics = ()
        code = '0105'
        try:
            frames = (o.header.frame_id, o.child_frame_id, v.header.frame_id, px.header.frame_id, px.child_frame_id)
            expected = ('drone_odom', 'drone_base', 'camera_init', 'px4_map', 'drone_base')
            if frames != expected:
                names = ('LIO 位姿', 'LIO 子坐标系', 'LIO 速度', 'PX4 位姿', 'PX4 子坐标系')
                raise ValueError('坐标系不符，' + '，'.join('%s 为 %r，要求 %s' % (name, got, want)
                                 for name, got, want in zip(names, frames, expected) if got != want))
            code = '0106'
            if o.header.stamp != v.header.stamp:
                metrics = [measurement('lio_pair_delta', 'LIO 位姿与速度时间差',
                                       abs((o.header.stamp - v.header.stamp).to_sec()), 0., 's')]
                raise ValueError('LIO 位姿和速度时间戳不一致')
            code = '0108'
            if not all(fresh(m,time.monotonic(),self.age) for m in (o,v,px)):
                now = rospy.Time.now().to_sec()
                metrics = [stamp_metric(o, 'lio', 'LIO', now, self.age), stamp_metric(px, 'px4', 'PX4', now, self.age)]
                raise ValueError('LIO 或 PX4 数据过期、超前或时间戳无效')
            stamp=o.header.stamp.to_sec()
            with self.lock:
                code = '0107'
                if stamp<=self.last:
                    metrics = [measurement('lio_rollback', 'LIO 回退量', self.last - stamp, 0., 's', strict=True)]
                    raise ValueError('LIO 时间戳重复' if stamp == self.last else 'LIO 时间戳回退')
                code = '0109'
                r = rotation(quat(o.pose.pose.orientation))
                code = '0111'
                a,t=tf_matrix(self.buf,'drone_odom','camera_init',o.header.stamp)
                code = '0109'
                p,vel=reference_state(xyz(o.pose.pose.position),a@xyz(v.vector),r,xyz(px.twist.twist.angular),self.c['lever_body'])
                if self.records:
                    prev=self.records[-1]
                    dt = stamp - self.last
                    jump = np.linalg.norm(p - xyz(prev[1].pose.pose.position))
                    limit = LOC['odom_jump_m'] + LOC['odom_jump_speed_mps'] * dt
                    if jump > limit:
                        metrics = [measurement('lio_jump', 'LIO 三维位移', jump, limit, 'm'),
                                   measurement('lio_dt', '相邻帧时间差', dt, unit='s')]
                        warn('0121', '疑似定位跳变，丢弃该帧', source='P02', phase='INPUTS',
                             metric='lio_jump', actual=float(jump), limit=limit, unit='m',
                             detail=dict(metrics=metrics))
                        return
                nav=copy.deepcopy(o);nav.child_frame_id='drone_nav_base';put(nav.pose.pose.position,p);put(nav.twist.twist.linear,r.T@vel);put(nav.twist.twist.angular,xyz(px.twist.twist.angular));nav.pose.covariance=shift_pose_covariance(o.pose.covariance,r@finite(self.c["lever_body"]))
                if self.bad:
                    self.error_event = None
                receipt = time.monotonic()
                if self.pose_receipt:
                    warn_gap('0124', '定位更新间隔异常', 'odom_gap', receipt-self.pose_receipt,
                             LOC['odom_warn_s'], self.pose_receipt, source='P05', phase='INPUTS')
                self.pose_receipt = receipt
                self.records.append((stamp,nav,xyz(o.pose.pose.position),r,a,t));self.last=stamp;self.bad='';self.odom_pub.publish(nav)
                pending=self.pending.pop(stamp,None)
                if pending is not None:self.on_cloud(pending)
        except Exception as e:
            self.fail(e, '0110' if isinstance(e, QuaternionError) else code, metrics)

    def on_cloud(self,m):
        metrics = ()
        cloud_code = '0710'
        try:
            if m.header.frame_id != 'camera_init':
                raise ValueError('避障点云坐标系为 %r，要求 camera_init' % m.header.frame_id)
            if not fresh(m, time.monotonic(), LOC['cloud_timeout_s']):
                cloud_code = '0711'
                metrics = [stamp_metric(m, 'cloud', '避障点云', rospy.Time.now().to_sec(), LOC['cloud_timeout_s'])]
                raise ValueError('避障点云过期、超前或时间戳无效')
            with self.lock:
                records=[x for x in self.records if abs(x[0]-m.header.stamp.to_sec())<1e-6]
                if not records:
                    self.pending[m.header.stamp.to_sec()]=m
                    while len(self.pending)>LOC['pending_cloud_count']:self.pending.pop(min(self.pending))
                    return
                _,nav,imu,r,a,t=records[-1]
                points=np.array(list(pc.read_points(m,field_names=('x','y','z'),skip_nans=True)),dtype=float).reshape(-1,3)
                points=points[np.isfinite(points).all(axis=1)]@a.T+t
                local=(points-xyz(nav.pose.pose.position))@r
                body=finite(self.c['body_half_extent'])
                points=points[~np.all(np.abs(local)<=body,axis=1)]
                if not len(points):
                    raise ValueError('去除无效点和机体范围内的点后，避障点云为空')
                cloud_code = '0712'
                origin=imu+a@rotation(quat(self.buf.lookup_transform('camera_init','body',m.header.stamp,rospy.Duration(LOC['tf_wait_s'])).transform.rotation))@finite(self.c['sensor_offset_imu'])
                sensor=copy.deepcopy(nav);put(sensor.pose.pose.position,origin)
                cloud_code = '0710'
                self.sensor_pub.publish(sensor)
                from std_msgs.msg import Header
                h=Header(stamp=m.header.stamp,frame_id='drone_odom')
                self.cloud_pub.publish(pc.create_cloud_xyz32(h,points.tolist()));self.cloud_receipt=time.monotonic();self.cloud_issue="";self.bad=''
        except Exception as e:
            with self.lock:
                self.cloud_issue = str(e)
                warn(cloud_code, self.cloud_issue, source='P04', phase='INPUTS', detail=dict(metrics=metrics))

    def tick(self):
        with self.lock:
            now = time.monotonic()
            pose = bool(self.records and fresh(self.records[-1][1], self.pose_receipt, self.age))
            if self.pose_receipt:
                gap = now-self.pose_receipt
                warn_gap('0124', '定位更新间隔异常', 'odom_gap', gap, LOC['odom_warn_s'],
                         self.pose_receipt, source='P05', phase='INPUTS')
                if not pose and not self.error_event:
                    self.error_event = fault_event('0101' if gap > self.age else '0104', '有效定位断流', 'inputs', 'P05',
                        rospy.Time.now().to_sec(), age_metrics(self.records[-1][1], self.pose_receipt,
                        'lio', '有效定位', self.age) if self.records else [])
            cloud_ok = bool(not self.cloud_issue and self.cloud_receipt and
                            now-self.cloud_receipt <= LOC['cloud_timeout_s'])
            if self.cloud_receipt:
                warn_gap('0713', '避障点云断流', 'cloud_gap', now-self.cloud_receipt,
                         LOC['cloud_timeout_s'], self.cloud_receipt, source='P04', phase='INPUTS')
            if self.error_event and self.last_reported != self.error_event['code']:
                rospy.logerr('%s', format_error(self.error_event))
            self.last_reported = self.error_event['code'] if self.error_event else None
            reason = self.error_event['reason'] if self.error_event else (
                self.bad or self.cloud_issue or ('' if cloud_ok else '等待有效避障点云'))
            status(self.stat, 'FAULT' if self.error_event else 'READY' if pose and cloud_ok else 'WAITING',
                   pose_ok=pose, cloud_ok=cloud_ok, error_code=self.last_reported,
                   reason=reason, error_event=self.error_event)
