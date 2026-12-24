"""Read-only ROS interface. Dynamic uav_map->uav_odom is emitted only with fresh valid odometry."""
from collections import deque
import json
import math
import os
import threading
import time
import numpy as np
from .controller import BufferedStartupController, StartupController
from .frames import ODOM,ODOM_EDGE,MOUNT_EDGE,init_edge
from .geometry import quat_R,R_quat,mapped_pose,unpack,yaw,level_solution
from .matching import relocalize


def xyz32_cloud(header, points):
    from sensor_msgs.msg import PointCloud2, PointField
    xyz = np.ascontiguousarray(points, dtype='<f4')
    if xyz.ndim != 2 or xyz.shape[1] != 3:
        raise ValueError('expected N x 3 XYZ points')
    fields = [PointField(name, offset, PointField.FLOAT32, 1)
              for name, offset in (('x', 0), ('y', 4), ('z', 8))]
    return PointCloud2(header=header, height=1, width=len(xyz), fields=fields,
                       is_bigendian=False, is_dense=False, point_step=12,
                       row_step=12 * len(xyz), data=xyz.tobytes())


def cloud2_xyz(m):
    fields={f.name:f for f in m.fields}
    if not all(n in fields and fields[n].datatype==7 and fields[n].count==1 for n in ('x','y','z')):
        raise ValueError('PointCloud2 requires scalar FLOAT32 xyz')
    if m.height<1 or m.width<1:return np.zeros((0,3))
    if m.row_step<m.width*m.point_step or len(m.data)<m.row_step*m.height:raise ValueError('truncated PointCloud2')
    endian='>' if m.is_bigendian else '<'
    dt=np.dtype(dict(names=['x','y','z'],formats=[endian+'f4']*3,
                     offsets=[fields[n].offset for n in ('x','y','z')],itemsize=m.point_step))
    a=np.ndarray((m.height,m.width),dtype=dt,buffer=m.data,strides=(m.row_step,m.point_step))
    p=np.c_[a['x'].ravel(),a['y'].ravel(),a['z'].ravel()].astype(float)
    return p[np.isfinite(p).all(1)]


class RosNode:
    def __init__(self,M,args):
        import rospy,tf2_ros
        from std_msgs.msg import String
        from geometry_msgs.msg import PoseStamped,TransformStamped
        from sensor_msgs.msg import PointCloud2
        from nav_msgs.msg import Odometry
        from tf2_msgs.msg import TFMessage
        from std_msgs.msg import Header
        self.rospy=rospy;self.String=String;self.Pose=PoseStamped;self.Transform=TransformStamped
        self.M,self.args=M,args;self.lock=threading.RLock()
        self.pipeline = getattr(args, "pipeline", False)
        controller = BufferedStartupController if self.pipeline else StartupController
        self.ctl=controller(M.cfg,getattr(args,'startup_started',time.monotonic()))
        self.tf={};self.clouds=[];self.worker=None;self.exit_code=0;self.last_status=None;self.status_time=0.;self.last_row=None
        self.pub_pose=rospy.Publisher('/uav_reloc/pose',PoseStamped,queue_size=10)
        self.pub_result=rospy.Publisher('/uav_reloc/result',String,queue_size=1,latch=True)
        self.pub_status=rospy.Publisher('/uav_reloc/status',String,queue_size=1,latch=True)
        self.pub_map=rospy.Publisher('/uav_reloc/map',PointCloud2,queue_size=1,latch=True)
        self.level_session = getattr(args, 'level_session', '')
        self.gravity_stamp = self.level_result = None
        if self.level_session:
            self.pub_level = rospy.Publisher('/uav_reloc/level_'+self.level_session,
                                             TransformStamped, queue_size=1, latch=True)
        self.broadcaster=tf2_ros.TransformBroadcaster()
        self.subs=[rospy.Subscriber('/tf_static',TFMessage,self.on_tf,queue_size=10),
                   rospy.Subscriber('/Odometry',Odometry,self.on_odom,queue_size=50),
                   rospy.Subscriber('/cloud_registered',PointCloud2,self.on_cloud,queue_size=30,buff_size=16777216)]
        self.pub_map.publish(xyz32_cloud(Header(stamp=rospy.Time.now(),frame_id='uav_map'), M.P))
        # ROS Timer stops when /clock freezes; freshness must use wall-clock receipt time.
        self.watchdog_stop=threading.Event()
        rospy.on_shutdown(self.on_shutdown)
        self.watchdog=threading.Thread(target=self.watch_inputs,daemon=True);self.watchdog.start()
        self.publish_status(force=True)

    def ready_tf(self):return ODOM_EDGE in self.tf and MOUNT_EDGE in self.tf

    def on_tf(self,msg):
        with self.lock:
            for tr in msg.transforms:
                raw=tr.header.frame_id.strip('/'),tr.child_frame_id.strip('/');key=init_edge(*raw)
                if self.level_session:
                    if raw == ('uav_odom_raw', 'camera_init'):
                        if (not tr.header.stamp.to_nsec() or
                                self.gravity_stamp is not None and self.gravity_stamp != tr.header.stamp):
                            self.ctl.invalidate('重力初始化时间已改变，旧调平解失效', True)
                            continue
                        self.gravity_stamp = tr.header.stamp
                        key = ODOM_EDGE  # ICP 只使用重力对齐后的原始局部系
                    elif key == ODOM_EDGE:
                        self.ctl.invalidate('调平底座收到旧版局部坐标边', True)
                        continue
                if key is None:continue
                q,p=tr.transform.rotation,tr.transform.translation
                try:R=quat_R([q.x,q.y,q.z,q.w]);t=np.array([p.x,p.y,p.z])
                except ValueError:self.ctl.invalidate('初始化TF旋转非法',True);continue
                if not np.isfinite(t).all():self.ctl.invalidate('初始化TF平移非法',True);continue
                if key in self.tf and any(not np.allclose(a,b,atol=1e-9,rtol=0) for a,b in zip(self.tf[key],(R,t))):
                    self.ctl.invalidate('初始化TF改变，旧定位失效，需重启',True)
                else:self.tf[key]=(R,t)
            self.publish_status()

    def on_odom(self,m):
        with self.lock:
            if not self.ready_tf():return
            if m.header.frame_id.strip('/')!='camera_init' or m.child_frame_id.strip('/')!='body':
                self.ctl.invalidate('Odometry坐标系不符',True);return
            p,q=m.pose.pose.position,m.pose.pose.orientation;row=np.array([m.header.stamp.to_sec(),p.x,p.y,p.z,q.x,q.y,q.z,q.w]);self.last_row=row
            Rwc,twc=self.tf[ODOM_EDGE];Rib,tib=self.tf[MOUNT_EDGE]
            try:
                world=row.copy();world[1:4]=Rwc@row[1:4]+twc;world[4:8]=R_quat(Rwc@quat_R(row[4:8]))
            except ValueError:self.ctl.invalidate('Odometry姿态非法',True);return
            self.ctl.observe_odom(world,time.monotonic());self.ctl.tick(time.monotonic())
            if self.ctl.valid and not self.rospy.is_shutdown():
                pm,Rm=mapped_pose(self.ctl.result,Rwc,twc,Rib,tib,row)
                ps=self.Pose();ps.header.stamp=m.header.stamp;ps.header.frame_id='uav_map'
                ps.pose.position.x,ps.pose.position.y,ps.pose.position.z=pm
                ps.pose.orientation.x,ps.pose.orientation.y,ps.pose.orientation.z,ps.pose.orientation.w=R_quat(Rm)
                R,t=unpack(self.level_result or self.ctl.result);tf=self.Transform();tf.header.stamp=m.header.stamp
                tf.header.frame_id='uav_map';tf.child_frame_id=ODOM;tf.transform.translation.x,tf.transform.translation.y,tf.transform.translation.z=t
                tf.transform.rotation.x,tf.transform.rotation.y,tf.transform.rotation.z,tf.transform.rotation.w=R_quat(R)
                self.broadcaster.sendTransform(tf);self.pub_pose.publish(ps)

    def on_cloud(self,m):
        with self.lock:
            if m.header.frame_id.strip('/')!='camera_init':self.ctl.invalidate('点云坐标系不符',True);return
            if self.pipeline:
                self.ctl.observe_cloud(m.header.stamp.to_sec(), time.monotonic(), m)
                return
            self.ctl.observe_cloud(m.header.stamp.to_sec(),time.monotonic())
            if self.ctl.state=='COLLECTING' and m.header.stamp.to_sec()>=self.ctl.start_stamp:
                try:self.clouds.append((m.header.stamp.to_sec(),cloud2_xyz(m)))
                except ValueError as exc:self.ctl.invalidate(str(exc),True)

    def publish_status(self,force=False):
        now=time.monotonic();s=self.ctl.status(self.rospy.Time.now().to_sec());key=(s['state'],s['why'],s['valid'],s['confirmations'])
        s['map'] = os.path.basename(os.path.normpath(self.args.map))
        if self.level_session:
            s['level_session'] = self.level_session
        s['map_path'] = self.args.map
        s['map_key'] = getattr(self.M, 'key', '')
        if force or key!=self.last_status or now-self.status_time>=1.:
            if self.last_status is not None and self.last_status[2] and not s['valid']:
                self.pub_result.publish(self.String(json.dumps(dict(schema_version=2,ok=False,confirmed=False,
                    stamp=s['stamp'],why=s['why']),ensure_ascii=False)))
            self.pub_status.publish(self.String(json.dumps(s,ensure_ascii=False)));self.last_status=key;self.status_time=now

    def watch_inputs(self):
        while not self.watchdog_stop.wait(.05):
            if self.rospy.is_shutdown():return
            self.on_tick(None)

    def on_tick(self,_):
        with self.lock:
            previous=(self.ctl.state,self.ctl.start_stamp)
            self.ctl.tick(time.monotonic())
            job=self.ctl.job(time.monotonic()) if self.worker is None or not self.worker.is_alive() else None
            if self.ctl.state=='COLLECTING' and previous!=(self.ctl.state,self.ctl.start_stamp):self.clouds=[]
            if job:
                if self.pipeline:
                    chunks = job.pop('scans')
                else:
                    chunks = [(ts, p) for ts, p in self.clouds if job['start'] <= ts <= job['end']+1e-6]
                    self.clouds = []
                frame = self.tf[ODOM_EDGE]
                self.worker = threading.Thread(target=self.solve, args=(job, chunks, frame), daemon=True)
                self.worker.start()
            self.publish_status()
            if self.ctl.terminal and self.ctl.state=='FAILED':
                self.exit_code=1;self.rospy.signal_shutdown(self.ctl.why)

    def solve(self,job,chunks,frame):
        try:
            arrays = [cloud2_xyz(p) if self.pipeline else p for _, p in chunks]
        except ValueError as exc:
            with self.lock:
                if job['token'] == self.ctl.epoch:
                    self.ctl.invalidate(str(exc), True)
                    self.publish_status(force=True)
            return
        try:
            cloud = np.concatenate(arrays) if arrays else np.zeros((0,3))
            Rwc, twc = frame
            cloud = cloud @ Rwc.T + twc
            r=relocalize(self.M,cloud,job['center'],hint=job.get('hint'))
        except Exception as exc:r=dict(schema_version=2,ok=False,why='匹配异常：'+str(exc))
        with self.lock:
            if self.rospy.is_shutdown():return
            if job["token"] != self.ctl.epoch:
                return
            accepted=self.ctl.submit(r,job['token'],time.monotonic())
            if job['token'] != self.ctl.epoch:
                self.publish_status(force=True)
                return
            geom_ok=r.get('ok',False)
            r.update(stamp=self.rospy.Time.now().to_sec(),map=self.args.map,map_key=getattr(self.M,'key',''),confirmed=accepted,candidate_ok=geom_ok,ok=accepted)
            if geom_ok and not accepted:r['why']=self.ctl.why
            if accepted and self.level_session:
                # ctl.result 仍然是 map <- raw。对外的 transform 始终与实时 TF 一致。
                try:
                    r = level_solution(r, self.level_session, self.gravity_stamp.to_nsec())
                except (ValueError, KeyError, TypeError) as exc:
                    self.ctl.invalidate('无法分解调平旋转：'+str(exc), True)
                    self.publish_status(force=True)
                    return
                self.level_result = r
                tr = self.Transform()
                tr.header.frame_id, tr.child_frame_id = ODOM, 'uav_odom_raw'
                tr.header.stamp = self.gravity_stamp
                q = tr.transform.rotation
                q.x, q.y, q.z, q.w = r['level_ev']['q_xyzw']
                self.pub_level.publish(tr)
            self.pub_result.publish(self.String(json.dumps(r,ensure_ascii=False)))
            self.publish_status(force=True)
            print('搜索%d: %s；确认%d/%d；%s'%(self.ctl.attempts,'可信候选' if geom_ok else '拒绝',self.ctl.confirmed,self.M.cfg['confirmations'],r.get('why','')),flush=True)
            if accepted and self.last_row is not None:
                # Same chain as /uav_reloc/pose: uav_base (origin = lidar IMU) in uav_map, from the latest odometry.
                Rwc,twc=self.tf[ODOM_EDGE];Rib,tib=self.tf[MOUNT_EDGE]
                pm,Rm=mapped_pose(self.ctl.result,Rwc,twc,Rib,tib,self.last_row)
                print('定位成功，当前位置（地图系，原点=建图起点的雷达 IMU）：x=%.3f y=%.3f z=%.3f m，航向 %.1f°，离地图地面 %.2f m'%(
                      pm[0],pm[1],pm[2],math.degrees(yaw(Rm)),pm[2]-self.M.zf),flush=True)
            if accepted and self.args.save:
                os.makedirs(self.args.save,exist_ok=True)
                fn=os.path.join(self.args.save,time.strftime('uav_reloc_%Y%m%d_%H%M%S.json'))
                with open(fn,'w') as f:json.dump(r,f,ensure_ascii=False,indent=2)

    def on_shutdown(self):
        self.watchdog_stop.set()
        with self.lock:
            if not self.ctl.terminal:self.ctl.invalidate('节点退出，输出失效',True)
            self.publish_status(force=True)


def online(M,args):
    import rospy
    rospy.init_node('uav_reloc',anonymous=False)
    node=RosNode(M,args);rospy.spin();return node.exit_code
