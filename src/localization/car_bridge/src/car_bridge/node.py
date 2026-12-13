"""Car pose into the board's TF tree. Reads the M65 car's rosbridge only; never publishes to the car.

  /tf_static  map -> drone_map   map_frame.yaml; only when --drone-map is the calibrated drone map
              map -> car_map     map_frame.yaml; only when the site has a registered car map
  /tf         car_map -> car_base  every fresh /tracked_pose, z = car_base_height, board-aligned source time
  /car/pose   PoseStamped, map <- car_base, same stamp as the TF
  /car/status latched JSON at 1 Hz: online, age_s, map_ok, score, why, valid
Source timestamps are translated with /rosapi/get_time. Receive time tracks link health.
A car map id other than the calibrated one (or no car map registered for the site) withholds car_base and /car/pose; status says why.
"""
from orange_gates import LIMITS
import argparse
import importlib.util
import json
import math
import os
import threading
import time
from . import calib
from .clock import ClockMonitor, ros_seconds

CAR_STALE_S = LIMITS['bridge']['stale_s']
MAX_POSE_AGE_S = LIMITS['bridge']['pose_age_s']
TOPICS=(('/tracked_pose',0),('/current_floormap',0),('/location_status',0),('/androidmsg_locationstatus',0),('/local_global_score',1000))
RAW_ODOM = '/raw_odom'


def location_ok(loc,android_loc=None):
    """M65 reports /location_status (3/13 ok) on changes and latched /androidmsg_locationstatus (10 ok, 9 lost)."""
    loc_v=loc.get('data') if isinstance(loc,dict) else loc
    android_v=android_loc.get('data') if isinstance(android_loc,dict) else android_loc
    if loc_v is None and android_v is None:return False
    if loc_v is not None and loc_v not in (3,13):return False
    if android_v is not None and android_v!=10:return False
    return True


class Bridge(threading.Thread):
    """Latest message per topic from the car rosbridge; subscribe only, reconnect every 2 s.
    on_message(topic, msg, monotonic_receive_time) runs in this thread."""

    def __init__(self,url,on_message=None,board_now=None,topics=TOPICS):
        super().__init__(daemon=True);self.url=url;self.on_message=on_message;self.lock=threading.Lock();self.latest={}
        self.stop=threading.Event();self.ws=None;self.last_error=None
        self.board_now = board_now
        self.topics = topics
        self.receive_wall = None
        self.clock = None

    def get(self,topic,max_age=None):
        with self.lock:r=self.latest.get(topic)
        if r is None or max_age is not None and time.monotonic()-r[0]>max_age:return None
        return r[1]

    def stamp(self,topic):
        with self.lock:return self.latest.get(topic,(0.,None))[0]

    def run(self):
        import websocket
        while not self.stop.is_set():
            try:
                self.ws=ws=websocket.create_connection(self.url,timeout=3)
                self.last_error=None
                if self.board_now:
                    self.clock = ClockMonitor(self.url, self.board_now)
                    self.clock.start()
                for topic,ms in self.topics:ws.send(json.dumps(dict(op='subscribe',topic=topic,throttle_rate=ms,queue_length=1)))
                last=time.monotonic()
                while not self.stop.is_set() and time.monotonic()-last<5:
                    try:
                        raw = ws.recv()
                        received = time.monotonic()
                        self.receive_wall = self.board_now() if self.board_now else None
                        m = json.loads(raw)
                    except websocket.WebSocketTimeoutException:continue
                    if m.get('op')=='publish':
                        last=received
                        with self.lock:self.latest[m['topic']]=(last,m['msg'])
                        if self.on_message:self.on_message(m['topic'],m['msg'],last)
            except Exception as exc:  # rosbridge offline, restarting, or malformed frame
                self.last_error=str(exc)
            finally:
                if self.clock:
                    self.clock.stopped.set()
                    self.clock = None
                with self.lock:self.latest.clear()
                if self.on_message:self.on_message('disconnect',{},time.monotonic())
                try:self.ws.close()
                except Exception:pass  # noqa: BLE001
            self.stop.wait(2.)


def car_state(bridge,F):
    """(tracked pose dict or None, reason); a pose only when the car is fresh and on the calibrated map."""
    floor=bridge.get('/current_floormap');pose=bridge.get('/tracked_pose',CAR_STALE_S)
    if pose is None:return None,'car offline'
    if F['car_map_id'] is None:return None,'no car map registered for this site'
    if floor is None:return None,'car map id unknown'
    if str(floor.get('mapId'))!=str(F['car_map_id']):
        return None,'car map %s (id %s) is not the calibrated %d'%(floor.get('mapName'),floor.get('mapId'),F['car_map_id'])
    if not location_ok(bridge.get('/location_status'),bridge.get('/androidmsg_locationstatus')):return None,'car localization unavailable'
    try:calib.pose_xyyaw(pose)
    except (TypeError, ValueError, KeyError):return None,'invalid raw car pose'
    return pose,''


def status(bridge,F,now):
    pose,why=car_state(bridge,F);floor=bridge.get('/current_floormap') or {};score=bridge.get('/local_global_score',5.)
    t=bridge.stamp('/tracked_pose')
    return dict(schema_version=1,online=bridge.get('/tracked_pose',CAR_STALE_S) is not None,age_s=round(now-t,3) if t else None,
                map_id=floor.get('mapId'),map_name=floor.get('mapName'),map_ok=F['car_map_id'] is not None and str(floor.get('mapId'))==str(F['car_map_id']),
                score=score['data'][-1] if score and score.get('data') else None,valid=pose is not None,why=why)


class CarBridgeNode:
    def __init__(self,F,drone_map,url):
        import rospy,tf2_ros
        from std_msgs.msg import String
        from geometry_msgs.msg import PoseStamped,TransformStamped,TwistStamped
        self.rospy=rospy;self.String=String;self.Pose=PoseStamped;self.Transform=TransformStamped;self.F=F
        self.signature=calib.signature(F)
        self.static=tf2_ros.StaticTransformBroadcaster();self.dynamic=tf2_ros.TransformBroadcaster()
        self.pub_pose=rospy.Publisher('/car/pose',PoseStamped,queue_size=5)
        self.pub_twist=rospy.Publisher('/car/twist',TwistStamped,queue_size=10)
        self.Twist = TwistStamped
        self.twist_source = self.twist_stamp = None
        self.pub_status=rospy.Publisher('/car/status',String,queue_size=1,latch=True)
        static=[] if F['map_car'] is None else [self.tf('map','car_map',F['map_car'],rospy.Time.now())]
        if F['map_car'] is None:rospy.logwarn('car_bridge: 本场地还没有配准车图，不发 map->car_map 和车位姿')
        name=os.path.basename(os.path.normpath(os.path.expanduser(drone_map)))
        self.drone_map_ok = name == F['drone_map']
        if self.drone_map_ok:static.append(self.tf('map','drone_map',F['map_drone'],rospy.Time.now()))
        else:rospy.logerr('car_bridge: 无人机图 %s 不是标定用的 %s，不发 map->drone_map'%(name,F['drone_map']))
        self.static.sendTransform(static)
        self.last_why=None
        self.timing_lock = threading.RLock()
        self.source_stamp = None
        self.published_stamp = None
        self.received_age = None
        self.accepted_generation = None
        self.timing_reason = 'clock acquiring'
        self.bridge=Bridge(url,self.on_message,rospy.get_time,TOPICS + ((RAW_ODOM, 0),))
        if importlib.util.find_spec('websocket') is None:rospy.logerr('car_bridge: 缺 websocket-client（pip3 install --user websocket-client），连不了车')
        else:self.bridge.start()
        rospy.on_shutdown(self.bridge.stop.set)
        self.timer=rospy.Timer(rospy.Duration(1.),self.publish_status)
        self.publish_status()

    def tf(self,parent,child,T,stamp):
        m=self.Transform();m.header.stamp=stamp;m.header.frame_id=parent;m.child_frame_id=child
        m.transform.translation.x,m.transform.translation.y,m.transform.translation.z=T[:3,3]
        m.transform.rotation.x,m.transform.rotation.y,m.transform.rotation.z,m.transform.rotation.w=calib.quat_yaw(calib.yaw(T))
        return m

    def on_message(self,topic,msg,_received):
        if self.rospy.is_shutdown():return
        with self.timing_lock:
            if topic == 'disconnect':
                self.source_stamp = self.accepted_generation = self.received_age = None
                self.twist_source = None
                self.timing_reason = 'car offline'
            pose, why = car_state(self.bridge, self.F)
            if topic == RAW_ODOM:
                if pose is not None:
                    try:
                        self.publish_twist(msg)
                    except (KeyError, TypeError, ValueError) as exc:
                        self.rospy.logwarn_throttle(5., 'car_bridge /raw_odom: %s', exc)
                return
            if topic == '/tracked_pose':
                self.accepted_generation = None
                self.received_age = None
                if pose is not None:
                    try:
                        self.publish_pose(pose)
                        self.timing_reason = ''
                    except (KeyError, TypeError, ValueError) as exc:
                        self.timing_reason = str(exc)
                else:
                    self.timing_reason = why
            why = why or self.timing_reason
            if why != self.last_why:
                self.last_why = why
                self.publish_status()

    def publish_pose(self, pose):
        source = ros_seconds(pose['header']['stamp'])
        clock = self.bridge.clock
        if self.source_stamp is not None and source < self.source_stamp:
            self.source_stamp = source
            if clock:
                clock.invalidate('car source time went backwards')
            raise ValueError('car source time went backwards')
        if source == self.source_stamp:
            raise ValueError('duplicate car source time')
        self.source_stamp = source
        sample, generation, reason = clock.snapshot() if clock else (None, None, 'clock acquiring')
        if sample is None:
            raise ValueError(reason)
        corrected = source + sample['offset_s']
        self.received_age = self.bridge.receive_wall - corrected
        if self.received_age < 0 or self.received_age > MAX_POSE_AGE_S:
            raise ValueError('car source time is future or stale')
        if self.published_stamp is not None and corrected <= self.published_stamp:
            raise ValueError('corrected car time did not advance')
        stamp = self.rospy.Time.from_sec(corrected)
        T = calib.car_base(self.F, pose)
        self.dynamic.sendTransform(self.tf('car_map','car_base',T,stamp))
        M=self.F['map_car']@T;ps=self.Pose();ps.header.stamp=stamp;ps.header.frame_id='map'
        ps.pose.position.x,ps.pose.position.y,ps.pose.position.z=M[:3,3]
        ps.pose.orientation.x,ps.pose.orientation.y,ps.pose.orientation.z,ps.pose.orientation.w=calib.quat_yaw(calib.yaw(M))
        self.pub_pose.publish(ps)
        self.published_stamp = corrected
        self.accepted_generation = generation

    def publish_twist(self, msg):
        if msg['child_frame_id'].strip('/') != 'base_footprint':
            raise ValueError('unexpected odometry twist frame')
        source = ros_seconds(msg['header']['stamp'])
        clock = self.bridge.clock
        previous, self.twist_source = self.twist_source, source
        if previous is not None and source < previous:
            if clock:
                clock.invalidate('raw odometry time went backwards')
            self.publish_status()
            return
        sample, generation, _ = clock.snapshot() if clock else (None, None, '')
        if source == previous or sample is None or generation != self.accepted_generation:
            return
        corrected = source + sample['offset_s']
        if not 0. <= self.bridge.receive_wall - corrected <= MAX_POSE_AGE_S:
            return
        if self.twist_stamp is not None and corrected <= self.twist_stamp:
            return
        twist = msg['twist']['twist']
        values = [float(twist[group][axis]) for group in ('linear', 'angular') for axis in 'xyz']
        if not all(math.isfinite(value) for value in values):
            raise ValueError('nonfinite odometry twist')
        m = self.Twist()
        m.header.frame_id, m.header.stamp = 'car_base', self.rospy.Time.from_sec(corrected)
        m.twist.linear.x, m.twist.linear.y, m.twist.linear.z = values[:3]
        m.twist.angular.x, m.twist.angular.y, m.twist.angular.z = values[3:]
        self.pub_twist.publish(m)
        self.twist_stamp = corrected

    def publish_status(self,_event=None):
        with self.timing_lock:
            s = status(self.bridge, self.F, time.monotonic())
            s['stamp'] = self.rospy.get_time()
            clock = self.bridge.clock
            sample, generation, reason = clock.snapshot() if clock else (None, None, 'clock offline')
            age = None if self.published_stamp is None else s['stamp'] - self.published_stamp
            s.update(clock=sample, clock_status=reason or 'ok', receive_age_s=s['age_s'],
                     pose_age_s=age, pose_age_at_receive_s=self.received_age)
            if s['valid']:
                why = self.timing_reason
                if sample is None or self.accepted_generation != generation:
                    why = why or reason or 'waiting for a synchronized pose'
                if age is None or not 0 <= age <= MAX_POSE_AGE_S:
                    why = why or 'car source time is future or stale'
                s.update(valid=not why, why=why)
        s.update(calibration=self.signature, drone_map=self.F['drone_map'], drone_map_ok=self.drone_map_ok, car_base_height=self.F['height'])
        self.pub_status.publish(self.String(data=json.dumps(s,ensure_ascii=False)))


def main():
    import rospy
    p=argparse.ArgumentParser(description='车位姿进板端 TF：只读车端 rosbridge')
    p.add_argument('--drone-map',required=True,help='无人机先验地图目录或名字，用来核对 map->drone_map 标定')
    p.add_argument('--frames',required=True,help='config/map_frame.yaml')
    p.add_argument('--car',default=os.environ.get('CAR_HOST', 'spirit.local') + ':9090',help='车端 rosbridge host:port')
    args=p.parse_args(rospy.myargv()[1:])
    rospy.init_node('car_bridge',anonymous=False)
    CarBridgeNode(calib.load(args.frames),args.drone_map,'ws://'+args.car)
    rospy.spin();return 0
