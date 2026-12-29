"""任务客户端。位姿用 (x, y, z, yaw_deg)，航向单位为度。"""
from math import radians, degrees, cos, sin
from pathlib import Path
import time
import threading
import uuid
import os
import json
from inspection_pace import inspection_actions, verify_profiles
from mn_pace import current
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
from math_util import finite, odom_vertical, rz, xyz, rotation, yaw, wrap, validate
from p2_landing import return_target
from orange_gates import LIMITS

FOLLOW = LIMITS['follow']


def target(x, y, z, yaw_deg, frame):
    a = radians(yaw_deg)/2
    return PoseStamped(Header(stamp=rospy.Time.now(), frame_id=frame),
                       Pose(Point(x, y, z), Quaternion(0, 0, sin(a), cos(a))))


class FollowSession:
    """一次随动一把租约。只有前台检查产生的新时间戳可以发出一次保活。"""

    def __init__(self, uav, msg):
        self.uav, self.msg = uav, msg
        self.done = threading.Event()
        self.authorized = self.error = self.pending_entry = None

    def prepare_entry(self, token, goal):
        if ('entry' not in inspection_actions(self.uav.pace) or self.uav.session is not self or self.done.is_set()
                or self.pending_entry is not None or self.msg.yaw_mode != self.msg.YAW_MAP_FIXED
                or type(token) is not int or token <= 0 or finite(goal).shape != (4,)):
            raise RuntimeError('换列交接会话、车段或目标无效')
        self.pending_entry = (self.lease_id, token, tuple(map(float, goal)))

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
            uav.entry = None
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
            if self.pending_entry is not None and not suppress_errors:
                if status and status.active and status.lease_id != self.lease_id:
                    raise RuntimeError('随动租约已更换，拒绝退出其他会话')
                try:
                    if not status or not status.active:
                        raise RuntimeError('换列交接的随动回执失效')
                    uav.release_entry(self.pending_entry)
                except BaseException:
                    uav.stop()
                    raise
            elif not status or not status.active or status.lease_id == self.lease_id:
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
    def __init__(self, *, relative_follow=False,
                 feedback=report, check_cancel=lambda: None):
        self.feedback, self.check_cancel = feedback, check_cancel
        self.relative = relative_follow
        self.session = self.receipt = self.entry = self.released = self.arrival_receipt = None
        self.rejected_goal = self.active_goal = None
        self.reject_sub = rospy.Subscriber('/uav/_ego/rejected', String, self.rejected, queue_size=8)
        self.pace = current()
        cfg = rospy.get_param('/uav/_ego/config', yaml.safe_load(Path(__file__).with_name('uav.yaml').read_text()))
        cfg.pop('map_id', None)  # 仅规划器使用的地图路径，不参与数值配置校验。
        self.c = validate(SimpleNamespace(**cfg))
        verify_profiles(self.c, self.pace, rospy.get_param)
        self.buf = tf2_ros.Buffer(debug=False)
        self.listener = tf2_ros.TransformListener(self.buf)
        self.state, self.last, self.ready = None, 0., False
        self.fcu, self.ext, self.current, self.ugv = State(), ExtendedState(), None, None
        commands = dict(takeoff=Float32, goal=PoseStamped, land=Float32, stop=Empty,
                        align_goal=PoseStamped, align_land=Float32)
        actions = inspection_actions(self.pace)
        commands.update({action+'_goal': PoseStamped for action in actions})
        if relative_follow and 'entry' in actions:
            commands['entry_release'] = String
            self.pace_sub = rospy.Subscriber('/uav/pace_status', String, self.pace_feedback, queue_size=10)
        if relative_follow:
            from uav_msgs.msg import FollowCommand, FollowStatus
            if not hasattr(FollowCommand, 'roof_z_m'):
                raise RuntimeError('随动消息缺少车顶高度，请重新编译 uav_msgs 并加载工作区环境')
            commands['follow'] = FollowCommand
            self.follow_sub = rospy.Subscriber('/uav/follow_status', FollowStatus,
                lambda m: setattr(self, 'receipt', m), queue_size=1, tcp_nodelay=True)
        self.pub = {k: rospy.Publisher('/uav/'+k, typ, queue_size=1) for k, typ in commands.items()}
        for topic, typ, attr in [('/uav/pose', PoseStamped, 'current'), ('/ugv/pose_map', PoseStamped, 'ugv'),
                                 ('/mavros/state', State, 'fcu'), ('/mavros/extended_state', ExtendedState, 'ext')]:
            rospy.Subscriber(topic, typ, lambda m, k=attr: setattr(self, k, m), queue_size=1)
        rospy.Subscriber('/uav/ready', Bool, lambda m: setattr(self, 'ready', m.data), queue_size=1)
        rospy.Subscriber('/uav/state', String, self.status, queue_size=1)

    def pace_feedback(self, msg):
        try:
            event = json.loads(msg.data)
        except ValueError:
            return
        if not isinstance(event, dict):
            return
        if event.get('event') == 'released':
            self.released = (event.get('lease_id'), event.get('roof_token'))
        elif (event.get('event') in ('entry_arrived', 'row_arrived') and self.active_goal
              and event.get('goal_stamp') == self.active_goal):
            self.arrival_receipt = (event['event'], event['goal_stamp'])

    def release_entry(self, entry):
        lease, token, goal = entry
        self.released = None
        self.pub['entry_release'].publish(json.dumps(dict(
            stamp=rospy.get_time(), lease_id=lease, roof_token=token, goal=goal), allow_nan=False))
        self.wait(lambda: self.released == (lease, token), FOLLOW['handoff_timeout_s'])
        self.entry = entry

    def bind_site(self, site):
        from map_manager.msg import MapStatus
        from orange_gates import DIGEST
        self.site = site
        self.site_session = os.environ.get('ORANGE_BASE_SESSION')
        self.site_hash = DIGEST
        self.site_status = None
        self.site_sub = rospy.Subscriber('/map/status', MapStatus, self._map_feedback, queue_size=1)
        self.wait(lambda: self.site_status is not None, LIMITS['readiness']['connect_s'])
        self.require_site()
        self.site_session = self.site_status.session_id

    def _map_feedback(self, msg):
        self.site_status = msg

    def require_site(self):
        msg = self.site_status
        if (not msg or not msg.ready or msg.site_signature != self.site.signature
                or msg.thresholds_sha256 != self.site_hash or msg.site_id != self.site.site_id
                or (self.site_session and msg.session_id != self.site_session)
                or not -LIMITS['localization']['future_s'] <= rospy.get_time()-msg.header.stamp.to_sec()
                   <= LIMITS['bridge']['stale_s']):
            raise RuntimeError('本趟场地身份或就绪证据失效')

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
        if state == 'IDLE' and hasattr(self, 'site'):
            self.require_site()
        if (not self.ready or self.state != state or time.monotonic()-self.last > self.c.odom_timeout_s
                or (state in ('HOVER', 'FOLLOWING') and self.fcu.mode != 'OFFBOARD')):
            raise RuntimeError('控制未就绪或任务已中止，当前状态 '+str(self.state))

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
        if hasattr(self, 'site'):
            self.require_site()
        self.wait(self.follow_idle, timeout or FOLLOW['handoff_timeout_s'])

    def measure_roof_offset(self):
        *p, a = self.pose('map')
        *ugv, heading = self.pose('map', ugv=True)
        return rz(-radians(heading)) @ np.subtract(p, ugv), a-heading

    def transform(self, parent, child):
        tf = self.buf.lookup_transform(parent, child, rospy.Time()).transform
        return rotation(tf.rotation), xyz(tf.translation)

    def roof_goal(self, offset, height, *, height_frame, yaw_mode, yaw_deg, yaw_frame):
        """同一套转换用于扫码排序终点、转场前回顶和随动首帧。"""
        *ugv, angle = self.pose('map', ugv=True)
        point = np.array(ugv) + rz(radians(angle)) @ finite(offset)
        up = odom_vertical(self.transform('uav_odom', 'map')[0])
        if height_frame == 'ugv_base':
            rise = height-offset[2]
        elif height_frame == 'uav_map':
            r, t = self.transform('uav_map', 'map')
            scale = r[2] @ up
            if not (r[2, 2] > 0 and scale > 0):
                raise ValueError('地图竖直方向不一致')
            rise = (height - (r @ point + t)[2]) / scale
        else:
            raise ValueError('未知随动高度坐标系')
        point += rise * up
        if yaw_mode == 'ugv_relative':
            heading = angle+yaw_deg
        elif yaw_mode == 'map_fixed' and yaw_frame in ('map', 'uav_map'):
            heading = yaw_deg
            if yaw_frame != 'map':
                heading = degrees(yaw(self.transform('map', yaw_frame)[0] @ rz(radians(yaw_deg))))
        else:
            raise ValueError('未知随动航向策略或坐标系')
        return (*finite(point), degrees(wrap(radians(heading)))), point[2]-ugv[2]

    def follow_ugv(self, offset, height, *, height_frame='ugv_base',
                   yaw_mode='ugv_relative', yaw_deg=0., yaw_frame='map'):
        from uav_msgs.msg import FollowCommand
        if not self.relative:
            raise RuntimeError('客户端未开启相对随动')
        self.wait_follow_ready()
        point, dz = self.roof_goal(offset, height, height_frame=height_frame,
                                   yaw_mode=yaw_mode, yaw_deg=yaw_deg, yaw_frame=yaw_frame)
        msg = FollowCommand()
        msg.header.frame_id = 'ugv_base'
        msg.offset.x, msg.offset.y, msg.roof_z_m = finite(offset)
        msg.offset.z = dz
        fixed = yaw_mode == 'map_fixed'
        msg.yaw_mode = msg.YAW_MAP_FIXED if fixed else msg.YAW_UGV_RELATIVE
        msg.yaw_rad = radians(point[3] if fixed else yaw_deg)
        if not np.isfinite(msg.yaw_rad):
            raise ValueError('随动航向非有限')
        return FollowSession(self, msg)

    def return_to_roof(self, offset, yaw_offset_deg, height, *, height_frame='uav_map', precision=True):
        ugv = self.pose('map', ugv=True)
        if height_frame == 'ugv_base':
            height += ugv[2]
            height_frame = 'map'
        if height_frame not in ('map', 'uav_map'):
            raise ValueError('未知返顶高度坐标系')
        goal = return_target(ugv, offset, yaw_offset_deg, self.transform('uav_odom', 'map'),
                             self.transform(height_frame, 'uav_odom'), height)
        self.goto(*goal, frame='uav_odom', precision=precision)
        return goal

    def wait_ready(self):
        self.wait(lambda: self.ready and self.state == 'IDLE' and self.current is not None
                  and all(p.get_num_connections() for p in self.pub.values())
                  and (not hasattr(self, 'pace_sub') or self.pace_sub.get_num_connections()))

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

    def pose(self, frame='uav_map', ugv=False):
        m = self.ugv if ugv else self.current
        if m is None or not -self.c.future_tolerance_s <= rospy.get_time()-m.header.stamp.to_sec() <= self.c.odom_timeout_s:
            raise RuntimeError('车机位姿缺失或过期')
        if m.header.frame_id != frame:
            m = do_transform_pose(m, self.buf.lookup_transform(frame, m.header.frame_id, rospy.Time()))
        return (*xyz(m.pose.position), degrees(yaw(rotation(m.pose.orientation))))

    def takeoff(self, h):
        self.guard('IDLE')
        z = self.pose('uav_odom')[2]
        self.feedback('TAKEOFF', '起飞')
        self.pub['takeoff'].publish(h)
        self.wait(lambda: self.state == 'MOVING', 2)
        self.wait(lambda: self.state == 'HOVER', 20, 'MOVING')
        if abs(self.pose('uav_odom')[2]-z-h) > self.c.arrival_m:
            raise RuntimeError('起飞未到目标高度')

    def rejected(self, msg):
        try:
            data = json.loads(msg.data)
            if self.active_goal and data['goal_stamp'] == self.active_goal:
                self.rejected_goal = (data['goal_stamp'], str(data['detail']))
        except (ValueError, TypeError, KeyError):
            return

    def goto(self, x, y, z, yaw_deg, frame='uav_map', *, precision=False, inspection=None, handoff=None, waypoint=None):
        self.guard('HOVER')
        key = 'align_goal' if precision else 'goal'
        entry = getattr(self, 'entry', None)
        self.entry = None
        if inspection is not None:
            if precision or frame != 'map' or inspection not in ('first', 'entry', 'row', 'row_timed'):
                raise ValueError('普通巡检点动作或坐标系无效')
            if inspection == 'entry' and entry is None and (handoff is not None or self.pace.d05s2c3t):
                raise RuntimeError('缺少本车段随动交接回执')
            # 未预备交接时使用原有微调，不把识别出的失配当作普通动作。
            if inspection != 'entry' or entry is not None:
                if inspection == 'entry' and (handoff != entry[:2] or (x, y, z, yaw_deg) != entry[2]):
                    raise RuntimeError('换列交接租约、车段或首点不符')
                key = inspection + '_goal'
                if key not in self.pub:
                    raise RuntimeError('本趟未启用该巡检动作')
        goal = target(x, y, z, yaw_deg, frame)
        self.rejected_goal = self.arrival_receipt = None
        self.active_goal = [goal.header.stamp.secs, goal.header.stamp.nsecs]
        if waypoint:
            self.feedback('ROUTE', '飞往 '+waypoint, point=waypoint, goal_stamp=self.active_goal)
        else:
            self.feedback('ROUTE', '飞往目标点')
        self.pub[key].publish(goal)
        def arrived():
            *p, a = self.pose(frame)
            return (np.linalg.norm(np.array(p)-[x,y,z]) <= self.c.arrival_m
                    and abs(degrees(wrap(radians(a-yaw_deg)))) <= self.c.arrival_deg)
        def reached(state):
            event = self.rejected_goal
            if event and event[0] == self.active_goal:
                raise RuntimeError((waypoint+' ' if waypoint else '') + event[1])
            return self.state == state
        try:
            self.wait(lambda: reached('MOVING'), 2, 'HOVER')
            self.wait(lambda: reached('HOVER'), 125, 'MOVING')
            if inspection in ('row_timed', 'entry') and self.pace.d05s2c3t:
                # 停止或接管也可能进入 HOVER，需本目标的成功回执才能作业。
                event = 'entry_arrived' if inspection == 'entry' else 'row_arrived'
                self.wait(lambda: self.arrival_receipt == (event, self.active_goal),
                          FOLLOW['handoff_timeout_s'], 'HOVER')
        finally:
            self.active_goal = None
        if not arrived():
            raise RuntimeError('已悬停，未到目标点')

    def hover(self, seconds, *, observe=None):
        end = time.monotonic()+seconds

        def complete():
            if observe is not None:
                observe()
            return time.monotonic() >= end

        self.guard('HOVER')
        self.wait(complete, during='HOVER')
        self.guard('HOVER')

    def land(self, vel=.10, *, precision=False):
        self.guard('HOVER')
        self.feedback('LANDING', '返顶慢降')
        self.pub['align_land' if precision else 'land'].publish(vel)
        self.wait(lambda: self.state == 'LANDING', 2)
        self.wait(lambda: self.state == 'IDLE', 60, 'LANDING')
        self.wait(lambda: not self.fcu.armed and self.ext.landed_state == 1 and self.fcu.mode == 'POSCTL', 5)

    def stop(self):
        self.entry = None
        self.pub['stop'].publish(Empty())
        # 任务异常退出前留出一次状态回报的时间。
        end = time.monotonic()+self.c.odom_timeout_s
        sent = time.monotonic()
        while not rospy.is_shutdown() and time.monotonic() < end:
            if self.last > sent and self.state in ('HOVER', 'IDLE'):
                break
            time.sleep(.02)
