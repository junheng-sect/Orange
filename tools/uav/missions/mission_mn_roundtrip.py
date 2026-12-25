"""车载地面往返。只通过受管底座派发，不创建飞控输出、绞盘控制或规划节点。"""
import json
import math
import os
import signal
import time
from threading import Event

from base_inputs import Inputs, require
from map_manager.roof import check_pose, check_start_heading, require_clear
from map_manager.roundtrip import ROUNDTRIP, check_route, load_roundtrip
from orange_gates import LIMITS
from roof_route import config
from test7_recording import recording_open
from tools.warehouse_monitor.recording_status import FRESH_S
from trip_progress import report
from ugv_bridge.ros_client import UGVRosClient, xyyaw


ACTIONS = (('OUTBOUND', '从点 1 驶向折返点'), ('TURN', '折返点原地掉头'),
           ('INBOUND', '原路返回点 1'), ('RESTORE', '原地恢复出发朝向'))
ODOM = ('/fastlio/odom_world', '/mavros/local_position/odom')
STREAMS = (*ODOM, '/ugv/pose', '/ugv/odom')
UGV = LIMITS['ugv']


class Recording:
    """先看到本趟 IDLE，再锁定新包。只有健康报告中真实写入的计数能放行。"""
    def __init__(self, folder):
        self.expected = (folder, ROUNDTRIP)
        self.idle = False
        self.path = self.last_at = self.counts = None
        self.started = None
        self.ready = False

    def observe(self, session, status, high, health_at, health):
        opened = recording_open(session, status, self.expected)
        if not self.idle:
            require(not high and status.startswith('state=IDLE ') and not session.get('recording'),
                    'CH6 须先在低位，等待本趟开包提示')
            self.idle = True
            report('WAIT_RECORD', '保持着地上锁，确认净空和急停监护后拨高 CH6，录包并静止采样后自动出发')
            return False
        if self.path is None:
            if not opened:
                return False  # 会话和状态分别发布，可能先到任意一个
            self.path = session['active_bag_path']
            self.started = time.monotonic()
            report('CHECK_RECORD', '已开包，核对 FAST-LIO、PX4 和小车数据写入', bag=self.path)
        require(high, 'CH6 已提前拨低')
        require(opened and session['active_bag_path'] == self.path, '本趟录包中断或文件改变')
        if not self.ready:
            require(time.monotonic()-self.started <= LIMITS['readiness']['connect_s'], '等待关键话题写入超时')
        if health_at == self.last_at:
            return self.ready
        self.last_at = health_at
        if not health.get('recording') or health.get('bag_path') != self.path:
            require(not self.ready, '录包健康回执与当前文件不符')
            return False
        require(health.get('state') != 'bad', '录包异常：'+str(health.get('detail', '缺少反馈')))
        rows = {r['topic']: r for r in health['topics']}
        counts = {}
        for topic in STREAMS:
            row = rows.get(topic)
            if not row or not row.get('connected') or not row.get('written'):
                require(not self.ready, topic+' 未持续写入')
                return False
            counts[topic] = row['written']
            if self.counts is not None:
                require(counts[topic] > self.counts[topic], topic+' 录包写入计数未增长')
        self.ready = self.counts is not None
        self.counts = counts
        return self.ready


class GroundMonitor(Inputs):
    def __init__(self, base, cancelled):
        import rospy
        from map_manager.msg import MapStatus
        from mavros_msgs.msg import RCIn
        from nav_msgs.msg import Odometry
        from std_msgs.msg import String

        self.base, self.cancelled = base, cancelled
        self.record = Recording(os.environ['ORANGE_TRIP_FOLDER'])
        self.release = Event()
        # 与 bag_recorder_node 的默认值一致，车载简版 YAML 未显式设置 active_high。
        cfg = rospy.get_param('/rc_bag_recorder', {})
        require(cfg.get('rc_channel') == 6 and cfg.get('active_high', True) is True
                and cfg.get('rc_topic', '/mavros/rc/in') == '/mavros/rc/in',
                '本趟需要 /mavros/rc/in 的 CH6 高位开包')
        self.threshold = cfg.get('rc_threshold')
        require(type(self.threshold) is int and self.threshold > 0, '未收到有效的 CH6 录包触发值')
        super().__init__(base.mapping)
        self.ttl['/rc_record/status'] = FRESH_S
        for name, kind, ttl in (
                ('/map/status', MapStatus, LIMITS['bridge']['stale_s']),
                ('/mavros/rc/in', RCIn, LIMITS['navigation']['fcu_timeout_s']),
                ('/rc_record/session', String, None),  # 只在会话变化时发布的 latched 消息
                ('/rc_record/health', String, FRESH_S),
                *((topic, Odometry, LIMITS['localization']['odom_timeout_s']) for topic in ODOM)):
            self.ttl[name] = ttl
            self.subs.append(rospy.Subscriber(name, kind, self.save, callback_args=name, queue_size=1))

    def high(self, msg):
        return len(msg.channels) >= 6 and msg.channels[5] >= self.threshold

    def save(self, msg, key):
        if key == '/mavros/rc/in' and self.record.path and not self.high(msg):
            self.release.set()  # 松开后录包器还有尾段，不能等它发布 IDLE
        super().save(msg, key)

    def check(self):
        require(not self.cancelled(), '已取消地面往返')
        require(self.grounded(0.), '地面测试要求飞控连接、着地、上锁')
        require(self.get('/winch/state').data == 'OFF' and self.get('/winch/duty').data == 0,
                '绞盘未保持 OFF 和零输出')
        require(self.base.map_valid(self.get('/map/status')) and self.localized(), '地图会话或定位失效')
        for topic, frame in zip(ODOM, ('uav_odom', 'px4_map')):
            msg = self.get(topic)
            p, q = msg.pose.pose.position, msg.pose.pose.orientation
            require(msg.header.frame_id == frame and msg.header.stamp.to_sec() > 0
                    and all(math.isfinite(v) for v in (p.x,p.y,p.z,q.x,q.y,q.z,q.w))
                    and q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w > 0, topic+' 位姿无效')
        high = self.high(self.get('/mavros/rc/in'))
        require(not self.release.is_set(), 'CH6 已提前拨低')
        session = json.loads(self.latest['/rc_record/session'][1].data)
        status = self.get('/rc_record/status').data
        health_at, health = self.latest['/rc_record/health']
        require(time.monotonic()-health_at < FRESH_S, '未收到最新录包写入回执')
        return self.record.observe(session, status, high, health_at, json.loads(health.data))

    def wait(self, car):
        end = time.monotonic()+LIMITS['readiness']['connect_s']
        required = self.ttl.keys() - {'/uav/odom'}
        while not required <= self.latest.keys():
            require(not self.cancelled() and time.monotonic() < end,
                    '取消或缺少地面反馈 '+str(sorted(required-self.latest.keys())))
            time.sleep(.05)
        check_route(car.route, car.stationary(), car.pnc)
        while True:
            car.stationary()
            if self.check():
                return
            time.sleep(.05)


class RoundtripCar(UGVRosClient):
    """只允许去程、原地掉头、回程、恢复朝向，逐段用实测车姿复核。"""
    def __init__(self, route, pnc, guard):
        super().__init__(route, pnc)
        self.guard = guard
        self.leg = 0
        self.points = None
        self.goal = None

    def stationary(self):
        self.check_ready()
        if self.leg:
            require(self.check_ride() == 'ARRIVED' and self.wait_arrived(0), '本段到站或停稳证据失效')
        twist = self.odom.twist.twist
        require(math.hypot(twist.linear.x, twist.linear.y) <= UGV['rest_speed_mps']
                and abs(twist.angular.z) <= UGV['rest_yaw_rate_radps'], '未连续停稳')
        pose = xyyaw(self.pose)
        if self.leg:
            check_pose(pose, self.goal, self.pnc, '到站车位')
        else:
            check_start_heading(pose, self.route['points'][0][2], self.pnc)
        return pose

    def target(self, start):
        require(self.leg < len(ACTIONS), '往返已完成')
        require(self.points is not None, '尚未绑定本趟实测起点')
        goal = self.points[self.leg+1]
        if self.leg in (1, 3):
            return [*start[:2], goal[2]]
        return goal

    def _check_roof_leg(self, points, stamp):
        start, goal = points
        require(self.roof and stamp > (self.roof_token or 0) and goal == self.target(start),
                '往返动作顺序或回执编号无效')
        actual = self.stationary()
        check_pose(actual, start, self.pnc, '发车位')
        require_clear(self.route, (actual, goal), self.pnc)
        require(self.guard(), '本趟录包未就绪')
        self.goal = goal
        self.leg += 1


def run(car, guard, feedback=report):
    """长直行不按总时长结束。每轮核验取消、关键反馈、本段回执和到站条件。"""
    track = car.route
    hold = track['sample_s']
    for i, label in enumerate(track['labels']):
        start = car.stationary()
        require(guard(), '本趟录包未就绪')
        begin = time.monotonic()
        feedback('SAMPLE', f'{i+1}/5 · {label}，静止记录 {hold:g} 秒', index=i+1, actual=start)
        while True:
            require(guard(), '静止采样时录包中断')
            pose = car.stationary()
            elapsed = time.monotonic()-begin
            if elapsed >= hold:
                break
            time.sleep(.05)
        feedback('SAMPLE_DONE', label+'采样完成', index=i+1, actual=pose, hold_s=elapsed)
        if i == len(ACTIONS):
            feedback('PARKED', '已恢复出发朝向并完成静止记录，确认停车后拨低 CH6 关包')
            return
        if i == 0:
            car.points = check_route(track, pose, car.pnc)
            distance = math.dist(pose[:2], car.points[1][:2])
            feedback('ROUTE', f'实测起点已锁定，单程 {distance:.2f} m', points=car.points, length_m=2*distance)
        goal = car.target(pose)
        phase, message = ACTIONS[i]
        feedback(phase, message, start=pose, goal=goal)
        try:
            car.send_path([pose, goal])
            while True:
                require(guard(), '行驶期间录包中断')
                car.check_ride()
                if car.wait_arrived(1/15):
                    break
            actual = car.stationary()
        except BaseException:
            car.stop()
            raise
        feedback('ARRIVED', message+'，已停稳', actual=actual, goal=goal, roof_token=car.roof_token)


def main():
    import rospy
    from tools.uav.missions import base_session as base
    base.owner = os.environ['ORANGE_BASE_SESSION']
    site = base.select_site(os.environ['ORANGE_SITE'])
    track, revision = load_roundtrip(site, level_ev=os.environ.get('ORANGE_LEVEL_EV') == '1')
    require(base.owner and os.environ.get('ORANGE_TRIP_FOLDER')
            and os.environ.get('ORANGE_ROUTE_REVISION') == revision, '须由受管底座确认当前地面路线')
    cancelled = Event()
    for sig in (signal.SIGTERM, signal.SIGINT):
        signal.signal(sig, lambda *_: cancelled.set())
    rospy.init_node('mission_mn_roundtrip', disable_signals=True)
    monitor = GroundMonitor(base, lambda: cancelled.is_set() or rospy.is_shutdown())
    with RoundtripCar(track, config('tools/ugv/pnc.yaml'), monitor.check) as car:
        try:
            monitor.wait(car)
            run(car, monitor.check)
        except (Exception, KeyboardInterrupt) as exc:
            report('ABORTED', f'地面往返中止，{exc}，请核实停车')
            raise
