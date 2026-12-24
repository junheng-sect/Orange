"""Docker-only integration: private ROS master, simulated M65, real recorder and client."""
import asyncio
from copy import deepcopy
import hashlib
import socketserver
from map_manager.msg import MapStatus, SiteConfig, FrameStatus
from tf_bridge.srv import ToUAV, ToUGV
import json
import os
from pathlib import Path
import signal
import socket
import subprocess
import sys
import tempfile
import threading
import time

import yaml
from autobahn.asyncio.websocket import WebSocketServerFactory, WebSocketServerProtocol

if __name__ != '__main__' or not Path('/.dockerenv').exists() or set(os.listdir('/sys/class/net')) != {'lo'}:
    raise SystemExit('仅在断网 Noetic 容器中运行')
with socket.socket() as s:
    s.bind(('127.0.0.1', 0))
    port = s.getsockname()[1]
os.environ.update(ROS_MASTER_URI='http://127.0.0.1:%s' % port, ROS_IP='127.0.0.1')
os.environ.pop('ROS_HOSTNAME', None)
sys.path[:0] = ['tools/uav', 'tools/uav/missions']
import rospy
import rosbag
import rosgraph
from geometry_msgs.msg import PoseStamped, TwistStamped, Vector3Stamped
from fast_lio.msg import DegeneracyStatus
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from mavros_msgs.msg import TimesyncStatus
from mavros_msgs.msg import State, ExtendedState, RCIn
from std_msgs.msg import String, UInt8
from ugv_bridge.msg import UGVStatus
from ugv_bridge.srv import SetMap, ManageNode
from ugv_bridge.ros_client import UGVRosClient
from test7_recording import wait_recording
from uav_follow_fixture import Preview

track = json.loads(Path('config/routes/indoor_fly/test7.json').read_text())
pnc = yaml.safe_load(Path('tools/ugv/pnc.yaml').read_text())
zero = dict(x=0., y=0., z=0.)
position = dict(position=zero, orientation=dict(zero, w=1.))
odom = dict(header=dict(frame_id='odom'), child_frame_id='base_footprint',
            pose=dict(pose=position, covariance=[0.]*36),
            twist=dict(twist=dict(linear=zero, angular=zero), covariance=[0.]*36))
commands, calls, links = [], [], []
floor = 'wrong'
ugv_running = False
loop = asyncio.get_event_loop()


class M65(WebSocketServerProtocol):
    def onOpen(self):
        links.append(self)
        self.topics = set()
        self.until = None
        self.stream()

    def stream(self):
        if self.state != self.STATE_OPEN:
            return
        state = 'IDLE' if self.until is None else ('MOVING' if time.monotonic() < self.until else 'ARRIVED')
        for name, msg in [('/current_floormap', dict(mapId=track['map_id'], floorId=floor)),
                          ('/location_status', dict(data=3)), ('/ugv/state', dict(data=state)),
                          ('/ugv/pose', dict(pose=position)), ('/ugv/odom', odom),
                          ('/ugv/loc_score', dict(data=.86))]:
            if name in self.topics and (ugv_running or not name.startswith('/ugv/')):
                self.sendMessage(json.dumps(dict(op='publish', topic=name, msg=msg)).encode())
        loop.call_later(.04, self.stream)

    def onMessage(self, payload, binary):
        global floor, ugv_running
        req = json.loads(payload)
        if req['op'] == 'subscribe':
            self.topics.add(req['topic'])
        if req['op'] == 'call_service':
            calls.append(req)
            if req['service'] == '/robot_ssh':
                ugv_running = True
            elif req['service'] == '/publish_map':
                floor = str(req['args']['floor_id'])
            self.sendMessage(json.dumps(dict(op='service_response', id=req['id'], result=True,
                                             values=dict(status=0, data='UGV_OK'))).encode())
        if req['op'] == 'publish':
            commands.append(req)
            self.until = None if req['topic'] == '/ugv/stop' else time.monotonic()+.25


def wait(check, timeout=15):
    deadline = time.monotonic()+timeout
    while time.monotonic() < deadline:
        if check():
            return
        time.sleep(.05)
    raise AssertionError('等待失败：' + str(check))


def cold_switch():
    import base_session as base
    base.select_site('indoor_fly')
    wait(lambda: rospy.wait_for_message('/ugv/status', UGVStatus, timeout=3).floor_id == 'wrong')
    fcu = rospy.Publisher('/mavros/state', State, queue_size=1)
    ext = rospy.Publisher('/mavros/extended_state', ExtendedState, queue_size=1)
    def ground(event):
        fcu.publish(State(connected=True))
        ext.publish(ExtendedState(landed_state=ExtendedState.LANDED_STATE_ON_GROUND))
    timer = rospy.Timer(rospy.Duration(1.), ground)
    try:
        base.set_map_once()
        assert base.own_ugv and base.check_ugv(require_alive=True)
        base.set_map_once()  # 已匹配时不重复切图或再启动
        assert [c['service'] for c in calls] == ['/robot_ssh', '/publish_map'] and not commands
        assert calls[1]['args']['map_id'] == int(track['map_id'])
        calls.clear()
    finally:
        timer.shutdown()
        timer.join(timeout=2)
        fcu.unregister()
        ext.unregister()
    print('错图冷启动、1 Hz 地面反馈、单次切图和同图复用通过')


def reject_bad_config(binding):
    source = rospy.Publisher('/test/bad_site', SiteConfig, queue_size=1, latch=True)
    for reason in ('场地身份', '无效四元数'):
        bad = deepcopy(binding)
        if reason == '场地身份':
            bad.uav_map_id = ''
        else:
            bad.map_from_ugv_map.rotation.z = bad.map_from_ugv_map.rotation.w = 0.
        source.publish(bad)
        proc = start('rosrun', 'tf_bridge', 'tf_bridge_node', '_session:=loop',
                     '/map/site_config:=/test/bad_site', '/map/frame_status:=/test/fault')
        def fault():
            msg = rospy.wait_for_message('/test/fault', FrameStatus, timeout=5)
            assert not msg.configured and msg.session_id == 'loop' and reason in msg.why
            assert not (msg.ugv_pose_valid or msg.ugv_twist_valid or msg.uav_pose_valid)
            return msg.header.stamp
        first = fault()
        source.publish(binding)
        assert fault() > first and proc.poll() is None
        services = dict(rosgraph.Master(rospy.get_name()).getSystemState()[2])
        assert '/map/to_ugv' not in services and '/map/to_uav' not in services
        os.killpg(proc.pid, signal.SIGINT)
        proc.wait(timeout=8)
    source.unregister()
    print('非法场地首帧持续报错，重发正确配置也不会解锁')


def exercise():
    with socket.socket() as s:
        s.bind(('127.0.0.1', 0))
        ws_port = s.getsockname()[1]
    start('roscore', '-p', str(port))
    wait(rosgraph.is_master_online)
    rospy.init_node('test_ugv_bridge')
    start('roslaunch', '--wait', 'ugv_bridge', 'ugv_bridge.launch', 'ugv_host:=127.0.0.1:%s' % ws_port)
    status = rospy.wait_for_message('/ugv/status', UGVStatus, timeout=15)
    assert not status.ws_connected and not status.ugv_alive
    assert rospy.wait_for_message('/ugv/motor_lock', UInt8, timeout=3).data == 0
    offline = rospy.Publisher('/ugv/goal', PoseStamped, queue_size=1)
    wait(offline.get_num_connections)
    goal = PoseStamped()
    goal.header.frame_id, goal.header.stamp, goal.pose.orientation.w = 'ugv_map', rospy.Time.now(), 1.
    offline.publish(goal)
    time.sleep(.15)
    offline.unregister()

    factory = WebSocketServerFactory()
    factory.protocol = M65
    asyncio.set_event_loop(loop)
    loop.run_until_complete(loop.create_server(factory, '127.0.0.1', ws_port))
    def serve():
        asyncio.set_event_loop(loop)
        loop.run_forever()
    threading.Thread(target=serve, daemon=True).start()
    global floor
    cold_switch()
    cfg = yaml.safe_load(Path('config/sites/indoor_fly.yaml').read_text())
    cfg.update(site_id='loopback',routes={})
    cfg['uav']['map_sha256'] = hashlib.sha256(b'fixture').hexdigest()
    folder_map = Path(folder)/cfg['uav']['map_id']
    folder_map.mkdir()
    (folder_map/'map_world.pcd').write_bytes(b'fixture')
    # 地图管理同时核对先验是否存在。只给临时场地提供一个已知为空的体素。
    prior = b'EGO_PRIOR_1 uav_map 0.05 0 0 0 1 1 1\n\x01'
    (folder_map/cfg['uav']['prior_grid']).write_bytes(prior)
    cfg['uav']['prior_sha256'] = hashlib.sha256(prior).hexdigest()
    fixture.write_text(yaml.safe_dump(cfg))
    manager = start('rosrun','map_manager','map_manager_node','--session','loop','--site','loopback',
                    '--mapping',str(folder_map))
    binding = rospy.wait_for_message('/map/site_config', SiteConfig, timeout=10)
    assert binding.session_id == 'loop'
    reject_bad_config(binding)
    bridge = start('rosrun','tf_bridge','tf_bridge_node','_session:=loop')
    class Sink(socketserver.StreamRequestHandler):
        def handle(self):
            self.rfile.read()
    sink = socketserver.ThreadingTCPServer(('127.0.0.1',0),Sink)
    threading.Thread(target=sink.serve_forever,daemon=True).start()
    winch = start('python3','tools/winch/node.py','--host','127.0.0.1','--port',str(sink.server_address[1]),
                  '--mode','ugv','__name:=winch')
    start('bash', 'scripts/rc_record/start_rc_record.sh', '__name:=rc_bag_recorder')
    channels = [1500]*8
    signals = [('/mavros/state', State(connected=True)), ('/mavros/extended_state', ExtendedState(landed_state=1)),
               ('/mavros/rc/in', RCIn(channels=channels))]
    # 满足录包器现有机端诊断要求，所有信号仅在容器环回网络上模拟。
    signals += [('/mavros/timesync_status', TimesyncStatus()), ('/mavros/local_position/pose', PoseStamped()),
                ('/mavros/local_position/velocity_local', TwistStamped()), ('/fastlio/odom_world', Odometry()),
                ('/fastlio/degeneracy', DegeneracyStatus()), ('/Odometry', Odometry()),
                ('/fastlio/velocity', Vector3Stamped())]
    raw_pose, raw_status = PoseStamped(), String()
    raw_pose.header.frame_id, raw_pose.pose.orientation.w = 'uav_map', 1.
    signals.extend([('/uav_reloc/status',raw_status),('/uav_reloc/pose',raw_pose)])
    preview = Preview(signals)
    imu = rospy.Publisher('/livox/imu', Imu, queue_size=10)
    imu_timer = rospy.Timer(rospy.Duration(.005), lambda _: imu.publish(Imu()))
    pubs = [(rospy.Publisher(k, type(m), queue_size=1), m) for k, m in signals]
    def emit(event):
        preview.emit()
        raw_pose.header.stamp = rospy.Time.now()
        raw_status.data = json.dumps(dict(valid=True,state='LOCALIZED',map=folder_map.name,
                                          stamp=raw_pose.header.stamp.to_sec()))
        raw_pose.pose = preview.src['/fastlio/odom_world'].pose.pose
        for pub, msg in pubs:
            pub.publish(msg)
    timer = rospy.Timer(rospy.Duration(.05), emit)
    rospy.wait_for_message('/rc_record/status', String, timeout=15)
    rospy.wait_for_message('/ugv/pose_map', PoseStamped, timeout=15)
    assert not commands and len(links) == 1
    wait(lambda: rospy.wait_for_message('/map/status',MapStatus,timeout=3).ready)
    from geometry_msgs.msg import PoseArray
    assert len(rospy.wait_for_message('/winch/endpoints', PoseArray,timeout=5).poses)==2
    print('车载手飞无 uav 节点时端点配对通过')
    mode = rospy.Publisher('/winch/mode',String,queue_size=1)
    wait(mode.get_num_connections)
    mode.publish('OFF')
    wait(lambda: rospy.wait_for_message('/winch/state',String,timeout=2).data == 'OFF')
    test = PoseStamped()
    test.header.frame_id, test.header.stamp, test.pose.orientation.w = 'map', rospy.Time.now(),1.
    convert = rospy.ServiceProxy('/map/to_uav',ToUAV)
    reply = convert([test])
    assert reply.ok and reply.poses[0].header.frame_id=='uav_map' and reply.poses[0].header.stamp == test.header.stamp
    assert not convert([test,PoseStamped()]).ok
    assert rospy.ServiceProxy('/map/to_ugv',ToUGV)([test]).ok
    odom['child_frame_id'] = 'map'
    def bad_twist():
        frame = rospy.wait_for_message('/map/frame_status', FrameStatus, timeout=3)
        return frame.ugv_pose_valid and not frame.ugv_twist_valid and 'base_footprint' in frame.why
    wait(bad_twist)
    try:
        rospy.wait_for_message('/ugv/twist_map', TwistStamped, timeout=.3)
        raise AssertionError('错误轮速坐标系仍在输出')
    except rospy.ROSException:
        pass
    odom['child_frame_id'] = 'base_footprint'
    wait(lambda: rospy.wait_for_message('/map/frame_status', FrameStatus, timeout=3).ugv_twist_valid)
    print('地图系轮速拒绝和车体系轮速恢复通过')
    floor = 'wrong'
    wait(lambda: not rospy.wait_for_message('/map/frame_status', FrameStatus, timeout=3).ugv_pose_valid)
    assert not rospy.wait_for_message('/map/status',MapStatus,timeout=3).ready
    try:
        rospy.wait_for_message('/ugv/pose_map', PoseStamped, timeout=.3)
        raise AssertionError('错楼层仍在发车姿')
    except rospy.ROSException:
        pass
    floor = track['floor_id']
    wait(lambda: rospy.wait_for_message('/map/status',MapStatus,timeout=3).ready)
    samples = []
    watcher = rospy.Subscriber('/ugv/pose_map',PoseStamped,
             lambda m:samples.append((time.monotonic(),rospy.get_time()-m.header.stamp.to_sec())))
    os.killpg(manager.pid, signal.SIGSTOP)
    try:
        time.sleep(.3)
        assert convert([test]*12000).ok
        time.sleep(1.)
    finally:
        os.killpg(manager.pid, signal.SIGCONT)
    watcher.unregister()
    assert len(samples)>10 and max(b[0]-a[0] for a,b in zip(samples,samples[1:]))<.35
    print('管理暂停和批量转换期间车姿持续输出',len(samples),max(t for _,t in samples))
    # 与受管任务一样接入 EGO 悬停段接口，始终只发预览。
    os.environ['ROS_PACKAGE_PATH'] = str(Path('tools/uav').resolve()) + ':' + os.environ['ROS_PACKAGE_PATH']
    start('roslaunch','--wait','tools/uav/uav.launch','relative_follow:=true','enable_output:=false')
    assert rospy.ServiceProxy('/ugv/set_map', SetMap)(track['map_id'], track['floor_id'], 0).accepted
    assert rospy.ServiceProxy('/ugv/manage_node', ManageNode)('stop', 'a'*32).success
    assert [c['service'] for c in calls] == ['/publish_map', '/robot_ssh']
    assert calls[0]['args']['map_id'] == int(track['map_id'])
    with UGVRosClient(track, pnc) as ugv:
        assert ugv.connected(recorder=True)
        threading.Timer(1., lambda: channels.__setitem__(5, 1900)).start()
        wait_recording(ugv)
        assert channels[5] == 1900 and not commands
        ugv.send_goal(*track['points'][0])
        assert ugv.wait_arrived(4)
        preview.exercise(start, wait, ugv, track['points'])
        ugv.stop()
        wait(lambda: len(commands) == 3)
        assert [m['topic'] for m in commands] == ['/ugv/goal', '/ugv/path', '/ugv/stop']
        assert commands[0]['msg']['header']['frame_id'] == 'map'
        assert all(p['header']['frame_id'] == 'map' for p in commands[1]['msg']['poses'])
        assert len(links) == 1
        loop.call_soon_threadsafe(links[0].sendClose)
        wait(lambda: ugv._closed)
        wait(lambda: len(links) == 2)
        time.sleep(.7)
        assert ugv._closed and len(commands) == 3
        channels[5] = 1000
        wait(lambda: rospy.wait_for_message('/rc_record/bag_path', String, timeout=3).data.startswith('CLOSED '))
    bag = next(Path(folder).glob('*.bag'))
    with rosbag.Bag(str(bag)) as log:
        counts = {name: v.message_count for name, v in log.get_type_and_topic_info().topics.items()}
        for name in ('goal', 'path', 'stop', 'state', 'status', 'loc_score', 'motor_lock'):
            assert counts['/ugv/'+name] > 0, counts
        assert counts['/ugv/goal'] == counts['/ugv/path'] == counts['/ugv/stop'] == 1
        for topic in ('/ugv/pose_map','/ugv/twist_map','/uav/pose_map','/map/status','/map/frame_status',
                      '/map/site_config','/ugv/pose','/ugv/odom'):
            assert counts.get(topic), topic
        for key in ('follow', 'follow_status', 'follow_pose', 'align_goal', 'align_land'):
            assert counts['/uav/'+key] > 0, counts
        assert counts.get('/uav/follow_target', 0) == 0
        assert counts.get('/mavros/setpoint_raw/local', 0) == 0
        commands_by_lease = {}
        for _, m, _ in log.read_messages(topics=['/uav/follow']):
            assert m.header.frame_id == 'ugv_base'
            commands_by_lease.setdefault(m.lease_id, []).append(m.header.stamp.to_sec())
        assert len(commands_by_lease) == 3
        stamps = max(commands_by_lease.values(), key=len)
        hz = (len(stamps)-1)/(stamps[-1]-stamps[0])
        assert 8 < hz < 12, hz
        print('随动保活实测 %.2f Hz' % hz)
        events = [row for row in log.read_messages(topics=['/ugv/goal','/ugv/path','/ugv/stop'])]
        assert [row.topic for row in events] == ['/ugv/goal','/ugv/path','/ugv/stop']
        assert events[0].message.header.frame_id == 'ugv_map'
        print('模拟 M65 单连接、CH6 开包、P1、P2、停车、断线重连通过', counts)
    # 同一底座再开一趟，运行真实的任务动作，模拟飞控只跟踪 Z。
    from map_manager.site import load_site
    from mission_test7 import run_test7, load_plan
    from skills import MissionContext
    from uav_client import UAVClient
    from winch_client import WinchClient
    from dataclasses import replace
    from types import SimpleNamespace
    stages, scanned = [], []
    def feedback(phase, text, **values):
        stages.append(phase)
        print('第二趟', phase, text)
        if phase == 'WAIT_RECORD':
            assert len(commands)==3 and channels[5]==1000
            channels[5] = 1900
        elif phase == 'WAIT_ARM':
            assert len(commands)==4 and commands[-1]['topic']=='/ugv/goal'
            threading.Timer(.25,lambda:setattr(preview.fcu,'armed',True)).start()
        elif phase == 'TAKEOFF':
            def autopilot():
                wait(lambda: preview.latest['state'].data=='MOVING')
                preview.fcu.mode = 'OFFBOARD'
            threading.Thread(target=autopilot,daemon=True).start()
    scanner = SimpleNamespace(results=[],scan_here=lambda name,*a,**kw:scanned.append(name))
    plan = load_plan()
    stations = [[(name,(0.,0.,.50,0.)) for name,_ in station] for station in plan.stations]
    plan = replace(plan, stations=stations, takeoff_z=.5, transfer_z=.5, return_z=.5)
    with UGVRosClient(track,pnc) as ugv:
        pilot = UAVClient(relative_follow=True)
        pilot.bind_site(load_site('loopback'))
        run_test7(MissionContext(pilot,ugv,WinchClient(),scanner,feedback),plan)
        assert scanned==['左下','左上','右上','右下']
        assert stages.index('PREWIND')<stages.index('WAIT_RECORD')<stages.index('HOME')<stages.index('WAIT_ARM')
        assert len(commands)==5 and commands[-1]['topic']=='/ugv/path'
    channels[5]=1000
    wait(lambda: len(list(Path(folder).glob('*.bag')))==2)
    wait(lambda: rospy.wait_for_message('/rc_record/bag_path', String, timeout=3).data.startswith('CLOSED '))
    second, = set(Path(folder).glob('*.bag'))-{bag}
    with rosbag.Bag(str(second)) as log:
        for topic in ('/tf_static','/map/site_config','/ugv/goal','/ugv/path','/uav/align_land'):
            assert log.get_message_count([topic])>0,topic
        assert log.get_message_count(['/mavros/setpoint_raw/local'])==0
    print('第二趟实际 test7 动作、合成观察点和锁存回读通过')
    # 切换前完整释放该会话的桥和绞盘。
    for proc in (winch,bridge,manager):
        os.killpg(proc.pid,signal.SIGINT)
        proc.wait(timeout=8)
    fixed = start('python3','tools/winch/node.py','--host','127.0.0.1','--port',str(sink.server_address[1]),
                  '--mode','fixed','__name:=winch')
    from std_msgs.msg import Float32
    import math
    wait(lambda:math.isfinite(rospy.wait_for_message('/winch/distance',Float32,timeout=5).data))
    os.killpg(fixed.pid,signal.SIGINT)
    fixed.wait(timeout=6)
    cfg.update(ugv=None,mode='uav_only')
    fixture.write_text(yaml.safe_dump(cfg))
    start('rosrun','map_manager','map_manager_node','--session','solo','--site','loopback','--mapping',str(folder_map))
    assert rospy.wait_for_message('/map/site_config', SiteConfig,timeout=10).session_id=='solo'
    start('rosrun','tf_bridge','tf_bridge_node','_session:=solo')
    wait(lambda:rospy.wait_for_message('/map/status',MapStatus,timeout=3).ready)
    assert not rospy.ServiceProxy('/map/to_ugv',ToUGV)([test]).ok
    state = rosgraph.Master(rospy.get_name()).getSystemState()
    assert not any(topic.startswith('/ugv/') and any(name in nodes for name in ('/tf_bridge','/map_manager'))
                   for group in state[:2] for topic,nodes in group)
    assert not rospy.wait_for_message('/map/status',MapStatus,timeout=3).ugv_ready
    print('固定绞盘独立运行、无车图定位及无车端依赖通过')
    imu_timer.shutdown()
    timer.shutdown()
    sink.shutdown()
    sink.server_close()


children = []
with tempfile.TemporaryDirectory() as folder:
    os.environ.update(ORANGE_TRIP_FOLDER=folder, RC_BAG_DIR=folder, RC_BAG_PREFIX='uav_test7',
                      RC_RECORD_CONFIG=str(Path('tools/uav/rc_record_simple.yaml').resolve()))
    def start(*args):
        children.append(subprocess.Popen(args, start_new_session=True))
        return children[-1]
    fixture = Path('config/sites/loopback.yaml')
    assert not fixture.exists()
    try:
        exercise()
    finally:
        if fixture.exists():
            fixture.unlink()
        rospy.signal_shutdown('done')
        for child in reversed(children):
            if child.poll() is None:
                os.killpg(child.pid, signal.SIGINT)
                try:
                    child.wait(timeout=8)
                except subprocess.TimeoutExpired:
                    os.killpg(child.pid, signal.SIGKILL)
                    child.wait()
