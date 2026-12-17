"""Shared car/fixed session. Only the owner stops children it launched."""
import json, math, os, signal, subprocess, sys, time, uuid
from pathlib import Path
import rosnode, rospy
from geometry_msgs.msg import PoseArray
from mavros_msgs.msg import State, ExtendedState
from nav_msgs.msg import Odometry
from std_msgs.msg import Float32, Int32, String
from orange_gates import LIMITS
from car_bridge.calib import load

session = sys.argv[1] if __name__ == '__main__' else 'warehouse-uav'
test5 = session == 'test5'
frames = Path('src/localization/car_bridge/config/map_frame_indoor_fly.yaml')
site = load(frames)
mapping = Path.home() / 'test_data/mapping' / site['drone_map']
# 使用板端独立发布的节点及其同目录设备配置，兼容改名前的安装。
share = Path.home() / '.local/share'
winch = share / 'winch/current/tools/winch/node.py'
if not (share / 'winch').exists():
    winch = share / 'winch_simple/current/tools/winch_simple/node.py'
owner = uuid.uuid4().hex
children = {}
own_car = False

def launch(name, *args):
    children[name] = subprocess.Popen(args, stdin=subprocess.DEVNULL, start_new_session=True)

def check_children():
    for name, proc in children.items():
        if proc.poll() is not None:
            raise RuntimeError(name + ' 已退出')

def wait_for(topic, kind, accept=bool, timeout=15):
    print('等待', topic)
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        check_children()
        try:
            msg = rospy.wait_for_message(topic, kind, timeout=1)
        except rospy.ROSException:
            continue
        if accept(msg):
            return msg
        time.sleep(.1)  # latched 状态等待下一次更新
    raise RuntimeError(topic + ' 未就绪')

def ground():
    state = wait_for('/mavros/state', State)
    ext = wait_for('/mavros/extended_state', ExtendedState)
    if not state.connected or state.armed or ext.landed_state != ExtendedState.LANDED_STATE_ON_GROUND:
        raise RuntimeError('需确认飞控已连接、着地、上锁')

def manage_car(operation):
    from ugv_bridge.srv import ManageNode
    name = '/ugv/manage_node'
    rospy.wait_for_service(name, timeout=LIMITS['readiness']['service_wait_s'])
    reply = rospy.ServiceProxy(name, ManageNode)(operation, owner)
    if not reply.success:
        raise RuntimeError(reply.reason)


def check_car(require_alive=False):
    from ugv_bridge.msg import UGVStatus
    from ugv_bridge.ros_client import check_status
    try:
        status = wait_for('/ugv/status', UGVStatus,
                          lambda m: m.ugv_alive or not require_alive or not m.ws_connected,
                          LIMITS['readiness']['connect_s'])
    except RuntimeError as exc:
        raise RuntimeError('请检查 ugv_bridge.service 和车端 UGV：' + str(exc)) from exc
    check_status(status, site['car_map_id'])
    if not status.ugv_alive:
        return False
    state = wait_for('/ugv/state', String)
    if state.data not in ('IDLE', 'ARRIVED'):
        raise RuntimeError('小车已有任务')
    latest = wait_for('/ugv/status', UGVStatus,
                      lambda m: not m.ws_connected or m.connection_gen != status.connection_gen
                      or (m.pose_fresh and m.odom_fresh))
    check_status(latest, site['car_map_id'])
    if latest.connection_gen != status.connection_gen:
        raise RuntimeError('复核期间车桥连接已变化')
    return True


def banner(text):
    # 仅覆盖本会话的底栏，避免启动日志刷走绕线器状态。
    try:
        result = subprocess.run(['tmux', 'set-option', '-t', session, 'status-format[0]', text],
                                timeout=1, stderr=subprocess.DEVNULL)
        if result.returncode == 0:
            return
    except (OSError, subprocess.TimeoutExpired):
        pass
    print(text)

def show_pair():
    score = wait_for('/car/loc_score', Float32, lambda m: math.isfinite(m.data))
    pair = wait_for('/winch/endpoints', PoseArray,
                    lambda m: m.header.frame_id == 'map' and len(m.poses) == 2)
    a, b = [(p.position.x, p.position.y, p.position.z) for p in pair.poses]
    detail = '距离 %.3f m | 定位 %.3f | 偏移 (%.2f, %.2f, %.2f) m' % (
        math.dist(a,b), score.data, *(y-x for x,y in zip(a,b)))
    print('车端到机端（map）', detail)
    return detail

def start(fixed=False, report=lambda level, text: None):
    global own_car
    busy = set(rosnode.get_node_names()).intersection({
        '/laserMapping', '/gravity_bridge', '/rc_bag_recorder', '/drone_reloc',
        '/car_bridge', '/car_bridge_simple', '/car_motion', '/offboard_gateway',
        '/uav', '/uav_ego', '/winch', '/tether_winch_control',
        '/uav_simple', '/winch_simple',  # 改名前的节点也占用同一套设备。
        '/manual_car_session' if test5 else '/test5_session'})
    if busy:
        raise RuntimeError('已有节点占用：' + ', '.join(sorted(busy)))
    required = [winch, Path(os.environ['RC_RECORD_CONFIG'])]
    if not fixed:
        required.append(mapping/'map_world.pcd')
    if not all(f.is_file() for f in required):
        raise RuntimeError('请检查地图、绕线器和录包配置')
    if test5:
        from tools.uav.missions.mission_test5 import preflight
        preflight(mapping)
    report('phase', '检查飞控连接、着地和上锁状态')
    ground()
    report('ok', '飞控已连接，已着地上锁')
    if not fixed:
        report('phase', '检查小车地图、定位和 UGV 状态')
        if check_car():
            report('ok', '小车定位通过，复用空闲的 UGV')
        else:
            report('phase', '正在启动车端 UGV')
            manage_car('start')
            own_car = True
            check_car(require_alive=True)
            report('ok', '车端 UGV 进程已启动')
        report('phase', '正在启动车机坐标桥，等待小车里程计')
        launch('车桥', sys.executable, '-u', 'tools/uav/car_bridge_simple.py', '--frames', frames)
        wait_for('/car/odom', Odometry)
        report('ok', '车机坐标桥已收到小车里程计')
    # 机端重定位尚未启动，没有成对输入。确认写零并切 OFF 后才启动机端定位。
    report('phase', '正在启动绞盘，等待写零和 OFF 确认')
    mode = rospy.Publisher('/winch/mode', String, queue_size=1)
    launch('绕线器', sys.executable, '-u', winch, '--mode', 'fixed' if fixed else 'car', '__name:=winch')
    wait_for('/winch/duty', Int32, lambda m: m.data == 0 and mode.get_num_connections())
    mode.publish('OFF')
    wait_for('/winch/state', String, lambda m: m.data == 'OFF')
    report('ok', '绞盘 OFF 和写零已确认')
    banner('OFF | 等待定位和录包器就绪，检查通过后自动切换 AUTO')
    report('phase', '正在启动雷达、FAST-LIO、重力桥和 CH6 录包器，等待首帧里程计')
    launch('手飞定位', 'tools/uav/missions/manual_flight.sh', '--no-winch', '--bag-prefix',
           'manual' if fixed else ('simple_test5' if test5 else 'manual_car'))
    wait_for('/fastlio/odom_world', Odometry, timeout=180)
    report('ok', '定位融合已输出里程计')
    if not fixed:
        report('phase', '正在进行室内重定位，等待地图对齐')
        launch('重定位', sys.executable, '-u', 'scripts/drone_reloc.py', '--map', mapping)
        def localized(m):
            s = json.loads(m.data)
            return s.get('valid') and s.get('state') == 'LOCALIZED' and s.get('map') == mapping.name
        wait_for('/drone_reloc/status', String, localized, 180)
        report('ok', '重定位成功，地图已对齐')
    report('phase', '等待 CH6 录包器空闲和遥控器信号')
    wait_for('/rc_record/status', String, lambda m: 'state=IDLE' in m.data and 'rc_valid=True' in m.data
             and 'healthy=True' in m.data)
    report('ok', 'CH6 录包器就绪')
    report('phase', '复核飞控和系留端点，检查通过后自动收线')
    banner('OFF | 正在复核车机状态，随后自动切换 AUTO')
    ground()
    if fixed:
        wait_for('/winch/distance', Float32, lambda m: math.isfinite(m.data))
        detail = '固定锚点'
    else:
        if not check_car():
            raise RuntimeError('未收到车端状态')
        report('ok', 'UGV 已连接，小车状态复核通过')
        wait_for('/drone_reloc/status', String, localized)
        detail = show_pair()
    wait_for('/winch/duty', Int32, lambda m: m.data == 0 and mode.get_num_connections())
    rospy.loginfo('车机检查通过，自动切换绕线器至 AUTO。%s', detail)
    report('phase', '正在切换绞盘至 AUTO，' + detail)
    mode.publish('AUTO')
    wait_for('/winch/state', String, lambda m: m.data in ('LOW', 'MID', 'HIGH'))
    wait_for('/winch/duty', Int32, lambda m: m.data >= 0)
    report('ok', '绞盘 AUTO 和写出反馈已确认')
    return mode


def standalone():
    mode = start()
    if test5:
        from tools.uav.missions.mission_test5 import run_test5
        from tools.uav.dll_observer import cli_observer
        with cli_observer('uav_test5'):
            return run_test5(mapping, site, launch, check_children, banner, mode)
    rospy.loginfo('车载自动收线已开启。CH6 拨高录包。着地上锁并关包后按 Ctrl+C 结束。')
    # 只展示上一秒收到的数据，断流后不沿用旧值。显示不参与控制。
    latest = {}
    def receive(msg, name):
        latest[name] = msg.data
    streams = [rospy.Subscriber('/winch/' + k, typ, receive, callback_args=k, queue_size=1)
               for k, typ in (('state', String), ('duty', Int32), ('distance', Float32))]
    banner('已确认 AUTO | 等待绕线器遥测')
    # 飞行中辅助进程退出时保持定位，不能因绕线器或车桥退出而连带关闭融合。
    while children['手飞定位'].poll() is None:
        for name, proc in list(children.items()):
            if name != '手飞定位' and proc.poll() is not None:
                print(name + ' 已退出，请检查收线和定位。手飞融合仍在运行。')
                del children[name]
        time.sleep(1)
        state = latest.pop('state', '--')
        duty = latest.pop('duty', '--')
        distance = latest.pop('distance', math.nan)
        tag = 'AUTO ' if state in ('LOW', 'MID', 'HIGH') else ''
        value = '%.3f m' % distance if math.isfinite(distance) else '无有效距离'
        banner(f'{tag}{state} | DUTY {duty} | {value} | CH6 拨高录包')
    raise RuntimeError('手飞定位已退出')

def cleanup():
    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(sig, signal.SIG_IGN)
    banner(session + ' | 正在关包并回收本次启动的进程')
    # 所有子进程都是独立会话。先通知全部，包括 test5 的 uav.launch，再统一回收。
    # 与 fusion.sh 的 stop_leader 一致，给 roslaunch 30 s 和 TERM 后 5 s。
    def finish(pending, sig, seconds):
        for name, p in pending.items():
            if p.poll() is None:
                print(signal.Signals(sig).name, name, 'pid', p.pid, flush=True)
                p.send_signal(sig)
        end = time.monotonic() + seconds
        left = {}
        for name, p in pending.items():
            try:
                p.wait(timeout=max(0., end-time.monotonic()))
            except subprocess.TimeoutExpired:
                left[name] = p
                print('仍在等待', name, 'pid', p.pid, flush=True)
        return left

    pending = finish(dict(reversed(list(children.items()))), signal.SIGINT, 30)
    # fusion.sh 自行按附属、核心、监控顺序收尾。不能中途杀掉关包、校验或恢复时钟的脚本。
    fusion = pending.pop('手飞定位', None)
    left = finish(pending, signal.SIGTERM, 5)
    if fusion:
        try:
            fusion.wait(timeout=90)
        except subprocess.TimeoutExpired:
            left['手飞定位'] = fusion
    if own_car:
        try:
            manage_car('stop')
        except Exception as exc:
            print('本次启动的车端 ugv 未确认退出', exc, flush=True)
            return False
    return not left

if __name__ == '__main__':
    import fcntl
    # This process owns the base, not the separate CLI mission running on top.
    lease = Path('/tmp/orange-uav-base-%d.lock' % os.getuid()).open('a')
    fcntl.flock(lease, fcntl.LOCK_EX | fcntl.LOCK_NB)
    if test5:
        from tools.uav.trip_progress import standalone_lease
        trip_lease = standalone_lease()
    rospy.init_node('test5_session' if test5 else 'manual_car_session', disable_signals=True)
    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(sig, signal.default_int_handler)
    try:
        standalone()
    except KeyboardInterrupt:
        print('结束本次会话', session)
    except Exception as exc:
        print('启动或运行中断：', exc)
        time.sleep(3)
        sys.exit(1)
    finally:
        if not cleanup():
            print('会话收尾未完全确认，请核查上面的进程和录包状态', flush=True)
            time.sleep(3)
            sys.exit(1)
