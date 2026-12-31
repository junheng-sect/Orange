"""Shared ugv/fixed session. Only the owner stops children it launched."""
import json, math, os, signal, subprocess, sys, time, uuid
from contextlib import contextmanager
from pathlib import Path
from queue import Empty, Queue
import rosnode, rospy
from geometry_msgs.msg import PoseArray, TwistStamped
from mavros_msgs.msg import State, ExtendedState
from nav_msgs.msg import Odometry
from std_msgs.msg import Float32, Int32, String
from orange_gates import DIGEST, LIMITS

session = 'warehouse-uav'
site = mapping = None
# 旧独立绞盘包不识别新坐标契约，禁止回落到旧安装。
winch = Path.home()/'.local/share/winch/current/tools/winch/node.py'
owner = uuid.uuid4().hex
children = {}
own_ugv = False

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

def manage_ugv(operation):
    from ugv_bridge.srv import ManageNode
    name = '/ugv/manage_node'
    rospy.wait_for_service(name, timeout=LIMITS['readiness']['service_wait_s'])
    reply = rospy.ServiceProxy(name, ManageNode)(operation, owner)
    if not reply.success:
        raise RuntimeError(reply.reason)


def start_ugv(profile=''):
    global own_ugv
    manage_ugv('start_mn_'+profile if profile else 'start')
    own_ugv = True


def check_car_profile(profile):
    from ugv_bridge.pace import decode_pace
    def matches(msg):
        receipt = decode_pace(msg.data, DIGEST, profile)
        if not profile and msg.data.startswith(('pace2-d05c3 ', 'pace2-d05c3t ')):
            raise RuntimeError('D05S2C3 车端仍在运行，不能复用为标准巡检')
        return receipt is not None and (profile not in ('d05c3', 'd05c3t') or receipt[0] == 0)
    wait_for('/ugv/mn_pace_state', String, matches, LIMITS['readiness']['connect_s'])


def check_ugv(require_alive=False, generation=None):
    from ugv_bridge.msg import UGVStatus
    from ugv_bridge.ros_client import check_status
    try:
        status = wait_for('/ugv/status', UGVStatus,
                          lambda m: m.ugv_alive or not require_alive or not m.ws_connected,
                          LIMITS['readiness']['connect_s'])
    except RuntimeError as exc:
        raise RuntimeError('请检查 ugv_bridge.service 和车端 UGV：' + str(exc)) from exc
    if generation is not None:
        check_map_link(status, generation)
    check_status(status, site.ugv['map_id'], site.ugv['floor_id'])
    if not status.ugv_alive:
        return False
    state = wait_for('/ugv/state', String)
    if state.data not in ('IDLE', 'ARRIVED'):
        raise RuntimeError('小车已有任务')
    latest = wait_for('/ugv/status', UGVStatus,
                      lambda m: not m.ws_connected or m.connection_gen != status.connection_gen
                      or (m.pose_fresh and m.odom_fresh))
    check_status(latest, site.ugv['map_id'], site.ugv['floor_id'])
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
    score = wait_for('/ugv/loc_score', Float32, lambda m: math.isfinite(m.data))
    pair = wait_for('/winch/endpoints', PoseArray,
                    lambda m: m.header.frame_id == 'map' and len(m.poses) == 2)
    a, b = [(p.position.x, p.position.y, p.position.z) for p in pair.poses]
    detail = '距离 %.3f m | 定位 %.3f | 偏移 (%.2f, %.2f, %.2f) m' % (
        math.dist(a,b), score.data, *(y-x for x,y in zip(a,b)))
    print('车端到机端（map）', detail)
    return detail

def select_site(name=None):
    global site, mapping
    from map_manager.site import load_site
    site = load_site(name, validate_routes=not os.getenv('ORANGE_IMPORT_DIGEST'))
    mapping = site.mapping
    return site


def map_valid(msg, *, combined=True):
    return (msg.session_id == owner and msg.site_signature == site.signature
            and msg.thresholds_sha256 == DIGEST
            and -LIMITS['localization']['future_s'] <= rospy.get_time()-msg.header.stamp.to_sec()
            <= LIMITS['bridge']['stale_s']
            and (msg.ready if combined else msg.ugv_ready))


def start_frames(walls_sha=None, inspection_prior_sha=None):
    from map_manager.msg import SiteConfig, FrameStatus
    launch('场地管理', 'rosrun', 'map_manager', 'map_manager_node', '--site', site.site_id,
           '--session', owner, '--signature', site.signature, '--mapping', str(mapping),
           *(['--virtual-walls-sha256', walls_sha] if walls_sha else []),
           *(['--inspection-prior-sha256', inspection_prior_sha] if inspection_prior_sha else []))
    def bound(msg):
        return (msg.session_id == owner and msg.site_signature == site.signature
                and msg.thresholds_sha256 == DIGEST)
    wait_for('/map/site_config', SiteConfig, bound, LIMITS['readiness']['startup_s'])
    launch('坐标桥', 'rosrun', 'tf_bridge', 'tf_bridge_node', '_session:='+owner)
    frames = wait_for('/map/frame_status', FrameStatus, bound)
    if not frames.configured:
        raise RuntimeError(frames.why or '坐标桥未绑定场地')


def check_map_link(msg, generation=None):
    from map_manager.manager import current
    if not msg.ws_connected or (generation is not None and msg.connection_gen != generation):
        raise RuntimeError('车图复核期间车桥断开或连接已变化')
    if not current(msg.header.stamp.to_sec(), rospy.get_time(), LIMITS['bridge']['stale_s'],
                   LIMITS['localization']['future_s']):
        raise RuntimeError('车图复核期间车桥状态时间戳无效')


@contextmanager
def parking_feedback():
    from ugv_bridge.msg import UGVStatus
    samples = Queue()
    def receive(msg, topic):
        samples.put((topic, time.monotonic(), msg))

    subs = []
    try:
        for topic, kind in (('/ugv/status', UGVStatus), ('/ugv/state', String), ('/ugv/odom', Odometry),
                            ('/mavros/state', State), ('/mavros/extended_state', ExtendedState)):
            subs.append(rospy.Subscriber(topic, kind, receive, topic))
        yield samples
    finally:
        for sub in subs:
            sub.unregister()


def wait_parked(samples, initial, expected=None):
    """逐帧复核停车和地面状态。仅切图时允许已匹配的目标图提前返回。"""
    from map_manager.manager import current
    loc, limits = LIMITS['localization'], LIMITS['ugv']
    fresh = loc['odom_timeout_s']
    ttl = {'/ugv/status': LIMITS['bridge']['stale_s'], '/ugv/state': fresh, '/ugv/odom': fresh}
    deadline = time.monotonic() + LIMITS['readiness']['connect_s']
    at = {}
    since = health = odom = None
    while not rospy.is_shutdown():
        check_children()
        remaining = deadline - time.monotonic()
        if remaining <= 0:
            raise RuntimeError('等待连续停车和飞控着地上锁超时')
        try:
            topic, received, msg = samples.get(timeout=min(remaining, fresh))
        except Empty:
            continue
        if since is not None and topic in ttl and received-at[topic] > ttl[topic]:
            raise RuntimeError('停车反馈中断：' + topic)
        at[topic] = received
        if topic == '/ugv/status':
            check_map_link(msg, initial.connection_gen)
            if expected is not None and (msg.map_id, msg.floor_id) == expected:
                return False
            if (msg.map_id, msg.floor_id) != (initial.map_id, initial.floor_id):
                raise RuntimeError('停车复核期间车图或楼层已变化，请重新确认')
            if not msg.ugv_alive or not msg.odom_fresh:
                if since is not None or (initial.ugv_alive and not msg.ugv_alive):
                    raise RuntimeError('驻车检查时车端 UGV 或轮速失效')
                del at[topic]  # 冷启动时等待车端首帧轮速
                continue
            health = msg
        elif topic == '/ugv/state':
            if msg.data not in ('IDLE', 'ARRIVED'):
                raise RuntimeError('驻车检查时小车未空闲：' + msg.data)
        elif topic == '/ugv/odom':
            v = msg.twist.twist
            if not current(msg.header.stamp.to_sec(), rospy.get_time(), fresh, loc['future_s']):
                raise RuntimeError('驻车检查时轮速时间戳无效')
            speed, yaw_rate = math.hypot(v.linear.x, v.linear.y), abs(v.angular.z)
            if not (math.isfinite(speed) and math.isfinite(yaw_rate)):
                raise RuntimeError('驻车检查时轮速非有限')
            if speed > limits['rest_speed_mps'] or yaw_rate > limits['rest_yaw_rate_radps']:
                raise RuntimeError(f"车辆未停稳，线速度 {speed:.4g} m/s，门限 {limits['rest_speed_mps']:g} m/s，"
                                   f"角速度 {yaw_rate:.4g} rad/s，门限 {limits['rest_yaw_rate_radps']:g} rad/s")
            if since is None and '/ugv/status' in at and '/ugv/state' in at:
                since = received
            odom = msg
        elif topic == '/mavros/state':
            if not msg.connected or msg.armed:
                raise RuntimeError('驻车检查时需确认飞控已连接、上锁')
        elif topic == '/mavros/extended_state' and msg.landed_state != ExtendedState.LANDED_STATE_ON_GROUND:
            raise RuntimeError('驻车检查时需确认飞控已着地')

        if since is None:
            continue
        now = time.monotonic()
        for key, limit in ttl.items():
            if now-at[key] > limit:
                raise RuntimeError('停车反馈过期：' + key)
        # 只用实收的轮速样本跨度计时，等待低频飞控反馈时继续处理每一帧车况。
        if (at['/ugv/odom']-since < limits['stopped_s'] or not samples.empty()
                or now-at.get('/mavros/state', -math.inf) > LIMITS['navigation']['fcu_timeout_s']
                or now-at.get('/mavros/extended_state', -math.inf) > LIMITS['landing']['feedback_age_s']):
            continue
        check_map_link(health, initial.connection_gen)
        if not current(odom.header.stamp.to_sec(), rospy.get_time(), fresh, loc['future_s']):
            raise RuntimeError('停车证据已过期')
        return True
    raise RuntimeError('ROS 结束，取消停车复核')


def set_map_once(observed=None, report=lambda level, text: None):
    """只在显式指定且确实错图时尝试一次。受理后仍须等同一代连接的加载结果。"""
    from ugv_bridge.msg import UGVStatus
    from ugv_bridge.srv import SetMap
    expected = site.ugv['map_id'], site.ugv['floor_id']
    ready = LIMITS['readiness']
    initial = wait_for('/ugv/status', UGVStatus,
                       lambda m: not m.ws_connected or (m.map_id and m.floor_id), ready['connect_s'])
    check_map_link(initial, observed["generation"] if observed else None)
    before = (initial.map_id, initial.floor_id)
    if observed and before not in (expected, (observed["mapId"], observed["floorId"])):
        raise RuntimeError('车图或楼层与确认时不一致，请重新确认')
    if (initial.map_id, initial.floor_id) == expected:
        return
    if not initial.ugv_alive:
        start_ugv()

    name = '/ugv/set_map'
    rospy.wait_for_service(name, timeout=ready['service_wait_s'])
    request = rospy.ServiceProxy(name, SetMap)
    with parking_feedback() as samples:
        if not wait_parked(samples, initial, expected):
            return
        report('phase', '已确认停车和着地上锁，切换车图 %s / 楼层 %s' % expected)
        result = request(*expected, 0)
        if not result.accepted:
            raise RuntimeError(result.reason)

    def loaded(msg):
        check_map_link(msg, initial.connection_gen)
        if msg.map_id and msg.floor_id and (msg.map_id, msg.floor_id) not in (before, expected):
            raise RuntimeError('回读到未预期的车图或楼层，请重新确认')
        return msg.location_ok and (msg.map_id, msg.floor_id) == expected
    report('phase', '切图请求已受理，等待车图、楼层和定位回读')
    wait_for('/ugv/status', UGVStatus, loaded, ready['startup_s'])
    report('ok', '小车已切换至地图 %s / 楼层 %s，定位通过' % expected)


def start(fixed=False, report=lambda level, text: None, *, auto_set_map=False, uav_only=False, observed=None,
          level_ev=False, level_flight=False, car_profile='', walls_sha=None, reloc_site=None,
          inspection_prior_sha=None):
    if car_profile and not (level_ev and level_flight):
        raise RuntimeError('提速车档仅支持本趟调平巡检')
    if level_flight and not level_ev:
        raise RuntimeError('调平巡检底座缺少调平定位模式')
    busy = set(rosnode.get_node_names()).intersection({
        '/laserMapping', '/gravity_bridge', '/rc_bag_recorder', '/uav_reloc',
        '/map_manager', '/tf_bridge', '/ugv_motion', '/offboard_gateway',
        '/uav', '/uav_ego', '/winch', '/tether_winch_control',
        '/uav_simple', '/winch_simple',  # 改名前的节点也占用同一套设备。
        '/manual_ugv_session'}) - {rospy.get_name()}
    if busy:
        raise RuntimeError('已有节点占用：' + ', '.join(sorted(busy)))
    required = [Path(os.environ['RC_RECORD_CONFIG'])]
    if not uav_only:
        required.append(winch)
    if not fixed:
        if site is None:
            select_site()
        if uav_only != (site.ugv is None) or (auto_set_map and uav_only):
            raise RuntimeError('底座模式与场地不匹配')
    elif auto_set_map or uav_only:
        raise RuntimeError('固定系留不支持切图')
    if reloc_site is not None and (fixed or not level_flight or not os.getenv('ORANGE_IMPORT_DIGEST')
                                   or reloc_site.signature != site.signature or reloc_site.mapping != mapping
                                   or not reloc_site.uav.get('reloc_zone_cache')):
        raise RuntimeError('独立起飞区与当前调平巡检底座不匹配')
    if not fixed:
        required.append(mapping/'map_world.pcd')
        from map_manager.site import BCLEAR, MONITOR_SITES
        if site.site_id == BCLEAR and not (level_ev and level_flight and os.getenv('ORANGE_IMPORT_DIGEST')):
            raise RuntimeError('双走廊 B-clear 底座只允许已绑定的签名巡检')
    if level_ev:
        if fixed or uav_only or auto_set_map or site.site_id not in MONITOR_SITES:
            raise RuntimeError('调平外部定位只支持 MN 调平场地的受管车载任务')
        import rosgraph
        pubs = dict(rosgraph.Master(rospy.get_name()).getSystemState()[0])
        if any(pubs.get(topic) for topic in ('/mavros/vision_pose/pose_cov', '/mavros/vision_pose/pose',
                                             '/mavros/odometry/out', '/fastlio/odom_world',
                                             '/fastlio/odom_world_raw', '/mavros/setpoint_raw/local')):
            raise RuntimeError('已有定位或飞控指令发布者，不能启动调平实验')
    if not all(f.is_file() for f in required):
        raise RuntimeError('请检查地图、绕线器和录包配置')
    report('phase', '检查飞控连接、着地和上锁状态')
    ground()
    report('ok', '飞控已连接，已着地上锁')
    if not fixed:
        from map_manager.msg import MapStatus
        start_frames(walls_sha, inspection_prior_sha)
        if uav_only:
            launch('手飞定位', 'tools/uav/missions/manual_flight.sh', '--no-winch', '--bag-prefix', 'uav_only')
            wait_for('/fastlio/odom_world', Odometry, timeout=180)
            launch('重定位', sys.executable, '-u', 'scripts/uav_reloc.py', *site.reloc_args())
            wait_for('/map/status', MapStatus, map_valid, 180)
            return None
        generation = observed["generation"] if observed else None
        if auto_set_map:
            report('phase', '复核切图前的车桥、停车和飞控状态')
            set_map_once(observed, report)
        report('phase', '检查小车地图、定位和 UGV 状态')
        if check_ugv(require_alive=own_ugv, generation=generation):
            if car_profile:
                raise RuntimeError('提速须使用本趟独立启动的车端节点，不能复用其他会话')
            if level_flight:
                # D05S2C3 也接收双姿态 MN 车令，复用前必须排除遗留的实验档进程。
                check_car_profile('')
            report('ok', '车端 UGV 进程已启动' if own_ugv else '小车定位通过，复用空闲的 UGV')
        else:
            report('phase', '正在启动车端 UGV')
            start_ugv(car_profile)
            check_ugv(require_alive=True, generation=generation)
            report('ok', '车端 UGV 进程已启动')
        if car_profile:
            check_car_profile(car_profile)
            report('ok', 'M65 本趟速度档回读通过 '+car_profile.upper())
        report('phase', '正在启动车机坐标桥，等待小车里程计')
        wait_for('/map/status', MapStatus, lambda msg: map_valid(msg, combined=False))
        wait_for('/ugv/twist_map', TwistStamped)
        report('ok', '车机坐标桥已收到小车里程计')
    # 机端重定位尚未启动，没有成对输入。确认写零并切 OFF 后才启动机端定位。
    report('phase', '正在启动绞盘，等待写零和 OFF 确认')
    mode = rospy.Publisher('/winch/mode', String, queue_size=1)
    options = ['--mode', 'fixed'] if fixed else ['--mode','ugv','--session',owner]
    launch('绕线器', sys.executable, '-u', winch, *options, '__name:=winch')
    wait_for('/winch/duty', Int32, lambda m: m.data == 0 and mode.get_num_connections())
    mode.publish('OFF')
    wait_for('/winch/state', String, lambda m: m.data == 'OFF')
    report('ok', '绞盘 OFF 和写零已确认')
    banner('OFF | 等待定位和录包器就绪，检查通过后自动切换 AUTO')
    report('phase', '正在启动雷达、FAST-LIO、重力桥和 CH6 录包器，等待首帧里程计')
    # MN 现场可在断开外网前对时。启动仍检查 chrony 一次，未同步时不写飞控 RTC。
    clock_args = ['--allow-unsynced-clock'] if not fixed and site.site_id in ('mn_four', *MONITOR_SITES) else []
    launch('手飞定位', 'tools/uav/missions/manual_flight.sh', '--no-winch', '--bag-prefix',
           'manual' if fixed else 'manual_ugv', *clock_args, *(['--level-session', owner] if level_ev else []))
    wait_for('/fastlio/odom_world_raw' if level_ev else '/fastlio/odom_world', Odometry, timeout=180)
    report('ok', '定位融合已输出里程计')
    if not fixed:
        report('phase', '正在进行场地重定位，等待地图对齐')
        launch('重定位', sys.executable, '-u', 'scripts/uav_reloc.py', *(reloc_site or site).reloc_args(),
               *(['--level-session', owner] if level_ev else []))
        def localized(m):
            s = json.loads(m.data)
            return (s.get('valid') and s.get('state') == 'LOCALIZED' and s.get('map') == mapping.name
                    and (not level_ev or s.get('level_session') == owner))
        wait_for('/uav_reloc/status', String, localized, 180)
        if level_ev:
            from geometry_msgs.msg import PoseWithCovarianceStamped
            if level_flight:
                wait_for('/fastlio/level_start', String, lambda m: json.loads(m.data).get('session_id') == owner)
            wait_for('/fastlio/odom_world', Odometry, lambda m: m.header.frame_id == 'uav_odom')
            wait_for('/mavros/vision_pose/pose_cov', PoseWithCovarianceStamped,
                     lambda m: m.header.frame_id == 'uav_odom')
            report('ok', '已锁定本次倾斜修正，正在发送调平外部定位，PX4 融合待复盘')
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
        if not check_ugv(generation=generation):
            raise RuntimeError('未收到车端状态')
        report('ok', 'UGV 已连接，小车状态复核通过')
        if site.ugv.get('parked_only') or site.ugv.get('roof_only'):
            from ugv_bridge.msg import UGVStatus
            report('phase', '等待连续停车和着地上锁确认')
            initial = wait_for('/ugv/status', UGVStatus)
            check_map_link(initial, generation)
            if (initial.map_id, initial.floor_id) != (site.ugv['map_id'], site.ugv['floor_id']):
                raise RuntimeError('驻车检查时车图或楼层不符')
            with parking_feedback() as samples:
                wait_parked(samples, initial)
            report('ok', '已确认小车停稳和飞控着地上锁')
        wait_for('/uav_reloc/status', String, localized)
        wait_for('/map/status', MapStatus, map_valid)
        detail = show_pair()
    wait_for('/winch/duty', Int32, lambda m: m.data == 0 and mode.get_num_connections())
    rospy.loginfo('车机检查通过，自动切换绕线器至 AUTO。%s', detail)
    report('phase', '正在切换绞盘至 AUTO，' + detail)
    mode.publish('AUTO')
    wait_for('/winch/state', String, lambda m: m.data in ('LOW', 'MID', 'HIGH'))
    wait_for('/winch/duty', Int32, lambda m: m.data >= 0)
    report('ok', '绞盘 AUTO 和写出反馈已确认')
    return mode


def standalone(args):
    select_site(args.site)
    mode = start(auto_set_map=args.auto_set_map, uav_only=args.uav_only)
    if args.uav_only:
        print('UAV 定位验证就绪，未启动绞盘和飞行控制')
        while not rospy.is_shutdown():
            check_children()
            time.sleep(1)
        return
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
    # 所有子进程都是独立会话。先通知全部，再统一回收。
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
    if own_ugv:
        try:
            manage_ugv('stop')
        except Exception as exc:
            print('本次启动的车端 ugv 未确认退出', exc, flush=True)
            return False
    return not left

if __name__ == '__main__':
    import argparse, fcntl
    parser = argparse.ArgumentParser()
    parser.add_argument('session', nargs='?', default='hand_ugv')
    parser.add_argument('--site')
    parser.add_argument('--auto-set-map', action='store_true')
    parser.add_argument('--uav-only', action='store_true')
    args = parser.parse_args(rospy.myargv()[1:])
    session = args.session
    os.environ.setdefault('RC_RECORD_CONFIG', 'tools/uav/rc_record_simple.yaml')
    # This process owns the base, not the separate CLI mission running on top.
    lease = Path('/tmp/orange-uav-base-%d.lock' % os.getuid()).open('a')
    fcntl.flock(lease, fcntl.LOCK_EX | fcntl.LOCK_NB)
    if args.auto_set_map:
        from tools.uav.trip_progress import standalone_lease
        trip_lease = standalone_lease()
    rospy.init_node('manual_ugv_session', disable_signals=True)
    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(sig, signal.default_int_handler)
    try:
        standalone(args)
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
