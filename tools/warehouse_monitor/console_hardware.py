"""ROS adapter for the board session. This module is only loaded on explicit startup."""
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import time
import yaml

import rosgraph
import rosnode
import rospy
import rosservice
from std_msgs.msg import Bool, Empty, Int32, String
from nav_msgs.msg import Odometry, Path as CarPath
from recorder_msgs.srv import SetRecorderSession
from geometry_msgs.msg import PoseStamped
from map_manager.validator import validation_reads
from orange_gates import LIMITS
from tools.uav.missions import base_session as base
from base_inputs import FeedbackUnavailable, Inputs, ReadySamples, localized
from tools.uav.dll_observer import Observer
from tools.uav import mn_pace
from tools.uav.camera_scan_health import CameraScanTelemetry, SERVICES
from tools.warehouse_common import fingerprint
from console_protocol import ROOT, SCAN, FOUR_TASKS, ROOF_TASKS, ROUNDTRIP, captures_photos
from point_photos import PhotoTrip
from map_manager.four_stations import flight_site
from winch_custody import AUTOMATIC
from recording_status import recorder_snapshot, inspect_trip_bags

UGV = LIMITS['ugv']
FRESH = LIMITS['localization']['odom_timeout_s']


def trip_environment(task):
    """只传播已经绑定在本趟任务上的模式，清除外层 shell 的同名设置。"""
    env = dict(os.environ)
    env.pop(mn_pace.ENV, None)
    env.pop('ORANGE_MN_TASK', None)
    pace = mn_pace.for_task(task)
    if pace.mode != 'standard':
        env.update(ORANGE_MN_TASK=task['id'], ORANGE_SITE=task['siteId'], ORANGE_LEVEL_EV='1')
        env[mn_pace.ENV] = json.dumps(pace.as_dict(), sort_keys=True)
    return env


class Hardware:
    def __init__(self, profile, session):
        base.owner = session
        self.fixed = profile == 'fixed'
        if not self.fixed:
            site = base.select_site()
            if not site.ugv or site.signature != os.environ.get('ORANGE_SITE_SIGNATURE', site.signature):
                raise ValueError('场地签名已变化或无车图')
        self.inputs = Inputs(None if self.fixed else base.mapping)
        self.camera = None
        self.photos = None
        self.ugv_gen = None
        self.rest_since = None
        self.rest_gap = None
        self.mode = None
        self.manual = rospy.Publisher('/winch/manual_duty', Int32, queue_size=1)
        self.aux = {}
        self.brakes = {}
        self.observer = Observer()
        self.record = {}
        self.trip_directory = None
        self.out = None
        self.ugv_pose = self.ugv_state = self.ugv_map = self.ugv_floor = None
        for key, typ in (('/uav/state', String), ('/uav/ready', Bool), ('/uav/_ego/status', String), ('/fastlio/odom_world', Odometry),
                          ('/mavros/local_position/odom', Odometry)):
            self.inputs.ttl[key] = FRESH
            self.inputs.subs.append(rospy.Subscriber(key, typ, self.receive, key, queue_size=1))
        if not self.fixed:
            from ugv_bridge.msg import UGVStatus
            from map_manager.msg import MapStatus
            for key, typ in (('/map/status', MapStatus), ('/ugv/status', UGVStatus), ('/ugv/state', String),
                             ('/ugv/roof_state', String), ('/ugv/mn_roof_state', String),
                             ('/ugv/mn_roof_path', CarPath),
                             ('/ugv/pose', PoseStamped), ('/ugv/odom', Odometry)):
                self.inputs.ttl[key] = LIMITS['bridge']['stale_s'] if key in ('/ugv/status','/map/status') else FRESH
                self.inputs.subs.append(rospy.Subscriber(key, typ, self.receive, key, queue_size=1))
        for key, topic in [('rc_session', 'session'), ('rc_health', 'health'), ('rc_path', 'bag_path'),
                           ('rc_status', 'status')]:
            self.inputs.subs.append(rospy.Subscriber('/rc_record/'+topic, String, self.recording, key, queue_size=1))

    def receive(self, msg, name):
        self.inputs.latest[name] = time.monotonic(), msg

    def recording(self, msg, key):
        try:
            value = json.loads(msg.data) if key in ('rc_session', 'rc_health') else msg.data
            self.record[key] = time.monotonic(), value
        except ValueError:
            self.record.pop(key, None)

    def start(self, data, report, observed=None, switch=False, *, level_ev=False):
        if not self.fixed:
            report('phase', '正在核对场地地图指纹')
            info = data['maps'][base.mapping.name]
            if fingerprint(base.mapping/'map_world.pcd') != info['sha256']:
                raise ValueError('场地地图指纹不一致')
            report('ok', '场地地图指纹一致')
        selected = next((t for t in data.get('tasks', ()) if t['id'] == data.get('levelTask')), {})
        if 'importDigest' in selected:
            # 只供任务界面回读，不作为动作许可。
            self.inputs.ttl['/uav/pose'] = FRESH
            self.inputs.subs.append(rospy.Subscriber('/uav/pose', PoseStamped, self.receive, '/uav/pose', queue_size=1))
        track = selected.get('ugvTrack', {})
        profile = track.get('home_profile') or mn_pace.for_task(selected).car_profile
        walls = track.get('planning', {}).get('virtual_walls')
        args = {'walls_sha': walls['sha256']} if walls else {}
        if 'reloc_center_m' in track.get('planning', {}):
            if (not level_ev or track.get('terminal_aisle') != 'D07'
                    or not selected.get('importDigest')
                    or selected['importDigest'] != os.getenv('ORANGE_IMPORT_DIGEST')):
                raise ValueError('入口 K 重定位须绑定本趟 D07 终端签名任务')
            args['reloc_site'] = flight_site(base.site, track)
            args['reloc_site'].verify_localization(base.mapping, check_cache=True)
            report('ok', '已核验入口 K 独立重定位缓存，车头应朝第一廊端墙')
        self.mode = base.start(self.fixed, report, observed=observed, auto_set_map=switch, level_ev=level_ev,
                               level_flight=bool(data.get('levelTask')), **args, **({'car_profile': profile} if profile else {}))

    def module_states(self):
        """仅取已订阅的反馈，不运行飞行门禁或改变停车计时。"""
        def get(name):
            try:
                return self.inputs.get(name)
            except RuntimeError:
                return None

        def health(ok, reason='等待新鲜反馈'):
            return ('ok', '反馈正常') if ok else ('warn', reason)

        fcu = get('/mavros/state')
        rc = get('/rc_record/status')
        states = {
            '飞控': health(fcu and fcu.connected, '等待飞控连接'),
            '定位融合': health(get('/fastlio/odom_world') is not None, '等待里程计'),
            'CH6 录包器': health(rc and 'healthy=True' in rc.data and 'rc_valid=True' in rc.data,
                              '请核对录包器和遥控器反馈'),
        }
        mode, duty, distance = get('/winch/state'), get('/winch/duty'), get('/winch/distance')
        if mode is None or duty is None:
            states['绞盘'] = ('warn', '等待模式和写出反馈')
        elif duty.data < 0:
            states['绞盘'] = ('error', '写出失败，请核对设备')
        elif mode.data in AUTOMATIC and (distance is None or not math.isfinite(distance.data)):
            states['绞盘'] = ('warn', '定位保护，已写零' if duty.data == 0 else '定位保护，等待写零')
        else:
            states['绞盘'] = ('ok', 'AUTO' if mode.data in AUTOMATIC else mode.data)
        if not self.fixed:
            try:
                localized = self.inputs.localized()
            except (RuntimeError, ValueError, AttributeError):
                localized = False
            states['重定位'] = health(localized, '等待地图对齐')
            ms = get('/map/status')
            states['场地管理'] = health(ms and base.map_valid(ms), getattr(ms,'why','等待场地状态'))
            states['车机坐标桥'] = health(get('/ugv/twist_map') is not None and get('/ugv/pose_map') is not None)
            status, state = get('/ugv/status'), get('/ugv/state')
            if not status:
                ugv = '等待 ugv_bridge.service 反馈'
            elif not status.ws_connected:
                ugv = '小车车桥未连接'
            elif not status.ugv_alive:
                ugv = '车端 UGV 未启动或反馈过期'
            else:
                ugv = status.why or ('' if state else '等待小车状态')
            states['小车 UGV'] = ('warn', ugv) if ugv else ('ok', state.data)
        return states

    def ground(self, after=0):
        return self.inputs.grounded(after)

    def parked(self):
        if self.fixed:
            return True
        samples = ReadySamples(self.inputs)
        try:
            self._parking(samples)
            return samples.missing is None
        except (RuntimeError, ValueError, TypeError):
            return False

    def _parking(self, samples):
        """先取停车所需的四路样本，缺帧后只能用新数据重新积累停稳时间。"""
        from ugv_bridge.ros_client import xyyaw
        self.ugv_map = self.ugv_floor = self.ugv_pose = self.ugv_state = None
        status, state, pose, odom = (samples.get('/ugv/'+key) for key in ('status','state','pose','odom'))
        if status is not None:
            if self.ugv_gen != status.connection_gen:
                self.rest_since = self.rest_gap = None
                self.ugv_gen = status.connection_gen
            self.ugv_map, self.ugv_floor = status.map_id, status.floor_id
        try:
            if state is not None:
                self.ugv_state = state.data
            if pose is not None:
                self.ugv_pose = xyyaw(pose)
            if status is not None and not (status.ws_connected and status.ugv_alive
                                            and status.pose_fresh and status.odom_fresh):
                raise ValueError('小车连接、定位或轮速失效')
            if state is not None and state.data not in ('IDLE', 'ARRIVED'):
                raise ValueError('小车未空闲')
            if odom is not None:
                v = odom.twist.twist
                if not (math.hypot(v.linear.x, v.linear.y) <= UGV['rest_speed_mps']
                        and abs(v.angular.z) <= UGV['rest_yaw_rate_radps']):
                    raise ValueError('小车未停稳或轮速无效')
        except (RuntimeError, ValueError, TypeError):
            self.rest_since = self.rest_gap = None
            raise
        now = time.monotonic()
        if samples.missing:
            self.rest_since = None
            self.rest_gap = samples.missing.topic
        else:
            if self.rest_since is None:
                self.rest_since = now
            if now-self.rest_since >= UGV['stopped_s']:
                self.rest_gap = None
            elif self.rest_gap:
                samples.missing = FeedbackUnavailable(self.rest_gap, '反馈已恢复，等待重新确认连续停车')
            else:
                raise ValueError('等待连续停车复核')
        return status

    def idle_recorder(self):
        try:
            return 'state=IDLE ' in self.inputs.get('/rc_record/status').data
        except RuntimeError:
            return False

    def winch(self):
        return tuple(self.inputs.get('/winch/'+k).data for k in ('state', 'duty', 'distance'))

    def switch(self, value):
        at = time.monotonic()
        if not self.mode.get_num_connections():
            raise ValueError('绕线器未连接')
        self.mode.publish(value)
        return at

    def confirmed(self, value, after):
        try:
            state, duty, distance = self.winch()
            return (all(self.inputs.latest['/winch/'+k][0] > after for k in ('state','duty'))
                    and (state == 'OFF' and duty == 0 if value == 'OFF'
                         else state in AUTOMATIC and duty >= 0 and math.isfinite(distance)))
        except RuntimeError:
            return False

    def hold(self, duty):
        if not self.manual.get_num_connections():
            raise ValueError('绕线器未连接')
        state, sent, _ = self.winch()
        if state not in ('OFF', 'MANUAL') or sent < 0:
            raise ValueError('手动控线状态或写出反馈失效')
        self.manual.publish(duty)

    def arm_ready(self):
        try:
            base.check_children()
            return (self.ground() and self.parked()
                    and (self.fixed or (self.inputs.localized() and base.map_valid(self.inputs.get('/map/status'))))
                    and self.inputs.get('/mavros/state').mode == 'POSCTL'
                    and self.inputs.get('/uav/state').data == 'IDLE'
                    and self.inputs.get('/uav/ready').data and self.winch()[1] >= 0
                    and all(p.poll() is None for p in self.aux.values()))
        except (RuntimeError, ValueError, KeyError):
            return False

    def ready(self, task=None):
        base.check_children()
        samples = ReadySamples(self.inputs)
        get = samples.get
        if not self.fixed:
            status = self._parking(samples)
        fcu, landed = get('/mavros/state'), get('/mavros/extended_state')
        if ((fcu is not None and (not fcu.connected or fcu.armed))
                or (landed is not None and landed.landed_state != 1)):
            raise ValueError('请确认飞控已连接、着地上锁')
        rc = get('/rc_record/status')
        if rc is not None:
            if 'state=IDLE ' not in rc.data:
                raise ValueError('请先拨低 CH6，等待封包')
            if 'healthy=True' not in rc.data or 'rc_valid=True' not in rc.data:
                raise ValueError('等待录包器和遥控器')
        get('/fastlio/odom_world')
        state, duty, distance = (get('/winch/'+key) for key in ('state','duty','distance'))
        if ((state is not None and state.data not in (*AUTOMATIC, 'OFF'))
                or (duty is not None and duty.data < 0)
                or (distance is not None and not math.isfinite(distance.data))):
            raise ValueError('请核对绕线器及端点')
        if not self.fixed:
            from ugv_bridge.ros_client import check_status
            if status is not None:
                check_status(status, base.site.ugv['map_id'], base.site.ugv['floor_id'])
            site, reloc = get('/map/status'), get('/uav_reloc/status')
            if site is not None and not base.map_valid(site):
                raise ValueError('场地管理失效或版本不符')
            if reloc is not None and not localized(reloc, self.inputs.mapping):
                raise ValueError('等待机端重定位')
            get('/ugv/twist_map')
            get('/ugv/pose_map')
        if task:
            session = self.record.get('rc_session', (None, {}))[1]
            if (session.get('bag_prefix') != task['id'] or session.get('bag_dir') != str(self.trip_directory)
                    or session.get('pending_bag_dir')):
                raise ValueError('等待本趟录包会话回读')
        if task and task['id'] == ROUNDTRIP:
            if ((state is not None and state.data != 'OFF') or (duty is not None and duty.data != 0)):
                raise ValueError('绞盘 OFF 或零输出未确认')
            get('/mavros/local_position/odom')
        elif task and task['automatic']:
            if task['id'] in ROOF_TASKS and not self.prior_ready:
                if 'virtual_walls' in task.get('ugvTrack', {}).get('planning', {}):
                    raise ValueError('几何预检通过，等待 EGO 虚拟墙投影及实时点云')
                raise ValueError('等待本趟 EGO 先验栅格投影完成')
            if 'pace' in task:
                from types import SimpleNamespace
                from tools.uav.inspection_pace import verify_profiles
                from roof_route import controller_config
                site = flight_site(base.site, task['ugvTrack'])
                pace = mn_pace.for_task(task)
                verify_profiles(SimpleNamespace(**pace.follow_config(controller_config(site))), pace, rospy.get_param)
            if 'press_policy' in task.get('ugvTrack', {}).get('planning', {}):
                from four_route import check_long_flight
                track = task['ugvTrack']
                check_long_flight(flight_site(base.site, track), track, self.trip_directory, rospy.get_param)
            if fcu is not None and fcu.mode != 'POSCTL':
                raise ValueError('等待 POSCTL 模式')
            ready, state, odom = get('/uav/ready'), get('/uav/state'), get('/uav/odom')
            if ((ready is not None and not ready.data) or (state is not None and state.data != 'IDLE')
                    or (odom is not None and odom.child_frame_id != 'uav_control')):
                raise ValueError('等待 UAV 就绪')
            ego = get('/uav/_ego/status')
            if ego is not None and ego.data not in ('0', '1', '2', '3', '4', '6'):
                raise ValueError('EGO 处于紧急状态')
            if any(p.poll() is not None for p in self.aux.values()):
                raise ValueError('本趟进程已退出')
            pubs = dict(rosgraph.Master('/warehouse_base').getSystemState()[0])
            if pubs.get('/mavros/setpoint_raw/local') != ['/uav']:
                raise ValueError('飞控输出未独占')
            if self.camera and (not self.camera.snapshot()['ok'] or not set(SERVICES) <= set(rosservice.get_service_list())):
                raise ValueError('等待相机标定、角点流和读码服务')
        if not self.fixed and task and task.get('ugvTrack'):
            self.check_track(task, samples=samples)
        if samples.missing:
            raise samples.missing

    def check_track(self, task, *, preparing=False, samples=None):
        track = task['ugvTrack']
        get = samples.get if samples is not None else self.inputs.get
        status = get('/ugv/status')
        if status is not None and (status.map_id, status.floor_id) != (str(track['map_id']), str(track['floor_id'])):
            raise ValueError('车图或楼层与路线不一致')
        if task['id'] in ROOF_TASKS or task['id'] == ROUNDTRIP:
            from ugv_bridge.ros_client import xyyaw, roof_result
            from map_manager.roof import check_start_heading
            from roof_route import config
            mn = task['id'] in FOUR_TASKS
            receipt = '/ugv/mn_roof_state' if mn else '/ugv/roof_state'
            message = get(receipt)
            if message is not None:
                roof_result(message.data, mn_obstacles=mn)
            raw = get('/ugv/pose')
            if raw is None:
                return  # ready 中统一报告缺帧，不能采用名义起点代替实测。
            pose = xyyaw(raw)
            if preparing and mn:
                return pose  # 下方 corridor.check 用这次实测姿态一并检查进站与固定段
            pnc = config('tools/ugv/pnc.yaml')
            if task['id'] == ROUNDTRIP:
                from map_manager.roundtrip import check_route
                check_route(track, pose, pnc)
            elif task['id'] in FOUR_TASKS:
                from four_route import approach
                approach(track, pose, pnc)
            else:
                check_start_heading(pose, track['points'][0][2], pnc)
            return pose

    def takeover_status(self):
        try:
            state = self.inputs.get('/uav/state').data
            mode, duty, distance = self.winch()
            mode = ('AUTO' if mode in AUTOMATIC and duty >= 0 and math.isfinite(distance)
                    else 'OFF' if mode == 'OFF' and duty == 0 else '待核对')
            return f'无人机 {state} · 绞盘 {mode}'
        except (ValueError, RuntimeError, KeyError):
            return '机端或绞盘反馈待核对'

    def check_ground_winch(self, token=None, *, winding=False):
        from ugv_bridge.ros_client import roof_result
        if (not self.ground() or not self.parked() or self.inputs.get('/mavros/state').mode != 'POSCTL'
                or not self.inputs.localized() or not base.map_valid(self.inputs.get('/map/status'))):
            raise ValueError('地面控线要求 POSCTL、着地上锁、停车及有效定位')
        mode, duty, distance = self.winch()
        if duty < 0 or not math.isfinite(distance) or not (
                mode == 'OFF' and duty == 0 or winding and mode in ('MANUAL', 'OFF')):
            raise ValueError('绞盘模式、写出或端点反馈异常')
        if token is not None:
            # 车轨是一次性命令。用本趟实际发出的路径和新鲜同号到站回执配对。
            path = self.inputs.latest.get('/ugv/mn_roof_path', (None, None))[1]
            expected = 3 if getattr(self, 'continuous_home', False) else 2
            if (path is None or path.header.stamp.to_nsec() != token or len(path.poses) != expected
                    or path.header.frame_id != 'ugv_map'
                    or self.inputs.get('/ugv/state').data != 'ARRIVED'
                    or roof_result(self.inputs.get('/ugv/mn_roof_state').data, token, mn_obstacles=True) != 'ARRIVED'):
                raise ValueError('首站行车指令或到站回执不匹配')
            from ugv_bridge.ros_client import xyyaw
            if not all(math.isclose(x, y, rel_tol=0, abs_tol=1e-12)
                       for x, y in zip(xyyaw(path.poses[-1]), self.home_goal)):
                raise ValueError('首站车轨目标不符')

    def zero_manual(self):
        self.manual.publish(0)

    def stop_motion(self):
        failed = []
        for name, pub in self.brakes.items():
            try:
                pub.publish(Empty())
            except Exception as exc:
                failed.append(f'{name} 停止请求失败 {exc}')
        if failed:
            raise RuntimeError('，'.join(failed))

    def recorder(self, directory, prefix):
        response = rospy.ServiceProxy('/recorder/set_session', SetRecorderSession)(str(directory), prefix)
        if (not response.success or response.deferred or response.active_bag_prefix != prefix or
                response.active_bag_dir != str(directory)):
            raise ValueError('录包会话尚未切换')

    @validation_reads()
    def prepare(self, task, folder):
        self.ready()
        names = set(rosnode.get_node_names())
        busy = names & {'/uav', '/uav_simple', '/uav_ego', '/offboard_gateway',
                        '/mission_test7', '/mission_mn_follow', '/mission_mn_roundtrip', *('/mission_'+key[4:] for key in FOUR_TASKS), '/ov13855_cam',
                        '/ov13855_full_cam', '/barcode_reader_camera', '/ov13855_apriltag_vision_node'}
        if busy or dict(rosgraph.Master('/warehouse_base').getSystemState()[0]).get('/mavros/setpoint_raw/local'):
            raise ValueError('外部节点占用，请先结束外部会话')
        pace = mn_pace.for_task(task)
        self.continuous_home = pace.motion or bool(task.get('ugvTrack', {}).get('home_profile'))
        self.recorder(folder, task['id'])
        self.trip_directory = folder
        if not task['automatic'] or task['id'] == ROUNDTRIP:
            return
        site = flight_site(base.site, task['ugvTrack']) if task['id'] in FOUR_TASKS else base.site
        prior = site.verify_map(base.mapping, navigation=True)
        walls = site.uav.get('virtual_walls')
        if walls:
            if rospy.get_param('/map_manager/virtual_walls_active_sha256', '') != walls['sha256']:
                raise ValueError('底座虚拟墙版本不一致')
        if task.get('ugvTrack'):
            start = self.check_track(task, preparing=True)
        extra = []
        if pace.mode != 'standard':
            extra += ['mn_pace:='+pace.mode, 'uav_speed_level:='+str(pace.uav_level),
                      'velocity_only:='+str(pace.velocity_only).lower()]
        if task['id'] in FOUR_TASKS:
            self.home_goal = task['ugvTrack']['points'][1]
            self.brakes = {k: rospy.Publisher('/'+k+'/stop', Empty, queue_size=1)
                           for k in ('ugv', 'uav')}
        if task['id'] in ROOF_TASKS:
            from roof_route import Corridor
            from four_route import FourCorridor
            kind = FourCorridor if task['id'] in FOUR_TASKS else Corridor
            corridor = kind(site, task['ugvTrack'], prior)
            corridor.check(start)
            path = folder/'uav.yaml'
            path.write_text(yaml.safe_dump(pace.follow_config(corridor.cfg) if pace.ugv_level else corridor.cfg))
            extra.append('config:='+str(path))
            plan = task['ugvTrack'].get('planning', {})
            if 'nav_radius_m' in plan:
                extra.extend(['radius:='+str(plan['nav_radius_m']), 'half_height:='+str(plan['nav_half_height_m'])])
            if 'ego_ceil_z_m' in plan:
                extra.append('ego_ceil_z:='+str(plan['ego_ceil_z_m']))
            if 'ego_size_x_m' in plan:
                extra.append('ego_size_x:='+str(plan['ego_size_x_m']))
                backend = plan.get('map_backend', 'column')
                extra.append('column_inflation:=true' if backend == 'column' else 'incremental:=true')
                if backend == 'rolling':
                    extra.append('rolling:=true')
                if 'ego_center_x_m' in plan:
                    extra.append('ego_center_x:='+str(plan['ego_center_x_m']))
            if 'ego_size_y_m' in plan:
                extra.append('ego_size_y:='+str(plan['ego_size_y_m']))
            self.prior_ready = False
            self.prior_sub = rospy.Subscriber('/uav_ego/grid_map/prior_ready', Bool,
                lambda m: setattr(self, 'prior_ready', m.data), queue_size=1)
        self.observer.start(task['id'], folder, base.mapping, site=base.site)
        self.out = (folder/'modules.log').open('ab')
        def launch(name, *args):
            self.aux[name] = subprocess.Popen(['roslaunch', '--wait', 'tools/uav/'+name+'.launch', *args], env=dict(trip_environment(task), ORANGE_TRIP_FOLDER=str(folder), ORANGE_EGO_TASK=task["id"]),
                stdout=self.out, stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL, start_new_session=True)
        if task['id'] in SCAN:
            self.camera = CameraScanTelemetry()
            launch('tether_scan_camera', 'pose_topic:=/uav/_scan/pose')
        if walls:
            extra.extend(['virtual_walls_file:='+str(prior), 'virtual_walls_sha256:='+walls['sha256'],
                          'virtual_map_sha256:='+site.uav['map_sha256']])
        launch('uav', 'map_dir:='+str(base.mapping), 'prior_grid_file:='+('' if walls else str(getattr(prior, 'path', prior))), 'enable_output:=true',
               'relative_follow:='+('true' if task['id'] in (SCAN | ROOF_TASKS) else 'false'), *extra)
        if captures_photos(task):
            # 可选的拍照进程不加入飞行就绪和解锁检查，也不启动扫码链路。
            self.photos = PhotoTrip(folder, task['stops'])
            self.photos.start(self.out)

    def execute(self, task, folder, *, request_id=None):
        if not task['automatic']:
            return None
        with (folder/'nav_test.log').open('ab') as log:
            return subprocess.Popen([sys.executable, '-uB', str(ROOT/'tools/warehouse_monitor/trip_entry.py'), task['id']],
                env=dict(trip_environment(task), ORANGE_TRIP_FOLDER=str(folder), ORANGE_BASE_SESSION=base.owner,
                         ORANGE_TRIP_ID=request_id or '', ORANGE_TASK_REVISION=task['revision'],
                         ORANGE_IMPORT_DIGEST=task.get('importDigest', ''),
                         ORANGE_LEVEL_EV='1' if task.get('levelEv') else '0',
                         ORANGE_STATION_POLICY=json.dumps(task.get('stationPolicy')),
                         ORANGE_CAPTURE_PHOTOS='1' if captures_photos(task) else '0',
                         ORANGE_SITE=base.site.site_id, ORANGE_ROUTE_REVISION=task['routeRevision']), stdin=subprocess.DEVNULL,
                stdout=log, stderr=subprocess.STDOUT, start_new_session=True)

    def evidence(self, folder, task):
        evidence = inspect_trip_bags(folder, task['id'], False, health=recorder_snapshot(self.record.copy(), time.monotonic()))
        evidence.update(paired=False, ugvDetail='未提供独立车包')
        return evidence

    def release(self):
        for pub in getattr(self, 'brakes', {}).values():
            pub.unregister()
        self.brakes = {}
        if getattr(self, 'prior_sub', None):
            self.prior_sub.unregister()
            self.prior_sub = None
        self.observer.close()
        if self.camera:
            self.camera.close()
            self.camera = None
        if self.photos:
            if self.photos.driver:
                self.aux['point_camera'] = self.photos.driver
            self.photos = None
        for p in self.aux.values():
            if p.poll() is None:
                p.send_signal(signal.SIGINT)
        for p in self.aux.values():
            p.wait(timeout=30)
        self.aux.clear()
        if self.out:
            self.out.close()
            self.out = None
        if self.trip_directory:
            self.recorder(Path.home()/'test_data/bags', 'manual' if self.fixed else 'manual_ugv')
            self.trip_directory = None

    def close(self):
        self.observer.close()
        return base.cleanup()
