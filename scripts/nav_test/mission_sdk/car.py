"""L3 CarSkill & CarMotionClient: resident car_motion orchestration, heartbeat lease and roof geometry."""
from orange_gates import LIMITS, DIGEST
from orange_gates.policy import PNC_ERROR_CODES, policy_matches
from orange_gates.events import ClearanceStop, fault_event, measurement
import json
import math
import sys
import threading
import time
import uuid
from pathlib import Path

import numpy as np
import rospy
from std_msgs.msg import String
from std_srvs.srv import Trigger

_NT_DIR = str(Path(__file__).resolve().parents[1])
if _NT_DIR not in sys.path:
    sys.path.insert(0, _NT_DIR)

from drone_navigation.core import heading  # noqa: E402
from tether_m65 import TripError, rotate, wrap  # noqa: E402
from vertical_profile import MAP, TETHER_SCAN_SYNC, TETHER_TRACK  # noqa: E402

from .runtime import CarControlFault, MissionAbort  # noqa: E402

CAR_STATUS_MAX_AGE = LIMITS['car']['status_age_s']
HEARTBEAT_PERIOD_S = LIMITS['car']['heartbeat_period_s']
DEFAULT_HEARTBEAT_TIMEOUT_S = LIMITS['car']['heartbeat_timeout_s']


class TrackNotReady(MissionAbort):
    """An explicit refusal cannot authorize another movement or a landing."""

    def __init__(self, reason, code='0860'):
        super().__init__(reason)
        self.code = code


class CarStatusError(TripError):
    def __init__(self, reason, code):
        super().__init__(reason)
        self.code = code


class CarProblem(str):
    def __new__(cls, error):
        result = super().__new__(cls, str(error))
        result.code = getattr(error, 'code', '0133')
        return result


class CarMotionClient:
    """L3 ROS client talking to resident /car_motion/{plan_check,go_to,stop,status,heartbeat}."""

    def __init__(self, heartbeat_timeout_s=DEFAULT_HEARTBEAT_TIMEOUT_S, *, task_id='tether_test2',
                 expected_map_id=None, prepared_motion=False):
        import actionlib
        from car_motion.msg import GoToAction, GoToGoal
        from car_motion.srv import PlanCheck

        self._GoToGoal = GoToGoal
        self.task_id = str(task_id or 'mission')
        self.expected_pnc_mode = None
        self.heartbeat_timeout_s = float(heartbeat_timeout_s)
        self.expected_map_id = None if expected_map_id is None else str(expected_map_id)
        if self.expected_map_id is not None:
            msg = rospy.wait_for_message('/car_motion/status', String, timeout=5.0)
            status = json.loads(msg.data)
            self._check_map_id(status)
            if not policy_matches(status):
                raise TripError('car_motion 错误码版本不一致，请在地面重新加载')
            if status.get('thresholds_sha256') != DIGEST:
                raise TripError('小车与任务门限配置不一致，请在地面重载底座')
        self.lease_id = '%s-%s' % (self.task_id, uuid.uuid4().hex[:12])
        self._lease_root, self._lease_seq = self.lease_id, 0
        self.lock = threading.RLock()
        self.status = None
        self.status_at = 0.0
        self._status_stamp = 0.
        self.start = None
        self.goal = None
        self.sent = False
        self.arrived = False
        self.parked = None
        self.report = {}
        self._last_distance = 1.0
        self._stop_hb = threading.Event()
        self._hb_enabled = False
        self.on_track_warning = None

        self._hb_pub = rospy.Publisher('/car_motion/heartbeat', String, queue_size=4)
        self._status_sub = rospy.Subscriber(
            '/car_motion/status', String, self._on_status, queue_size=5, tcp_nodelay=True
        )
        service_wait = LIMITS['readiness']['service_wait_s']
        rospy.wait_for_service('/car_motion/plan_check', timeout=service_wait)
        rospy.wait_for_service('/car_motion/stop', timeout=service_wait)
        self._plan_srv = rospy.ServiceProxy('/car_motion/plan_check', PlanCheck)
        self._stop_srv = rospy.ServiceProxy('/car_motion/stop', Trigger)
        action_name = '/car_motion/execute_prepared' if prepared_motion else '/car_motion/go_to'
        self._action = actionlib.SimpleActionClient(action_name, GoToAction)
        if not self._action.wait_for_server(rospy.Duration(service_wait)):
            raise TripError('等待 %s Action Server 超时' % action_name)
        if prepared_motion:
            from car_motion.srv import PrepareMotion
            rospy.wait_for_service('/car_motion/prepare_motion', timeout=service_wait)
            self.prepare_motion = rospy.ServiceProxy('/car_motion/prepare_motion', PrepareMotion)

        self._hb_thread = threading.Thread(target=self._heartbeat_loop, name='car-motion-hb', daemon=True)
        self._hb_thread.start()

    @property
    def _scan_client(self):
        return getattr(self, 'task_id', None) in (TETHER_SCAN_SYNC, TETHER_SCAN_SYNC + '_car')

    def _on_status(self, msg):
        received = time.monotonic()
        try:
            data = json.loads(msg.data)
        except ValueError:
            return
        if not isinstance(data, dict):
            return
        with self.lock:
            self.policy_mismatch = not policy_matches(data)
            if self.policy_mismatch:
                self.status = None
                return
            if self._scan_client:
                from car_motion.lease_time import source_age
                stamp = data.get('stamp')
                if source_age(stamp, rospy.Time.now().to_sec(), self._status_stamp) is None:
                    return
                self._status_stamp = stamp
            self.status = data
            self.status_at = received

    def _heartbeat_loop(self):
        while not self._stop_hb.wait(HEARTBEAT_PERIOD_S):
            if rospy.is_shutdown():
                return
            with self.lock:
                active = self._hb_enabled
            if active:
                payload = json.dumps(dict(
                    lease_id=self.lease_id,
                    task_id=self.task_id,
                    stamp=time.time(),
                ))
                try:
                    self._hb_pub.publish(String(data=payload))
                except rospy.ROSException:
                    return

    def _fresh_status(self):
        with self.lock:
            if getattr(self, 'policy_mismatch', False):
                raise TripError('car_motion 错误码版本不一致，请在地面重新加载')
            if self.status is None:
                raise TripError('car_motion 状态缺失或过期')
            received_age = time.monotonic() - self.status_at
            if received_age > CAR_STATUS_MAX_AGE:
                raise TripError('car_motion 状态缺失或过期')
            if self._scan_client:
                from car_motion.lease_time import status_age
                age = status_age(self.status, rospy.Time.now().to_sec(), received_age)
                if age is None:
                    raise CarStatusError('扫码车位状态源时间戳或接收时间过期', '0134')
                if self.status.get('lease_active') and self.status.get('lease_id') == self.lease_id:
                    lease_age = self.status.get('lease_age_s')
                    if type(lease_age) not in (int, float) or not 0 <= lease_age <= self.heartbeat_timeout_s - age:
                        raise CarStatusError('扫码车位租约心跳已过期（租约龄期 %s s，状态龄期 %.3f s，有效期 %g s）'
                                        % (lease_age, age, self.heartbeat_timeout_s), '0135')
            return dict(self.status)

    def _check_map_id(self, st):
        if self.expected_map_id is not None and str(st.get('map_id', '')) != self.expected_map_id:
            raise TripError('M65 地图 ID %s 与本趟标定 ID %s 不符' % (st.get('map_id'), self.expected_map_id))

    def landing_allowed(self):
        st = self._fresh_status()
        if st.get('error'):
            raise TripError('M65 故障，禁止自动下降：%s' % st['error'])
        if getattr(self, 'task_id', None) in (TETHER_TRACK, TETHER_TRACK + '_car'):
            if (st.get('track_phase') != 'track_lap' or st.get('lap_owner') != self.lease_id
                    or not st.get('lap_complete') or st.get('state') != 'STOPPED'
                    or not st.get('stopped') or not st.get('stop_confirmed')):
                raise TripError('尚未确认本趟在 Q、P 依次停稳，禁止自动下降')
        if self._scan_client and (st.get('lease_id') != self.lease_id or st.get('lease_active') is not True
                                  or st.get('track_phase') != 'scan_transfer' or st.get('state') != 'STOPPED'
                                  or st.get('path_backend') != 'orange' or st.get('scan_complete') is not True
                                  or not st.get('stopped') or not st.get('stop_confirmed')):
            raise TripError('未确认本趟 P2 租约和停车状态，禁止自动下降')
        if st.get('state') == 'STOP_UNCONFIRMED' or st.get('allow_landing') is not True:
            raise TripError('小车停车未确认（state=%s），禁止自动下降' % st.get('state'))
        self._check_map_id(st)
        return True

    def stopped(self):
        st = self._fresh_status()
        return bool(st.get('stopped')) and st.get('state') != 'STOP_UNCONFIRMED'

    def check(self):
        st = self._fresh_status()
        if getattr(self, 'start', None) is not None and st.get('online') and not st.get('pnc_fault'):
            age = st.get('pose_gap_s')
            limit = LIMITS['localization']['odom_timeout_s']
            if isinstance(age, (int, float)) and age > limit:
                raise CarControlFault(fault_event('0102', '小车有效定位断流', 'car_motion', 'L02', None,
                                      [measurement('pose_gap', '小车定位间隔', age, limit, 's')]))
            if st.get('localized') is False:
                raise CarControlFault(fault_event('0118', '小车主定位失效', 'car_motion', 'L05', None))
        if st.get('state') == 'STOP_UNCONFIRMED':
            raise TripError('小车停车未确认（STOP_UNCONFIRMED），禁止继续任务与自动下降')
        if st.get('error'):
            # Status can arrive before the Action result while the node verifies its stop.
            fault = st.get('pnc_fault')
            if (isinstance(fault, dict) and fault.get('node') == 'car_motion'
                    and policy_matches(fault) and fault.get('code') in PNC_ERROR_CODES and fault.get('reason')
                    and st.get('track_phase') in ('track_lap', 'scan_transfer') and st.get('lease_active') is True
                    and self.lease_id and st.get('lease_id') == self.lease_id):
                raise CarControlFault(fault)
            hit = st.get('waiting_clearance_hit')
            if (isinstance(hit, dict) and hit and st.get('lease_active') is True
                    and st.get('track_phase') in ('track_lap', 'scan_transfer') and st.get('lease_id') == self.lease_id):
                raise ClearanceStop(st['error'], report=dict(hit=hit, lease_id=self.lease_id, stage='waiting'))
            raise TripError('M65 故障：%s' % st['error'])
        if not st.get('online'):
            raise TripError('car_motion 与 M65 连接中断：%s' % st.get('reason', ''))
        if not st.get('map_ok'):
            raise TripError('M65 地图未就绪或 ID 不符：%s' % st.get('reason', ''))
        self._check_map_id(st)
        if not st.get('localized'):
            raise TripError('M65 定位未就绪')
        pose = st.get('pose_xyyaw')
        if not pose or len(pose) != 3:
            raise TripError('M65 位姿缺失或过期')
        return np.array(pose, dtype=float)

    def require_drive_mode(self):
        st = self._fresh_status()
        if not st.get('drive_mode_ok'):
            raise TripError('预检不通过：M65 电机锁未关闭或状态异常')

    def capture(self, distance):
        self._last_distance = float(distance)
        self.require_drive_mode()
        pose = self.check()
        if not self.stopped():
            raise TripError('起始车姿及 /raw_odom 尚未连续停稳 %g s' % LIMITS['car']['stopped_s'])
        self.start = pose.copy()
        return pose.copy()

    def checked_plan(self, guard, *, preflight, distance=None, capture_start=True):
        guard()
        dist = float(self._last_distance if distance is None else distance)
        self._last_distance = dist
        resp = self._plan_srv(
            distance=dist,
            capture_start=bool(capture_start),
            require_drive_mode=True,
            stage='preflight' if preflight else 'navigation',
        )
        if not resp.success:
            raise TripError(resp.message or 'car_motion 路径或净空校验失败')
        self.start = np.array(resp.start_xyyaw, dtype=float)
        self.goal = np.array(resp.goal_xyyaw, dtype=float)
        try:
            self.report.update(json.loads(resp.report_json))
        except ValueError:
            pass
        return self.start

    def next_lease(self):
        # A preparation for the start, a preview and an airborne lap are distinct.
        with self.lock:
            if self.sent and not self.arrived:
                raise TripError('上一段小车运动尚未结束')
            self._hb_enabled = False
            self._lease_seq += 1
            self.lease_id = '%s#%d' % (self._lease_root, self._lease_seq)
            self.sent = self.arrived = False
            self.parked = None
            self.report = {}
            return self.lease_id

    def start_heartbeat(self):
        with self.lock:
            self._hb_enabled = True
        self._hb_pub.publish(String(data=json.dumps(dict(
            lease_id=self.lease_id, task_id=self.task_id, stamp=time.time(),
        ))))

    def navigate(self, guard, *, distance=None, approach=False):
        dist = float(self._last_distance if distance is None else distance)
        self._last_distance = dist
        guard()
        with self.lock:
            self.sent = True
            self.arrived = False
            self.parked = None
        self.start_heartbeat()
        goal = self._GoToGoal(
            distance=dist,
            heartbeat_timeout_s=self.heartbeat_timeout_s,
            lease_id=self.lease_id,
        )
        self._action.send_goal(goal)
        keep_lease = False
        try:
            while not rospy.is_shutdown():
                guard()
                if self._action.wait_for_result(rospy.Duration(0.05)):
                    break
            result = self._action.get_result()
            if result is None:
                if self._scan_client:
                    raise TrackNotReady('car_motion go_to 未返回结果', '0873')
                raise TripError('car_motion go_to 未返回结果')
            try:
                payload = json.loads(result.report_json)
                if ('pnc_fault' in payload or 'lease_fault' in payload) and not policy_matches(payload):
                    raise TripError('car_motion 动作回执的错误码版本不一致')
                if not policy_matches(payload):
                    payload.pop('warnings', None)
                self.report.update(payload)
            except ValueError:
                pass
            if getattr(result, 'state', '') == 'CAR_CLEARANCE_STOP':
                event = self.report.get('clearance_stop', {})
                if event.get('lease_id') != self.lease_id:
                    raise TripError('停车结果的租约不匹配')
                raise ClearanceStop(result.message, event.get('confirmed') is True, event)
            if not result.success:
                lost = self.report.get('lease_fault') or {}
                if lost.get('lease_id') == self.lease_id and policy_matches(lost) and lost.get('code') == '0306':
                    raise CarControlFault(lost)
                fault = self.report.get('pnc_fault') or {}
                if (self.report.get('pnc_lease') == self.lease_id and policy_matches(fault) and fault.get('code') in PNC_ERROR_CODES
                        and self.report.get('mode') in ('track_lap', 'scan_transfer') and fault.get('node') == 'car_motion'):
                    raise CarControlFault(fault)
                reason = result.message or ('car_motion 导航失败（%s）' % result.state)
                if self._scan_client or getattr(self, 'task_id', '') in (TETHER_TRACK, TETHER_TRACK + '_car'):
                    raise TrackNotReady(reason)
                raise TripError(reason)
            mode = self.report.get('mode')
            scan = mode in ('scan_start', 'scan_transfer')
            if self._scan_client:
                from car_motion import scan_track
                if (mode != ('scan_start' if approach else 'scan_transfer')
                        or self.report.get('track_id') != scan_track.TRACK_ID
                        or self.report.get('pnc_mode') != self.expected_pnc_mode
                        or self.report.get('path_backend') != ('vendor' if approach else 'orange')):
                    raise TrackNotReady('本趟扫码路线或控制器回执不符', '0337')
                if not approach:
                    legs = self.report.get('legs') or []
                    if len(legs) != 1 or legs[0].get('name') != 'P1P2':
                        raise TrackNotReady('本趟 OrangePNC 转场段身份不匹配', '0337')
                    if legs[0].get('path_echo') is not True:
                        raise TrackNotReady('本趟 OrangePNC 转场回显缺失', '0334')
                    if legs[0].get('pnc_state') != 'ARRIVED':
                        raise TrackNotReady('本趟 OrangePNC 转场到站证据缺失', '0335')
            self.parked = np.array(result.parked_xyyaw, dtype=float)
            if self._scan_client and (self.parked.shape != (3,) or not np.isfinite(self.parked).all()):
                raise TrackNotReady('停车回执位姿无效', '0336')
            if self._scan_client or mode in ('track_start', 'track_lap'):
                self._await_track_stop(guard, mode)
                keep_lease = self._scan_client
                self.arrived = True
                return self.parked.copy()
            self.arrived = True
            # Wait briefly for /car_motion/status topic to catch up with the Action result.
            deadline = time.monotonic() + LIMITS['car']['action_sync_s']
            while time.monotonic() < deadline:
                st = self._fresh_status()
                if st.get('state') == 'STOP_UNCONFIRMED':
                    break
                if scan and (st.get('lease_active') is not True or st.get('lease_id') != self.lease_id
                             or st.get('track_phase') != mode or st.get('state') != 'STOPPED'):
                    time.sleep(.02)
                    continue
                if approach:
                    if (st.get('track_phase') == ('scan_start' if scan else 'track_start') and st.get('state') == 'STOPPED'
                            and st.get('stopped') and st.get('stop_confirmed')):
                        self.check()
                        guard()
                        keep_lease = scan
                        return self.parked.copy()
                elif st.get('allow_landing') is True:
                    break
                time.sleep(0.02)
            else:
                if scan:
                    raise TripError('扫码车位停车状态或本趟租约未确认')
            if approach:
                raise TripError('归位后停车状态未确认')
            self.landing_allowed()
            keep_lease = scan
            return self.parked.copy()
        except (ClearanceStop, CarControlFault):
            # The node already executed the stop. Cancellation must not overwrite its result.
            raise
        except BaseException:
            try:
                self._action.cancel_goal()
            except Exception:
                pass
            raise
        finally:
            with self.lock:
                # A guard may cancel before the action returns its report. Keep only this lease's counters.
                status = self.status or {}
                if (status.get('warnings') and status.get('lease_id') == self.lease_id
                        and not self.report.get('warnings')):
                    self.report['warnings'] = status['warnings']
                self._hb_enabled = keep_lease

    def _await_track_stop(self, guard, mode):
        # An action result and the status topic can arrive in either order.
        # Until both agree, keep supervision active without sending a new goal.
        started = time.monotonic()
        limit = LIMITS['car']['action_sync_s']
        while True:
            guard()
            try:
                st = self._fresh_status()
                same_trip = True
                if mode in ('scan_start', 'scan_transfer'):
                    from car_motion import scan_track
                    same_trip = (st.get('lease_active') is True and st.get('lease_id') == self.lease_id
                                 and st.get('track_id') == scan_track.TRACK_ID)
                    if st.get('state') in ('STOP_UNCONFIRMED', 'FAULT') or st.get('error'):
                        raise TrackNotReady(st.get('error') or '停车未确认')
                if (same_trip and st.get('track_phase') == mode and st.get('state') == 'STOPPED'
                        and st.get('stopped') and st.get('stop_confirmed')):
                    self.check()
                    if mode in ('track_lap', 'scan_transfer'):
                        self.landing_allowed()
                    return
                why = '本趟停车状态未确认'
            except TripError as exc:
                why = str(exc)
            elapsed = time.monotonic() - started
            if elapsed >= limit and getattr(self, 'on_track_warning', None):
                self.on_track_warning('0874', why, source='M27', metric='action_sync', actual=elapsed, limit=limit, unit='s')
            time.sleep(.02)

    def stop_and_verify(self):
        with self.lock:
            self._hb_enabled = False
        try:
            self._action.cancel_all_goals()
        except Exception:
            pass
        try:
            resp = self._stop_srv()
            return resp.message or ('已发 /navi_stop，已复核停车' if resp.success else '停车未确认，请现场急停并复核')
        except Exception as exc:
            return '停车未确认，调用 /car_motion/stop 失败：%s' % exc

    def close(self):
        with self.lock:
            self._hb_enabled = False
        self._stop_hb.set()
        try:
            self._status_sub.unregister()
        except Exception:
            pass
        if self._hb_thread.is_alive():
            self._hb_thread.join(timeout=1.0)


def compute_target_above_car(car_from_odom, roof_offset_car_xy, home_z, height, car_xyyaw):
    """Reconstruct drone_odom hover point directly above the car roof, accounting for map tilt."""
    xy = rotate(roof_offset_car_xy, car_xyyaw[2]) + car_xyyaw[:2]
    tf = car_from_odom
    ground_xy = np.linalg.solve(tf[:2, :2], xy - tf[:2, 3] - tf[:2, 2] * home_z)
    return np.r_[ground_xy, home_z + height]


class CarSkill:
    """Composable L3 skill wrapping car_motion (or legacy CarTrip) plus car/drone roof geometry."""

    def __init__(self, backend, site):
        self.backend = backend
        self.site = site or {}
        self.car_from_odom = None
        self.roof_offset = None
        self.roof_yaw_offset = None

    @classmethod
    def from_base(cls, frames_path, *, heartbeat_timeout_s=DEFAULT_HEARTBEAT_TIMEOUT_S,
                  task_id='mission', map_name=MAP, prepared_motion=False):
        from car_bridge import calib
        site = calib.load(frames_path)
        if map_name and (site.get('drone_map') != map_name or site.get('map_car') is None):
            raise ValueError('车机地图标定不匹配')
        client = CarMotionClient(heartbeat_timeout_s=heartbeat_timeout_s, task_id=task_id,
                                 expected_map_id=site['car_map_id'], prepared_motion=prepared_motion)
        return cls(client, site)

    @classmethod
    def from_legacy(cls, frames_path, *, open_fn=None):
        if open_fn is None:
            from tether_test2_entry import open_trip
            open_fn = open_trip
        backend, site = open_fn(frames_path)
        return cls(backend, site)

    @property
    def report(self):
        return self.backend.report

    @property
    def sent(self):
        return bool(getattr(self.backend, 'sent', False))

    @property
    def arrived(self):
        return bool(getattr(self.backend, 'arrived', False))

    @property
    def parked(self):
        return getattr(self.backend, 'parked', None)

    def problem(self, *, require_stopped_before_start=True):
        try:
            with self.backend.lock:
                self.backend.check()
                if require_stopped_before_start and self.backend.start is None and not self.backend.stopped():
                    return '等待 M65 连续静止 %g s' % LIMITS['car']['stopped_s']
        except TripError as error:
            return CarProblem(error)
        return ''

    def check(self):
        try:
            return self.backend.check()
        except TripError as error:
            raise MissionAbort(str(error)) from error

    def stopped(self):
        try:
            return self.backend.stopped()
        except TripError as error:
            raise MissionAbort(str(error)) from error

    def require_drive_mode(self):
        try:
            self.backend.require_drive_mode()
        except TripError as error:
            raise MissionAbort(str(error)) from error

    def capture(self, distance):
        try:
            return self.backend.capture(distance)
        except TripError as error:
            raise MissionAbort(str(error)) from error

    def plan_check(self, guard, *, preflight=True, distance=None):
        try:
            if distance is not None and isinstance(self.backend, CarMotionClient):
                return self.backend.checked_plan(guard, preflight=preflight, distance=distance)
            return self.backend.checked_plan(guard, preflight=preflight)
        except TripError as error:
            raise MissionAbort(str(error)) from error

    def go_to(self, guard, *, distance=None):
        try:
            if distance is not None and isinstance(self.backend, CarMotionClient):
                return self.backend.navigate(guard, distance=distance)
            return self.backend.navigate(guard)
        except TripError as error:
            raise MissionAbort(str(error)) from error

    def landing_allowed(self):
        if hasattr(self.backend, 'landing_allowed'):
            try:
                return self.backend.landing_allowed()
            except TripError as error:
                raise MissionAbort(str(error)) from error
        return True

    def stop_and_verify(self):
        return self.backend.stop_and_verify()

    def bind_drone_frame(self, reference_rt):
        r, t = reference_rt
        drone_from_odom = np.eye(4)
        drone_from_odom[:3, :3], drone_from_odom[:3, 3] = r, t
        self.car_from_odom = self.site['car_drone'] @ drone_from_odom
        return self.car_from_odom

    def capture_roof_offset(self, home_odom, home_yaw_odom, car_xyyaw, *, max_yaw_diff_deg=LIMITS['follow']['initial_yaw_deg'], warn=None):
        if self.car_from_odom is None:
            raise MissionAbort('尚未绑定车机坐标系')
        body = self.car_from_odom @ np.r_[home_odom, 1.0]
        car_yaw = heading(self.car_from_odom[:3, :3], home_yaw_odom)
        yaw_offset = wrap(car_yaw - car_xyyaw[2])
        if max_yaw_diff_deg is not None and abs(yaw_offset) > math.radians(max_yaw_diff_deg):
            reason = '车机起飞航向不一致（超过 %g°）' % max_yaw_diff_deg
            if warn:
                warn('0830', reason, source='F01', metric='initial_yaw', actual=math.degrees(abs(yaw_offset)),
                     limit=max_yaw_diff_deg, unit='°')
            else:
                raise MissionAbort(reason)
        self.roof_yaw_offset = yaw_offset
        self.roof_offset = rotate(body[:2] - car_xyyaw[:2], -car_xyyaw[2])
        return self.roof_offset.copy()

    def forward_goal_odom(self, base_odom, car_xyyaw, distance, height_offset):
        if self.car_from_odom is None:
            raise MissionAbort('尚未绑定车机坐标系')
        forward_yaw = heading(self.car_from_odom[:3, :3].T, car_xyyaw[2])
        forward_xy = rotate([float(distance), 0.0], forward_yaw)
        return np.asarray(base_odom, dtype=float) + np.r_[forward_xy, float(height_offset)]

    def target_above(self, car_xyyaw, home_z, height, *, roof_offset=None):
        offset = self.roof_offset if roof_offset is None else roof_offset
        return compute_target_above_car(self.car_from_odom, offset, home_z, height, car_xyyaw)

    def close(self):
        self.backend.close()
