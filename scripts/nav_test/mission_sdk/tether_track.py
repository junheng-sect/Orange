"""Pilot-armed, single-lap follow mission on the surveyed M65 track."""
from orange_gates import LIMITS, snapshot
from orange_gates.policy import ERROR_POLICY_VERSION
from orange_gates.events import (ClearanceStop, WarnTracker, build_fault_summary, clearance_event,
                                 format_error, format_warning, record_state)
from functools import partial
import json
import math
import time

import numpy as np
import rospy
from std_msgs.msg import String

from car_motion import track
from drone_navigation.core import BoundaryError, wrap
from nav_forward import path_of
from vertical_profile import MAX_MAP_Z, TETHER_SCAN_SYNC, TETHER_TRACK, flight_pnc_ready
from .car import TrackNotReady
from .roof_follow import TRACK_SAMPLE_COLUMNS, odom_heading
from .runtime import CarControlFault, MissionAbort, say
from .tether_sync import TetherSyncMission


def prepare_track(car, mode, call, *, route=track):
    """Prepare one stage. Never execute a ticket from another stage or preview."""
    backend = car.backend
    lease_id = backend.next_lease()
    if mode != 'track_start':
        backend.start_heartbeat()
    reply = call('prepare_motion', backend.prepare_motion, mode=mode, distance=route.LENGTH,
                 lease_id=lease_id)
    if not reply.success:
        try:
            refused = json.loads(getattr(reply, 'report_json', '') or '{}')
        except (ValueError, TypeError):
            refused = None
        if (isinstance(refused, dict) and refused.get('mode') == mode and refused.get('lease_id') == lease_id
                and isinstance(refused.get('clearance_hit'), dict) and refused['clearance_hit']):
            raise ClearanceStop(reply.message, report=dict(hit=refused['clearance_hit'], lease_id=lease_id, stage=mode))
        raise TrackNotReady(reply.message)
    report = json.loads(reply.report_json)
    start = np.asarray(reply.start_xyyaw, float)
    goal = np.asarray(reply.goal_xyyaw, float)
    path = np.asarray(report['plan_xyyaw'], float)
    at_goal = route.at_end if mode == 'scan_transfer' else route.at_start
    if (report.get('mode') != mode or report.get('track_id') != route.TRACK_ID
            or start.shape != (3,) or not np.isfinite(start).all()
            or goal.shape != (3,) or not np.isfinite(goal).all() or not at_goal(goal)
            or path.ndim != 2 or path.shape[1] != 3 or len(path) < 2 or not np.isfinite(path).all()
            or (mode != 'scan_transfer' and report.get('already_at_start') is not route.at_start(start))):
        raise TrackNotReady('小车预检结果与固定路线不匹配')
    from car_motion.orange_path import CAR_MODES, FLIGHT_MODES, VERSION
    pnc_mode = report.get('pnc_mode')
    task = getattr(backend, 'task_id', None)
    unloaded = task in (TETHER_TRACK + '_car', TETHER_SCAN_SYNC + '_car')
    if (report.get('path_backend') != ('vendor' if mode in ('track_start', 'scan_start') else 'orange')
            or pnc_mode not in (CAR_MODES if unloaded else FLIGHT_MODES)
            or report.get('laser_only') is not (pnc_mode in ('laser', 'car'))
            or getattr(backend, 'expected_pnc_mode', None) not in (None, pnc_mode)):
        raise TrackNotReady('OrangePNC 未确认或传感器模式不符')
    if report.get('pnc_version') != VERSION:
        raise TrackNotReady('OrangePNC 车端版本与固定路线任务不符')
    backend.expected_pnc_mode = pnc_mode
    if mode in ('track_lap', 'scan_transfer') and (
            (mode == 'track_lap' and not route.at_start(start)) or not np.array_equal(path, route.POINTS)):
        raise TrackNotReady('固定路线预检起点或轨迹不符')
    return start, report


def release_parked_lap(car, call):
    reply = call('release_parked_lap', car.backend.prepare_motion, mode='track_release',
                 distance=track.LENGTH, lease_id=car.backend.lease_id)
    if not reply.success:
        raise TrackNotReady(reply.message)


def start_error(pose, target=track.START):
    return dict(xy_m=float(np.linalg.norm(pose[:2] - target[:2])),
                yaw_deg=math.degrees(wrap(pose[2] - target[2])))


class FixedRouteSupport:
    """Carry a disarmed aircraft to a fixed start, then monitor the reserved path."""

    route_spec = track
    start_mode, drive_mode, start_label = 'track_start', 'track_lap', 'P'

    def _before_approach(self):
        pass

    def _before_capture(self):
        from .track_carry import CarryClearance

        self.run_seq = self.drone.s.get('gateway_status', 'run_seq')
        if type(self.run_seq) is not int or self.run_seq < 1:
            raise MissionAbort('网关没有有效任务编号')
        self.car.capture(self.route_spec.LENGTH)
        self.car.bind_drone_frame(self.drone.freeze_reference())
        self._publish('VERIFY')
        p, _, _ = self._capture_when_ready(before_approach=True)
        self.follow.setup()
        self.carry_z = p[2]
        self._wait(lambda: self._inputs_ready(p[2]), LIMITS['readiness']['carry_wait_s'], '归位前缺少车桥对时及位姿',
                   source='F02')
        self._publish('VERIFY')
        self._before_approach()
        self.prepared = True
        start, report = prepare_track(self.car, self.start_mode, route=self.route_spec,
                                      call=partial(self.drone.service_call, guard=self.ctx.guard, rpc_timeout_s=LIMITS['readiness']['service_wait_s']))
        self.journal.flight['approach'] = report
        self.journal.flight['initial_error'] = start_error(start, self.route_spec.START)
        self.journal.save()
        if not report['already_at_start']:
            say('无人机保持上锁，小车即将前往起点 ' + self.start_label)
            carry = CarryClearance(self.drone, self.car, report['plan_xyyaw'], p[2])
            try:
                self._wait(carry.ready, LIMITS['readiness']['carry_wait_s'], '未获得新鲜载机净空点云', source='F02')
                self.carry = carry
                self._publish('APPROACH')
                self.car.backend.navigate(self.ctx.guard, distance=self.route_spec.LENGTH, approach=True)
            finally:
                self.carry = None
                carry.close()
                report.update(self.car.report)
        self.at_start = True
        self._publish('VERIFY')
        self.ctx.guard()
        self.drone.require_disarmed_ground_start()
        self.journal.flight['start_error'] = start_error(self.car.check(), self.route_spec.START)
        self.journal.save()
        say('小车已在起点 %s 停稳，复核路线净空，请勿提前解锁' % self.start_label)

    def _waiting_clearance(self, ground_ready=True):
        # A late reply cannot renew readiness. Keep at most one live RPC, and
        # require a fresh, positive response before accepting a new arm edge.
        now = time.monotonic()
        max_age = LIMITS['readiness']['grid_response_s']
        previous_ready = self.stage in ('WAIT_ARM', 'TAKEOFF') and now - self.clearance_at <= max_age
        if self.pending is None and now - self.checked_at >= LIMITS['readiness']['grid_poll_s']:
            self.checked_at = now
            self.pending = self.follow._check_async(self.entry_path)
        refusal = ''
        if self.pending:
            answer = self.pending[0]
            refusal = answer['reason']
            self.pending = None
            self.clearance_at = (self.checked_at if not answer['reason'] and now - self.checked_at <= max_age
                                 else -math.inf)
        ready = now - self.clearance_at <= max_age
        if not ready and (now-self.checked_at >= max_age or self.pending is None):
            self.ctx.record_state('F12', refusal or '等待本趟净空复核', metric='clearance_elapsed',
                                 actual=now-self.checked_at, limit=max_age, unit='s')
        state = self.drone.s
        # Never consume an arm edge observed while the previous ready signal
        # was withdrawn. A late reply cannot authorize an already armed FCU.
        if state.fcu.armed and not (previous_ready and ready and ground_ready):
            with state.lock:
                state.arm_at = None
            self.ctx.warn('0727', '解锁时未通过起飞复核，等待重新上锁', source='F13', metric='entry_clearance',
                          actual=refusal or ('地面条件未确认' if not ground_ready else '净空未确认'))
            return False
        return ready and ground_ready

    def _lease_confirmed(self):
        status = self.car.backend._fresh_status()
        pnc = status.get('pnc') or {}
        if not (status.get('path_backend') == 'orange' and pnc.get('track_id') == self.route_spec.TRACK_ID
                and flight_pnc_ready(pnc, self.route_spec.TRACK_ID, self.pnc_mode)):
            return False
        return (status.get('lease_active') is True and status.get('state') == 'READY'
                and status.get('lease_id') == self.car.backend.lease_id
                and status.get('track_id') == self.route_spec.TRACK_ID and status.get('track_phase') == self.drive_mode)


class TetherTrackMission(FixedRouteSupport, TetherSyncMission):
    task = TETHER_TRACK
    distance = track.LENGTH
    destination = '跑道起点 P'
    route_label = 'P→B→C→Q 停稳，Q→D→A→P 分段跑道'
    arm_prompt = '小车已归位，等待本趟起点与飞控复核，请以网页当前提示为准'
    extra_columns = TRACK_SAMPLE_COLUMNS

    def __init__(self, *, pnc_mode=None, **kwargs):
        super().__init__(car_mode='track_lap', **kwargs)
        self.drone.on_request_blocked = self.ctx.wait_for_operator
        self.car.backend.on_track_warning = self.ctx.warn
        self.follow.track_heading = True
        self.status = rospy.Publisher('/tether_test6/status', String, queue_size=1)
        self.ctx.add_cleanup_hook(self.status.unregister)
        self.run_seq = None
        self.prepared = False
        self.at_start = False
        self.carry = None
        self.stage = ''
        self.published_at = self.checked_at = 0.
        self.pending = None
        self.clearance_at = -math.inf
        self.lap_lease = None
        self.pnc_mode = self.car.backend.expected_pnc_mode = pnc_mode

    def _create_records(self):
        super()._create_records()
        identity = dict(track_id=track.TRACK_ID, car_map_id=track.MAP_ID,
                        grid_sha256=track.GRID['sha256'], start_xyyaw=track.START.tolist(),
                        labels=track.LABELS, breaks=list(track.BREAKS), length_m=track.LENGTH,
                        q_xyyaw=track.Q.tolist())
        self.journal.flight.update(track=identity, stages=[])
        self.journal.record.update(track=identity, car_path_xyyaw=track.POINTS.tolist())
        self.journal.save()

    def _publish(self, stage):
        now = time.monotonic()
        if stage != self.stage:
            self.stage = stage
            self.journal.flight['stages'].append(dict(stage=stage, wall=time.time()))
        elif now - self.published_at < .18:
            return
        self.published_at = now
        payload = dict(track_id=track.TRACK_ID, pnc_mode=self.pnc_mode, run_seq=self.run_seq, stage=stage,
                       landing_attempt=len(self.journal.flight.get('landing_attempts', [])),
                       recovering=self.ctx.recovering, hold_reason=self.ctx.waiting_for_operator,
                       ready=stage == 'WAIT_ARM', xy_error_m=self.follow.xy_error_m)
        try:
            self.status.publish(String(data=json.dumps(payload, allow_nan=False)))
        except (ValueError, TypeError, rospy.ROSException):
            pass  # best-effort status only

    def _guard(self):
        super()._guard()
        if self.run_seq is None:
            return
        if self.drone.s.get('gateway_status', 'run_seq') != self.run_seq:
            raise MissionAbort('网关任务编号已改变')
        self.car.require_drive_mode()
        phase = self.drone.s.phase
        if self.carry is not None:
            self.follow.check_carried(self.carry_z)
            self.carry.check()
            self._publish('APPROACH')
            return
        if not self.at_start:
            self._publish('HOLD' if self.ctx.waiting_for_operator else 'VERIFY')
            return
        # Until the lap action starts, a ground stop is necessary but does
        # not authorize landing. Recheck even after the 10 s preview expires.
        parked = True
        if phase != 'ROUTE' or not self.car.sent or self.car.arrived:
            pose = self.car.check()
            parked = self.car.stopped() and track.at_start(pose)
        lease_ok = not self.lap_lease or self.car.sent or self._lease_confirmed()
        if not (parked and lease_ok) and not self.ctx.waiting_for_operator:
            reason = '小车离开固定起点或不再停稳' if not parked else '固定跑道预检租约已失效'
            if phase == 'WAIT_ARM':
                self.ctx.record_state('M20', reason)
            elif phase in ('LAND_REQUEST', 'LANDING') and self.drone.s.land_requested:
                # An active descent has lost its verified target. Never use
                # the advisory pre-dispatch wait to continue descending.
                raise MissionAbort(reason)
            else:
                self.ctx.warn('0873', reason, source='M27', metric='track_authorization', actual='未确认')
                self.ctx.wait_for_operator(reason)
        if phase == 'PREFLIGHT' and self.home is None:
            self.follow.check_carried(self.carry_z)
        if self.ctx.waiting_for_operator:
            self._publish('HOLD')
        elif phase == 'WAIT_ARM':
            ground_ready = self._ground_check() is not None
            carried = self.follow.check_carried(self.home[2])
            if self._waiting_clearance(ground_ready and carried is not False and parked and lease_ok):
                self._publish('TAKEOFF' if self.drone.s.fcu.armed else 'WAIT_ARM')
            else:
                self._publish('VERIFY')
        elif phase in ('COUNTDOWN', 'OFFBOARD_ENTRY', 'TAKEOFF', 'HOVER'):
            self._publish('TAKEOFF')
        elif phase == 'ROUTE':
            self._publish('LANDING' if self.ctx.recovering else ('LAP' if self.car.sent else
                          ('RECHECK' if self.stage == 'RECHECK' else 'TAKEOFF')))
        elif phase in ('LAND_REQUEST', 'LANDING'):
            self._publish('LANDING')
        else:
            self._publish('VERIFY')

    def _prepare_route(self):
        # While blocked only poll the read-only service. After recovery renew
        # the one-use ticket and revalidate the full path against the new start.
        while True:
            result, blocked_path = self._prepare_once()
            if result is not None:
                return result
            self._publish('RECHECK')
            while True:
                self.drone.pause(LIMITS['readiness']['grid_poll_s'], guard=self.ctx.guard)
                points = [self.drone.pose()[0]] + blocked_path
                pending = self.follow._check_async(points)
                while not pending:
                    self.ctx.guard()
                    time.sleep(.02)
                reply = pending[0]
                if not reply['reason'] and reply.get('elapsed_s', 0.) <= LIMITS['readiness']['grid_response_s']:
                    break
                self.ctx.warn('0728', reply['reason'] or '整圈复核响应过期', source='F18', metric='lap_clearance',
                              actual='拒绝' if reply['reason'] else '过期')

    def _prepare_once(self):
        self.lap_lease = None
        start, report = prepare_track(self.car, 'track_lap',
                                      partial(self.drone.service_call, guard=self.ctx.guard))
        if self.pnc_mode is not None and self.pnc_mode != report['pnc_mode']:
            raise TrackNotReady('本趟 OrangePNC 传感器模式已变化', '0412')
        self.pnc_mode = report['pnc_mode']
        self.journal.flight['pnc_mode'] = self.pnc_mode
        self._wait(self._lease_confirmed, LIMITS['car']['action_sync_s'], '未确认本趟跑道预检租约', source='M27', code='0409')
        self.lap_lease = self.car.backend.lease_id
        distance = float(np.linalg.norm(start[:2] - self.car_start[:2]))
        angle = math.degrees(abs(wrap(start[2] - self.car_start[2])))
        for metric, actual, unit in (('departure_m', distance, 'm'), ('departure_deg', angle, 'deg')):
            if actual > LIMITS['follow'][metric]:
                self.ctx.warn('0846' if metric == 'departure_m' else '0847', '小车偏离起飞位置，按实时测量复核', source='F18', metric=metric,
                              actual=actual, limit=LIMITS['follow'][metric], unit=unit)
        path = [self._roof(start)] + [self._roof(p) for p in track.POINTS]
        r, t = self.drone.reference
        for point in path:
            height = float((r @ point + t)[2])
            if height > MAX_MAP_Z:
                self.ctx.warn('0508', '预计空中跑道超过室内地图限高', source='P14', metric='map_height',
                              actual=height, limit=MAX_MAP_Z, unit='m')
                raise TrackNotReady('预计空中跑道超过室内地图限高')
        try:
            self.drone.check_targets_bounds(path, ['车顶跑道'] * len(path))
        except BoundaryError as exc:
            raise TrackNotReady(str(exc)) from exc
        if self.drone.s.phase == 'PREFLIGHT':
            self.grid.check_entry(path, self.drone, self.ctx.guard, warmup=True)
            self.entry_path = path
        else:
            path.insert(0, self.drone.pose()[0])
            result = self.drone.service_call('check_trajectory', self.grid.path, path_of(path), guard=self.ctx.guard)
            if not result.valid:
                reason = '起飞后整圈净空复核失败：' + result.reason
                self.ctx.warn('0728', reason, source='F18', metric='lap_clearance', actual='拒绝')
                return None, path[1:]
        self.journal.flight.setdefault('routes', []).append(dict(
            phase=self.drone.s.phase, car=report, takeoff_yaw=self.home_yaw,
            roof_offset=self.car.roof_offset.tolist(), roof_yaw_offset=self.car.roof_yaw_offset,
            corridor_odom=[p.tolist() for p in path]))
        self.journal.save()
        a = odom_heading(self.car.car_from_odom, start[2])
        return (start, np.array([math.cos(a), math.sin(a)])), None

    def _park_heading(self, parked):
        if not track.at_start(parked):
            raise MissionAbort('整圈结束后小车未回到 P')
        self.journal.flight['stop_error'] = start_error(parked)
        self.follow.parked_yaw = odom_heading(self.car.car_from_odom, parked[2] + self.car.roof_yaw_offset)
        return self.follow.parked_yaw

    def _execute(self):
        try:
            super()._execute()
            release_parked_lap(self.car, partial(self.drone.service_call, guard=self.ctx.guard))
        except TrackNotReady as refused:
            if self.car.sent and not self.car.arrived:
                self.follow.emergency_hold.set()
            self.ctx.warn(refused.code, str(refused), source='M27', metric='track_authorization', actual='拒绝')
            self.ctx.wait_for_operator(str(refused))
        self.journal.record['end'] = 'SUCCEEDED'
        self._publish('DONE')

    def _abort(self, reason):
        try:
            if self.car.report.get('mode') == 'track_lap':
                self.journal.flight['m65'] = self.car.report
            self._publish('INTERRUPTED' if self.journal.flight.get('end') == 'INTERRUPTED' else 'ABORTED')
        finally:
            if (self.prepared and not self.car.sent and self.drone.s.phase in ('PREFLIGHT', 'WAIT_ARM')
                    and self.drone.fc.on_ground() and not self.drone.s.fcu.armed):
                self.journal.flight['car_abort_stop'] = self.car.stop_and_verify()
                say(self.journal.flight['car_abort_stop'])
            super()._abort(reason)


def run_car_only(args):
    """Explicit CLI-only unloaded acceptance. No FCU, winch or drone interfaces."""
    from pathlib import Path
    from .car import CarSkill
    from .entry import mission_signals, trip_directory, trip_lock

    with trip_lock(), mission_signals():
        rospy.init_node('tether_test6_car', anonymous=True, disable_signals=True)
        out = Path(trip_directory(args.out, 'tether_test6_car'))
        car = CarSkill.from_base(args.frames, task_id='tether_test6_car', prepared_motion=True)
        log = dict(track_id=track.TRACK_ID, grid_sha256=track.GRID['sha256'], start_wall=time.time(),
                   stages=[], end='ABORTED', thresholds=snapshot(), error_policy_version=ERROR_POLICY_VERSION)
        mode = 'preflight'
        warnings = WarnTracker()

        def warn(code, message, **kwargs):
            if warnings.record(code, message, mode, **kwargs):
                say(format_warning(code, message, **kwargs))

        car.backend.on_track_warning = warn

        def guard():
            if rospy.is_shutdown():
                raise MissionAbort('ROS 已退出')
            car.check()
            car.require_drive_mode()

        def call(name, service, **kwargs):
            guard()
            return service(**kwargs)

        try:
            while True:
                if rospy.is_shutdown():
                    raise MissionAbort('ROS 已退出')
                problem = car.problem()
                if not problem:
                    break
                record_state(log, 'M01', problem, mode, time.time())
                time.sleep(.05)
            for mode in ('track_start', 'track_lap'):
                car.capture(track.LENGTH)
                start, report = prepare_track(car, mode, call)
                log.update(pnc_mode=report['pnc_mode'], pnc_version=report['pnc_version'])
                log['stages'].append(report)
                if mode == 'track_start' and report['already_at_start']:
                    continue
                say('空车核验：' + mode)
                parked = car.backend.navigate(guard, distance=track.LENGTH, approach=mode == 'track_start')
                report.update(car.report)
                report['error_at_P'] = start_error(parked)
                if not track.at_start(parked):
                    raise MissionAbort('小车到位误差超限')
            release_parked_lap(car, call)
            log['end'] = 'SUCCEEDED'
            say('空车完成一圈，已在 Q、P 依次复核停车')
            return 0
        except BaseException as exc:
            log['reason'] = str(exc)
            if isinstance(exc, KeyboardInterrupt):
                log['end'] = 'INTERRUPTED'
                record_state(log, 'D14', '用户主动取消任务', mode, time.time())
            if car.sent and log['stages']:
                log['stages'][-1].update(car.report)
            if car.sent or log['stages']:
                log['stop'] = car.stop_and_verify()
                say(log['stop'])
            if isinstance(exc, TrackNotReady):
                warn(exc.code, str(exc) + '，保持停车，等待人工取消，不重发动作', source='M27',
                     metric='track_authorization', actual='拒绝')
                try:
                    while not rospy.is_shutdown():
                        problem = car.problem()
                        if problem:
                            warn(getattr(problem, 'code', '0133'), problem, source='M26', metric='car_status', actual='待复核')
                        elif not car.stopped():
                            warn('0875', '停车尚未确认', source='M28', metric='stop_confirmed', actual='未确认')
                        time.sleep(.05)
                except KeyboardInterrupt:
                    log['end'] = 'INTERRUPTED'
                    record_state(log, 'D14', '用户主动取消任务', mode, time.time())
                    raise
                log['end'] = 'INTERRUPTED'
            if isinstance(exc, CarControlFault):
                log['errors'] = [dict(exc.event, phase=mode)]
                say(format_error(exc.event))
            if isinstance(exc, ClearanceStop):
                log['car_clearance_stop'] = clearance_event(exc, mode)
                event = log['car_clearance_stop']
                say(format_error(event) if event['level'] == 'ERROR' else
                    format_warning(event['code'], event['reason'], source=event['source']))
            raise
        finally:
            car.close()
            log['end_wall'] = time.time()
            log['warnings'] = warnings.summary() + [item for stage in log['stages'] for item in stage.get('warnings', [])]
            log['fault_summary'] = build_fault_summary(log)
            try:
                (out / 'car_track.json').write_text(json.dumps(log, ensure_ascii=False, allow_nan=False))
            except (OSError, TypeError, ValueError) as exc:
                warn('1005', '空车记录保存失败，' + str(exc), source='O07', metric='car_track_save')
