"""Session-bound recovery of a confirmed roof descent, never a retry of the mission."""
import math
import numpy as np

from drone_navigation.core import wrap
from mavros_msgs.msg import ExtendedState
from orange_gates import LIMITS
from orange_gates.events import fault_event, measurement

R = LIMITS['roof_landing']
NAV = LIMITS['navigation']


class _Drift(Exception):
    def __init__(self, error):
        self.error = error
        super().__init__('车顶水平误差 %.1f mm 超过 %.0f mm' % (error * 1000, R['descent_xy_m'] * 1000))


class RoofLanding:
    def __init__(self, ctx, target, yaw, check_parked, roof_map_z, before_descent=None):
        self.ctx, self.drone, self.journal = ctx, ctx.drone, ctx.journal
        self._clock, self.abort = ctx._clock, ctx.abort_error
        self.target, self.yaw, self.check_parked = target, yaw, check_parked
        self.roof_map_z, self.before_descent = float(roof_map_z), before_descent
        self.start = self.start_yaw = self.session = None

        self.last_check = []
        self.failure_metrics = []

    def _abort(self, code, reason):
        error = self.abort(code + ' ' + reason)
        error.fault_code = code
        return error

    def _failure(self, code, reason, drift=None, source='S10'):
        metrics = list(self.failure_metrics)
        if drift is not None:
            metrics.insert(0, measurement('xy_error', '车顶水平偏心', drift*1000, R['descent_xy_m']*1000, 'mm'))
        event = fault_event(code, reason, 'roof_landing', source, None, metrics, wall=self._clock.time())
        event['phase'] = getattr(self.drone.s, 'phase', 'LANDING')
        if drift is not None:
            event.update(metrics[0])  # Keep the original scalar fields for older readers.
        self.journal.flight['roof_recovery_error'] = event

    def _xy(self):
        distance = float(np.linalg.norm(self.drone.pose()[0][:2] - self.target()[:2]))
        if not math.isfinite(distance):
            raise self.abort('车顶落点无效，禁止下降')
        return distance

    def _guard(self, **options):
        s = self.drone.s
        if s.land_requested and s.land_confirmed_at is not None:
            try:
                self.check_parked()
            except self.abort as error:
                self._lost_parking(str(error))
        self.ctx.guard(**options)
        self.check_parked()
        if not s.land_requested:
            return
        error = self._xy()
        f = self.journal.flight
        f['landing_max_xy_error_m'] = max(f.get('landing_max_xy_error_m', 0.), error)
        if error <= R['descent_xy_m'] + 1e-9:
            return
        self.ctx.warn('0844', '车顶慢降偏心', source='F30', metric='xy_error', actual=error,
                      limit=R['descent_xy_m'], unit='m')
        if s.land_confirmed_at is None or s.get('gateway_status', 'land') != 'DESCENDING':
            message = '0848 %s，未确认可暂停的位置慢降，下降状态=%s，已确认下降=%s' % (
                _Drift(error), s.get('gateway_status', 'land') or '未知', s.land_confirmed_at is not None)
            self._failure('0848', message, error, 'F30')
            raise self.abort(message)
        raise _Drift(error)

    def _precheck(self):
        self.check_parked()
        if self.before_descent:
            self.before_descent()
        if self.drone.s.phase != 'LAND_REQUEST':
            return
        # A fresh excursion invalidates the settled interval, not the whole flight.
        if self._xy() > R['alignment_xy_m'] + 1e-9:
            self._align()
            self.check_parked()
        p, yaw, _ = self.drone.pose()
        if self.start is None:
            self.start, self.start_yaw = p.copy(), float(yaw)
            self.journal.flight.update(landing_start_odom=p.tolist(), landing_start_yaw_rad=float(yaw))
        elif not self._aligned():
            self.failure_metrics = self.last_check
            message = '0849 重试下降前已偏离首次慢降起点'
            self._failure('0849', message)
            raise self.abort(message)
        status = self.drone.s.st['gateway_status']
        self.session = dict(run_seq=status.get('run_seq'), land_session=status.get('land_session'))
        self.journal.flight['landing_attempts'][-1].update(session=self.session)

    def _align(self):
        self.drone.wait_settled(self.target, R['alignment_xy_m'], height_ref_z=self.target()[2],
                                target_height=0., yaw_ref=self.yaw, seconds=R['alignment_duration_s'],
                                speed_limit=R['alignment_speed_mps'], yaw_limit_deg=R['alignment_yaw_deg'],
                                stopped=False, guard=self._guard)

    def _recovery_guard(self, **options):
        self.ctx.guard(**options)
        s, fc = self.drone.s, self.drone.fc
        self.check_parked()
        height = fc.agl()
        r, t = self.drone.reference
        relative = (r @ self.drone.pose()[0] + t)[2] - self.roof_map_z
        minimum = R['retry_min_height_m']
        why = ''
        if s.disarmed_at is not None or not s.fcu.armed:
            code, why = '0402', '已上锁或曾经上锁'
        elif s.fcu.mode != 'OFFBOARD':
            code, why = '0401', '当前模式为 ' + s.fcu.mode
        elif not fc.ext_fresh():
            code, why = '0209', '飞控着地反馈过期'
        elif fc.landed != ExtendedState.LANDED_STATE_IN_AIR:
            code, why = '0120', '未确认在空中，landed_state=%s' % fc.landed
        elif height is None or not (height > minimum and relative > minimum):
            code = '0119' if height is None else '0856' if not height > minimum else '0882'
            why = '飞控离地高度缺失' if height is None else '双路高度未同时高于恢复下限'
        if why:
            self.failure_metrics = [measurement('fc_agl', '飞控离地高度', height, minimum, 'm', minimum=True, strict=True),
                                    measurement('roof_height', '地图相对车顶高度', relative, minimum, 'm', minimum=True, strict=True)]
            raise self._abort(code, '%s，未确认仍在空中且高于车顶 %g cm，禁止复飞' % (why, 100 * minimum))
        if s.get('gateway_status', 'run_seq') != self.session['run_seq']:
            raise self._abort('0406', '降落会话改变，禁止复飞')

    def _lost_parking(self, reason):
        # Once the roof is untrusted it must not be used as a recovery target.
        # Only the gateway can pause the current supervised position descent.
        s = self.drone.s
        self.ctx.warn('0845', reason, source='M04', metric='parking', actual='失效')
        def supervise():
            self.drone.guard()
            if s.get('gateway_status', 'run_seq') != self.session['run_seq']:
                raise self._abort('0406', '网关会话改变，禁止恢复')
        try:
            self._pause_descent(supervise)
            if not self._stationary():
                self.failure_metrics = self.last_check.copy()
                raise self._abort('0853', '小车停车失效，未能确认悬停')
        except self.abort as error:
            if not s.issue:
                self._failure(getattr(error, 'fault_code', '0850'), str(error), source='M04')
            raise
        self.ctx.warn('0873', '已暂停，原停车授权失效', source='M27', metric='parking_permit')
        self.ctx.supervise_stopped_action(reason, supervise, self._stationary)
        raise self.abort(reason)

    def _pause_descent(self, guard=None):
        import rospy
        from drone_navigation.srv import PauseLanding

        s = self.drone.s
        guard = guard or self._recovery_guard
        guard()
        status = s.st['gateway_status']
        if (status.get('state') != 'READY' or status.get('land') != 'DESCENDING'
                or status.get('vertical_aborted') is not False or status.get('land_limit_reached')
                or status.get('land_z_velocity_only') or status.get('land_disarm_requests')
                or not all(k in status for k in ('run_seq', 'land_session', 'stamp'))):
            flags = ', '.join('%s=%s' % (key, status.get(key, '缺失')) for key in
                              ('state', 'land', 'vertical_aborted', 'land_limit_reached', 'land_z_velocity_only',
                               'land_disarm_requests', 'run_seq', 'land_session', 'stamp'))
            raise self._abort('0850', '网关未确认可暂停的下降状态，禁止复飞，' + flags)
        session = dict(run_seq=status['run_seq'], land_session=status['land_session'])
        if session != self.session:
            raise self._abort('0406', '降落会话改变，禁止暂停其他下降')
        pause = rospy.ServiceProxy('/drone_nav/pause_landing', PauseLanding)
        reply = self.drone.service_call('pause_landing', pause, guard=guard,
                                        status_stamp=status['stamp'], **session)
        if not reply.success:
            raise self._abort('0851', '网关拒绝暂停下降：' + reply.message)
        started = self._clock.monotonic()
        until = started + R['pause_ack_s']
        while True:
            guard()
            current = s.st['gateway_status']
            if (current.get('state') != 'READY' or current.get('vertical_aborted') is not False
                    or any(current.get(k) != v for k, v in session.items())
                    or current.get('land') not in ('DESCENDING', 'PAUSED')):
                mismatch = any(current.get(k) != v for k, v in session.items())
                raise self._abort('0406' if mismatch else '0850', '暂停下降时网关状态或降落会话改变')
            if current['land'] == 'PAUSED' and current.get('stamp', 0.) > status['stamp']:
                break
            now = self._clock.monotonic()
            if now >= until:
                self.failure_metrics = [measurement('pause_wait', '等待暂停回执', now-started,
                                                    R['pause_ack_s'], 's', strict=True)]
                raise self._abort('0852', '未收到本次暂停下降确认，禁止复飞，当前状态=%s' % current['land'])
            self._clock.sleep(.02)
        with s.lock:
            s.land_requested = False
            s.land_confirmed_at = None
        self.drone.stage_deadline = None
        self.ctx.phase('ROUTE')
        return session

    def _aligned(self):
        p, yaw, speed = self.drone.pose()
        xy = np.linalg.norm(p[:2] - self.start[:2])
        dz = abs(p[2] - self.start[2])
        limit = R['alignment_xy_m']
        self.last_check = [measurement('start_xy', '距首次起点水平偏差', xy, limit, 'm'),
                           measurement('start_z', '距首次起点高度偏差', dz, limit, 'm')]
        if not (xy <= limit and dz <= limit):
            return False
        roof_xy = self._xy()
        angle = abs(wrap(yaw - self.start_yaw))
        self.last_check.extend([measurement('roof_xy', '重新对准水平偏差', roof_xy, limit, 'm'),
                                measurement('start_yaw', '起点航向偏差', math.degrees(angle), R['alignment_yaw_deg'], '°'),
                                measurement('settle_speed', '对准速度', speed, R['alignment_speed_mps'], 'm/s')])
        return (roof_xy <= limit and angle <= math.radians(R['alignment_yaw_deg'])
                and speed <= R['alignment_speed_mps'])

    def _wait(self, condition, duration, timeout, reason, stopped=False, code='0855'):
        started = self._clock.monotonic()
        deadline = started + timeout
        since = None
        self.last_check = []
        while self._clock.monotonic() < deadline:
            self._recovery_guard(stopped=stopped)
            now = self._clock.monotonic()
            if condition():
                since = now if since is None else since
                if now - since >= duration:
                    return
            else:
                since = None
            self._clock.sleep(.04)
        self.failure_metrics = self.last_check + [
            measurement('settle_wait', '等待稳定用时', self._clock.monotonic()-started, timeout, 's', strict=True)]
        if duration:
            self.failure_metrics.append(measurement('stable_span', '末次连续稳定时长',
                                                    now-since if since is not None else 0., duration, 's', minimum=True))
        raise self._abort(code, reason)

    def _stationary(self):
        status = self.drone.s.st['gateway_status']
        if status.get('land') != 'PAUSED' or any(status.get(k) != v for k, v in self.session.items()):
            mismatch = any(status.get(k) != v for k, v in self.session.items())
            raise self._abort('0406' if mismatch else '0850', '暂停下降时网关状态或降落会话改变')
        limit = R['retry_settle_speed_mps']
        speed = self.drone.pose()[2]
        self.last_check = [measurement('pause_speed', '暂停后导航速度', speed, limit, 'm/s')]
        if not speed <= limit:
            return False
        vz = abs(self.drone.fc.descent())
        self.last_check.append(measurement('pause_vz', '暂停后垂直速度绝对值', vz, limit, 'm/s'))
        return vz <= limit

    def _recover(self, entry, attempt):
        self.ctx.recovering = True
        self.drone.recovering_roof = True
        self.failure_metrics = []
        session = self._pause_descent()
        entry.update(paused_wall=self._clock.time(), pause_session=session, pause_state=self.drone.snapshot())
        self._wait(self._stationary, R['retry_settle_duration_s'], R['retry_settle_timeout_s'],
                   '暂停下降后未停稳，禁止复飞', code='0854')
        if attempt > R['max_retries']:
            reason = '已用完 %d 次慢降重试，已暂停下降，请飞手接管' % R['max_retries']
            self.failure_metrics = [measurement('retries_used', '已使用重试次数', attempt-1, R['max_retries'],
                                                '次', strict=True)]
            self.ctx.warn('0862', reason, source='S10', metric='retries_used', actual=attempt-1,
                          limit=R['max_retries'], unit='次')
            self.ctx.supervise_stopped_action(reason, self._recovery_guard, self._stationary)
            raise self.abort(reason)
        self.ctx.record_state('S09', '车顶偏心，开始第 %d 次慢降重试' % attempt, retry=attempt,
                             metric='xy_error', actual=entry['error_m'] * 1000,
                             limit=R['descent_xy_m'] * 1000, unit='mm', drift_wall=entry['drift_wall'])
        self.drone.fly_to(self.start, self.start_yaw, name='慢降重试 %d 回到首次降落起点' % attempt,
                          guard=self._recovery_guard, check_segment=True, max_map_z=NAV['indoor_max_map_z_m'])
        reason = '回到慢降起点后未满足对准及停稳条件'
        self._wait(self._aligned, 0., NAV['alignment_timeout_s'], reason, stopped=True)
        self.drone.reprepare(guard=self._recovery_guard)
        self.drone.anchor_hold(self.target()[:2], self.start_yaw, guard=self._recovery_guard)
        self._wait(self._aligned, R['alignment_duration_s'], NAV['alignment_timeout_s'], reason)
        self.ctx.recovering = False
        self.drone.recovering_roof = False
        entry['realigned_wall'] = self._clock.time()

    def run(self):
        flight = self.journal.flight
        attempts = flight['landing_attempts'] = []
        self.ctx.roof_landing = self
        try:
            self.check_parked()
            self.drone.anchor_hold(self.target()[:2], self.yaw, guard=self._guard)
            self._align()
            for attempt in range(1, R['max_retries'] + 2):
                entry = dict(attempt=attempt, start_wall=self._clock.time())
                attempts.append(entry)
                try:
                    self.drone.land(test_name=self.ctx.test_name, guard=self._guard,
                                    pre_land_check=self._precheck, prepare_mode='ready_only')
                except _Drift as drift:
                    entry.update(result='drift', error_m=drift.error, state=self.drone.snapshot(),
                                 drift_wall=self._clock.time())
                    try:
                        self._recover(entry, attempt)
                    except self.abort as exc:
                        entry['recovery_error'] = str(exc)
                        if not flight.get('handover') and not self.drone.s.issue:
                            self._failure(getattr(exc, 'fault_code', '0850'), str(exc), drift.error)
                        raise
                else:
                    entry.update(result='landed', end_wall=self._clock.time())
                    return True
        finally:
            self.drone.recovering_roof = False
            self.ctx.recovering = False
            self.ctx.roof_landing = None
