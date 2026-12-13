"""Session-bound recovery of a confirmed roof descent, never a retry of the mission."""
import math
import numpy as np

from drone_navigation.core import wrap
from mavros_msgs.msg import ExtendedState
from orange_gates import LIMITS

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

    def _xy(self):
        distance = float(np.linalg.norm(self.drone.pose()[0][:2] - self.target()[:2]))
        if not math.isfinite(distance):
            raise self.abort('车顶落点无效，禁止下降')
        return distance

    def _guard(self, **options):
        self.ctx.guard(**options)
        self.check_parked()
        s = self.drone.s
        if not s.land_requested:
            return
        error = self._xy()
        f = self.journal.flight
        f['landing_max_xy_error_m'] = max(f.get('landing_max_xy_error_m', 0.), error)
        if error <= R['descent_xy_m'] + 1e-9:
            return
        if s.land_confirmed_at is None or s.get('gateway_status', 'land') != 'DESCENDING':
            message = 'E11 %s，未确认可暂停的位置慢降' % _Drift(error)
            f['roof_recovery_error'] = dict(code='E11', reason=message, phase=getattr(s, 'phase', 'LANDING'), wall=self._clock.time(),
                                            metric='xy_error', actual=error*1000, limit=R['descent_xy_m']*1000, unit='mm')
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
            raise self.abort('E11 重试下降前已偏离首次慢降起点')
        status = self.drone.s.st['gateway_status']
        self.session = dict(run_seq=status.get('run_seq'), land_session=status.get('land_session'))
        self.journal.flight['landing_attempts'][-1].update(session=self.session)

    def _align(self):
        self.drone.wait_settled(self.target, R['alignment_xy_m'], height_ref_z=self.target()[2],
                                target_height=0., yaw_ref=self.yaw, seconds=R['alignment_duration_s'],
                                speed_limit=R['alignment_speed_mps'], stopped=False, guard=self._guard)

    def _recovery_guard(self, **options):
        self.ctx.guard(**options)
        s, fc = self.drone.s, self.drone.fc
        self.check_parked()
        height = fc.agl()
        r, t = self.drone.reference
        relative = (r @ self.drone.pose()[0] + t)[2] - self.roof_map_z
        minimum = R['retry_min_height_m']
        if (s.disarmed_at is not None or not s.fcu.armed or s.fcu.mode != 'OFFBOARD'
                or not fc.ext_fresh() or fc.landed != ExtendedState.LANDED_STATE_IN_AIR
                or height is None or not (height > minimum and relative > minimum)):
            raise self.abort('E11 未确认仍在空中且高于车顶 %g cm，禁止复飞' % (100 * minimum))
        if s.get('gateway_status', 'run_seq') != self.session['run_seq']:
            raise self.abort('降落会话改变，禁止复飞')

    def _pause_descent(self):
        import rospy
        from drone_navigation.srv import PauseLanding

        s = self.drone.s
        self._recovery_guard()
        status = s.st['gateway_status']
        if (status.get('state') != 'READY' or status.get('land') != 'DESCENDING'
                or status.get('vertical_aborted') is not False or status.get('land_limit_reached')
                or status.get('land_z_velocity_only') or status.get('land_disarm_requests')
                or not all(k in status for k in ('run_seq', 'land_session', 'stamp'))):
            raise self.abort('网关未确认可暂停的下降状态，禁止复飞')
        session = dict(run_seq=status['run_seq'], land_session=status['land_session'])
        if session != self.session:
            raise self.abort('降落会话改变，禁止暂停其他下降')
        pause = rospy.ServiceProxy('/drone_nav/pause_landing', PauseLanding)
        reply = self.drone.service_call('pause_landing', pause, guard=self._recovery_guard,
                                        status_stamp=status['stamp'], **session)
        if not reply.success:
            raise self.abort('网关拒绝暂停下降：' + reply.message)
        until = self._clock.monotonic() + R['pause_ack_s']
        while True:
            self._recovery_guard()
            current = s.st['gateway_status']
            if (current.get('state') != 'READY' or current.get('vertical_aborted') is not False
                    or any(current.get(k) != v for k, v in session.items())
                    or current.get('land') not in ('DESCENDING', 'PAUSED')):
                raise self.abort('暂停下降时网关状态或降落会话改变')
            if current['land'] == 'PAUSED' and current.get('stamp', 0.) > status['stamp']:
                break
            if self._clock.monotonic() >= until:
                raise self.abort('未收到本次暂停下降确认，禁止复飞')
            self._clock.sleep(.02)
        with s.lock:
            s.land_requested = False
            s.land_confirmed_at = None
        self.drone.stage_deadline = None
        self.ctx.phase('ROUTE')
        return session

    def _aligned(self):
        p, yaw, speed = self.drone.pose()
        return (np.linalg.norm(p[:2] - self.start[:2]) <= R['alignment_xy_m']
                and abs(p[2] - self.start[2]) <= R['alignment_xy_m']
                and self._xy() <= R['alignment_xy_m']
                and abs(wrap(yaw - self.start_yaw)) <= math.radians(R['alignment_yaw_deg'])
                and speed <= R['alignment_speed_mps'])

    def _wait(self, condition, duration, timeout, reason, stopped=False):
        deadline = self._clock.monotonic() + timeout
        since = None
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
        raise self.abort('E11 ' + reason)

    def _stationary(self):
        status = self.drone.s.st['gateway_status']
        if status.get('land') != 'PAUSED' or any(status.get(k) != v for k, v in self.session.items()):
            raise self.abort('暂停下降时网关状态或降落会话改变')
        limit = R['retry_settle_speed_mps']
        return self.drone.pose()[2] <= limit and abs(self.drone.fc.descent()) <= limit

    def _recover(self, entry, attempt):
        self.ctx.recovering = True
        session = self._pause_descent()
        entry.update(paused_wall=self._clock.time(), pause_session=session, pause_state=self.drone.snapshot())
        self._wait(self._stationary, R['retry_settle_duration_s'], R['retry_settle_timeout_s'],
                   '暂停下降后未停稳，禁止复飞')
        if attempt > R['max_retries']:
            reason = 'E11 已用完 %d 次慢降重试，已暂停下降，请飞手接管' % R['max_retries']
            self.ctx.hold_for_pilot('E11', reason, self._recovery_guard, self._stationary)
            raise self.abort(reason)
        self.ctx.record_info('S09', '车顶偏心，开始第 %d 次慢降重试' % attempt, retry=attempt,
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
                            flight['roof_recovery_error'] = dict(
                                code='E11', reason=str(exc), phase=self.drone.s.phase, wall=self._clock.time(),
                                metric='xy_error', actual=drift.error*1000, limit=R['descent_xy_m']*1000, unit='mm')
                        raise
                else:
                    entry.update(result='landed', end_wall=self._clock.time())
                    return True
        finally:
            self.ctx.recovering = False
            self.ctx.roof_landing = None
