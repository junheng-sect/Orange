"""One OFFBOARD descent. The gateway owns touchdown and normal disarm."""
import rospy

from orange_gates import LIMITS


def land(self, *, test_name='mission', guard, pre_land_check=None,
         prepare_mode='reprepare'):
    guard(stopped=True)
    why = self.landing_precheck(self.s, self.fc)
    if why:
        raise self.abort_error('降落预检拒绝：' + why)
    if pre_land_check is not None:
        pre_land_check()
    self.set_phase('LAND_REQUEST', test_name=test_name)
    start = self._clock.monotonic()
    timeout = LIMITS['landing']['timeout_s']
    self.stage_deadline = None
    reminder = start + timeout
    if self.journal.flight is not None:
        self.journal.flight['land_request_wall'] = self._clock.time()
        self.journal.save()

    if prepare_mode == 'reprepare':
        self.reprepare(guard=guard)
    elif prepare_mode == 'ready_only':
        if self.s.get('gateway_status') != 'READY':
            raise self.abort_error('悬停后网关未 READY，取消慢降')
    else:
        raise ValueError('未知 prepare_mode：%r' % (prepare_mode,))

    guard()
    if pre_land_check is not None:
        pre_land_check()
    reply = self.service_call('land', self._land_srv, guard=guard)
    if not reply.success:
        self.warn('0858', reply.message, source='D28', metric='landing_request', actual='rejected', limit='accepted')
        self.request_blocked('慢速降落被拒：' + reply.message)
    self.s.land_requested = True
    if self.journal.flight is not None:
        self.journal.flight['land_service_wall'] = self._clock.time()
        self.journal.save()

    last_land_status = None
    while True:
        guard()
        now = self._clock.monotonic()
        land_status = (
            self.s.get('gateway_status', 'land'),
            self.s.get('gateway_status', 'land_limit_reached'),
            self.s.get('gateway_status', 'land_disarm_requests'),
            self.s.get('gateway_status', 'land_disarm_result'),
        )
        if land_status != last_land_status:
            if self.journal.flight is not None:
                self.journal.flight.setdefault('landing_states', []).append(dict(
                    wall=self._clock.time(),
                    ros=rospy.Time.now().to_sec(),
                    state=self.snapshot(),
                ))
                self.journal.save()
            last_land_status = land_status
        if self.s.land_confirmed_at is not None and self.s.phase != 'LANDING':
            if self.journal.flight is not None:
                self.journal.flight['land_confirmed_wall'] = self._clock.time()
            self.set_phase('LANDING', test_name=test_name)
        if self.s.land_confirmed_at is not None and self.fc.on_ground() and not self.s.fcu.armed:
            if self.journal.flight is not None:
                self.journal.flight.update(
                    touchdown_disarmed=self.snapshot(),
                    landed_wall=self._clock.time(),
                    landing_s=now - start,
                )
                self.journal.save()
            self.stage_deadline = None
            return True
        if now >= reminder:
            self.warn('0819', self.land_timeout_reason(), source='D29', metric='landing_elapsed',
                      actual=now-start, limit=timeout, unit='s')
            reminder = now + timeout
        self._clock.sleep(0.05)
