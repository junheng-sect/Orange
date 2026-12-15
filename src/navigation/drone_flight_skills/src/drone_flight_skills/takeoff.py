"""Guarded takeoff after manual arming. Never issue an arm command."""
import math

from mavros_msgs.msg import ExtendedState
from drone_navigation.core import check_goal_bounds
from orange_gates import LIMITS

TK = LIMITS['takeoff']
MODE_TIMEOUT = TK['mode_attempts'] * TK['mode_retry_s']


def takeoff(self, target_height, expected_map_z, *, delay_s=TK['delay_s'], min_odom_z=-math.inf,
            test_name='mission', guard, pre_takeoff_check=None, on_stable=None, clearance_check=None):
    self.takeoff_min_odom_z = float(min_odom_z)
    self.set_phase('COUNTDOWN', test_name=test_name)
    guard()
    self.stage_deadline = self._clock.monotonic() + TK['prepare_timeout_s']
    result = None
    for attempt in range(TK['prepare_attempts']):
        guard()
        result = self.service_call('prepare_takeoff', self._prepare_takeoff_srv, guard=guard)
        if result.success:
            break
        self.warn('0873', 'prepare_takeoff 被拒，' + result.message, source='D21', metric='prepare_attempt',
                  actual=attempt + 1, limit=TK['prepare_attempts'], unit='次')
        if attempt + 1 < TK['prepare_attempts']:
            self._clock.sleep(TK['prepare_retry_s'])
    if not result.success:
        self.request_blocked('prepare_takeoff 被拒：' + result.message)
    self.stage_deadline = None
    while self._clock.monotonic() - self.s.arm_at < delay_s:
        guard()
        self._clock.sleep(0.05)

    self.set_phase('OFFBOARD_ENTRY', test_name=test_name)
    started, next_try, tries = self._clock.monotonic(), self._clock.monotonic(), 0
    self.stage_deadline = started + MODE_TIMEOUT
    while not self.s.offboard() or self.s.get('gateway_status') != 'READY':
        guard()
        if self._clock.monotonic() - started > MODE_TIMEOUT:
            self.warn('0862', '切 OFFBOARD 超时', source='D21', metric='mode_wait', actual=self._clock.monotonic() - started,
                      limit=MODE_TIMEOUT, unit='s')
            self.request_blocked('切 OFFBOARD 超时')
        if tries < TK['mode_attempts'] and self._clock.monotonic() >= next_try:
            guard()
            self.service_call('set_mode', self._set_mode_srv, guard=guard,
                              base_mode=0, custom_mode='OFFBOARD')
            tries += 1
            next_try = self._clock.monotonic() + TK['mode_retry_s']
        self._clock.sleep(0.05)

    self.set_phase('TAKEOFF', test_name=test_name)
    guard()
    if not self.fc.on_ground():
        raise self.abort_error('发起飞请求前不在地面')
    self.stage_deadline = None
    started = self._clock.monotonic()
    reminder = started + TK['timeout_s']
    if clearance_check is not None:
        clearance_check()
    origin = self.s.pose()[0].copy()
    reply = self.service_call(
        'takeoff',
        lambda: self.dispatch_takeoff(self._takeoff_srv, pre_check=pre_takeoff_check),
        guard=guard,
    )
    if not reply.success:
        self.warn('0860', reply.message, source='D22', metric='takeoff_request', actual='rejected', limit='accepted')
        self.request_blocked('takeoff 被拒：' + reply.message)
    if self.journal.flight is not None:
        self.journal.flight['takeoff_request_wall'] = self._clock.time()
        self.journal.save()

    stable_at = None
    while True:
        guard()
        now, p = self._clock.monotonic(), self.s.pose()
        h = float(self.fc.pos()[2] - self.ground_z)
        if now >= reminder:
            self.warn('0810', '起飞确认超时，高度 %.3f m，速度 %.3f m/s' % (h, p[2]), source='D23',
                      metric='takeoff_elapsed', actual=now-started, limit=TK['timeout_s'], unit='s')
            reminder = now + TK['timeout_s']
        map_z = float((self.reference[0] @ p[0] + self.reference[1])[2])
        drift = math.hypot(*(p[0]-origin)[:2])
        if drift > TK['hover_xy_m']:
            self.warn('0836', '起飞水平漂移', source='F15', metric='hover_xy', actual=drift, limit=TK['hover_xy_m'], unit='m')
        if self.s.get('gateway_status', 'takeoff') == 'DONE':
            for metric, value, limit, unit in (
                    ('height_error', abs(h-target_height), TK['stable_position_m'], 'm'),
                    ('map_height_error', abs(map_z-expected_map_z), TK['stable_position_m'], 'm'),
                    ('settle_speed', p[2], TK['stable_speed_mps'], 'm/s')):
                if value > limit:
                    self.warn({'height_error': '0837', 'map_height_error': '0838', 'settle_speed': '0839'}[metric], '起飞停稳偏差', source='S02', metric=metric, actual=value, limit=limit, unit=unit)
        ok = (
            self.s.get('gateway_status', 'takeoff') == 'DONE'
            and self.fc.landed == ExtendedState.LANDED_STATE_IN_AIR
            and p[0][2] >= self.takeoff_min_odom_z
            and abs(h - target_height) <= TK['stable_position_m']
            and abs(map_z - expected_map_z) <= TK['stable_position_m']
            and p[2] <= TK['stable_speed_mps']
        )
        stable_at = (now if stable_at is None else stable_at) if ok else None
        if stable_at is not None and now - stable_at >= TK['stable_duration_s']:
            check_goal_bounds([p[0]], self.cfg, ['实测起飞终点'])
            if self.journal.flight is not None:
                self.journal.flight['takeoff_stable'] = self.snapshot()
            if on_stable is not None:
                on_stable(p[0])
            self.journal.save()
            self.stage_deadline = None
            return p[0].copy()
        self._clock.sleep(0.05)


def manual_test(a, s, fc, prepare, takeoff, set_mode, h, rec, t_arm, *,
                clock, mode, armed, call, say, hint, stop, watch):
    """Standalone takeoff-only trial, no route client, caller owns the log."""
    import rospy
    if mode(s) != 'POSCTL':
        return stop('NOT_POSCTL', '解锁时模式是 %s，不是定点：不起飞（10 s 后飞控自动上锁）' % (mode(s) or '?'))
    if not fc.on_ground() or fc.ground_z is None:
        return stop('NOT_ON_GROUND', '飞控不报在地面或没记到地面高度：不起飞')
    ok, msg = False, ''
    while clock.monotonic() - t_arm < TK['prepare_timeout_s'] and not ok:
        ok, msg = call(prepare)
        if not ok:
            clock.sleep(TK['prepare_retry_s'])
    if not ok:
        return stop('PREPARE_FAILED', 'prepare_takeoff 被拒：%s。不起飞（10 s 后飞控自动上锁）' % hint(msg))
    say('已解锁、网关在地面预发送。%.0f s 后切 OFFBOARD 起飞；现在上锁或拨模式开关即取消' % a.delay)
    while clock.monotonic() - t_arm < a.delay:
        if not armed(s) or mode(s) not in ('', 'POSCTL') or s.get('gateway_status') == 'FAULT':
            return stop('CANCELLED', '倒计时中%s：取消起飞' % ('上锁了' if not armed(s) else '网关故障（%s）' % hint(
                s.get('gateway_status', 'reason')) if s.get('gateway_status') == 'FAULT' else '模式变成 %s' % mode(s)))
        clock.sleep(0.05)

    # 切 OFFBOARD：模式要等 1 Hz 的 /mavros/state 才看得到，网关 READY 同理；最多试 3 次、每次等 1.5 s
    t0, tries = clock.monotonic(), []
    while s.get('gateway_status') != 'READY':
        if not armed(s):
            return stop('DISARMED', '切 OFFBOARD 前飞控上锁了：不起飞')
        if s.get('gateway_status') == 'FAULT':
            return stop('GATEWAY_FAULT', '网关故障：%s。不起飞' % hint(s.get('gateway_status', 'reason')))
        if mode(s) not in ('', 'POSCTL', 'OFFBOARD'):
            return stop('TAKEOVER', '模式变成 %s：飞手接管，不起飞' % mode(s))
        if len(tries) < TK['mode_attempts'] and clock.monotonic() - t0 >= TK['mode_retry_s'] * len(tries):
            try:
                tries.append('已发出' if set_mode(base_mode=0, custom_mode='OFFBOARD').mode_sent else 'MAVROS 没发出去')
            except rospy.ServiceException as e:
                tries.append('服务调用失败：%s' % e)
        if clock.monotonic() - t0 > MODE_TIMEOUT:
            return stop('OFFBOARD_FAILED', '切 OFFBOARD 没成功（%s）：不起飞，飞机还在地面（10 s 后飞控自动上锁）' % '，'.join(tries))
        clock.sleep(0.05)
    rec.update(offboard_s=clock.monotonic() - t_arm, set_mode_tries=tries)
    ok, msg = call(takeoff)
    if not ok:
        return stop('TAKEOFF_REFUSED', '网关拒绝起飞：%s。飞机在 OFFBOARD 地面怠速：拨回定点上锁' % msg)
    t_climb = clock.monotonic()
    rec.update(takeoff_request_wall=clock.time(), takeoff_after_arm_s=t_climb - t_arm)
    say('开始爬升 %.2f m（解锁后 %.1f s）。推杆即切回定点接管' % (h, t_climb - t_arm))
    return watch(t_climb)
