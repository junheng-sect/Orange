#!/usr/bin/env python3
"""test10: one manually armed outdoor flight, automatic takeoff/route/slow OFFBOARD landing.

No arming publisher/service, no automatic retry of a flight. --dry-run uses no ROS.
The six map goals intentionally turn only after translation (existing executor).
"""
# CLI dry runs and the desktop monitor intentionally do not source catkin.
from pathlib import Path
import sys
sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'src/navigation/orange_gates/src'))
from orange_gates import LIMITS, DIGEST
import argparse
import json
import math
import os
import time
import threading

ROUTE = ((2., 0., 1., -90.), (2., -2., 1., -90.),
         (2., -2., 2., 0.), (0., -2., 2., 0.),
         (0., -2., 1., 0.), (0., 0., 1., 0.))
HOLDS = (0., 0., 1., 0., 1., 2.)
NAMES = ('前进后右转90°', '朝前沿-y前进', '上升后左转90°',
         '保持机头后退', '原地下降', '向左侧飞返回')
TAKEOFF_TIMEOUT = LIMITS['takeoff']['timeout_s']
LEG_TIMEOUT = LIMITS['navigation']['leg_timeout_s']
LAND_TIMEOUT = LIMITS['landing']['timeout_s']
STABLE_SECONDS = LIMITS['takeoff']['stable_duration_s']
SERVICE_TIMEOUT = LIMITS['navigation']['rpc_timeout_s']
PREFLIGHT_MAP_TIMEOUT = LIMITS['readiness']['map_timeout_s']
PREFLIGHT_MAP_RETRY = LIMITS['readiness']['map_retry_s']
LEG_COVERAGE_TIMEOUT = LIMITS['readiness']['coverage_timeout_s']
STARTUP_READY_TIMEOUT = LIMITS['readiness']['startup_s']
STARTUP_READY_STABLE = LIMITS['readiness']['stable_s']
EXIT_REASON = 'OFFBOARD exited; explicit prepare/start required'


def parser():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--delay', type=float, default=3.)
    p.add_argument('--preview', action='store_true')
    p.add_argument('--dry-run', action='store_true')
    p.add_argument('--nav-config', default=os.path.join(os.path.dirname(__file__), 'outdoor_nav_yaw45.yaml'),
                   help='--dry-run reads this file; real run uses /drone_nav/config')
    p.add_argument('--out', default='')
    return p


def arguments(argv=None):
    p = parser()
    a = p.parse_args(argv)
    if not math.isfinite(a.delay) or not 1. <= a.delay <= 4.:
        p.error('--delay 要在 1~4 s 之间')
    return a


def profile(c):
    # Reject overrides that would silently change the approved flight envelope.
    expected = dict(takeoff_height=1., yaw_rate_deg=45., max_vel=1., max_acc=1.,
                    max_vel_z=.3, max_acc_z=.3)
    for k, v in expected.items():
        if not math.isfinite(float(c.get(k, float('nan')))) or abs(float(c[k]) - v) > 1e-9:
            raise ValueError('test10 要求 %s=%g，收到 %r' % (k, v, c.get(k)))
    if not c.get('map_id'):
        raise ValueError('map_id 为空')


def dry_run(a):
    import yaml
    with open(a.nav_config) as f:
        c = yaml.safe_load(f)['config']
    profile(c)
    print('test10 DRY RUN：不初始化 ROS、不启动链路、不写运行记录')
    print('配置：%s；地图：%s' % (a.nav_config, c['map_id']))
    print('人工解锁 → 等 %g s → OFFBOARD 自动起飞1 m → 实测稳定2 s' % a.delay)
    for i, (p, hold) in enumerate(zip(ROUTE, HOLDS), 1):
        print('#%d %s (%g,%g,%g,%g°)，额外保持%g s' % (i, NAMES[i-1], *p, hold))
    print('返回稳定 → prepare 后 /drone_nav/land 慢速下降（0.1 m/s）→ 近地速度下压 → 新鲜着地后普通上锁确认；只飞一圈，不自动解锁')
    print('水平8 m，范围2×2 m，高度1–2 m；yaw45°/s，上升0.3 m/s、0.3 m/s²，降落0.1 m/s')
    print('预计解锁至上锁70–90 s（非保证）；单起飞/航段20 s，慢速降落%g s 提醒' % LAND_TIMEOUT)
    if a.preview:
        print('PREVIEW：仅空中航线，不验证起飞/降落，不调用切模式服务')


# Allow a dry run or help without importing ROS, NumPy or creating subscribers.
if __name__ == '__main__' and ('--dry-run' in sys.argv or '-h' in sys.argv or '--help' in sys.argv):
    early = arguments()
    if early.dry_run:
        dry_run(early)
    raise SystemExit(0)

import numpy as np
import rospy
import actionlib
import tf2_ros
from mavros_msgs.msg import ExtendedState
from mavros_msgs.srv import SetMode
from std_srvs.srv import Trigger
from traj_utils.srv import CheckTrajectory
from drone_navigation.msg import ExecuteRouteAction
from drone_navigation.core import heading, wrap, check_goal_bounds
from drone_navigation.ros_common import age_metrics
from nav_forward import State, path_of, say
from nav_square import SquareState, SquareRunner, Stopped, STOP_REASON
from nav_global import GlobalRunner
from nav_land import EXT_TIMEOUT, FEEDBACK_TIMEOUT, Fc, precheck
from orange_gates import snapshot as threshold_snapshot
from orange_gates.events import (WarnTracker, capture_node_warnings, fault_event, format_error, format_warning,
                                 measurement, update_journal, record_state)
from orange_gates.policy import AIRBORNE, can_abort, policy_matches
from drone_flight_skills.runtime import FullFlightAdapter


def flight_problem(state, code, source, reason, metrics=(), *, mode_exit=False):
    """Remember only the first airborne trigger, leaving ground readiness and stopping to the caller."""
    if (getattr(state, 'phase', None) in AIRBORNE and getattr(state, 'monitor', False)
            and getattr(state, 'error_event', None) is None):
        with state.lock:
            if state.error_event is None:
                event = fault_event(code, reason, 'mission', source, rospy.Time.now().to_sec(), metrics)
                state.error_event = dict(event, phase=state.phase, mode_exit=mode_exit)
    return reason


def odometry_problem(state, pose):
    if pose is None:
        at = getattr(state, 'odom_at', None)
        metrics = [measurement('odom_gap', '导航里程计接收间隔', time.monotonic()-at,
                               getattr(state, 'odom_receive_timeout', None), 's')] if at else []
        return flight_problem(state, '0101' if at else '0103', 'P05', '/drone_nav/odom 断流或数值无效，' +
                              ('里程计过期' if at else '未收到里程计'), metrics)
    bad = [k for k, x in zip(('位置', '航向', '速度'), pose) if not np.isfinite(x).all()]
    return flight_problem(state, '0109', 'P02', '/drone_nav/odom 断流或数值无效，' + '、'.join(bad) + '非有限')


def check_fcu_feedback(state, fc, fcu, fcu_at, timeout, clock):
    if fcu is None or clock.monotonic() - fcu_at >= timeout or not fcu.connected:
        if fcu is None:
            raise Stopped(flight_problem(state, '0203', 'D10', '未收到飞控心跳'))
        if not fcu.connected:
            raise Stopped(flight_problem(state, '0201', 'D11', '飞控连接断开，connected=false'))
        raise Stopped(flight_problem(state, '0202', 'D10', '飞控心跳过期', [
            measurement('fcu_gap', '飞控心跳间隔', clock.monotonic()-fcu_at, timeout, 's', strict=True)]))
    record = getattr(state, 'record_warning', None)
    gap = clock.monotonic()-fcu_at
    warn_at = LIMITS['navigation']['fcu_warn_s']
    if gap > warn_at and record:
        record('0204', '飞控心跳延迟', source='D10', metric='fcu_gap', actual=gap, limit=warn_at,
               unit='s', duration_s=gap-warn_at, episode=fcu_at)
    if not fc.ext_fresh() or (pos := fc.pos()) is None or (descent := fc.descent()) is None:
        now = clock.monotonic()
        missing, readings = [], []
        codes = {'landed': '0207', 'position': '0205', 'vz': '0206'}
        for key, label, received, limit in (
                ('landed', '着地反馈', getattr(fc, 'landed_at', None), EXT_TIMEOUT),
                ('position', '局部位置', getattr(fc, 'p_at', None), FEEDBACK_TIMEOUT),
                ('vz', '垂直速度', getattr(fc, 'v_at', None), FEEDBACK_TIMEOUT)):
            if not isinstance(received, (int, float)) or not received:
                missing.append(label + '未收到')
                readings.append((key, None, None))
            elif now - received >= limit:
                missing.append(label + '过期')
                readings.append((key, now-received, limit))
        reason = '飞控着地/位置/速度状态断流' + ('，' + '、'.join(missing) if missing else '')
        if record:
            for key, elapsed, limit in readings:
                record(codes[key], reason, source='D10', metric=key + '_gap',
                       cause='missing' if elapsed is None else 'stale',
                       actual=elapsed, limit=limit, unit='s')
        return False
    if not np.isfinite(pos).all() or not math.isfinite(descent):
        invalid = '局部位置' if not np.isfinite(pos).all() else '垂直速度'
        raise Stopped(flight_problem(state, '0109', 'G11', '飞控位置/速度数值无效，' + invalid + '含非有限值'))
    why = state.estimator_fault()
    if why:
        raise Stopped(why)
    return not getattr(state, 'feedback_missing', False)


class FullState(SquareState):
    """Latch transient faults; allow only the explicitly requested mode transitions."""
    def __init__(self):
        self.phase = 'STARTUP'
        self.error_event = None
        self.fc = None
        self.initial_armed = None
        self.startup_armed = False
        self.arm_at = None
        self.land_requested = False
        self.land_confirmed_at = None
        self.disarmed_at = None
        self.offboard_entered_at = None
        super().__init__()

    def odometry_problem(self, pose):
        return odometry_problem(self, pose)

    def estimator_fault(self):
        with self.lock:
            source, why = self._ekf_diagnosis()
            self.feedback_missing = bool(why and source in ('D10', 'D12'))
            if not why:
                return ''
            metrics = []
            if source == 'D12':
                if self.est is None:
                    why += '，未收到估计器状态'
                else:
                    metrics = age_metrics(self.est, self.est_at, 'estimator', '估计器状态', LIMITS['navigation']['estimator_s'])
            elif source == 'D10':
                metrics = age_metrics(self.fc.ext, self.fc.landed_at, 'landed', '着地反馈', EXT_TIMEOUT)
            if self.feedback_missing:
                if getattr(self, 'record_warning', None):
                    self.record_warning('0208' if source == 'D12' else '0207', why, source=source, detail=dict(metrics=metrics), metric='estimate_feedback')
                return ''
            code = '0117' if self.est is not None and self.est.const_pos_mode_status_flag and self.resting_only() else '0116'
            if self.phase == 'TAKEOFF' and self.fc and self.fc.takeoff_transition and self.fc.takeoff_transition.expired:
                code = '0117'
            return flight_problem(self, code, source, why, metrics)

    def on_fcu(self, m):
        with self.lock:
            old = self.fcu
            if self.initial_armed is None:
                self.initial_armed = bool(m.armed)
            if self.phase == 'STARTUP' and m.armed:
                self.startup_armed = True
            State.on_fcu(self, m)
            if not self.monitor or not self.real:
                return
            if not m.connected:
                self.stop(flight_problem(self, '0201', 'D11', '飞控连接断开，connected=false'))
            landing = self.phase in ('LAND_REQUEST', 'LANDING')
            if landing:
                # The slow descent stays in OFFBOARD; only the pilot leaving it while still armed is a takeover.
                if m.armed and m.mode != 'OFFBOARD':
                    self.stop(flight_problem(self, '0401', 'D15', '降落期间飞手接管/模式改变：' + m.mode,
                                             mode_exit=m.connected and m.armed))
                if not m.armed:
                    self.disarmed_at = self.disarmed_at or time.monotonic()
                elif self.disarmed_at is not None:
                    self.stop('降落后重新解锁，本轮不重跑')
                return
            allowed = ('POSCTL', 'OFFBOARD') if self.phase == 'OFFBOARD_ENTRY' else (
                ('OFFBOARD',) if self.phase in ('TAKEOFF', 'ROUTE', 'HOVER') else ('POSCTL',))
            if m.mode not in allowed:
                self.stop(flight_problem(self, '0401', 'D15', '飞手接管/模式改变：' + m.mode,
                                         mode_exit=m.connected and m.armed))
            if self.phase == 'OFFBOARD_ENTRY':
                if m.mode == 'OFFBOARD':
                    self.offboard_entered_at = self.offboard_entered_at or time.monotonic()
                elif self.offboard_entered_at is not None:
                    self.stop('切入 OFFBOARD 后又切出，本轮终止')
            if self.phase == 'PREFLIGHT' and m.armed:
                self.stop('预检未结束就解锁，不触发起飞')
            if self.phase == 'WAIT_ARM' and old is not None and not old.armed and m.armed:
                self.arm_at = time.monotonic()
            if self.phase in ('COUNTDOWN', 'OFFBOARD_ENTRY', 'TAKEOFF', 'ROUTE', 'HOVER') and not m.armed:
                self.stop(flight_problem(self, '0402', 'D15', '飞控上锁，本轮终止'))
            if self.phase == 'WAIT_ARM' and self.arm_at is not None and not m.armed:
                self.stop('解锁后又上锁，本轮终止')

    def ekf_diagnosis(self):
        with self.lock:
            return self._ekf_diagnosis()

    def _ekf_diagnosis(self):
        source, why = super().ekf_diagnosis()
        ground = self.fc is not None and self.fc.on_ground()
        ground_phase = self.phase in ('STARTUP', 'PREFLIGHT', 'WAIT_ARM', 'COUNTDOWN',
                                      'OFFBOARD_ENTRY', 'TAKEOFF', 'LAND_REQUEST', 'LANDING')
        const_only = why == '飞控 EKF 处于 const_pos（飞机静止在地面时 PX4 就报这个，起飞后消失）'
        if self.phase == 'TAKEOFF' and self.fc is not None and self.fc.takeoff_transition is not None:
            if why and not const_only:
                return source, why
            return self.fc.takeoff_transition.diagnosis(self.est, self.est_at, self.fc.ext, self.fc.landed_at)
        if ground and ground_phase and const_only:
            return '', ''
        # PX4 raises const_pos a moment before its landed state flips at touchdown: within 5 cm of the
        # recorded ground reference during the descent this is the ground, not an estimate fault.
        h = self.fc.agl() if self.fc is not None else None
        if const_only and self.phase in ('LAND_REQUEST', 'LANDING') and h is not None and h <= .05:
            return '', ''
        return source, why

    def on_est(self, m):
        with self.lock:
            State.on_est(self, m)
            if self.phase == 'TAKEOFF' and self.fc is not None and self.fc.takeoff_transition is not None:
                self.fc.takeoff_transition.on_estimator(m)
            if self.monitor and self.real:
                why = self.estimator_fault()
                if why:
                    self.stop(why)

    def begin(self, real, map_id):
        with self.lock:
            self.error_event = None
            self.monitor_start_wall = time.time()
            super().begin(real, map_id)

    def _latch_error(self, status):
        # Cancel and FAULT use separate topics. Keep the first timestamped evidence
        # even if cancellation, a later IDLE or an abort hook replaces the status.
        event = status.get('error_event')
        if (self.monitor and self.error_event is None and status.get('state') == 'FAULT'
                and policy_matches(status) and policy_matches(event)
                and event.get('level') == 'ERROR' and can_abort(event.get('code'))
                and event.get('code') == status.get('error_code')
                and isinstance(event.get('wall'), (int, float))
                and event['wall'] >= self.monitor_start_wall):
            self.error_event = dict(event, phase=self.phase)

    def on_status(self, m, name):
        with self.lock:
            if name != 'gateway_status':
                SquareState.on_status(self, m, name)
                if name == 'executor_status' or (name == 'input_status' and self.in_flight()):
                    self._latch_error(self.st[name])
                return
            State.on_status(self, m, name)
            d = self.st[name]
            # The gateway owns the slow descent, so its state replaces the old AUTO.LAND confirmation.
            land = d.get('land')
            if self.land_requested and self.phase in ('LAND_REQUEST', 'LANDING'):
                if land in ('DESCENDING', 'PRESSING', 'TOUCHED', 'DONE'):
                    self.land_confirmed_at = self.land_confirmed_at or time.monotonic()
                elif land == 'STOPPED' and self.land_confirmed_at is not None and not (
                        self.fc is not None and self.fc.on_ground() and
                        self.fcu is not None and not self.fcu.armed):
                    self.stop('降落中止：' + (d.get('reason') or '网关停止下降'))
            if d.get('state') == 'FAULT':
                reason = d.get('reason', '')
                normal = reason == STOP_REASON
                normal_exit = (reason == EXIT_REASON and self.land_requested and
                               self.phase in ('LAND_REQUEST', 'LANDING'))
                resting = (reason == 'PX4 local estimate unavailable' and self.fc is not None and
                           self.fc.on_ground() and not self.ekf_problem() and
                           self.phase in ('PREFLIGHT', 'WAIT_ARM', 'LANDING'))
                if not (normal or normal_exit or resting):
                    self._latch_error(d)
                    self.stop('网关故障：' + reason)
                elif self.in_flight() and policy_matches(d) and d.get('error_code') in ('0201', '0202', '0203'):
                    # The landing mode-exit exemption must not hide a recorded disconnect.
                    self._latch_error(d)
            if self.monitor and d.get('real_output') is not self.real:
                self.stop('网关输出模式改变')


def check_frozen_transform(reference, current, airborne, warn):
    for metric, delta, unit in (('map_rotation_norm', current[0] - reference[0], ''),
                                ('map_translation_m', current[1] - reference[1], 'm')):
        actual, limit = float(np.linalg.norm(delta)), LIMITS['localization'][metric]
        if actual > limit:
            if not airborne:
                raise Stopped('地图变换已重置，保持本趟冻结参考')
            warn('0139', '地图变换已重置，保持本趟冻结参考', source='D09', metric=metric,
                 actual=actual, limit=limit, unit=unit)


class FullRunner(GlobalRunner):
    test_name = 'test10'
    route_name = '完整室外综合测试'
    record_prefix = 'test10'
    arm_prompt = '起飞预检通过：通道6开录包，然后 POSCTL 地面人工解锁；起飞后逐段检查目标，只触发这一轮'
    takeoff_min_odom_z = -math.inf
    route = ROUTE
    holds = HOLDS
    names = NAMES
    @property
    def leg_timeout(self):
        return LEG_TIMEOUT

    def verify_profile(self):
        profile(self.cfg)

    def preflight_targets(self):
        return self.goals, self.names

    def __init__(self, args, cfg, state, buf, prepare, check, client, fc,
                 prepare_takeoff=None, takeoff=None, land=None, set_mode=None):
        args.points, args.hold, args.check_segments, args.max_start_offset = list(self.route), 0., False, 3.
        super().__init__(args, cfg, state, buf, prepare, check, client)
        self.fc = fc
        self.s.fc = fc
        self.prepare_takeoff, self.takeoff, self.set_mode = prepare_takeoff, takeoff, set_mode
        self.used = False
        self.flight = None
        self.warnings = WarnTracker(time)
        self.s.record_warning = self.warn
        self.flight_path = None
        self.ground_z = None
        self.deadline = None
        self.current = None
        self.holding = False
        self.stage_deadline = None
        self.map_deadline = None
        self.prepare = lambda: self.service_call('prepare', prepare, stopped=True, preparing=True)
        self.check = lambda path: self.service_call('check_trajectory', check, path)
        self.prepare_takeoff = lambda: self.service_call('prepare_takeoff', prepare_takeoff)
        self.takeoff = lambda: self.service_call('takeoff', self.dispatch_takeoff, takeoff)
        self.land_start = lambda: self.service_call('land', land)
        self.set_mode = lambda **kw: self.service_call('set_mode', set_mode, **kw)

    def dispatch_takeoff(self, service):
        return service()

    def service_call(self, name, service, *args, stopped=False, preparing=False, **kwargs):
        """Bound a stalled RPC without retrying an ambiguously delivered request.

        ROS cannot revoke an already delivered RPC. On timeout/guard failure the
        daemon may finish that request, but it cannot issue ANY follow-up command.
        """
        self.guard(stopped=stopped, preparing=preparing)
        done, abandoned, result = threading.Event(), threading.Event(), {}
        start = time.monotonic()
        until = min(start + SERVICE_TIMEOUT, self.stage_deadline or math.inf,
                    self.map_deadline or math.inf)
        event = dict(service=name, request=kwargs, wall=time.time(), phase=self.s.phase)
        if name == 'check_trajectory' and args:
            path = args[0]
            event['request'] = dict(frame_id=path.header.frame_id,
                                   positions=[[p.pose.position.x, p.pose.position.y, p.pose.position.z]
                                              for p in path.poses])
        if self.flight is not None:
            self.flight.setdefault('services', []).append(event)
            self.save()

        def deliver():
            try:
                if not abandoned.is_set():
                    result['reply'] = service(*args, **kwargs)
            except Exception as e:
                result['error'] = e
            finally:
                done.set()

        threading.Thread(target=deliver, daemon=True).start()
        try:
            while not done.wait(.01):
                self.guard(stopped=stopped, preparing=preparing)
                if time.monotonic() >= until:
                    raise Stopped('%s 服务调用超时，本轮终止，不重发请求' % name)
                time.sleep(.02)
            self.guard(stopped=stopped, preparing=preparing)
            if time.monotonic() >= until:
                raise Stopped('%s 服务调用超时，本轮终止，不重发请求' % name)
            if 'error' in result:
                raise Stopped('%s 服务调用失败：%s' % (name, result['error']))
            reply = result['reply']
            event['result'] = {k: getattr(reply, k) for k in ('success', 'message', 'mode_sent', 'valid', 'reason')
                               if hasattr(reply, k)}
            return reply
        except BaseException as e:
            abandoned.set()
            event['error'] = str(e)
            raise
        finally:
            event.update(end_wall=time.time(), elapsed_s=time.monotonic()-start)
            self.save()

    def snapshot(self):
        p, fp, f = self.s.pose(), self.fc.pos(), self.s.fcu
        valid_pose = p is not None and np.isfinite(np.r_[p[0], p[1], p[2]]).all()
        return dict(error_event=getattr(self.s, 'error_event', None),
                    error_code=self.s.get('gateway_status', 'error_code') or self.s.get('executor_status', 'error_code'),
                    mode=f.mode if f else None, armed=bool(f.armed) if f else None,
                    landed=self.fc.landed if self.fc.ext_fresh() else None,
                    fc_position=fp.tolist() if fp is not None and np.isfinite(fp).all() else None,
                    odom_position=p[0].tolist() if valid_pose else None,
                    speed=p[2] if valid_pose else None,
                    gateway=self.s.get('gateway_status'), takeoff=self.s.get('gateway_status', 'takeoff'),
                    land=self.s.get('gateway_status', 'land'),
                    land_press_source=self.s.get('gateway_status', 'land_press_source'),
                    land_target_z=self.s.get('gateway_status', 'land_target_z'),
                    land_ground_z=self.s.get('gateway_status', 'land_ground_z'),
                    land_limit_z=self.s.get('gateway_status', 'land_limit_z'),
                    land_limit_reached=self.s.get('gateway_status', 'land_limit_reached'),
                    land_z_velocity_only=self.s.get('gateway_status', 'land_z_velocity_only'),
                    land_command_vz=self.s.get('gateway_status', 'land_command_vz'),
                    land_disarm_requests=self.s.get('gateway_status', 'land_disarm_requests'),
                    land_disarm_result=self.s.get('gateway_status', 'land_disarm_result'))

    def warn(self, code, message, detail=None, **kw):
        if self.warnings.record(code, message, self.s.phase, detail, **kw):
            say(format_warning(code, message, **kw))

    def save(self):
        if self.flight is not None:
            if 'thresholds' not in self.flight:
                self.flight['thresholds'] = threshold_snapshot()
            capture_node_warnings(self.flight, self.s.get)
            update_journal(self.flight, self.warnings)
        super().save()
        if self.flight_path:
            temp = self.flight_path + '.tmp'
            with open(temp, 'w') as f:
                json.dump(self.flight, f, indent=1, ensure_ascii=False, allow_nan=False)
            os.replace(temp, self.flight_path)

    def phase(self, name):
        with self.s.lock:
            self.s.phase = name
        if self.flight is not None:
            self.flight['phases'].append(dict(phase=name, wall=time.time(), ros=rospy.Time.now().to_sec(),
                                              state=self.snapshot()))
            self.save()
        say(self.test_name + ' 阶段：' + name)

    def guard(self, stopped=False, preparing=False):
        while True:
            self.feedback_ready = True
            self._guard_once(stopped, preparing)
            if self.feedback_ready and self.s.get('gateway_status', 'motion_blocked') is not True:
                return
            if getattr(self, 'wait_checks', None):
                for check in self.wait_checks:
                    check()
            time.sleep(.04)

    def _guard_once(self, stopped, preparing):
        if rospy.is_shutdown():
            raise Stopped('ROS 已退出')
        capture_node_warnings(self.flight, self.s.get)
        why = self.s.issue or self.inputs_problem()
        if why:
            raise Stopped(why)
        if self.reference is not None:
            try:
                r, t = self.transform()
            except (Stopped, tf2_ros.LookupException, tf2_ros.ConnectivityException, tf2_ros.ExtrapolationException) as exc:
                if not self.s.in_flight():
                    raise
                self.warn('0140', str(exc), source='D09', metric='transform_status', actual=str(exc))
            else:
                check_frozen_transform(self.reference, (r, t), self.s.in_flight(), self.warn)
        if self.real:
            # on_fcu updates the mode and its entry latch together. Keep this check on one heartbeat.
            with self.s.lock:
                f, fcu_at = self.s.fcu, self.s.fcu_at
                offboard_entered_at = self.s.offboard_entered_at
            self.feedback_ready = check_fcu_feedback(self.s, self.fc, f, fcu_at, LIMITS['navigation']['fcu_timeout_s'], time)
            phase = self.s.phase
            allowed = {'PREFLIGHT': ('POSCTL',), 'WAIT_ARM': ('POSCTL',),
                       'COUNTDOWN': ('POSCTL',), 'OFFBOARD_ENTRY': ('POSCTL', 'OFFBOARD'),
                       'TAKEOFF': ('OFFBOARD',), 'ROUTE': ('OFFBOARD',), 'HOVER': ('OFFBOARD',),
                       'LAND_REQUEST': ('OFFBOARD', 'POSCTL') if not f.armed and self.fc.on_ground() else ('OFFBOARD',),
                       'LANDING': ('OFFBOARD', 'POSCTL') if not f.armed else ('OFFBOARD',)}[phase]
            if f.mode not in allowed:
                raise Stopped(flight_problem(self.s, '0401', 'D15', '飞手接管/模式改变：' + f.mode,
                                             mode_exit=f.connected and f.armed))
            if phase == 'OFFBOARD_ENTRY' and f.mode != 'OFFBOARD' and offboard_entered_at is not None:
                raise Stopped('切入 OFFBOARD 后又切出，本轮终止')
            if self.feedback_ready and phase in ('ROUTE', 'HOVER') and self.fc.landed != ExtendedState.LANDED_STATE_IN_AIR:
                raise Stopped(flight_problem(self.s, '0801', 'G23', '航线期间飞控不再报在空中，landed_state=%s' % self.fc.landed))
            if phase in ('COUNTDOWN', 'OFFBOARD_ENTRY', 'TAKEOFF', 'ROUTE', 'HOVER') and not f.armed:
                raise Stopped(flight_problem(self.s, '0402', 'D15', '飞控上锁'))
            if phase == 'PREFLIGHT' and f.armed:
                raise Stopped('预检期间已解锁')
            if self.feedback_ready and phase in ('PREFLIGHT', 'WAIT_ARM', 'COUNTDOWN', 'OFFBOARD_ENTRY') and not self.fc.on_ground():
                raise Stopped('地面预检/起飞准备期间不在地面')
            if phase in ('LAND_REQUEST', 'LANDING') and self.s.disarmed_at is not None and not self.fc.on_ground():
                if time.monotonic() - self.s.disarmed_at > 2.:
                    raise Stopped('已上锁但没有新鲜着地确认，不算成功')
        if self.s.phase in ('ROUTE', 'HOVER') or not self.real:
            super().guard(stopped=stopped, preparing=preparing)
            self.trace_leg()
        elif self.s.phase == 'TAKEOFF' and self.s.get('gateway_status') != 'READY':
            raise Stopped('起飞网关不再 READY')
        if self.stage_deadline is not None and time.monotonic() >= self.stage_deadline:
            if self.s.phase in ('LAND_REQUEST', 'LANDING', 'TAKEOFF'):
                limit = LIMITS['takeoff' if self.s.phase == 'TAKEOFF' else 'landing']['timeout_s']
                self.warn('0810' if self.s.phase == 'TAKEOFF' else '0819', '动作确认超时，继续监护',
                          source='D23' if self.s.phase == 'TAKEOFF' else 'D29',
                          metric='stage_elapsed', actual=time.monotonic()-self.stage_deadline+limit,
                          limit=limit, unit='s')
                self.stage_deadline = None
                return
            if self.s.phase in ('COUNTDOWN', 'OFFBOARD_ENTRY'):
                countdown = self.s.phase == 'COUNTDOWN'
                limits = LIMITS['takeoff']
                limit = limits['prepare_timeout_s'] if countdown else limits['mode_attempts'] * limits['mode_retry_s']
                self.warn('0870' if countdown else '0859', self.s.phase + ' 阶段等待超时',
                          source='D20' if countdown else 'D21', metric='stage_deadline',
                          actual=time.monotonic()-self.stage_deadline+limit, limit=limit, unit='s')
                self.stage_deadline = None
            else:
                raise Stopped(self.s.phase + ' 阶段等待超时')
        if self.deadline is not None and time.monotonic() >= self.deadline:
            self.warn('0811', '单段任务超时，继续等待', source='D26', metric='leg_elapsed',
                      actual=time.monotonic() - self.deadline + self.leg_timeout, limit=self.leg_timeout, unit='s')
            self.deadline = None
        if self.holding and self.current == len(self.route) - 1:
            self.check_return()

    def check_return(self):
        p = self.s.pose()
        if p is None or np.linalg.norm(p[0] - self.goals[-1]) > .15 or p[2] > .1 or \
                abs(wrap(p[1] - self.yaws[-1])) > math.radians(5):
            raise Stopped('返回点位置/速度/航向未稳定，不降落')

    def hold_for(self, i):
        return self.holds[i]

    def trace_leg(self):
        if self.current is None or not self.record or len(self.record['legs']) <= self.current:
            return
        leg = self.record['legs'][self.current]
        p = self.s.pose()
        if not p:
            return
        near = np.linalg.norm(p[0] - self.goals[self.current]) <= .15 and p[2] <= .1
        yaw_gap = abs(wrap(p[1] - self.yaws[self.current]))
        label = ('HOLD' if self.holding else 'TURN' if near and yaw_gap > math.radians(5) and
                 self.s.get('executor_status') == 'HOLD' else 'SETTLING' if near and
                 yaw_gap <= math.radians(5) else 'MOTION')
        events = leg.setdefault('phases', [])
        if not events or events[-1]['phase'] != label:
            events.append(dict(phase=label, wall=time.time(), ros=rospy.Time.now().to_sec(),
                               state=self.snapshot()))
            self.save()

    def pause(self, seconds, **guards):
        self.holding = bool(guards.get('stopped')) and self.current is not None
        try:
            return super().pause(seconds, **guards)
        finally:
            self.holding = False

    def send_leg(self, i, goal, goal_map, yaw_map):
        self.wait_leg_coverage(i, goal)
        self.current = i
        self.deadline = time.monotonic() + self.leg_timeout
        try:
            # Existing action/result/bounds/cancel/reprepare semantics stay unchanged.
            return super().send_leg(i, goal, goal_map, yaw_map)
        finally:
            self.deadline = None
            self.current = None

    def expected_takeoff_map_z(self):
        return 1.

    def ground_geometry(self):
        p, a, speed = self.s.pose()
        r, t = self.reference
        here = r @ p + t
        if np.linalg.norm(here[:2]) > .30 or abs(here[2]) > .10:
            raise Stopped('起点不在 map 原点附近（水平≤0.30 m、高度±0.10 m），拒绝固定路线')
        if abs(wrap(heading(r, a))) > math.radians(10):
            raise Stopped('起飞机头偏离 map 0° 超过10°')
        if speed > .1:
            raise Stopped('地面未静止')
        return p

    def create_records(self):
        out = os.path.expanduser(self.a.out or '~/test_data/nav_test/' + time.strftime('%Y%m%d_%H%M%S') + '_' + self.test_name)
        os.makedirs(out, exist_ok=True)
        suffix = '%s_%d' % (time.strftime('%H%M%S'), time.time_ns())
        self.record_path = os.path.join(out, 'goal_' + self.test_name + '_' + suffix + '.json')
        self.flight_path = os.path.join(out, 'flight_' + self.test_name + '_' + suffix + '.json')
        self.flight = dict(test=self.test_name, map_id=self.cfg['map_id'], real_output=self.real,
                           phases=[], end='RUNNING', start_wall=time.time(), start_ros=rospy.Time.now().to_sec())
        self.record = dict(test=self.test_name, map_id=self.cfg['map_id'], real_output=self.real,
                           trigger='manual_arm', goals_map=[list(p[:3]) for p in self.route],
                           goal_yaw_map_deg=[p[3] for p in self.route], legs=[], hold_s=list(self.holds),
                           end='RUNNING', start_wall=time.time(), start_ros=rospy.Time.now().to_sec())
        self.save()

    def preflight(self):
        self.verify_profile()
        self.guard()
        if self.s.initial_armed or self.s.startup_armed or self.s.fcu.armed or not self.fc.on_ground() or self.fc.ground_z is None:
            raise Stopped('必须从地面上锁状态启动，不自动上锁/解锁')
        self.reference = self.transform()  # Only capture ONCE, before any arming.
        p = self.ground_geometry()
        self.goals_map = np.array([p[:3] for p in self.route]).reshape(-1, 3)
        r, t = self.reference
        yaw = self.s.pose()[1]
        if np.linalg.norm((r @ np.array([math.cos(yaw), math.sin(yaw), 0.]))[:2]) < .9:
            raise Stopped('地图变换不能保持水平航向')
        self.goals = (self.goals_map - t) @ r
        self.yaw_map = np.radians([p[3] for p in self.route])
        self.yaws = np.array([heading(r.T, a) for a in self.yaw_map])
        targets, names = self.preflight_targets()
        expected = p + np.array([0., 0., self.cfg['takeoff_height']])
        check_goal_bounds(np.vstack([expected, targets]), self.cfg,
                          ['预计起飞终点'] + list(names))
        if getattr(self.a, 'no_planner', False) and not self.route:
            say('无规划器底座模式（--attach-base）：跳过 /drone_nav/check_trajectory 体素预检，保留边界/限高/绞盘/着地守卫')
            self.flight['preflight_checks'] = []
            self.flight['planner_map_check_skipped'] = True
        else:
            self.preflight_map(np.vstack([expected, targets]), ['预计起飞终点'] + list(names), p)
        self.record.update(goals_odom=self.goals.tolist(), goal_yaw_odom_deg=np.degrees(self.yaws).tolist(),
                           transform_rotation=r.tolist(), transform_translation=t.tolist(),
                           max_vel=self.cfg['max_vel'], max_acc=self.cfg['max_acc'])
        self.flight.update(transform_rotation=r.tolist(), transform_translation=t.tolist(),
                           start_ground=self.snapshot(), goal_record=os.path.basename(self.record_path))
        self.save()

    def preflight_map(self, targets, names, start):
        self.map_deadline = time.monotonic() + PREFLIGHT_MAP_TIMEOUT
        try:
            return self.check_ground_map(targets, names, start)
        finally:
            self.map_deadline = None

    def check_ground_map(self, targets, names, start):
        """Retry only read-only map checks, while still disarmed on the ground.

        READY is input freshness, not coverage. The takeoff endpoint must be known;
        only future unknown goals may be deferred to strict per-leg observation.
        Never defer an occupied goal or retry a flight command, ambiguous RPC or fault.
        """
        started = self.map_deadline - PREFLIGHT_MAP_TIMEOUT
        attempt = 0
        last_detail = '地图覆盖检查未完成'
        while True:
            attempt += 1
            for index, (target, name) in enumerate(zip(targets, names)):
                self.guard()
                if self.s.fcu.armed or not self.fc.on_ground():
                    raise Stopped('地图预检等待期间必须保持地面上锁')
                if np.linalg.norm(self.ground_geometry() - start) > .05:
                    raise Stopped('地图预检等待期间机体移动超过5 cm，重新放置后启动')
                if time.monotonic() >= self.map_deadline:
                    raise Stopped('起飞终点/路线目标包络预检等待%g s仍未通过：%s' %
                                  (PREFLIGHT_MAP_TIMEOUT, last_detail))
                reply = self.check(path_of([target]))
                reason = getattr(reply, 'reason', 'clear' if reply.valid else 'unknown/occupied')
                unknown = reason.startswith(('unknown footprint', 'unknown path center'))
                deferred = index > 0 and not reply.valid and unknown
                self.flight.setdefault('preflight_checks', []).append(dict(
                    attempt=attempt, target_index=index, target_name=name,
                    target_odom=target.tolist(), valid=bool(reply.valid), reason=reason,
                    deferred_until_leg=deferred,
                    elapsed_s=time.monotonic()-started))
                self.save()
                if reply.valid:
                    continue
                if deferred:
                    # The ground view need not cover every future hover point. This is NOT a
                    # free-space approval: the goal must pass again before its own leg is sent.
                    continue
                retryable = reason.startswith(('unknown footprint', 'unknown path center')) or (
                    reason == 'stale map or invalid frame')
                elapsed = time.monotonic() - started
                detail = '目标%d（%s） %s：%s' % (index, name, target.tolist(), reason)
                last_detail = detail
                if not retryable:
                    raise Stopped('起飞终点/路线目标包络预检拒绝：' + detail)
                if elapsed >= PREFLIGHT_MAP_TIMEOUT:
                    raise Stopped('起飞终点/路线目标包络预检等待%g s仍未通过：%s' %
                                  (PREFLIGHT_MAP_TIMEOUT, detail))
                say('地面上锁等待地图覆盖（%.1f/%g s）：%s' %
                    (elapsed, PREFLIGHT_MAP_TIMEOUT, detail))
                self.pause(min(PREFLIGHT_MAP_RETRY, PREFLIGHT_MAP_TIMEOUT-elapsed))
                break  # Restart the complete target sweep against fresh map evidence.
            else:
                checks = [x for x in self.flight['preflight_checks'] if x['attempt'] == attempt]
                self.flight['deferred_ground_targets'] = [x for x in checks if x['deferred_until_leg']]
                if self.flight['deferred_ground_targets']:
                    say('起飞点预检通过；后续目标 %s 地面尚未观测，逐段出发前再核验，不向未知目标发指令' %
                        ','.join(str(x['target_index']) for x in self.flight['deferred_ground_targets']))
                self.save()
                return

    def wait_leg_coverage(self, i, goal):
        """Hold at the current verified point until this leg's goal is observed free."""
        hold = self.s.pose()[0].copy()
        started, attempt, last_reason = time.monotonic(), 0, '尚未完成检查'
        self.map_deadline = started + LEG_COVERAGE_TIMEOUT
        try:
            while True:
                self.guard()
                p = self.s.pose()
                if np.linalg.norm(p[0]-hold) > .15 or p[2] > .15:
                    raise Stopped('#%d 等待目标观测期间悬停位置/速度未稳定，本轮终止' % (i+1))
                if time.monotonic() >= self.map_deadline:
                    raise Stopped('#%d 目标包络等待%g s仍未通过：%s；保持当前点，不发本段目标' %
                                  (i+1, LEG_COVERAGE_TIMEOUT, last_reason))
                attempt += 1
                reply = self.check(path_of([goal]))
                last_reason = getattr(reply, 'reason', 'clear' if reply.valid else 'unknown/occupied')
                self.flight.setdefault('leg_coverage_checks', []).append(dict(
                    leg=i+1, attempt=attempt, target_odom=goal.tolist(), hold_odom=hold.tolist(),
                    valid=bool(reply.valid), reason=last_reason, elapsed_s=time.monotonic()-started))
                self.save()
                if reply.valid:
                    return
                if not (last_reason.startswith(('unknown footprint', 'unknown path center')) or
                        last_reason == 'stale map or invalid frame'):
                    raise Stopped('#%d 目标包络检查拒绝：%s' % (i+1, last_reason))
                say('#%d 悬停等待目标观测（%.1f/%g s）：%s；尚未发送本段目标' %
                    (i+1, time.monotonic()-started, LEG_COVERAGE_TIMEOUT, last_reason))
                self.pause(min(PREFLIGHT_MAP_RETRY, max(0., self.map_deadline-time.monotonic())))
        finally:
            self.map_deadline = None

    def wait_arm(self):
        self.phase('WAIT_ARM')
        say(self.arm_prompt)
        while self.s.arm_at is None:
            self.guard()
            self.ground_geometry()
            time.sleep(.05)
        self.guard()
        self.ground_geometry()
        self.ground_z = float(self.fc.pos()[2])  # Freeze: Fc starts updating ground_z again after disarming.
        self.flight.update(arm_wall=time.time(), ground_z=self.ground_z)

    def trigger_takeoff(self):
        FullFlightAdapter(self, time, Stopped, precheck).takeoff()

    def record_takeoff_stable(self, position):
        self.flight['takeoff_stable'] = self.snapshot()

    def fly_route(self):
        self.phase('ROUTE')
        for i, (goal, gm, yaw) in enumerate(zip(self.goals, self.goals_map, self.yaw_map)):
            if i:
                self.reprepare()
            self.send_leg(i, goal, gm, yaw)
        self.guard(stopped=True)
        self.check_return()
        self.record['end'] = 'SUCCEEDED'
        self.record['end_wall'] = time.time()
        self.save()

    def land_timeout_reason(self):
        if self.fc.on_ground():
            return '慢速降落%g s超时：已确认着地但尚未上锁，请飞手确认' % LAND_TIMEOUT
        return '慢速降落%g s超时：未检测到新鲜着地确认，请飞手接管' % LAND_TIMEOUT

    def route_finished(self):
        return len(self.record['legs']) == len(self.route) and all(
            leg['end'] == 'SUCCEEDED' for leg in self.record['legs'])

    def prepare_for_landing(self):
        self.reprepare()

    def land_once(self):
        self.guard(stopped=True)
        self.check_return()
        why = precheck(self.s, self.fc)
        if why:
            raise Stopped('降落预检拒绝：' + why)
        # Check the last action really succeeded; never clear an arbitrary fault.
        if not self.route_finished():
            raise Stopped('路线没有全部成功，不自动降落')
        FullFlightAdapter(self, time, Stopped, precheck).land()

    def run_once(self):
        if self.used:
            raise Stopped(self.test_name + ' 已执行过一轮，禁止自动重跑')
        self.used = True
        self.create_records()
        self.s.begin(True, self.cfg['map_id'])
        try:
            self.phase('PREFLIGHT')
            self.preflight()
            self.wait_arm()
            self.trigger_takeoff()
            self.fly_route()
            self.land_once()
            self.flight['end'] = 'SUCCEEDED'
            self.phase('DONE')
            if self.fc.on_ground() and not self.s.fcu.armed:
                say(self.test_name + ' 完整成功：已确认着地且上锁。先停止通道6录包，再拿飞机，最后 Ctrl+C')
            else:
                say(self.test_name + ' 航线完成，终点保持，请飞手接管降落')
            return True
        except BaseException as e:
            cancel_error = ''
            if self.active:
                try:
                    self.client.cancel_goal()
                except Exception as failure:
                    cancel_error = '；取消请求异常：' + str(failure)
                self.active = False
            reason = 'Ctrl+C，本轮永久终止' if isinstance(e, KeyboardInterrupt) else str(e)
            reason += cancel_error
            if self.record['end'] == 'RUNNING':
                self.record.update(end='INTERRUPTED' if isinstance(e, KeyboardInterrupt) else 'ABORTED', reason=reason)
                if self.record['legs'] and self.record['legs'][-1]['end'] == 'RUNNING':
                    self.record['legs'][-1].update(end=self.record['end'], reason=reason)
            if isinstance(e, KeyboardInterrupt):
                record_state(self.flight, 'D14', '用户主动取消任务', self.s.phase, time.time())
            self.flight.update(end='INTERRUPTED' if isinstance(e, KeyboardInterrupt) else 'ABORTED', reason=reason,
                               stop_state=self.snapshot())
            event = self.flight['stop_state'].get('error_event')
            if event:
                say(format_error(event))
            if (self.s.fcu is not None and not self.s.fcu.armed and self.fc.on_ground() and
                    self.s.phase in ('PREFLIGHT', 'WAIT_ARM')):
                say(self.test_name + ' 地面终止：%s；未进入自动起飞，保持上锁。定位链路保留' % reason)
            else:
                say(self.test_name + ' 终止：%s；不会续飞/抢回模式。定位链路保留，请飞手接管或监视已开始的降落' % reason)
            if isinstance(e, KeyboardInterrupt):
                raise
            return False
        finally:
            self.s.end()
            self.deadline = self.stage_deadline = None
            self.flight.update(end_wall=time.time(), end_ros=rospy.Time.now().to_sec())
            self.save()
            say('完整流程记录：' + self.flight_path)


def wait_ground_ready(runner, released=None):
    """Wait for the pilot's ground mode selection before enabling flight monitoring.

    An initial ALTCTL is a missing startup condition, not an in-flight takeover.
    Never switch modes here; any observed arming permanently cancels this start.
    """
    s, fc = runner.s, runner.fc
    end = time.monotonic() + STARTUP_READY_TIMEOUT
    healthy_at, last_note = None, None
    while True:
        f = s.fcu
        if s.initial_armed or s.startup_armed or (f is not None and f.armed):
            raise Stopped('启动等待期间已解锁，本轮取消；保持上锁后重新启动，不自动起飞')
        if rospy.is_shutdown():
            raise Stopped('ROS 已退出')
        if fc.ext_fresh() and not fc.on_ground():
            raise Stopped('启动时不在地面，不触发自动起飞')
        est_why = s.ekf_problem()
        why = runner.inputs_problem()
        if f is None or not f.connected or time.monotonic()-s.fcu_at >= 2.:
            why = '飞控状态未就绪或断流'
        elif not fc.ext_fresh() or fc.pos() is None or fc.descent() is None or fc.ground_z is None:
            why = '飞控位置/速度/着地状态未就绪'
        elif est_why and not s.resting_only():
            why = '飞控数据流未就绪：' + est_why
        elif f.mode != 'POSCTL':
            why = '地面模式未就绪：当前 %s，请保持上锁，用遥控器切到 POSCTL（定点）' % f.mode
        if not why:
            healthy_at = time.monotonic() if healthy_at is None else healthy_at
            if time.monotonic()-healthy_at >= STARTUP_READY_STABLE and (released is None or released()):
                say('地面启动条件就绪：POSCTL、上锁、着地及输入稳定，开始包络预检')
                return
        else:
            healthy_at = None
            if why != last_note:
                say('%s；等待就绪后自动继续预检（最多 %g s），不要提前解锁，无需重启脚本' %
                    (why, STARTUP_READY_TIMEOUT))
                last_note = why
        if time.monotonic() >= end:
            raise Stopped('启动就绪等待%g s超时：%s；保持上锁后重新启动' %
                          (STARTUP_READY_TIMEOUT, why or '输入尚未连续稳定'))
        time.sleep(.05)


def main():
    a = arguments(rospy.myargv()[1:])
    if a.preview:
        # This path never even constructs takeoff or set_mode service proxies.
        from nav_global import serve
        a.points, a.hold, a.check_segments, a.max_start_offset = list(ROUTE), 0., False, 3.
        class PreviewRunner(GlobalRunner):
            test_name = record_prefix = 'test10'
            def __init__(self, args, cfg, *services):
                profile(cfg)
                super().__init__(args, cfg, *services)
            def hold_for(self, i):
                return HOLDS[i]
        say('test10 PREVIEW：仅预览空中六段，不验证起飞/降落，不切飞控模式')
        return serve('nav_test10_preview', a, PreviewRunner)
    return run_full(a, FullRunner, 'test10')


def run_full(a, runner_cls, test_name, state_cls=None, wait_release=None, released=None):
    rospy.init_node(test_name, anonymous=True, disable_signals=True)
    s = (state_cls or FullState)()
    fc = Fc(s)
    s.fc = fc
    buf = tf2_ros.Buffer()
    listener = tf2_ros.TransformListener(buf)  # noqa: F841
    if wait_release is not None:
        wait_release(s)
    end = time.monotonic() + 15.
    while s.fcu is None or not rospy.has_param('/drone_nav/config'):
        if rospy.is_shutdown() or time.monotonic() >= end:
            raise Stopped('15 s没收到配置/飞控状态')
        time.sleep(.05)
    if s.initial_armed:
        raise Stopped('启动时已经解锁，%s 不触发' % test_name)
    cfg = rospy.get_param('/drone_nav/config')
    no_planner = bool(getattr(a, 'no_planner', False)) and not (
        runner_cls.route or getattr(runner_cls, 'dynamic_route', False)
    )
    required_services = [
        '/drone_nav/prepare',
        '/drone_nav/prepare_takeoff',
        '/drone_nav/takeoff',
        '/drone_nav/land',
        '/mavros/set_mode',
    ]
    if not no_planner:
        required_services.insert(1, '/drone_nav/check_trajectory')
    for name in required_services:
        rospy.wait_for_service(name, timeout=10)
    client = None
    if runner_cls.route or getattr(runner_cls, 'dynamic_route', False):
        client = actionlib.SimpleActionClient('/drone_nav/execute_route', ExecuteRouteAction)
        if not client.wait_for_server(rospy.Duration(10)):
            raise Stopped('10 s没等到 execute_route')
    check_srv = None if no_planner else rospy.ServiceProxy('/drone_nav/check_trajectory', CheckTrajectory)
    runner = runner_cls(a, cfg, s, buf, rospy.ServiceProxy('/drone_nav/prepare', Trigger),
                        check_srv, client, fc,
                        rospy.ServiceProxy('/drone_nav/prepare_takeoff', Trigger),
                        rospy.ServiceProxy('/drone_nav/takeoff', Trigger),
                        rospy.ServiceProxy('/drone_nav/land', Trigger),
                        rospy.ServiceProxy('/mavros/set_mode', SetMode))
    wait_ground_ready(runner, released)
    return 0 if runner.run_once() else 1


if __name__ == '__main__':
    try:
        raise SystemExit(main())
    except KeyboardInterrupt:
        raise SystemExit(130)
    except Exception as e:
        say('test10 拒绝/终止：%s；请飞手确认模式，定位链路保留' % e)
        raise SystemExit(1)
