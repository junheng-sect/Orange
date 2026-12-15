"""Shared L3 mission runtime: abort exception, atomic FlightJournal and composable MissionContext."""
import json
import os
import sys
import time
from pathlib import Path

import rospy

_NT_DIR = str(Path(__file__).resolve().parents[1])
if _NT_DIR not in sys.path:
    sys.path.insert(0, _NT_DIR)

from orange_gates import LIMITS, snapshot
from orange_gates.policy import ERROR_POLICY_VERSION, can_abort, WARNS
from orange_gates.events import (WarnTracker, ClearanceStop, clearance_event, fault_event, format_error, format_warning,
                                 measurement, record_state, update_journal)
from drone_flight_skills import FlightSkills
from nav_forward import say as _default_say  # noqa: E402
from nav_square import Stopped  # noqa: E402

MissionAbort = Stopped


class CarControlFault(MissionAbort):
    """Confirmed loss of the running controller, scoped to the current action."""
    def __init__(self, event):
        super().__init__(event['reason'])
        self.event = event


class FlightPathFault(MissionAbort):
    """A mission-side stop with evidence captured before cleanup."""
    def __init__(self, reason, source, metrics=(), node='mission', *, code):
        super().__init__(reason)
        self.event = fault_event(code, reason, node, source, rospy.Time.now().to_sec(), metrics)


def check_map_height(z, limit, label='实测高度', node='mission'):
    if z > limit:
        raise FlightPathFault('0503 %s超过室内地图限高' % label, 'F17',
                          [measurement('map_height', label, z, limit, 'm')], node, code='0503')


def is_msg_fresh(msg, receipt_at, max_age, *, clock=time):
    """Equivalent to drone_navigation.ros_common.fresh with injectable monotonic clock."""
    if msg is None or receipt_at is None or clock.monotonic() - receipt_at > max_age:
        return False
    stamp = msg.header.stamp.to_sec()
    delta = rospy.Time.now().to_sec() - stamp
    return stamp > 0 and -LIMITS['localization']['future_s'] <= delta <= max_age


def say(msg):
    _default_say(msg)


class FlightJournal:
    """Atomic JSON persistence for flight_*.json and goal_*.json records."""

    def __init__(self, *, clock=time):
        self._clock = clock
        self.warnings = WarnTracker(clock)
        self.pending_state = {}
        self.flight = None
        self.flight_path = None
        self.record = None
        self.record_path = None
        self.best_effort = False
        self.unsaved = set()

    def create(self, out_dir, test_name, map_id, real_output, *,
               route=(), holds=(), trigger='manual_arm',
               extra_flight=None, extra_record=None):
        out = os.path.expanduser(
            out_dir or '~/test_data/nav_test/' + self._clock.strftime('%Y%m%d_%H%M%S') + '_' + test_name
        )
        os.makedirs(out, exist_ok=True)
        suffix = '%s_%d' % (self._clock.strftime('%H%M%S'), self._clock.time_ns())
        self.record_path = os.path.join(out, 'goal_' + test_name + '_' + suffix + '.json')
        self.flight_path = os.path.join(out, 'flight_' + test_name + '_' + suffix + '.json')
        now_wall = self._clock.time()
        now_ros = rospy.Time.now().to_sec()
        self.flight = dict(
            test=test_name,
            map_id=map_id,
            real_output=bool(real_output),
            thresholds=snapshot(), warnings=[], error_policy_version=ERROR_POLICY_VERSION,
            phases=[],
            end='RUNNING',
            start_wall=now_wall,
            start_ros=now_ros,
        )
        if self.pending_state:
            self.flight.update(self.pending_state)
            self.pending_state = {}
        if extra_flight:
            self.flight.update(extra_flight)
        self.record = dict(
            test=test_name,
            map_id=map_id,
            real_output=bool(real_output),
            thresholds_sha256=self.flight['thresholds']['sha256'], error_policy_version=ERROR_POLICY_VERSION,
            trigger=trigger,
            goals_map=[list(p[:3]) for p in route],
            goal_yaw_map_deg=[p[3] for p in route],
            legs=[],
            hold_s=list(holds),
            end='RUNNING',
            start_wall=now_wall,
            start_ros=now_ros,
        )
        if extra_record:
            self.record.update(extra_record)
        self.save()
        return self.flight, self.record

    def save(self):
        if self.flight is not None:
            update_journal(self.flight, self.warnings)
        for name, path, data in (('goal', self.record_path, self.record), ('flight', self.flight_path, self.flight)):
            if not path or data is None:
                continue
            try:
                with open(path + '.tmp', 'w') as fh:
                    json.dump(data, fh, indent=1, ensure_ascii=False, allow_nan=False)
                os.replace(path + '.tmp', path)
                self.unsaved.discard(name)
            except (OSError, TypeError, ValueError) as exc:
                if not self.best_effort:
                    raise
                self.unsaved.add(name)
                phase = ((self.flight or {}).get('phases') or [{}])[-1].get('phase', 'PREFLIGHT')
                reason = '%s 记录保存失败，%s' % (name, exc)
                if self.warnings.record('1005', reason, phase, source='O07', metric=name + '_save'):
                    say(format_warning('1005', reason, source='O07'))
                if self.flight is not None:
                    update_journal(self.flight, self.warnings)

    def record_phase(self, name, snapshot):
        if self.flight is not None:
            self.flight['phases'].append(dict(
                phase=name,
                wall=self._clock.time(),
                ros=rospy.Time.now().to_sec(),
                state=snapshot,
            ))
            self.save()


class MissionContext:
    """Composable guard chain, single-run latch and abort/cleanup coordinator (zero base ownership)."""

    def __init__(self, test_name, drone, journal, *, clock=time, say_fn=None):
        self.test_name = str(test_name)
        self.drone = drone
        self.journal = journal
        self._clock = clock
        self._say = say_fn or say
        self.used = False
        self.recovering = False
        self.waiting_for_operator = ''
        self.roof_landing = None
        self.skills = FlightSkills(self)
        # Status callbacks are shared with the control loop, never write files from them.
        self.drone.s.record_warning = self.warn
        self.drone.s.record_state = self.record_state
        self._input_checks = []
        self._runtime_guards = []
        self.drone.wait_checks = self._runtime_guards
        self._abort_hooks = []
        self._cleanup_hooks = []

    abort_error = MissionAbort

    def warn(self, code, message, detail=None, **kw):
        if self.journal.warnings.record(code, message, self.drone.s.phase, detail, **kw):
            self._say(format_warning(code, message, **kw))

    def record_state(self, code, message, **extra):
        target = self.journal.flight if self.journal.flight is not None else self.journal.pending_state
        record_state(target, code, message, self.drone.s.phase, self._clock.time(), **extra)

    def wait_for_operator(self, reason, *, guard=None):
        # A refused or indeterminate command must not be replayed. Keep the
        # guards and permit heartbeat live until cancellation or a real fault.
        self.waiting_for_operator = reason or '控制请求未获确认'
        self.drone.stage_deadline = None
        if self.journal.flight is not None:
            self.journal.flight['operator_wait'] = dict(phase=self.drone.s.phase, reason=reason, wall=self._clock.time())
            self.journal.save()
        supervise = guard or self.guard
        while True:
            supervise()
            self._clock.sleep(.04)

    def hold_for_pilot(self, code, reason, guard, verify):
        if code in WARNS:
            self.warn(code, reason, source=WARNS[code][1].split()[0])
            return
        if not can_abort(code):
            raise ValueError('未注册的接管事件')
        # Keep the supervisor and the gateway alive. Do not issue another goal
        # or start a new landing when the pilot leaves OFFBOARD.
        key = 'car_clearance_stop' if code in ('0701', '0703') else 'roof_recovery_error'
        event = self.journal.flight.get(key)
        if event:
            detail = event['reason']
            self._say(format_error(dict(event, reason=reason if reason == detail else reason + '，' + detail)))
        else:
            self._say('[ERROR][%s] %s' % (code, reason))
        self.supervise_stopped_action(reason, guard, verify, code=code)

    def supervise_stopped_action(self, reason, guard, verify, *, code=None):
        """A terminated chassis action or an acknowledged PAUSED descent needs a pilot.

        Neither can be resumed by returning a fictitious arrival/landing to its caller.
        """
        handover = dict(requested=True, reason=reason, phase=self.drone.s.phase, wall=self._clock.time())
        if code is not None:
            handover['code'] = code
        self.journal.flight['handover'] = handover
        self.journal.save()
        while True:
            guard()
            if not verify():
                raise MissionAbort(reason + '，悬停状态已改变')
            self._clock.sleep(.04)

    def move_car(self, car, winch, *, distance=None, follow=None, grid=None):
        # The car action has its own result channel. A stopped vehicle is never
        # an arrived waypoint or a permit to descend.
        def guard():
            # While moving, the action owns parking. If the vehicle status is
            # missing, supervise flight without reading an old parking pose.
            if car.sent and not car.arrived:
                problem = car.problem(require_stopped_before_start=False)
                if problem:
                    received = getattr(car.backend, 'status_at', None)
                    self.warn(getattr(problem, 'code', '0133'), problem, source='M26', metric='car_status_age',
                              actual=self._clock.monotonic() - received if isinstance(received, (int, float)) else None,
                              limit=LIMITS['car']['status_age_s'], unit='s')
                    if follow is not None:
                        follow.input_hold.set()
                        follow.guard()
                    self.drone.guard(stopped=follow is None)
                    winch.guard()
                    if grid is not None:
                        grid.guard()
                    return
                if follow is not None:
                    follow.input_hold.clear()
            self.guard(stopped=follow is None)

        try:
            try:
                result = car.go_to(guard, distance=distance)
            finally:
                report = getattr(car, 'report', None)
                if self.journal.flight is not None and isinstance(report, dict) and report.get('warnings'):
                    self.journal.flight.setdefault('node_warnings', {})['car_motion'] = report['warnings']
            if follow is not None:
                follow.input_hold.clear()
            return result
        except ClearanceStop as stop:
            if follow is not None:
                follow.emergency_hold.set()
            event = clearance_event(stop, self.drone.s.phase)
            self.journal.flight['car_clearance_stop'] = event
            if not stop.confirmed:
                self.warn('0875', '停车未确认，禁止下降', source='M28', metric='stop_confirmed')
            def supervise():
                self.drone.guard(stopped=follow is None)
                winch.guard()
                if grid is not None:
                    grid.guard()
                if follow is not None:
                    follow.guard()
            detail = '已确认停车' if stop.confirmed else '停车未确认，请现场复核'
            reason = '小车净空急停，' + detail + '，等待接管'
            if can_abort(event['code']):
                self.hold_for_pilot(event['code'], reason, supervise, lambda: True)
            else:
                self.supervise_stopped_action(reason, supervise, lambda: True)
            raise MissionAbort('车辆急停，禁止自动下降')

    def add_input_check(self, fn):
        self._input_checks.append(fn)

    def add_runtime_guard(self, fn):
        self._runtime_guards.append(fn)

    def add_abort_hook(self, fn):
        self._abort_hooks.append(fn)

    def add_cleanup_hook(self, fn):
        self._cleanup_hooks.append(fn)

    def inputs_problem(self):
        return self.drone.inputs_problem(extra_checks=self._input_checks)

    def guard(self, stopped=False, preparing=False):
        self.drone.guard(
            stopped=stopped,
            preparing=preparing,
            extra_input_checks=self._input_checks,
        )
        for check in self._runtime_guards:
            check()

    def phase(self, name):
        self.drone.set_phase(name, test_name=self.test_name)

    def _run_abort_hooks(self, reason):
        for hook in self._abort_hooks:
            try:
                hook(reason)
            except Exception as exc:
                self._say('%s 中止收尾回调异常：%s' % (self.test_name, exc))

    def _run_cleanup_hooks(self):
        for hook in self._cleanup_hooks:
            try:
                hook()
            except Exception as exc:
                self._say('%s 资源释放异常：%s' % (self.test_name, exc))

    def _finish_records(self):
        if self.journal.flight is not None:
            self.journal.save()
        if self.journal.flight_path and 'flight' not in getattr(self.journal, 'unsaved', ()):
            self._say('完整流程记录：' + self.journal.flight_path)

    def run_once(self, mission_fn, *, create_records=None):
        if self.used:
            raise MissionAbort(self.test_name + ' 已执行过一轮，禁止自动重跑')
        self.used = True
        try:
            if create_records is not None:
                create_records()
            self.drone.begin_monitor()
            try:
                mission_fn()
                if self.journal.flight is not None:
                    self.journal.flight.update(end='SUCCEEDED', end_wall=self._clock.time(),
                                               end_ros=rospy.Time.now().to_sec())
                self.phase('DONE')
                self._finish_records()
                if self.drone.fc.on_ground() and self.drone.s.fcu is not None and not self.drone.s.fcu.armed:
                    self._say(self.test_name + ' 完整成功：已确认着地且上锁。先停止通道6录包，再拿飞机，最后 Ctrl+C')
                else:
                    self._say(self.test_name + ' 航线完成，终点保持，请飞手接管降落')
                return True
            except BaseException as exc:
                interrupted = isinstance(exc, KeyboardInterrupt)
                if isinstance(exc, ClearanceStop) and self.journal.flight is not None:
                    self.journal.flight['car_clearance_stop'] = clearance_event(exc, self.drone.s.phase)
                reason = str(exc) or ('Ctrl+C，本轮永久终止' if interrupted else type(exc).__name__)
                end_state = 'INTERRUPTED' if interrupted else 'ABORTED'
                # Safety actions must also run without a journal, with a full disk,
                # or when the telemetry snapshot used for diagnostics is unavailable.
                try:
                    reason += self.drone.cancel_active_goal()
                    if self.journal.flight is not None:
                        # Capture the failure instant, not the completion of the parking check.
                        flight = self.journal.flight
                        if interrupted:
                            self.record_state('D14', '用户主动取消任务')
                        flight.update(end=end_state, reason=reason, end_wall=self._clock.time())
                        if isinstance(exc, (FlightPathFault, CarControlFault)):
                            flight.setdefault('errors', []).append(dict(exc.event, phase=self.drone.s.phase))
                        try:
                            flight['end_ros'] = rospy.Time.now().to_sec()
                            flight['stop_state'] = self.drone.snapshot()
                        except Exception as snapshot_error:
                            flight['stop_state_error'] = str(snapshot_error)
                            self.warn('1005', '中止快照保存失败', source='O07', metric='stop_snapshot', actual=str(snapshot_error))
                finally:
                    self._run_abort_hooks(reason)
                if self.journal.record is not None and self.journal.record.get('end') == 'RUNNING':
                    self.journal.record.update(end=end_state, reason=reason)
                    legs = self.journal.record.get('legs') or []
                    if legs and legs[-1].get('end') == 'RUNNING':
                        legs[-1].update(end=end_state, reason=reason)
                flight = self.journal.flight or {}
                # A fault sent before cancel can arrive during parking verification.
                # Never attribute a permit revoked by the abort hooks to the trigger.
                event = getattr(self.drone.s, 'error_event', None)
                if (isinstance(event, dict) and not flight.get('stop_state', {}).get('error_event')
                        and event['wall'] <= flight.get('end_wall', 0)):
                    flight.setdefault('errors', []).append(event)
                try:
                    self._finish_records()
                except Exception as log_error:
                    self._say('%s 中止记录未能保存：%s' % (self.test_name, log_error))
                for error in flight.get('fault_summary', {}).get('errors', []):
                    if error['code'] != (flight.get('handover') or {}).get('code'):
                        self._say(format_error(error))
                if (self.drone.s.fcu is not None and not self.drone.s.fcu.armed
                        and self.drone.fc.on_ground()
                        and self.drone.s.phase in ('PREFLIGHT', 'WAIT_ARM')):
                    self._say(self.test_name + ' 地面终止：%s；未进入自动起飞，保持上锁。定位链路保留' % reason)
                else:
                    self._say(self.test_name + ' 终止：%s；不会续飞/抢回模式。定位链路保留，请飞手接管或监视已开始的降落' % reason)
                if isinstance(exc, KeyboardInterrupt):
                    raise
                return False
            finally:
                self.drone.end_monitor()
        finally:
            self._run_cleanup_hooks()
