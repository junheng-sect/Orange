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

from nav_forward import say as _default_say  # noqa: E402
from nav_square import Stopped  # noqa: E402

MissionAbort = Stopped


def is_msg_fresh(msg, receipt_at, max_age, *, clock=time):
    """Equivalent to drone_navigation.ros_common.fresh with injectable monotonic clock."""
    if msg is None or receipt_at is None or clock.monotonic() - receipt_at > max_age:
        return False
    stamp = msg.header.stamp.to_sec()
    delta = rospy.Time.now().to_sec() - stamp
    return stamp > 0 and -0.05 <= delta <= max_age


def say(msg):
    _default_say(msg)


class FlightJournal:
    """Atomic JSON persistence for flight_*.json and goal_*.json records."""

    def __init__(self, *, clock=time):
        self._clock = clock
        self.flight = None
        self.flight_path = None
        self.record = None
        self.record_path = None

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
            phases=[],
            end='RUNNING',
            start_wall=now_wall,
            start_ros=now_ros,
        )
        if extra_flight:
            self.flight.update(extra_flight)
        self.record = dict(
            test=test_name,
            map_id=map_id,
            real_output=bool(real_output),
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
        if self.record_path and self.record is not None:
            temp = self.record_path + '.tmp'
            with open(temp, 'w') as fh:
                json.dump(self.record, fh, indent=1, ensure_ascii=False, allow_nan=False)
            os.replace(temp, self.record_path)
        if self.flight_path and self.flight is not None:
            temp = self.flight_path + '.tmp'
            with open(temp, 'w') as fh:
                json.dump(self.flight, fh, indent=1, ensure_ascii=False, allow_nan=False)
            os.replace(temp, self.flight_path)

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
        self._input_checks = []
        self._runtime_guards = []
        self._abort_hooks = []
        self._cleanup_hooks = []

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
        if self.journal.flight_path:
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
                reason = str(exc) or ('Ctrl+C，本轮永久终止' if interrupted else type(exc).__name__)
                end_state = 'INTERRUPTED' if interrupted else 'ABORTED'
                # Safety actions must also run without a journal, with a full disk,
                # or when the telemetry snapshot used for diagnostics is unavailable.
                try:
                    reason += self.drone.cancel_active_goal()
                    if self.journal.flight is not None:
                        # Capture the failure instant, not the completion of the parking check.
                        flight = self.journal.flight
                        flight.update(end=end_state, reason=reason, end_wall=self._clock.time())
                        try:
                            flight['end_ros'] = rospy.Time.now().to_sec()
                            flight['stop_state'] = self.drone.snapshot()
                        except Exception as snapshot_error:
                            flight['stop_state_error'] = str(snapshot_error)
                finally:
                    self._run_abort_hooks(reason)
                if self.journal.record is not None and self.journal.record.get('end') == 'RUNNING':
                    self.journal.record.update(end=end_state, reason=reason)
                    legs = self.journal.record.get('legs') or []
                    if legs and legs[-1].get('end') == 'RUNNING':
                        legs[-1].update(end=end_state, reason=reason)
                try:
                    self._finish_records()
                except Exception as log_error:
                    self._say('%s 中止记录未能保存：%s' % (self.test_name, log_error))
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
