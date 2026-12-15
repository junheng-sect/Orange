"""Ground-side lifecycle shared by the composable mission entry points."""
from contextlib import contextmanager, ExitStack
import fcntl
import os
from pathlib import Path
import signal
import tempfile
import time

import rospy

from vertical_profile import FOLLOW_PARAMETERS, MAP, TETHER_SCAN_SYNC, validate, validate_value
from .car import CarSkill
from .drone import DroneSkill
from .recorder import RecorderRefused, RecorderSession
from orange_gates.events import format_warning
from .runtime import FlightJournal, say
from .winch import WinchSkill


@contextmanager
def trip_lock():
    # Same inode as nav_test/common.sh; do not unlink it. Legacy exec keeps the fd.
    with open('/tmp/mid360s-nav-test-%d.lock' % os.getuid(), 'a') as lease:
        try:
            fcntl.flock(lease, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError as exc:
            raise RuntimeError('已有导航测试运行，请先收尾') from exc
        yield lease


class _MissionSignal(KeyboardInterrupt):
    def __init__(self, signum):
        self.signum = signum
        super().__init__('收到 %s，本轮永久终止' % signal.Signals(signum).name)


@contextmanager
def mission_signals():
    interrupted = False

    def interrupt(signum, _frame):
        nonlocal interrupted
        if not interrupted:  # A repeated stop must not interrupt the parking/cleanup hooks.
            interrupted = True
            raise _MissionSignal(signum)

    with ExitStack() as handlers:
        for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
            previous = signal.signal(sig, interrupt)
            handlers.callback(signal.signal, sig, previous)
        yield


def validate_profile(height, hover, delay, land_vel, distance, *, steps=1, waypoint_hold=None):
    validate(dict(height=height, hover=hover, delay=delay, land_vel=land_vel))
    validate_value('distance', distance, FOLLOW_PARAMETERS)
    if type(steps) is not int or steps < 1:
        raise ValueError('连续跟随要求 steps 为正整数')
    if waypoint_hold is not None:
        validate_value('hover', waypoint_hold)


def trip_directory(requested, task_name):
    if requested:
        path = Path(requested).expanduser().resolve()
        path.mkdir(parents=True, exist_ok=True)
        return str(path)
    root = Path.home() / 'test_data/nav_test'
    root.mkdir(parents=True, exist_ok=True)
    return tempfile.mkdtemp(prefix=time.strftime('%Y%m%d_%H%M%S_') + task_name + '_', dir=str(root))


def run_example(args, task_name, mission_cls, *, prepare_mission=None, prepared_motion=False, **mission_options):
    """Only real runs enter here; keep the trip lock until all mission resources close."""
    try:
        with trip_lock(), mission_signals(), ExitStack() as setup:
            rospy.init_node(task_name, anonymous=True, disable_signals=True)
            car = CarSkill.from_base(args.frames, task_id=task_name, map_name=MAP,
                                     prepared_motion=prepared_motion)
            setup.callback(car.close)
            out = trip_directory(args.out, task_name)
            journal = FlightJournal()
            journal.best_effort = task_name == TETHER_SCAN_SYNC
            recorder = RecorderSession(out, task_name, enabled=args.attach_base and not args.no_recorder_session)
            setup.callback(recorder.close)
            if args.attach_base:
                from drone_relocalization.cache import cache_key
                from drone_relocalization.settings import load
                map_path = Path(args.map).expanduser().resolve()
                key = cache_key((map_path / 'meta.json').read_bytes(),
                                str(map_path / 'map_world.pcd'), load(args.reloc_config))
                DroneSkill.verify_reloc(str(map_path), key)
            drone = DroneSkill.connect(test_name=task_name, use_planner=True, journal=journal)
            if args.attach_base:
                try:
                    rec_info = (recorder.activate_bounded() if task_name == TETHER_SCAN_SYNC
                                else recorder.activate())
                except (RuntimeError, OSError, rospy.ROSException, rospy.ServiceException) as exc:
                    rec_info = dict(enabled=False, message=str(exc))
                    if task_name == TETHER_SCAN_SYNC:
                        drone.warn('1002' if isinstance(exc, RecorderRefused) else '1001', '录包会话切换未确认，' + str(exc), source='O03', metric='recorder_session')
                    else:
                        say('录包会话切换未确认 ' + str(exc))
                if recorder.enabled:
                    def recorder_status(text):
                        if 'healthy=False' in text.split():
                            if journal.warnings.record('1003', '录包节点报告故障', drone.s.phase, source='O03',
                                                       metric='recorder_health', actual='failed',
                                                       limit='healthy', detail=text):
                                say(format_warning('1003', '录包节点报告故障 ' + text, source='O03'))
                    try:
                        recorder.watch(on_status=recorder_status)
                    except (RuntimeError, OSError, rospy.ROSException) as exc:
                        if task_name != TETHER_SCAN_SYNC:
                            raise
                        drone.warn('1004', '录包状态订阅失败，' + str(exc), source='O03', metric='recorder_health')
                if rec_info.get('enabled'):
                    tag = '（活动包未封口，延后至下一新包生效）' if rec_info.get('deferred') else '（立即生效）'
                    say('[ OK ] 录包会话切换成功%s：%s / %s' % (tag, out, task_name))
                gw_info = drone.configure_run(args.height, args.land_vel, str(map_path),
                                              vertical_test_guard=True, allow_short_goals=True, reset_aborted=True,
                                              scan_run=task_name == TETHER_SCAN_SYNC)
                say('[ OK ] 网关地面装参与回读通过（run_seq=%d, height=%.2fm, land_vel=%.2fm/s）'
                    % (gw_info['run_seq'], gw_info['takeoff_height'], gw_info['vertical_test_land_vel']))
            winch = WinchSkill(anchor_mode='car', enabled=True, state=drone.s)
            setup.callback(winch.close)
            if args.attach_base and not args.skip_prewind:
                pw_info = winch.prewind(check_car_stopped=True)
                say('[ OK ] 绞盘串行预收通过：%s（writes=%d）' % (pw_info['message'], pw_info['writes_sent']))
            mission = mission_cls(drone=drone, car=car, winch=winch, recorder=recorder, journal=journal,
                                  height=args.height, hover_s=args.hover, delay_s=args.delay,
                                  land_vel=args.land_vel, out_dir=out, **mission_options)
            if prepare_mission is not None:
                prepare_mission(mission, setup)
            drone.wait_ground_ready(input_check=mission.ctx.inputs_problem)
            # From run_once onwards MissionContext owns these same cleanup hooks.
            setup.pop_all()
            return 0 if mission.run_once() else 1
    except _MissionSignal as exc:
        say(str(exc))
        return 128 + exc.signum
