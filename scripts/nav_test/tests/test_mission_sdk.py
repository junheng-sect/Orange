#!/usr/bin/env python3
"""Stage-3 unit & deterministic fake-clock tests for composable L3 mission_sdk."""
from contextlib import ExitStack
import errno
import fcntl
import json
import math
import os
from pathlib import Path
import signal
import sys
import tempfile
import threading
from types import SimpleNamespace as NS
import unittest
from unittest.mock import Mock, patch

import numpy as np
import rospy
from std_msgs.msg import String

NT_DIR = Path(__file__).resolve().parents[1]
if str(NT_DIR) not in sys.path:
    sys.path.insert(0, str(NT_DIR))

import nav_indoor_takeoff_land as vertical  # noqa: E402
import nav_outdoor_full as nav  # noqa: E402
import nav_tether_test2 as follow  # noqa: E402
from mission_sdk import (  # noqa: E402
    CarMotionClient,
    CarSkill,
    DroneSkill,
    FlightJournal,
    MissionAbort,
    MissionContext,
    RecorderSession,
    WinchSkill,
    compute_target_above_car,
)
from mission_sdk import entry
from mission_sdk.examples import continuous_follow, inspection_shuttle
from mission_sdk.examples.continuous_follow import ContinuousFollowMission  # noqa: E402
from mission_sdk.examples.inspection_shuttle import InspectionShuttleMission, parse_waypoint  # noqa: E402
from test_nav_outdoor_full import Harness, ros_common  # noqa: E402
from test_tether_m65 import Vendor, m  # noqa: E402


class _MultiStepCarBackend:
    """Deterministic fake-clock CarSkill backend supporting sequential multi-leg go_to."""

    def __init__(self, clock, *, start_xyyaw=(0.0, 0.0, 0.0), stop_offsets=None,
                 unconfirmed_on_leg=None):
        self.clock = clock
        self.lock = __import__('threading').RLock()
        self.pose = np.array(start_xyyaw, dtype=float)
        self.start = None
        self.goal = None
        self.sent = False
        self.arrived = False
        self.parked = None
        self.report = {'legs': []}
        self.stop_calls = 0
        self.plan_calls = []
        self.go_to_calls = []
        self._stop_offsets = list(stop_offsets or [])
        self._unconfirmed_on_leg = unconfirmed_on_leg
        self._unconfirmed = False

    def stopped(self):
        return not self._unconfirmed

    def check(self):
        if self._unconfirmed:
            raise m.TripError('小车停车未确认（STOP_UNCONFIRMED），禁止继续任务与自动下降')
        return self.pose.copy()

    def require_drive_mode(self):
        return True

    def capture(self, distance):
        self.start = self.pose.copy()
        self._last_distance = float(distance)
        return self.pose.copy()

    def checked_plan(self, guard, *, preflight, distance=None):
        guard()
        dist = float(self._last_distance if distance is None else distance)
        self.plan_calls.append((preflight, dist))
        self.goal = np.array([
            self.pose[0] + dist * math.cos(self.pose[2]),
            self.pose[1] + dist * math.sin(self.pose[2]),
            self.pose[2],
        ])
        return self.pose.copy()

    def navigate(self, guard, *, distance=None):
        guard()
        leg_no = len(self.go_to_calls) + 1
        dist = float(self._last_distance if distance is None else distance)
        self.sent = True
        self.arrived = False
        self.parked = None
        self.go_to_calls.append(dist)
        for _ in range(5):
            guard()
            self.clock.sleep(0.05)
        if self._unconfirmed_on_leg == leg_no:
            self._unconfirmed = True
            raise m.TripError('小车停车未确认（STOP_UNCONFIRMED）')
        delta = self._stop_offsets[leg_no - 1] if leg_no - 1 < len(self._stop_offsets) else 0.0
        actual_dist = dist + delta
        self.pose = np.array([
            self.pose[0] + actual_dist * math.cos(self.pose[2]),
            self.pose[1] + actual_dist * math.sin(self.pose[2]),
            self.pose[2],
        ])
        self.arrived = True
        self.parked = self.pose.copy()
        self.report['legs'].append(dict(leg=leg_no, distance=dist, parked=self.parked.tolist()))
        return self.parked.copy()

    def landing_allowed(self):
        if self._unconfirmed:
            raise m.TripError('小车停车未确认（STOP_UNCONFIRMED），禁止自动下降')
        return True

    def stop_and_verify(self):
        self.stop_calls += 1
        return '已发 /navi_stop，已复核停车'

    def close(self):
        pass


class MissionSdkUnitTests(unittest.TestCase):
    def test_deep_inheritance_chain_is_removed(self):
        self.assertFalse(issubclass(vertical.VerticalFlight, nav.FullRunner))
        self.assertFalse(issubclass(follow.FollowFlight, vertical.VerticalFlight))
        self.assertFalse(issubclass(follow.FollowFlight, nav.FullRunner))

    def test_recorder_session_switch_deferred_and_noop(self):
        noop = RecorderSession('', 'demo', enabled=False)
        res = noop.activate()
        self.assertFalse(res['enabled'])
        self.assertFalse(res['deferred'])

        reply = NS(
            success=True, deferred=True, message='活动包未封口，延后切换',
            active_bag_dir='/tmp/old', active_bag_prefix='old',
            pending_bag_dir='/tmp/new', pending_bag_prefix='new',
        )
        with tempfile.TemporaryDirectory() as tmp, \
                patch.object(rospy, 'wait_for_service') as wait_srv, \
                patch.object(rospy, 'ServiceProxy', return_value=Mock(return_value=reply)):
            sess = RecorderSession(tmp, 'continuous_follow', timeout_s=3.0)
            info = sess.activate()
            wait_srv.assert_called_once_with('/recorder/set_session', timeout=3.0)
            self.assertTrue(info['enabled'])
            self.assertTrue(info['deferred'])
            self.assertEqual(info['pending_bag_prefix'], 'new')

    def test_winch_skill_guards_authority_gap_and_prewind(self):
        with tempfile.TemporaryDirectory() as owner_dir, \
                patch.dict(os.environ, {'ORANGE_WINCH_STATE_DIR': owner_dir}), \
                patch.object(rospy, 'Publisher') as pub_cls, \
                patch.object(rospy, 'Subscriber'):
            pub = pub_cls.return_value
            clock = NS(t=10.0, monotonic=lambda: clock.t)
            state = nav.FullState()
            state.begin(True, 'synthetic')
            winch = WinchSkill(anchor_mode='fixed', enabled=True, state=state, clock=clock, subscribe=False)

            with patch.object(rospy.Time, 'now', side_effect=lambda: rospy.Time.from_sec(clock.t)):
                good = NS(
                    _connection_header={'anchor_mode': 'fixed'}, transport='tcp',
                    header=NS(stamp=rospy.Time.from_sec(clock.t)),
                    enabled=True, command_valid=True, input_valid=True,
                    mode='LOW', communication_error='',
                    last_send_time=rospy.Time.from_sec(clock.t), last_sent_duty=0.0, reason='',
                )
                winch.on_status(good)
                self.assertEqual(winch.problem(), '')
                winch.guard()
                pub.publish.assert_called_with(True)

                # Simulate 0.6s gap -> stops state & revokes vertical permit
                clock.t += 0.6
                good.header.stamp = rospy.Time.from_sec(clock.t)
                winch.on_status(good)
                self.assertIn('断流', state.issue)
                pub.publish.assert_called_with(False)

                # Simulate manual authority handoff
                state.begin(True, 'synthetic')
                winch.owner.command('take', 'b' * 64, winch.owner.read()['revision'])
                self.assertIn('手动接管', winch.problem())
                with self.assertRaisesRegex(MissionAbort, '手动接管'):
                    winch.guard()

            # Prewind service delegation
            pw_resp = NS(success=True, message='ok', writes_sent=5)
            with patch.object(rospy, 'wait_for_service'), \
                    patch.object(rospy, 'ServiceProxy', return_value=Mock(return_value=pw_resp)) as proxy:
                out = winch.prewind(duty=210, duration_sec=2.0, settle_sec=0.4)
                self.assertEqual(out['writes_sent'], 5)
                proxy.return_value.assert_called_once_with(
                    duty=210, duration_sec=2.0, settle_sec=0.4, check_car_stopped=False,
                )

    def test_car_skill_roof_geometry_and_stop_unconfirmed_guard(self):
        tilt = 0.05
        c, s = math.cos(tilt), math.sin(tilt)
        car_from_odom = np.array([
            [c, 0.0, s, 0.6],
            [0.0, 1.0, 0.0, -0.3],
            [-s, 0.0, c, 0.0],
            [0.0, 0.0, 0.0, 1.0],
        ])
        target = compute_target_above_car(car_from_odom, np.array([0.18, -0.07]), 0.35, 0.7, np.array([1.2, 0.4, math.pi / 2]))
        at_touchdown = car_from_odom @ np.r_[target[:2], 0.35, 1.0]
        np.testing.assert_allclose(at_touchdown[:2], [1.27, 0.58])
        self.assertAlmostEqual(target[2], 1.05)

        client = CarMotionClient.__new__(CarMotionClient)
        client.lock = __import__('threading').RLock()
        client._on_status(String(data='{"error_policy_version":4,"state":"STOP_UNCONFIRMED","allow_landing":false,"online":true}'))
        skill = CarSkill(client, {})
        with self.assertRaisesRegex(MissionAbort, 'STOP_UNCONFIRMED'):
            skill.check()
        with self.assertRaisesRegex(MissionAbort, '禁止自动下降'):
            skill.landing_allowed()

    def _run_composed_mission(self, make_mission, *, winch_fault_at=None, mode_takeover_at=None):
        st = ExitStack()
        owner_dir = st.enter_context(tempfile.TemporaryDirectory())
        st.enter_context(patch.dict(os.environ, {'ORANGE_WINCH_STATE_DIR': owner_dir}))
        self.addCleanup(st.close)
        st.enter_context(patch.object(rospy, 'Publisher'))
        st.enter_context(patch.object(rospy, 'ServiceProxy', return_value=lambda **kw: NS(success=False)))
        st.enter_context(patch.object(vertical, 'MAP', 'synthetic'))

        holder = {}

        def build(args, cfg, state, h, prepare, check, client, fc, prepare_takeoff, takeoff, land, set_mode):
            cfg.update(
                takeoff_height=1.0,
                vertical_test_guard=True,
                vertical_test_land_vel=0.10,
                allow_unknown_above=False,
                bounds_min=[-4.0, -4.0, -0.2],
                bounds_max=[4.0, 4.0, 2.5],
            )
            st.enter_context(patch.object(ros_common, 'time', h.clock))
            journal = FlightJournal(clock=h.clock)
            drone = DroneSkill(
                cfg, state, h, fc,
                prepare=prepare, check=check, client=client,
                prepare_takeoff=prepare_takeoff, takeoff=takeoff, land=land, set_mode=set_mode,
                journal=journal, real_output=True, use_planner=True, clock=h.clock, say_fn=lambda _: None,
            )
            winch = WinchSkill(anchor_mode='car', enabled=True, state=state, clock=h.clock, subscribe=False)
            drone._anchor_hold_srv = Mock(return_value=NS(success=True, applied_offset_m=.0))
            mission, car_backend = make_mission(h, drone, winch, journal)
            holder.update(mission=mission, drone=drone, winch=winch, car_backend=car_backend)
            return mission

        h = Harness(build)
        self.addCleanup(h.close)
        mission = holder['mission']
        winch = holder['winch']
        car_backend = holder['car_backend']

        def telemetry():
            status = NS(
                _connection_header={'anchor_mode': 'car'}, transport='tcp',
                header=NS(stamp=rospy.Time.now()),
                enabled=True, input_valid=True, command_valid=True,
                mode='LOW', communication_error='',
                last_send_time=rospy.Time.now(), last_sent_duty=0.0, reason='',
            )
            if winch_fault_at is not None and len(car_backend.go_to_calls) >= winch_fault_at:
                status.mode = 'FAULT'
            winch.on_status(status)
            if mode_takeover_at is not None and len(car_backend.go_to_calls) >= mode_takeover_at:
                h.mode = 'POSCTL'
            h.state.st['gateway_status'].update(run_seq=7, vertical_test_height=1.0, vertical_test_land_vel=0.10)

        h.inject = telemetry
        h.clock.hook = h.tick
        h.publish()
        telemetry()
        ok = mission.run_once()
        return h, holder, ok

    def test_continuous_follow_two_segments_with_final_roof_correction(self):
        def factory(h, drone, winch, journal):
            # Leg 1 lands exact, Leg 2 stops 6 cm short -> triggers final roof micro-correction leg!
            backend = _MultiStepCarBackend(h.clock, stop_offsets=[0.0, -0.06])
            car = CarSkill(backend, dict(car_drone=np.eye(4)))
            mission = ContinuousFollowMission(
                drone=drone, car=car, winch=winch, journal=journal,
                height=1.0, step_distance=0.60, steps=2, hover_s=0.5,
                delay_s=1.0, land_vel=0.10, out_dir=h.tmp.name,
                clock=h.clock, say_fn=lambda _: None,
            )
            return mission, backend

        h, holder, ok = self._run_composed_mission(factory)
        self.assertTrue(ok, holder['mission'].journal.flight.get('reason'))
        self.assertEqual(holder['car_backend'].go_to_calls, [0.60, 0.60])
        self.assertEqual(len(holder['mission'].journal.flight['follow_segments']), 2)
        # 2 forward legs + 1 roof micro-correction leg = 3 drone legs
        self.assertEqual(len(h.client.goals), 3)
        self.assertEqual(h.land_calls, 1)
        self.assertEqual(holder['mission'].journal.flight['end'], 'SUCCEEDED')

    def test_continuous_follow_warns_on_winch_fault_during_leg2(self):
        def factory(h, drone, winch, journal):
            backend = _MultiStepCarBackend(h.clock)
            car = CarSkill(backend, dict(car_drone=np.eye(4)))
            mission = ContinuousFollowMission(
                drone=drone, car=car, winch=winch, journal=journal,
                height=1.0, step_distance=0.60, steps=2, hover_s=0.5,
                delay_s=1.0, land_vel=0.10, out_dir=h.tmp.name,
                clock=h.clock, say_fn=lambda _: None,
            )
            return mission, backend

        h, holder, ok = self._run_composed_mission(factory, winch_fault_at=2)
        self.assertTrue(ok, holder['mission'].journal.flight.get('reason'))
        self.assertIn(('0915', 'J16'), {(e['code'], e['source']) for e in holder['mission'].journal.flight['warnings']})
        self.assertEqual(h.land_calls, 1)
        self.assertEqual(holder['car_backend'].stop_calls, 0)

    def test_inspection_shuttle_visits_waypoints_and_lands_on_car(self):
        visited = []

        def factory(h, drone, winch, journal):
            backend = _MultiStepCarBackend(h.clock, stop_offsets=[0.0])
            car = CarSkill(backend, dict(car_drone=np.eye(4)))
            waypoints = [parse_waypoint('0.5,0.4,1.0,0'), parse_waypoint('0.9,0.2,1.0,0')]
            mission = InspectionShuttleMission(
                drone=drone, car=car, winch=winch, waypoints=waypoints, journal=journal,
                height=1.0, shuttle_distance=0.80, waypoint_hold_s=0.3, hover_s=0.4,
                delay_s=1.0, land_vel=0.10, out_dir=h.tmp.name,
                on_waypoint=lambda idx, wp, pose: visited.append(idx) or f'ok-{idx}',
                clock=h.clock, say_fn=lambda _: None,
            )
            return mission, backend

        h, holder, ok = self._run_composed_mission(factory)
        self.assertTrue(ok, holder['mission'].journal.flight.get('reason'))
        self.assertEqual(visited, [1, 2])
        self.assertEqual(len(holder['mission'].journal.flight['inspection_samples']), 2)
        self.assertEqual(holder['car_backend'].go_to_calls, [0.80])
        # 2 inspection waypoints + 1 shuttle flight (exact car stop -> no micro-correction needed)
        self.assertEqual(len(h.client.goals), 3)
        self.assertEqual(h.land_calls, 1)

    def test_inspection_shuttle_blocks_landing_when_car_stop_unconfirmed(self):
        def factory(h, drone, winch, journal):
            backend = _MultiStepCarBackend(h.clock, unconfirmed_on_leg=1)
            car = CarSkill(backend, dict(car_drone=np.eye(4)))
            waypoints = [parse_waypoint('0.5,0.3,1.0,0')]
            mission = InspectionShuttleMission(
                drone=drone, car=car, winch=winch, waypoints=waypoints, journal=journal,
                height=1.0, shuttle_distance=0.80, waypoint_hold_s=0.2, hover_s=0.3,
                delay_s=1.0, land_vel=0.10, out_dir=h.tmp.name,
                clock=h.clock, say_fn=lambda _: None,
            )
            return mission, backend

        h, holder, ok = self._run_composed_mission(factory)
        self.assertFalse(ok)
        self.assertIn('STOP_UNCONFIRMED', holder['mission'].journal.flight['reason'])
        self.assertEqual(h.land_calls, 0)
        self.assertGreaterEqual(holder['car_backend'].stop_calls, 1)


class MissionSafetyTests(unittest.TestCase):
    entries = (continuous_follow, inspection_shuttle)

    def test_contending_entries_cannot_touch_base_or_create_output(self):
        with open('/tmp/mid360s-nav-test-%d.lock' % os.getuid(), 'a') as lease, \
                tempfile.TemporaryDirectory() as tmp, patch.object(rospy, 'init_node') as init:
            fcntl.flock(lease, fcntl.LOCK_EX | fcntl.LOCK_NB)
            out = Path(tmp) / 'must-not-exist'
            for mod in self.entries:
                with self.subTest(task=mod.TASK_NAME), self.assertRaisesRegex(RuntimeError, '已有导航测试'):
                    mod.main(['--attach-base', '--out', str(out)])
            init.assert_not_called()
            self.assertFalse(out.exists())

    def test_validation_precedes_dry_run_and_live_setup(self):
        with patch.object(rospy, 'init_node') as init:
            for mod in self.entries:
                for flags in (['--dry-run'], ['--attach-base']):
                    for key, value in [('--delay', '-1'), ('--delay', 'nan'), ('--delay', '4.1'),
                                       ('--hover', 'inf'), ('--land-vel', '0.21')]:
                        with self.subTest(task=mod.TASK_NAME, flags=flags, key=key, value=value), \
                                self.assertRaises(ValueError):
                            mod.main(flags + [key, value])
                for delay in ('1', '4'):
                    self.assertEqual(mod.main(['--delay', delay, '--dry-run']), 0)
            init.assert_not_called()

    def test_signals_stop_locked_task_and_share_default_recording_directory(self):
        for mod, cls, sig in [(continuous_follow, ContinuousFollowMission, signal.SIGTERM),
                              (inspection_shuttle, InspectionShuttleMission, signal.SIGHUP)]:
            with self.subTest(task=mod.TASK_NAME), ExitStack() as st:
                tmp = Path(st.enter_context(tempfile.TemporaryDirectory()))
                st.enter_context(patch.dict(os.environ, {'HOME': str(tmp)}))
                st.enter_context(patch.object(rospy, 'init_node'))
                st.enter_context(patch.object(rospy.Time, 'now', return_value=rospy.Time(100)))
                (tmp / 'meta.json').write_text('{}')
                st.enter_context(patch('drone_relocalization.cache.cache_key', return_value='key'))
                st.enter_context(patch('drone_relocalization.settings.load', return_value={}))
                st.enter_context(patch.object(DroneSkill, 'verify_reloc'))
                car = st.enter_context(patch.object(CarSkill, 'from_base')).return_value
                car.stop_and_verify.return_value = '已停车'
                winch = st.enter_context(patch.object(entry, 'WinchSkill')).return_value
                drone = st.enter_context(patch.object(DroneSkill, 'connect')).return_value
                drone.cfg, drone.real, drone.s.phase = {'map_id': 'test'}, True, 'ROUTE'
                drone.snapshot.return_value, drone.cancel_active_goal.return_value = {}, ''
                switch = st.enter_context(patch('mission_sdk.recorder.switch_recorder_session', return_value={}))
                previous = signal.getsignal(sig)

                def interrupt(_mission):
                    with self.assertRaisesRegex(RuntimeError, '已有导航测试'), entry.trip_lock():
                        pass
                    self.assertTrue(callable(signal.getsignal(sig)))
                    self.assertIsNot(signal.getsignal(sig), previous)
                    os.kill(os.getpid(), sig)

                st.enter_context(patch.object(cls, '_execute', interrupt))
                self.assertEqual(mod.main(['--attach-base', '--map', str(tmp), '--skip-prewind']), 128 + sig)
                switch.assert_called_once()
                out = Path(switch.call_args.args[0])
                self.assertEqual(out.parent, tmp / 'test_data/nav_test')
                flight = json.loads(next(out.glob('flight_*.json')).read_text())
                self.assertEqual(flight['end'], 'INTERRUPTED')
                self.assertIn(signal.Signals(sig).name, flight['reason'])
                self.assertEqual(flight['car_abort_stop'], '已停车')
                drone.cancel_active_goal.assert_called_once_with()
                winch.publish_permit.assert_called_once_with(False)
                car.stop_and_verify.assert_called_once_with()
                car.close.assert_called_once_with()
                self.assertEqual(signal.getsignal(sig), previous)
                with entry.trip_lock():  # Released only after the abort and close hooks.
                    pass

    def test_fcu_age_and_pure_state_are_distinct(self):
        with patch.object(rospy, 'Subscriber'), patch.object(rospy.Time, 'now', return_value=rospy.Time(42)):
            state = nav.FullState()
            state.phase = 'ROUTE'
            clock = NS(monotonic=lambda: 20.)
            for fcu in (None, NS(connected=True), NS(connected=False)):
                state.begin(True, 'synthetic')
                with self.assertRaises(MissionAbort):
                    nav.check_fcu_feedback(state, Mock(), fcu, 17.8, 2., clock)
                self.assertEqual(state.error_event['code'], '0203' if fcu is None else '0202' if fcu.connected else '0201')
                if fcu is None:
                    self.assertEqual(state.error_event['source'], 'D10')
                    self.assertEqual(state.error_event['metrics'], [])
                elif fcu.connected:
                    self.assertEqual(state.error_event['source'], 'D10')
                    self.assertAlmostEqual(state.error_event['metrics'][0]['excess'], .2)
                else:
                    self.assertEqual(state.error_event['source'], 'D11')
                    self.assertEqual(state.error_event['metrics'], [])
                    self.assertIn('connected=false', state.error_event['reason'])
            state.begin(True, 'synthetic')
            fc = NS(ext_fresh=lambda: False, landed_at=18.8, p_at=19.9, v_at=19.4)
            state.record_warning = Mock()
            self.assertFalse(nav.check_fcu_feedback(state, fc, NS(connected=True), 19.9, 2., clock))
            self.assertIsNone(state.error_event)
            self.assertEqual([v[1]['metric'] for v in state.record_warning.call_args_list], ['landed_gap', 'vz_gap'])

    def test_fcu_invalid_data_and_estimator_loss_have_different_sources(self):
        h = Harness()
        self.addCleanup(h.close)
        s = h.state
        s.phase = 'ROUTE'
        h.mode, h.armed, h.landed, h.const_pos = 'OFFBOARD', True, 2, False
        with patch.object(ros_common, 'time', h.clock):
            for case in ('position', 'velocity', 'flag', 'const_pos', 'missing', 'stale'):
                with self.subTest(case=case):
                    h.publish()
                    s.begin(True, 'synthetic')
                    if case == 'position':
                        h.fc.p[0] = float('nan')
                    elif case == 'velocity':
                        h.fc.vz = float('inf')
                    elif case == 'flag':
                        s.est.velocity_horiz_status_flag = False
                        s.on_est(s.est)
                    elif case == 'const_pos':
                        s.est.const_pos_mode_status_flag = True
                    elif case == 'missing':
                        s.est = None
                    else:
                        s.est_at -= 2.25
                    if case in ('missing', 'stale'):
                        self.assertFalse(nav.check_fcu_feedback(s, h.fc, s.fcu, s.fcu_at, 2., h.clock))
                        self.assertIsNone(s.error_event)
                        s.end()
                        continue
                    with self.assertRaises(MissionAbort):
                        nav.check_fcu_feedback(s, h.fc, s.fcu, s.fcu_at, 2., h.clock)
                    event = s.error_event
                    expected = ('0122' if case in ('position','velocity') else '0138' if case=='const_pos' else '0133', 'G11')
                    self.assertEqual((event['code'], event['source']), expected)
                    self.assertEqual(event['metrics'], [])
                    if case == 'flag':
                        self.assertIn('水平速度', event['reason'])
                    s.end()

    def test_gateway_disconnect_is_preserved_during_landing(self):
        from orange_gates.events import fault_event
        with patch.object(rospy, 'Subscriber'):
            s = nav.FullState()
            s.phase, s.land_requested = 'LANDING', True
            s.begin(True, 'synthetic')
            event = fault_event('0201', '飞控断连', 'gateway', 'D11', 5.)
            s.on_status(String(json.dumps(dict(error_policy_version=4, state='FAULT', reason=nav.EXIT_REASON, real_output=True,
                                               error_code='0201', error_event=event))), 'gateway_status')
            s.on_fcu(NS(connected=True, armed=True, mode='POSCTL'))
            self.assertEqual(s.error_event, dict(event, phase='LANDING'))

    def test_fault_survives_cancel_and_idle_and_is_scoped_to_one_trip(self):
        from orange_gates.events import fault_event, measurement
        with tempfile.TemporaryDirectory() as out, patch.object(rospy, 'Subscriber'), \
                patch.object(rospy.Time, 'now', return_value=rospy.Time(12)):
            state = nav.FullState()
            state.begin(True, 'synthetic')
            state.phase = 'ROUTE'
            journal = FlightJournal()
            journal.create(out, 'error', 'test', False)
            event = fault_event('0302', 'trajectory limits', 'executor', 'P25', 10., [
                measurement('speed', '速度', .6, .5, 'm/s')])
            def send(event, status='FAULT'):
                state.on_status(String(json.dumps(dict(error_policy_version=4, state=status, error_code='0302', error_event=event,
                                                       reason='trajectory limits'))), 'executor_status')
            send(dict(event, wall=state.monitor_start_wall-1.))
            self.assertIsNone(state.error_event)
            send(event)
            send(None, 'IDLE')
            state.phase = 'LANDING'
            skill = DroneSkill.__new__(DroneSkill)
            skill.s, skill.fc = state, Mock()
            skill.fc.pos.return_value = None
            skill.fc.ext_fresh.return_value = False
            journal.flight.update(end='ABORTED', stop_state=skill.snapshot())
            journal.save()
            data = json.loads(Path(journal.flight_path).read_text())['fault_summary']
            self.assertEqual(len(data['errors']), 1)
            row = data['errors'][0]
            self.assertEqual((row['ros'], row['phase'], row['code']), (10., 'ROUTE', '0302'))
            self.assertAlmostEqual(row['excess'], .1)
            state.begin(True, 'synthetic')
            self.assertIsNone(state.error_event)

    def test_cancel_before_fault_uses_original_timestamp_not_teardown(self):
        from orange_gates.events import fault_event, measurement
        for before in (True, False):
            with tempfile.TemporaryDirectory() as out, patch.object(rospy.Time, 'now', return_value=rospy.Time(10)):
                journal = FlightJournal()
                journal.create(out, 'late', 'test', False)
                drone = Mock()
                drone.s.phase = 'ROUTE'
                drone.cancel_active_goal.return_value = ''
                drone.snapshot.return_value = dict(error_event=None)
                ctx = MissionContext('late', drone, journal, say_fn=Mock())
                def on_abort(reason):
                    event = fault_event('0301', 'stale', 'gateway', 'G14', 9., [
                        measurement('command_gap', '接收间隔', .427, .3, 's')])
                    event['wall'] = journal.flight['end_wall'] + (-.01 if before else .01)
                    drone.s.error_event = dict(event, phase='ROUTE')
                ctx.add_abort_hook(on_abort)
                ctx.run_once(Mock(side_effect=MissionAbort('cancel')))
                errors = journal.flight['fault_summary']['errors']
                self.assertEqual(len(errors), int(before))
                if before:
                    self.assertEqual(errors[0]['ros'], 9.)
                    self.assertIn('超出 0.127 s', str(ctx._say.call_args_list))

    def test_report_is_embedded_in_existing_journal_only(self):
        with tempfile.TemporaryDirectory() as out, patch('rospy.Time.now', return_value=rospy.Time(5)):
            journal = FlightJournal()
            journal.create(out, 'summary', 'test', False)
            self.assertNotIn('fault_summary', journal.flight)
            self.assertEqual(journal.flight['error_policy_version'], 4)
            journal.warnings.record('0811', 'timeout', 'ROUTE', source='D26', metric='leg_elapsed', actual=11., limit=10., unit='s')
            journal.flight.update(end='SUCCEEDED')
            journal.save()
            self.assertEqual(journal.flight['fault_summary']['error_policy_version'], 4)
            self.assertEqual(set(Path(out).iterdir()), {Path(journal.flight_path), Path(journal.record_path)})
            event = json.loads(Path(journal.flight_path).read_text())['fault_summary']['warnings'][0]
            self.assertEqual((event['code'], event['source'], event['excess']), ('0811', 'D26', 1.))

    def test_write_failure_does_not_suppress_abort_or_close(self):
        journal = FlightJournal()
        journal.flight, journal.record = {'end': 'RUNNING'}, {'end': 'RUNNING', 'legs': []}
        drone = Mock()
        drone.cancel_active_goal.return_value = ''
        ctx = MissionContext('disk-full', drone, journal, say_fn=Mock())
        actions = []
        ctx.add_abort_hook(lambda why: actions.append('revoke/stop'))
        ctx.add_cleanup_hook(lambda: actions.append('close'))
        def no_space():
            actions.append('write')
            raise OSError(errno.ENOSPC, 'no space')
        with patch.object(journal, 'save', side_effect=no_space), \
                patch.object(rospy.Time, 'now', return_value=rospy.Time(100)):
            self.assertFalse(ctx.run_once(journal.save))
        self.assertEqual(actions, ['write', 'revoke/stop', 'write', 'close'])
        drone.cancel_active_goal.assert_called_once_with()
        self.assertEqual(journal.flight['end'], 'ABORTED')

    def test_base_map_id_must_match_on_attach_capture_and_land(self):
        site = dict(drone_map=vertical.MAP, map_car=np.eye(4), car_map_id=101)
        status = dict(error_policy_version=4, map_id='202', state='READY', online=True, drive_mode_ok=True, map_ok=True,
                      localized=True, stopped=True, allow_landing=True, pose_xyyaw=[0, 0, 0])
        with patch('car_bridge.calib.load', return_value=site), \
                patch.object(rospy, 'wait_for_message', return_value=String(data=json.dumps(status))), \
                patch.object(rospy, 'Publisher') as pub:
            with self.assertRaisesRegex(m.TripError, '202.*101'):
                CarSkill.from_base('frames')
            pub.assert_not_called()
        client = CarMotionClient.__new__(CarMotionClient)
        client.lock, client.expected_map_id = threading.RLock(), '101'
        skill = CarSkill(client, site)
        for actual in (None, '202', 101):
            status['map_id'] = actual
            client._on_status(String(data=json.dumps(status)))
            if actual == 101:
                np.testing.assert_array_equal(skill.capture(.6), [0, 0, 0])
                self.assertTrue(skill.landing_allowed())
            else:
                for check in (lambda: skill.capture(.6), skill.landing_allowed):
                    with self.assertRaisesRegex(MissionAbort, '标定 ID'):
                        check()

    def test_slow_waypoint_sampling_keeps_guarding_and_times_out(self):
        for timeout in (1.0, 0.12):
            release = threading.Event()
            mission = InspectionShuttleMission.__new__(InspectionShuttleMission)
            mission._clock = clock = NS(t=0., monotonic=lambda: clock.t)
            clock.sleep = lambda dt: setattr(clock, 't', clock.t + dt)
            mission.on_waypoint = lambda *args: release.wait(2.) and 'sample'
            heartbeats = []
            def guard(stopped):
                self.assertTrue(stopped)
                heartbeats.append(clock.t)
                if clock.t >= .7:
                    release.set()
            mission.ctx = NS(guard=guard, warn=Mock())
            try:
                with patch.object(inspection_shuttle, 'WAYPOINT_SAMPLE_TIMEOUT_S', timeout):
                    if timeout < .7:
                        self.assertEqual(mission._sample_waypoint(1, (), ())['status'], 'failed')
                        self.assertEqual(mission.ctx.warn.call_args[0][0], '1024')
                    else:
                        self.assertEqual(mission._sample_waypoint(1, (), ()), 'sample')
                        self.assertGreaterEqual(clock.t, .7)
                    self.assertLess(max(np.diff(heartbeats)), .5)
            finally:
                release.set()


if __name__ == '__main__':
    unittest.main()
