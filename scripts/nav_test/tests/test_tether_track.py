"""Mission sequencing with deterministic flight, car and grid boundary doubles."""
import json
import math
import tempfile
import threading
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch

import numpy as np
import rospy

from car_motion import track
from mission_sdk.car import CarMotionClient, CarSkill, TrackNotReady
from mission_sdk.drone import DroneSkill
from mission_sdk.runtime import CarControlFault, FlightJournal, MissionAbort
from mission_sdk.tether_track import TetherTrackMission
from mission_sdk.track_carry import check_swept
from mission_sdk.trip_grid import TripGrid
from orange_gates import DIGEST, LIMITS
from orange_gates.events import ClearanceStop
from tether_m65 import TripError
from vertical_profile import MAP, TETHER_TRACK


class LapLandingTests(unittest.TestCase):
    def test_pnc_switch_reuses_existing_mode_and_never_replays(self):
        import pnc_control
        with patch.object(pnc_control, 'current', return_value=dict(owned=True, mode='lower', ready=True)), \
                patch.object(pnc_control, 'invoke') as invoke:
            pnc_control.apply('lower')
            for expected in (None, 'vendor'):
                with self.assertRaises(ValueError):
                    pnc_control.apply('car_lower', expected)
            invoke.assert_not_called()
            pnc_control.apply('vendor', 'lower')
            self.assertEqual([c.args[0] for c in invoke.call_args_list], ['release', 'vendor'])
            invoke.reset_mock()
            invoke.side_effect = RuntimeError('unconfirmed')
            with self.assertRaises(RuntimeError):
                pnc_control.apply('laser', 'lower')
            invoke.assert_called_once_with('release')

    def test_early_pnc_status_error_requires_matching_active_lease(self):
        client = CarMotionClient.__new__(CarMotionClient)
        client.lease_id = 'trip#2'
        event = dict(node='car_motion', error_policy_version=4, code='0307', reason='OrangePNC heartbeat')
        st = dict(state='FAULT', track_phase='track_lap', error=event['reason'], lease_active=True,
                  lease_id='trip#2', pnc_fault=event)
        client._fresh_status = Mock(return_value=st)
        with self.assertRaises(CarControlFault) as error:
            client.check()
        self.assertEqual(error.exception.event, event)
        for change in (dict(lease_id='old'), dict(lease_active=False), dict(track_phase='track_start'),
                       dict(pnc_fault=dict(event, code='0860'))):
            client._fresh_status.return_value = dict(st, **change)
            with self.assertRaises(TripError):
                client.check()

    def test_waiting_hit_requires_current_lease(self):
        client = CarMotionClient.__new__(CarMotionClient)
        client.lease_id = 'trip#2'
        st = dict(state='FAULT', track_phase='track_lap', error='obstacle', lease_id='trip#2',
                  lease_active=True, waiting_clearance_hit=dict(source='scan', min_dist_m=.3, threshold_m=.5))
        client._fresh_status = Mock(return_value=st)
        with self.assertRaises(ClearanceStop) as exc:
            client.check()
        self.assertEqual(exc.exception.report['hit'], st['waiting_clearance_hit'])
        for change in (dict(lease_id='other#2'), dict(lease_active=False), dict(waiting_clearance_hit=None)):
            client._fresh_status.return_value = dict(st, **change)
            with self.assertRaises(TripError):
                client.check()

    def test_only_current_completed_lap_allows_landing(self):
        client = CarMotionClient.__new__(CarMotionClient)
        client.task_id, client.lease_id, client.expected_map_id = TETHER_TRACK, 'trip#3', track.MAP_ID
        done = dict(state='STOPPED', track_phase='track_lap', stopped=True, stop_confirmed=True,
                    allow_landing=True, lap_complete=True, lap_owner='trip#3', map_id=track.MAP_ID)
        client._fresh_status = Mock(return_value=done)
        self.assertTrue(client.landing_allowed())
        for change in (dict(lap_complete=False), dict(lap_owner='other#3'), dict(track_phase=''),
                       dict(stopped=False), dict(state='MOVING'), dict(stop_confirmed=False)):
            with self.subTest(change=change), self.assertRaises(TripError):
                client._fresh_status.return_value = dict(done, **change)
                client.landing_allowed()


class TrackMissionTests(unittest.TestCase):
    def setUp(self):
        out = tempfile.TemporaryDirectory()
        self.addCleanup(out.cleanup)
        self.events = []
        self.messages = []
        self.at = track.START.copy()
        self.airborne = False
        self.scenario = ''
        self.start = track.START.copy()
        self.status = {}
        self.fcu = SimpleNamespace(armed=False, mode='POSCTL')
        self.state = SimpleNamespace(lock=threading.RLock(), phase='STARTUP', get=self.get, st={'gateway_status': {}},
                                     fcu=self.fcu, land_requested=False)
        drone = self.drone = Mock()
        drone.real, drone.s, drone.cfg = False, self.state, dict(map_id=MAP)
        drone.fc.on_ground.side_effect = lambda: not self.airborne
        drone.pose.side_effect = lambda: (np.r_[self.at[:2], .7 if self.airborne else 0.], self.at[2], 0.)
        drone.set_phase.side_effect = self.phase
        drone.guard.side_effect = self.guard
        drone.reference = np.eye(3), np.zeros(3)
        drone.freeze_reference.return_value = drone.reference
        drone.service_call.side_effect = self.call
        drone.wait_arm.side_effect = self.arm
        drone.takeoff.side_effect = self.takeoff
        drone.hover.side_effect = lambda *a, **kw: self.phase('HOVER')
        drone.land.side_effect = self.land
        drone.cancel_active_goal.return_value = ''
        drone.snapshot.return_value = {}
        backend = self.backend = Mock(spec=CarMotionClient)
        backend.lock = threading.RLock()
        backend.prepare_motion = Mock()
        backend.check.side_effect = lambda: self.at.copy()
        backend.capture.side_effect = lambda _: self.at.copy()
        backend.next_lease.side_effect = self.new_lease
        backend.sent = backend.arrived = False
        backend.report = {}
        backend.stopped.return_value = True
        backend.stop_and_verify.return_value = '已复核停车'
        backend.navigate.side_effect = self.move
        backend._fresh_status.side_effect = lambda: dict(self.status)
        car = CarSkill(backend, dict(car_drone=np.eye(4)))
        for target in ('mission_sdk.tether_sync.TripGrid', 'mission_sdk.tether_sync.RoofFollow',
                       'mission_sdk.track_carry.CarryClearance', 'mission_sdk.tether_sync.verify_vertical_profile',
                       'rospy.Publisher', 'rospy.Time.now'):
            ctx = patch(target)
            item = ctx.start()
            self.addCleanup(ctx.stop)
            if target == 'rospy.Time.now':
                item.return_value = rospy.Time(100)
            if target.endswith('CarryClearance'):
                self.carry = item.return_value
        mission = self.mission = TetherTrackMission(drone=drone, car=car, winch=Mock(), recorder=Mock(),
                                                   journal=FlightJournal(), height=.70, hover_s=3.,
                                                   delay_s=3., land_vel=.1, out_dir=out.name)
        mission.status.publish.side_effect = lambda msg: self.messages.append(json.loads(msg.data))
        mission.grid.name = '/test_grid'
        mission.grid.check_entry.side_effect = self.entry
        follow = mission.follow
        follow.profile, follow.first_fault, follow.xy_error_m = 'shaped-pva', None, None
        follow.yaw_reference, follow.samples = None, []
        follow.reference = (track.START[:2], np.zeros(2))
        follow._check_async.return_value = [dict(reason='')]

    def new_lease(self):
        self.backend.sent = self.backend.arrived = False
        self.backend.lease_id = 'mission#%d' % self.backend.next_lease.call_count
        return self.backend.lease_id

    def get(self, name, field='state'):
        return dict(run_seq=6, roof_follow_streaming=True, follow_profile='shaped-pva').get(field, 'READY')

    def phase(self, name, **kwargs):
        self.state.phase = name
        self.events.append(name)

    def guard(self, **kwargs):
        if self.state.phase == 'PREFLIGHT' and self.fcu.armed:
            raise MissionAbort('提前解锁')

    def call(self, name, service, *args, guard, **kwargs):
        guard()
        if name == 'check_trajectory':
            if self.scenario == 'blocked_after_hover':
                self.scenario = 'rechecking'
                return SimpleNamespace(valid=False, reason='blocked')
            if self.scenario == 'rechecking':
                self.assertNotIn('lap', self.events)
                self.assertFalse(self.messages[-1]['ready'])
                self.scenario = ''
            return SimpleNamespace(valid=True, reason='')
        if name == 'release_parked_lap':
            self.assertFalse(self.fcu.armed or self.airborne)
            self.assertEqual(kwargs['lease_id'], self.backend.lease_id)
            self.assertEqual(kwargs['mode'], 'track_release')
            return SimpleNamespace(success=True)
        self.assertEqual(name, 'prepare_motion')
        mode = kwargs['mode']
        self.events.append(mode)
        if self.scenario == 'm65_blocked':
            hit = dict(source='grid', min_dist_m=.12, threshold_m=.54, wall=123.5)
            return SimpleNamespace(success=False, message='预检净空不足', report_json=json.dumps(
                dict(mode=mode, lease_id=kwargs['lease_id'], clearance_hit=hit)))
        path = track.POINTS.copy() if mode == 'track_lap' else np.array([self.at, track.START])
        if mode == 'track_lap' and self.scenario == 'changed':
            path[3, 0] += .01
        self.status = dict(lease_id=kwargs['lease_id'], track_phase=mode, track_id=track.TRACK_ID,
                           state='READY', lease_active=True, path_backend='orange',
                           pnc=dict(ready=True, owned=True, mode='lower', laser_only=False, track_id=track.TRACK_ID))
        from car_motion.orange_path import VERSION
        report = dict(track_id=track.TRACK_ID, mode=mode, pnc_version=VERSION, already_at_start=track.at_start(self.at),
                      plan_xyyaw=path.tolist(), path_backend='vendor' if mode == 'track_start' else 'orange', pnc_mode='lower', laser_only=False)
        return SimpleNamespace(success=True, start_xyyaw=self.at, goal_xyyaw=track.START,
                               report_json=json.dumps(report))

    def move(self, guard, distance, approach=False):
        self.assertAlmostEqual(distance, track.LENGTH)
        self.assertEqual(self.fcu.armed, not approach)
        guard()
        self.backend.sent = True
        self.events.append('approach' if approach else 'lap')
        if self.scenario == 'early':
            self.fcu.armed = True
        guard()
        self.at = track.START.copy()
        self.backend.arrived = True
        return self.at

    def entry(self, points, *args, **kwargs):
        self.assertEqual(len(points), len(track.POINTS) + 1)
        np.testing.assert_allclose(np.asarray(points)[:, 2], .7)
        self.events.append('entry')
        if self.scenario == 'blocked':
            raise MissionAbort('净空不足')

    def arm(self, prompt, *, guard, ground_check, **kw):
        self.phase('WAIT_ARM')
        if self.scenario == 'lost':
            self.status['lease_active'] = False
        if self.scenario == 'drift':
            self.at[0] += .06
        guard()
        if self.scenario in ('lost', 'drift'):
            self.assertFalse(self.messages[-1]['ready'])
            self.assertNotIn('lap', self.events)
            self.at = track.START.copy()
            self.status['lease_active'] = True
            guard()
        ground_check()
        self.assertTrue(self.messages[-1]['ready'])
        self.fcu.armed = True
        guard()

    def takeoff(self, height, z, *, guard, clearance_check, delay_s, **kw):
        self.phase('COUNTDOWN')
        self.assertEqual((height, z, delay_s), (.7, .7, 3.))
        guard()
        clearance_check()
        self.airborne = True
        self.phase('TAKEOFF')

    def land(self, *, guard, pre_land_check, **kwargs):
        self.phase('LANDING')
        guard()
        pre_land_check()
        self.airborne = self.fcu.armed = False

    def check_run(self, expected):
        self.assertEqual(self.mission.run_once(), expected, self.mission.journal.flight.get('reason'))
        for msg in self.messages:
            self.assertEqual(msg['ready'], msg['stage'] == 'WAIT_ARM')
        self.assertFalse(self.messages[-1]['ready'])

    def summary(self):
        flight = json.loads(Path(self.mission.journal.flight_path).read_text())
        self.assertEqual(flight['thresholds']['sha256'], DIGEST)
        return flight['fault_summary']

    def test_ground_speed_warning_counts_without_recapture(self):
        normal = self.drone.pose.side_effect
        speeds = iter((.14, .17))
        def sample():
            p, yaw, speed = normal()
            return p, yaw, next(speeds, speed)
        self.drone.pose.side_effect = sample
        self.check_run(True)
        row, = self.summary()['warnings']
        self.assertEqual((row['code'], row['source'], row['metric'], row['unit']), ('0829', 'F01', 'ground_speed', 'm/s'))
        self.assertEqual(row['limit'], LIMITS['follow']['ground_speed_mps'])
        self.assertEqual(row['count'], 2)
        self.assertAlmostEqual(row['peak'], .17)
        self.assertFalse(self.summary()['errors'])
        self.backend.stop_and_verify.assert_not_called()

    def test_initial_heading_warns_without_corrupting_reference(self):
        normal = self.drone.pose.side_effect
        def sample():
            self.drone.pose.side_effect = normal
            return np.r_[self.at[:2], 0.], self.at[2] - math.radians(7.), 0.
        self.drone.pose.side_effect = sample
        self.check_run(True)
        row, = self.summary()['warnings']
        self.assertEqual((row['code'], row['source'], row['unit']), ('0830', 'F01', '°'))
        self.assertEqual(row['limit'], LIMITS['follow']['initial_yaw_deg'])
        self.assertAlmostEqual(row['actual'], 7.)
        self.assertAlmostEqual(self.mission.car.roof_yaw_offset, 0.)
        self.backend.stop_and_verify.assert_not_called()

    def test_dispatch_timeout_warns_and_still_requires_continuous_alignment(self):
        follow = LIMITS['follow']
        clock = SimpleNamespace(now=0.)
        clock.monotonic = lambda: clock.now
        clock.sleep = lambda dt: setattr(clock, 'now', clock.now + dt)
        warnings = self.mission.journal.warnings
        state = SimpleNamespace(phase='ROUTE')
        state.pose = lambda: (np.array([.2 if clock.now < follow['dispatch_timeout_s'] else 0., 0., .7]), 0., 0.)
        drone = SimpleNamespace(s=state, _clock=clock, warn=lambda code, text, **kw: warnings.record(code, text, **kw))
        DroneSkill.wait_settled(drone, np.zeros(3), .05, height_ref_z=0., target_height=.7, yaw_ref=0.,
                                seconds=follow['dispatch_settle_s'], timeout_s=follow['dispatch_timeout_s'], alignment_code='0814', guard=Mock())
        row, = warnings.summary()
        self.assertEqual((row['code'], row['source'], row['unit']), ('0814', 'D27', 's'))
        self.assertEqual(row['limit'], follow['dispatch_timeout_s'])
        self.assertEqual(row['detail']['required_s'], follow['dispatch_settle_s'])
        self.assertGreaterEqual(clock.now, follow['dispatch_timeout_s'] + follow['dispatch_settle_s'])

    def test_m65_preparation_hit_warns_before_action(self):
        self.scenario = 'm65_blocked'
        self.check_run(False)
        self.assertFalse(self.summary()['errors'])
        row, = self.summary()['warnings']
        self.assertEqual((row['code'], row['source'], row['first_wall']), ('0729', 'M10', 123.5))
        self.assertAlmostEqual(row['excess'], .42)
        self.backend.navigate.assert_not_called()
        self.drone.wait_arm.assert_not_called()

    def test_route_height_records_prediction_before_takeoff(self):
        self.mission.ctx.wait_for_operator = Mock(side_effect=MissionAbort('operator cancelled'))
        self.drone.reference[1][2] = 1.1
        self.check_run(False)
        self.assertFalse(self.summary()['errors'])
        self.mission.ctx.wait_for_operator.assert_called_once()
        row, = [r for r in self.summary()['warnings'] if r['code']=='0508']
        self.assertEqual((row['code'], row['source'], row['unit']), ('0508', 'P14', 'm'))
        self.assertAlmostEqual(row['actual'], 1.8)
        self.assertAlmostEqual(row['limit'], LIMITS['navigation']['indoor_max_map_z_m'])
        self.drone.wait_arm.assert_not_called()

    def test_route_bounds_preserve_signed_clearance(self):
        self.mission.ctx.wait_for_operator = Mock(side_effect=MissionAbort('operator cancelled'))
        self.drone.cfg.update(bounds_min=[-1.,-1.,-1.], bounds_max=[1.,1.,1.],
                              goal_boundary_margin=.1)
        self.drone.warn = self.mission.ctx.warn
        self.drone.check_targets_bounds.side_effect = lambda points, labels: DroneSkill.check_targets_bounds(
            self.drone, [[self.drone.cfg['bounds_max'][0]+.02,0.,0.]], ['车顶跑道'])
        self.check_run(False)
        self.assertFalse(self.summary()['errors'])
        self.mission.ctx.wait_for_operator.assert_called_once()
        row, = [r for r in self.summary()['warnings'] if r['code']=='0507']
        self.assertEqual((row['code'], row['source']), ('0507', 'P14'))
        self.assertAlmostEqual(row['actual'], -.02)
        self.assertAlmostEqual(row['excess'], .12)
        self.drone.wait_arm.assert_not_called()

    def test_warning_cannot_request_handover(self):
        ctx = self.mission.ctx
        ctx.journal.flight = {}
        guard = Mock(side_effect=AssertionError('WARN started a hold'))
        ctx.hold_for_pilot('0862', '诊断', guard, guard)
        guard.assert_not_called()
        self.assertNotIn('handover', ctx.journal.flight)
        self.assertEqual(ctx.journal.warnings.summary()[0]['count'], 1)

    def test_clearance_stop_never_counts_as_arrival(self):
        from orange_gates.events import ClearanceStop

        for confirmed in (False, True):
            with self.subTest(confirmed=confirmed):
                self.backend.navigate.side_effect = ClearanceStop('obstacle', confirmed, {'hit': {'source': 'scan'}})
                self.mission.journal.flight = {}
                self.mission.journal.save = Mock()
                self.mission.ctx.supervise_stopped_action = Mock(side_effect=MissionAbort('pilot'))
                with self.assertRaisesRegex(MissionAbort, 'pilot'):
                    self.mission.ctx.move_car(self.mission.car, self.mission.winch, distance=track.LENGTH,
                                              follow=self.mission.follow, grid=self.mission.grid)
                self.assertEqual(self.mission.journal.flight['car_clearance_stop']['confirmed'], confirmed)
                self.assertEqual(self.mission.journal.flight['car_clearance_stop']['code'], '0707')
                self.mission.follow.emergency_hold.set.assert_called()
                self.drone.land.assert_not_called()
                self.mission.follow.abort.assert_not_called()

    def test_approach_capture_after_parking_and_lap(self):
        self.at[0] -= .25
        self.check_run(True)
        self.assertEqual(self.events, ['PREFLIGHT', 'track_start', 'approach', 'track_lap', 'entry',
                                       'WAIT_ARM', 'COUNTDOWN', 'entry', 'TAKEOFF', 'HOVER', 'ROUTE',
                                       'track_lap', 'lap', 'LANDING', 'DONE'])
        self.assertEqual(self.backend.next_lease.call_count, 3)
        self.carry.check.assert_called()
        self.assertAlmostEqual(self.mission.home[0], track.START[0])
        self.assertAlmostEqual(self.mission.journal.flight['initial_error']['xy_m'], .25)
        self.drone.anchor_hold.assert_called_once()
        options = self.drone.wait_settled.call_args_list[0].kwargs
        self.assertEqual(options['seconds'], LIMITS['follow']['dispatch_settle_s'])
        self.assertEqual(options['timeout_s'], LIMITS['follow']['dispatch_timeout_s'])
        self.assertTrue(self.summary()['clean'])

    def test_parked_does_not_move_before_arming(self):
        self.check_run(True)
        self.assertNotIn('approach', self.events)
        self.assertEqual(self.events.count('lap'), 1)

    def test_arming_during_approach_stops_without_takeoff(self):
        self.scenario = 'early'
        self.at[0] -= .25
        self.check_run(False)
        self.backend.stop_and_verify.assert_called_once()
        self.drone.takeoff.assert_not_called()
        self.assertNotIn('WAIT_ARM', self.events)

    def test_yaw_only_approach(self):
        # The aircraft is still pointing in the car's direction.
        self.at[2] += math.pi / 2
        self.check_run(True)
        self.assertIn('approach', self.events)

    def test_changed_route_blocks_arm(self):
        self.scenario = 'changed'
        self.mission.ctx._clock = Mock()
        self.mission.ctx._clock.time.return_value = 1.
        self.mission.ctx._clock.sleep.side_effect = KeyboardInterrupt
        with self.assertRaises(KeyboardInterrupt):
            self.mission.run_once()
        self.assertIn('HOLD', [item['stage'] for item in self.messages])
        self.assertEqual(self.summary()['end'], 'INTERRUPTED')
        self.assertFalse(self.summary()['errors'])
        self.assertNotIn('first_fault', self.mission.journal.flight)
        self.drone.wait_arm.assert_not_called()

    def test_grid_rejection_before_arm(self):
        self.scenario = 'blocked'
        self.check_run(False)
        self.drone.wait_arm.assert_not_called()

    def test_grid_rejection_before_lap(self):
        self.scenario = 'blocked_after_hover'
        self.check_run(True)
        self.assertEqual(self.events.count('lap'), 1)
        self.assertIn('RECHECK', [m['stage'] for m in self.messages])
        self.backend.stop_and_verify.assert_not_called()
        report = self.summary()
        self.assertFalse(report['errors'])
        row, = report['warnings']
        self.assertEqual((row['code'], row['source'], row['phase']), ('0728', 'F18', 'ROUTE'))
        self.assertIn('blocked', row['first_message'])

    def test_lease_dropout_withdraws_ready_until_reconfirmed(self):
        self.scenario = 'lost'
        self.check_run(True)
        self.assertEqual(self.events.count('lap'), 1)

    def test_start_drift_withdraws_ready_until_back_at_start(self):
        self.scenario = 'drift'
        self.check_run(True)
        self.assertEqual(self.events.count('lap'), 1)

    def test_loaded_clearance_uses_full_segments_and_height(self):
        from orange_gates.events import ClearanceStop
        path = np.array([[0., 0., .7], [2., 0., .7]])
        check_swept(np.array([[1., 0., 0.], [1., 0., 1.5]]), path, .52, .28)
        with self.assertRaises(ClearanceStop) as error:
            check_swept(np.array([[1., .4, .7]]), path, .52, .28, 'live')
        from orange_gates.events import clearance_event
        event = clearance_event(error.exception, 'APPROACH')
        self.assertEqual(event['source'], 'F03')
        self.assertAlmostEqual(event['metrics'][0]['excess'], .12)
        with self.assertRaises(ClearanceStop):
            check_swept(np.array([[0., .4, .7]]), path[[0, 0]], .52, .28)

    def test_ground_recheck_rejects_late_response_then_recovers(self):
        self.mission.pending = []
        self.mission.checked_at = 0.
        self.mission.entry_path = []
        with patch('time.monotonic', return_value=10.):
            self.assertFalse(self.mission._waiting_clearance())
            self.mission.pending.append(dict(reason=''))
            self.assertFalse(self.mission._waiting_clearance())
            self.assertTrue(self.mission._waiting_clearance())
            self.mission.pending = [dict(reason='occupied')]
            self.assertFalse(self.mission._waiting_clearance())
            self.fcu.armed = True
            self.state.arm_at = 8.
            self.assertFalse(self.mission._waiting_clearance())
            self.assertIsNone(self.state.arm_at)
            self.drone.takeoff.assert_not_called()
            row, = self.mission.journal.warnings.summary()
            self.assertEqual((row['code'], row['source']), ('0727', 'F13'))
            info, = self.mission.journal.pending_state['state_events']
            self.assertEqual((info['kind'], info['source']), ('waiting', 'F12'))

    def test_delayed_action_status_warns_then_rechecks_without_redispatch(self):
        client = CarMotionClient.__new__(CarMotionClient)
        client.on_track_warning = self.mission.ctx.warn
        client.check = Mock()
        client.landing_allowed = Mock()
        client._fresh_status = Mock(side_effect=[
            dict(state='MOVING'),
            dict(state='STOPPED', track_phase='track_lap', stopped=True, stop_confirmed=True)])
        guard = Mock()
        with patch('mission_sdk.car.time') as clock:
            clock.monotonic.side_effect = (0., LIMITS['car']['action_sync_s'] + .1)
            client._await_track_stop(guard, 'track_lap')
        self.assertEqual(guard.call_count, 2)
        client.landing_allowed.assert_called_once()
        row, = self.mission.journal.warnings.summary()
        self.assertEqual((row['source'], row['code']), ('M27', '0874'))
        self.assertAlmostEqual(row['excess'], .1)

    def test_arm_edge_rejected_while_not_ready_cannot_revive_on_late_reply(self):
        mission = self.mission
        mission.entry_path = []
        mission.stage = 'VERIFY'
        self.state.arm_at = 10.
        self.fcu.armed = True
        with patch('time.monotonic', return_value=10.):
            self.assertFalse(mission._waiting_clearance())
            self.assertIsNone(self.state.arm_at)
            self.assertFalse(mission._waiting_clearance())
            self.fcu.armed = False
            self.assertTrue(mission._waiting_clearance())
            mission.stage = 'WAIT_ARM'
            self.fcu.armed = True
            self.state.arm_at = 10.1
            self.assertTrue(mission._waiting_clearance())
            self.assertEqual(self.state.arm_at, 10.1)

    def test_failed_control_rpc_is_never_retried_or_silently_accepted(self):
        clock = Mock()
        clock.monotonic.return_value = clock.time.return_value = 1.
        drone = DroneSkill(dict(bounds_min=[0.]*3, bounds_max=[2.]*3), self.state, None, self.drone.fc,
                           journal=self.mission.journal, clock=clock, say_fn=Mock())
        self.mission.ctx._clock = clock
        drone.on_request_blocked = self.mission.ctx.wait_for_operator
        check = Mock(side_effect=[None, KeyboardInterrupt])
        self.mission.ctx.guard = check
        service = Mock(side_effect=RuntimeError('no reply'))
        with self.assertRaises(KeyboardInterrupt):
            drone.service_call('takeoff', service, guard=Mock())
        self.assertEqual(check.call_count, 2)
        self.assertEqual(service.call_count, 1)
        row, = self.mission.journal.warnings.summary()
        self.assertEqual((row['code'], row['source']), ('0329', 'D18'))
        self.assertTrue(self.mission.ctx.waiting_for_operator)

    def test_final_clearance_refusal_waits_without_replaying_takeoff(self):
        grid = TripGrid.__new__(TripGrid)
        grid.entry = Mock()
        drone = self.drone
        drone.warn = self.mission.ctx.warn
        drone.request_blocked = self.mission.ctx.wait_for_operator
        drone.service_call.side_effect = None
        drone.service_call.return_value = SimpleNamespace(valid=False, reason='unknown footprint')
        self.mission.ctx.guard = Mock(side_effect=[None, KeyboardInterrupt])
        with self.assertRaises(KeyboardInterrupt):
            grid.check_entry([np.zeros(3)], drone, Mock())
        drone.service_call.assert_called_once()
        self.assertEqual(self.mission.ctx.guard.call_count, 2)
        row, = self.mission.journal.warnings.summary()
        self.assertEqual((row['code'], row['source']), ('0727', 'F13'))
        drone.takeoff.assert_not_called()

    def test_refused_car_action_holds_until_explicit_cancel(self):
        def refused(*args, **kwargs):
            self.backend.sent = True
            raise TrackNotReady('本趟路线预检已过期')
        self.backend.navigate.side_effect = refused
        self.mission.ctx._clock = Mock()
        self.mission.ctx._clock.time.return_value = 1.
        self.mission.ctx._clock.sleep.side_effect = KeyboardInterrupt
        with self.assertRaises(KeyboardInterrupt):
            self.mission.run_once()
        self.assertIn('HOLD', [item['stage'] for item in self.messages])
        self.assertEqual(self.summary()['end'], 'INTERRUPTED')
        self.assertFalse(self.summary()['errors'])
        self.mission.follow.emergency_hold.set.assert_called_once()
        self.backend.navigate.assert_called_once()
        self.drone.land.assert_not_called()

    def test_operator_wait_retains_guard_and_never_redispatches(self):
        self.mission.journal.flight = {}
        self.mission.ctx.guard = Mock(side_effect=[None, KeyboardInterrupt])
        self.mission.ctx._clock = Mock()
        self.mission.ctx._clock.time.return_value = 1.
        with self.assertRaises(KeyboardInterrupt):
            self.mission.ctx.wait_for_operator('起飞被拒')
        self.assertEqual(self.mission.ctx.guard.call_count, 2)
        self.assertNotIn('end', self.mission.journal.flight)
        self.assertNotIn('first_fault', self.mission.journal.flight)
        self.drone.takeoff.assert_not_called()
        self.backend.navigate.assert_not_called()

    def test_approach_abort_keeps_car_warnings(self):
        self.at[0] -= .25
        def refuse(*args, **kw):
            self.backend.sent = True
            self.backend.report = dict(warnings=[dict(code='0864', source='M21', phase='track_start',
                                                       metric='arrival_remaining', actual=.4, limit=.18, unit='m')])
            raise TripError('独立的车端故障')
        self.backend.navigate.side_effect = refuse
        self.check_run(False)
        row, = self.summary()['warnings']
        self.assertEqual((row['source'], row['node'], row['phase']), ('M21', 'car_motion', 'track_start'))
        self.assertAlmostEqual(row['excess'], .22)
        self.drone.wait_arm.assert_not_called()
        self.backend.stop_and_verify.assert_called_once()


if __name__ == '__main__':
    unittest.main()
