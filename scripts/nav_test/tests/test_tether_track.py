"""Mission sequencing with deterministic flight, car and grid boundary doubles."""
import json
import math
import tempfile
import threading
import unittest
from types import SimpleNamespace
from unittest.mock import Mock, patch

import numpy as np
import rospy

from car_motion import track
from mission_sdk.car import CarMotionClient, CarSkill
from mission_sdk.runtime import FlightJournal, MissionAbort
from mission_sdk.tether_track import TetherTrackMission
from mission_sdk.track_carry import check_swept
from tether_m65 import TripError
from vertical_profile import MAP, TETHER_TRACK


class LapLandingTests(unittest.TestCase):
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
        self.state = SimpleNamespace(phase='STARTUP', get=self.get, st={'gateway_status': {}},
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
            return SimpleNamespace(valid=self.scenario != 'blocked_after_hover', reason='blocked')
        if name == 'release_parked_lap':
            self.assertFalse(self.fcu.armed or self.airborne)
            self.assertEqual(kwargs['lease_id'], self.backend.lease_id)
            self.assertEqual(kwargs['mode'], 'track_release')
            return SimpleNamespace(success=True)
        self.assertEqual(name, 'prepare_motion')
        mode = kwargs['mode']
        self.events.append(mode)
        path = track.POINTS.copy() if mode == 'track_lap' else np.array([self.at, track.START])
        if mode == 'track_lap' and self.scenario == 'changed':
            path[3, 0] += .01
        self.status = dict(lease_id=kwargs['lease_id'], track_phase=mode, track_id=track.TRACK_ID,
                           state='READY', lease_active=True)
        report = dict(track_id=track.TRACK_ID, mode=mode, already_at_start=track.at_start(self.at),
                      plan_xyyaw=path.tolist())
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

    def test_clearance_stop_never_counts_as_arrival(self):
        from orange_gates.events import ClearanceStop

        for confirmed in (False, True):
            with self.subTest(confirmed=confirmed):
                self.backend.navigate.side_effect = ClearanceStop('obstacle', confirmed, {'source': 'grid'})
                self.mission.journal.flight = {}
                self.mission.journal.save = Mock()
                self.mission.ctx.hold_for_pilot = Mock(side_effect=MissionAbort('pilot'))
                with self.assertRaisesRegex(MissionAbort, 'pilot'):
                    self.mission.ctx.move_car(self.mission.car, self.mission.winch, distance=track.LENGTH,
                                              follow=self.mission.follow, grid=self.mission.grid)
                self.assertEqual(self.mission.journal.flight['car_clearance_stop']['confirmed'], confirmed)
                self.assertEqual(self.mission.ctx.hold_for_pilot.call_args[0][0], 'E10')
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
        self.check_run(False)
        self.drone.wait_arm.assert_not_called()

    def test_grid_rejection_before_arm(self):
        self.scenario = 'blocked'
        self.check_run(False)
        self.drone.wait_arm.assert_not_called()

    def test_grid_rejection_before_lap(self):
        self.scenario = 'blocked_after_hover'
        self.check_run(False)
        self.assertNotIn('lap', self.events)
        self.drone.land.assert_not_called()
        self.backend.stop_and_verify.assert_called_once()

    def test_lease_loss_or_drift_never_shows_ready(self):
        self.scenario = 'lost'
        self.check_run(False)
        self.assertFalse(any(m['ready'] for m in self.messages))
        self.drone.takeoff.assert_not_called()

    def test_start_drift_blocks_arm(self):
        self.scenario = 'drift'
        self.check_run(False)
        self.assertFalse(any(m['ready'] for m in self.messages))
        self.drone.takeoff.assert_not_called()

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
            with self.assertRaisesRegex(MissionAbort, '禁止继续起飞'):
                self.mission._waiting_clearance()


if __name__ == '__main__':
    unittest.main()
