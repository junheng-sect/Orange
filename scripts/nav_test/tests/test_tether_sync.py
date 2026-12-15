import math
import unittest
from types import SimpleNamespace
from unittest.mock import Mock, patch

import numpy as np
import rospy
from geometry_msgs.msg import PoseStamped, TwistStamped

from mission_sdk.car import compute_target_above_car
from mission_sdk.drone import DroneSkill
from mission_sdk.roof_follow import RoofFollow, roof_velocity, step_reference, summarize
from mission_sdk.roof_reference import RESPONSE_S, RoofEstimate, advance, advance_velocity, stopping_points
from mission_sdk.runtime import MissionAbort
from mission_sdk.tether_sync import TetherSyncMission
from nav_square import STOP_REASON


class TelemetryTests(unittest.TestCase):
    def setUp(self):
        self.now = 10.
        for name in ('ServiceProxy', 'Subscriber', 'Publisher'):
            mocked = patch.object(rospy, name)
            mocked.start()
            self.addCleanup(mocked.stop)
        for mocked in (patch('time.monotonic', side_effect=lambda: self.now),
                       patch.object(rospy.Time, 'now', side_effect=lambda: rospy.Time.from_sec(self.now))):
            mocked.start()
            self.addCleanup(mocked.stop)
        car = SimpleNamespace(car_from_odom=np.eye(4), roof_offset=np.zeros(2))
        car.target_above = lambda p, z, h: compute_target_above_car(car.car_from_odom, car.roof_offset, z, h, p)
        self.follow = RoofFollow(None, car, .7)
        self.follow.car_map_from_world, self.follow.car_map_yaw = np.eye(4), 0.
        self.follow.calibration = 'site'
        self.follow.status = self.now, dict(valid=True, clock={'offset_s': 0.}, drone_map_ok=True, calibration='site')

    def pose(self, stamp):
        msg = PoseStamped()
        msg.header.frame_id, msg.header.stamp = 'map', rospy.Time.from_sec(stamp)
        msg.pose.orientation.w = 1.
        self.follow._receive(msg, (self.follow.poses, 'map'))

    def twist(self, stamp, speed=0.):
        msg = TwistStamped()
        msg.header.frame_id, msg.header.stamp = 'car_base', rospy.Time.from_sec(stamp)
        msg.twist.linear.x = speed
        self.follow._receive(msg, (self.follow.twists, 'car_base'))

    def evaluate(self, odom=None):
        return self.follow._telemetry(self.now, self.now if odom is None else odom, 0.)

    def test_map_limit_and_brake_capture_trigger_before_cancel(self):
        from nav_msgs.msg import Odometry
        from mission_sdk.runtime import check_map_height
        from orange_gates.events import build_fault_summary
        check_map_height(1.70, 1.70)
        for braking in (False, True):
            follow = self.follow
            odom = Odometry()
            odom.header.stamp = rospy.Time.now()
            odom.pose.pose.orientation.w = 1.
            follow.drone = SimpleNamespace(warn=Mock(), reference=(np.eye(3), np.zeros(3)),
                cfg=dict(max_vel=.5, max_acc=.5, bounds_min=[-2., -2., 0.], bounds_max=[2., 2., 3.]),
                s=SimpleNamespace(odom=odom, odom_at=self.now, phase='ROUTE'))
            follow.reference = (np.zeros(2), np.zeros(2), np.zeros(2))
            follow._telemetry = Mock(return_value=((np.zeros(3), np.zeros(2), 0., 0.), (np.zeros(3), 0.)))
            if braking:
                follow.input_hold.set()
            follow.cancel.publish.side_effect = lambda msg: self.assertIsNotNone(follow.first_fault)
            follow._run(1, 1.06, 0., (1., 0.))
            with self.assertRaisesRegex(MissionAbort, '制动参考'):
                follow.guard()
            row, = build_fault_summary(dict(error_policy_version=4, first_fault=follow.first_fault))['errors']
            self.assertEqual((row['source'], row['code'], row['ros']), ('F17', '0503', self.now))
            self.assertAlmostEqual(row['actual'], 1.76)
            self.assertAlmostEqual(row['excess'], .06)

    def test_late_pose_braking_and_historical_odometry(self):
        self.pose(9.842)
        self.twist(9.840, .2)
        self.twist(9.900, .1)
        self.twist(9.966, 0.)
        (roof, feed, age, speed_age), (past, past_feed, _, _) = self.evaluate(9.830)
        self.assertAlmostEqual(age, .158)
        self.assertAlmostEqual(speed_age, .034)
        self.assertAlmostEqual(roof[0], .058 * .2 + .066 * .1)
        np.testing.assert_allclose(feed, [0., 0.])
        self.assertAlmostEqual(past[0], -.012 * .2)
        np.testing.assert_allclose(past_feed, [.2, 0.])
        self.assertAlmostEqual(self.follow.input_times['paired_twist_stamp'], 9.840)
        self.assertAlmostEqual(self.follow.input_times['selected_twist_stamp'], 9.966)

    def test_latest_pose_without_paired_velocity_aborts_immediately(self):
        self.pose(9.99)
        self.twist(9.86)
        with self.assertRaisesRegex(MissionAbort, '无法按源戳配对'):
            self.evaluate()

    def test_brake_sample_just_after_pose_does_not_erase_prior_travel(self):
        self.pose(9.90)
        self.twist(9.88, .2)
        self.twist(9.91)
        (roof, feed, _, _), _ = self.evaluate()
        self.assertAlmostEqual(roof[0], .01 * .2)
        np.testing.assert_allclose(feed, [0., 0.])

    def test_receipt_and_source_age_are_independent_of_pairing(self):
        self.pose(9.6)
        self.twist(9.6)
        with self.assertRaisesRegex(MissionAbort, '0.35'):
            self.evaluate()
        self.now = 10.0
        self.pose(10.04)
        self.twist(10.04)
        self.now += .36
        with self.assertRaisesRegex(MissionAbort, '0.35'):
            self.evaluate()

    def test_sustained_pose_lag_with_historical_pairs_and_recovery(self):
        for i in range(15):
            self.twist(9.70 + .02 * i)
        self.pose(9.74)
        self.twist(10.)
        self.evaluate()
        self.now += .18
        self.pose(self.now - .25)
        self.twist(self.now)
        self.evaluate()
        self.pose(self.now)
        self.evaluate()
        for i in range(1, 27):
            self.now = 10.18 + .02 * i
            if i >= 14:
                self.pose(self.now - .25)
            self.twist(self.now)
            if i <= 20:
                self.evaluate()
        with self.assertRaisesRegex(MissionAbort, '持续偏斜'):
            self.evaluate()

    def test_invalid_intermediate_velocity_aborts(self):
        self.pose(9.85)
        self.twist(9.85)
        self.twist(9.90, float('nan'))
        self.twist(9.97)
        with self.assertRaisesRegex(MissionAbort, '无效数值'):
            self.evaluate()

    def test_main_guard_reports_follow_cancel_and_preserves_other_causes(self):
        status = dict(state='FAULT', reason=STOP_REASON)
        state = SimpleNamespace(issue='', phase='ROUTE', get=lambda _, key='state': status.get(key))
        cfg = dict(map_id='fixture', bounds_min=[0.] * 3, bounds_max=[1.] * 3)
        drone = DroneSkill(cfg, state, None, Mock(), real_output=False)
        drone.inputs_problem = Mock(return_value='')
        mission = TetherSyncMission(drone=drone, car=Mock(), winch=Mock(), recorder=Mock(), journal=Mock(),
                                    height=.7, hover_s=0., delay_s=0., land_vel=.1, out_dir='/tmp', car_mode='goal')
        with self.assertRaisesRegex(MissionAbort, '网关 FAULT'):
            mission.ctx.guard()
        mission.follow.error = '空中净空失效'
        mission.follow.first_fault = dict(run_seq=1, monotonic=9.)
        status['first_follow_cancel'] = dict(caller=rospy.get_name(), run_seq=1, monotonic=9.02)
        with self.assertRaisesRegex(MissionAbort, '空中净空失效'):
            mission.ctx.guard()
        status['first_follow_cancel']['caller'] = '/external'
        with self.assertRaisesRegex(MissionAbort, '网关 FAULT'):
            mission.ctx.guard()
        status['reason'] = 'input lost'
        with self.assertRaisesRegex(MissionAbort, 'input lost'):
            mission.ctx.guard()


class RoofFollowTests(unittest.TestCase):
    def test_pose_innovation_and_wheel_propagation(self):
        estimator = RoofEstimate()
        feed = np.array([.10, 0.])
        estimator.update(np.zeros(2), feed, 1., .02)
        p = estimator.update(np.array([.009, 0.]), feed, 2., .02)
        self.assertLess(.002, p[0])
        self.assertLess(p[0], .009)
        # The same delayed frame is not treated as another independent observation.
        q = estimator.update(np.array([9., 0.]), feed, 2., .02)
        self.assertLess(.002, q[0] - p[0])
        self.assertLess(q[0], .013)

    def test_shaped_start_reversal_stop_and_clearance_endpoint(self):
        state = tuple(np.zeros(2) for _ in range(3))
        for i in range(250):
            dt = (.013, .02, .031)[i % 3]
            feed = np.array([.356, .02]) if i < 100 else np.array([-.20, .3])
            target = state[0] + np.sign(feed) * (1. + .006 * (-1)**i)
            new = advance(state, target, feed, .45, .4, dt, True)
            self.assertLessEqual(np.linalg.norm(new[1]), .45 + 1e-9)
            self.assertLessEqual(np.linalg.norm(new[2]), .4 + 1e-9)
            self.assertLessEqual(np.linalg.norm(new[2] - state[2]), 2. * .4 / RESPONSE_S * dt + 1e-9)
            state = new
        prediction = list(stopping_points(state, .4, 2000))
        with self.assertRaises(ValueError):
            list(stopping_points(state, .4, 2))
        for point in prediction[:-1]:
            state = advance_velocity(state, np.zeros(2), .4, .05)
            np.testing.assert_allclose(point, state[0])
        for _ in range(80):
            state = advance_velocity(state, np.zeros(2), .4, .05)
        np.testing.assert_allclose(prediction[-1], state[0], atol=1e-8)

    def test_signed_body_twist_rotates_and_accounts_for_anchor_offset(self):
        velocity = roof_velocity(np.eye(4), np.array([.2, 0.]), math.pi / 2, [-.15, 0., .5])
        np.testing.assert_allclose(velocity, [-.10, -.15], atol=1e-10)

    def test_reference_tracks_start_stop_with_bounded_derivatives(self):
        p, v = np.zeros(2), np.zeros(2)
        target = np.zeros(2)
        for tick in range(500):
            speed = .15 if 20 < tick < 300 else 0.
            feed = np.array([speed, 0.])
            target += feed * .02
            new_p, new_v, a = step_reference(p, v, target, feed, .45, .40)
            np.testing.assert_allclose(new_p - p, (v + new_v) * .01, atol=1e-9)
            self.assertLessEqual(np.linalg.norm(new_v), .45 + 1e-9)
            self.assertLessEqual(np.linalg.norm(a), .40 + 1e-9)
            p, v = new_p, new_v
        np.testing.assert_allclose(p, target, atol=.002)

    def test_cruise_error_is_measured_and_landing_is_interlocked(self):
        mission = TetherSyncMission.__new__(TetherSyncMission)
        mission.home = np.zeros(3)
        mission.height, mission.home_yaw = .70, 0.
        mission.drone = SimpleNamespace(
            reference=(np.eye(3), np.zeros(3)), pose=lambda: (np.array([.25, .1, .70]), 0., .05),
            s=SimpleNamespace(phase='ROUTE', land_requested=False))
        mission.car, mission.follow, mission.winch = Mock(), Mock(), Mock()
        mission._roof = lambda: np.array([.5, 0., .70])
        mission.ctx = Mock(recovering=False)
        mission._guard()
        self.assertGreater(summarize([[1., -.25, .1, .15]])['max_xy_m'], .25)
        mission.ctx.warn.assert_not_called()
        mission.drone.pose = lambda: (np.array([.25, .1, .5]), 0., .05)
        mission._guard()
        mission.ctx.warn.assert_not_called()


if __name__ == '__main__':
    unittest.main()
