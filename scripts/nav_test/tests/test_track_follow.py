"""Offline tests for the heading-tracking follower, no active ROS master required."""
import math
import unittest
from types import SimpleNamespace
from unittest.mock import Mock, patch

import numpy as np
import rospy
from geometry_msgs.msg import PoseStamped, TwistStamped
from nav_msgs.msg import Odometry

from drone_navigation.core import heading, rz, wrap
from mission_sdk.car import compute_target_above_car
from mission_sdk.roof_follow import (TRACK_SAMPLE_COLUMNS, RoofFollow, advance_heading, odom_heading,
                                     roof_arc_step)
from mission_sdk.runtime import MissionAbort


def set_yaw(pose, angle):
    pose.orientation.z = math.sin(angle / 2.)
    pose.orientation.w = math.cos(angle / 2.)


class TrackMathTests(unittest.TestCase):
    def test_wrap_full_turn_both_directions_and_bound_step(self):
        for sign in (-1, 1):
            initial = sign * math.radians(178.)
            ref = initial
            for n in range(1, 1001):
                target = initial + sign * (2. * math.pi * n / 1000)
                prev, ref = ref, advance_heading(ref, wrap(target), .02)
                self.assertLessEqual(abs(ref - prev), math.radians(30.) * .02 + 1e-12)
                self.assertGreater((ref - prev) * sign, 0.)
            self.assertLess(abs(ref - target), math.radians(3.))
            self.assertAlmostEqual(abs(advance_heading(ref, ref + sign, .02) - ref), math.radians(.6))
        with self.assertRaises(MissionAbort):
            advance_heading(0., float('nan'), .02)

    def test_heading_round_trip_with_tilt_and_nonzero_takeoff_offset(self):
        transform = np.eye(4)
        transform[:3, :3] = rz(-1.2) @ np.array([[1., 0., 0.], [0., .96, -.28], [0., .28, .96]])
        yaw, car_yaw = 2.3, 1.06
        delta = wrap(heading(transform[:3, :3], yaw) - car_yaw)
        self.assertAlmostEqual(odom_heading(transform, car_yaw + delta), yaw)

    def test_arc_integrates_rotating_roof_offset(self):
        # A 0.5 m radius CCW semicircle in car map, rotated by 90 degrees into odom.
        transform = np.eye(4)
        transform[:3, :3] = rz(-math.pi / 2)
        offset = np.array([.1, -.05])
        delta, velocity = roof_arc_step(transform, offset, 0., [.2, 0., .4], math.pi / .4)
        np.testing.assert_allclose(delta, [-1.1, -.2], atol=1e-9)
        np.testing.assert_allclose(velocity, [.04, -.22], atol=1e-9)
        delta, velocity = roof_arc_step(transform, offset, -.5, [.2, 0., 0.], .05)
        np.testing.assert_allclose(delta, .05 * velocity)


class TrackWorkerTests(unittest.TestCase):
    def setUp(self):
        self.now = 10.
        for name in ('ServiceProxy', 'Subscriber', 'Publisher'):
            mocked = patch.object(rospy, name, side_effect=lambda *args, **kwargs: Mock())
            mocked.start()
            self.addCleanup(mocked.stop)
        for mocked in (patch('time.monotonic', side_effect=lambda: self.now),
                       patch.object(rospy.Time, 'now', side_effect=lambda: rospy.Time.from_sec(self.now))):
            mocked.start()
            self.addCleanup(mocked.stop)
        self.odom = Odometry()
        self.odom.pose.pose.position.z = .7
        self.odom.pose.pose.orientation.w = 1.
        drone = SimpleNamespace(
            warn=Mock(), cfg=dict(max_vel=.5, max_acc=.5, bounds_min=[-4., -4., 0.], bounds_max=[4., 4., 1.7]),
            s=SimpleNamespace(odom=self.odom, odom_at=self.now, phase='ROUTE'),
            reference=(np.eye(3), np.zeros(3)))
        car = SimpleNamespace(car_from_odom=np.eye(4), roof_offset=np.zeros(2), roof_yaw_offset=.05)
        car.target_above = lambda p, z, h: compute_target_above_car(car.car_from_odom, car.roof_offset, z, h, p)
        self.follow = RoofFollow(drone, car, .7)
        f = self.follow
        f.track_heading = True
        f.car_map_from_world, f.car_map_yaw = np.eye(4), 0.
        f.calibration = 'site'
        f.status = self.now, dict(valid=True, clock={'offset_s': 0.}, drone_map_ok=True, calibration='site')
        f.reference = tuple(np.zeros(2) for _ in range(3))
        f._check_async = Mock(return_value=[dict(reason='', elapsed_s=.005)])

    def observations(self, car_yaw=0., error=0., lag=0., speed=0., turn=0.):
        pose = PoseStamped()
        pose.header.frame_id = 'map'
        pose.header.stamp = self.odom.header.stamp = rospy.Time.from_sec(self.now - lag)
        set_yaw(pose.pose, car_yaw)
        set_yaw(self.odom.pose.pose, car_yaw + self.follow.car.roof_yaw_offset + error)
        self.follow._receive(pose, (self.follow.poses, 'map'))
        twist = TwistStamped()
        twist.header.frame_id, twist.header.stamp = 'car_base', pose.header.stamp
        twist.twist.linear.x, twist.twist.angular.z = speed, turn
        self.follow._receive(twist, (self.follow.twists, 'car_base'))

    def run_ticks(self, count=1, yaw=.05):
        def tick(_):
            self.now += .02

        with patch.object(rospy, 'is_shutdown', side_effect=[False] * count + [True]), \
                patch.object(self.follow.stop, 'wait', side_effect=tick):
            self.follow._run(4, 0., yaw, np.array([1., 0.]))

    def test_shelf_transfer_stays_in_map_plane_despite_odom_tilt_and_car_steering(self):
        f = self.follow
        f.shelf_map_z = 1.35
        tilt = .04
        c, s = math.cos(tilt), math.sin(tilt)
        r = np.array([[c, 0., s], [0., 1., 0.], [-s, 0., c]])
        t = np.array([0., 0., .45])
        f.drone.reference = r, t
        self.odom.pose.pose.position.z = .90 / c
        self.observations(car_yaw=.16, speed=.15, turn=.18)
        yaw = math.radians(-89.5)
        set_yaw(self.odom.pose.pose, yaw)
        self.run_ticks(3, yaw)
        self.assertFalse(f.error, f.error)
        for call in f.command.publish.call_args_list:
            msg = call.args[0]
            self.assertAlmostEqual(msg.yaw, yaw)
            for v, goal_z in [(msg.position, .9), (msg.velocity, 0.), (msg.acceleration, 0.)]:
                self.assertAlmostEqual(r[2] @ [v.x, v.y, v.z], goal_z)
        predicted = f._check_async.call_args[0][0][3:]
        for p in predicted:
            self.assertAlmostEqual((r @ p + t)[2], 1.35)

    def test_shelf_guard_measures_aircraft_against_shelf(self):
        self.follow.shelf_map_z = .7
        self.observations(car_yaw=.2)
        self.run_ticks(yaw=math.pi / 2.)
        self.assertEqual(self.follow.drone.warn.call_args[0][0], '0844')
        self.assertTrue(self.follow.samples)
        self.follow.command.publish.assert_called_once()
        self.follow.cancel.publish.assert_not_called()

    def test_shelf_samples_altitude_excursion(self):
        self.follow.shelf_map_z = 1.35
        self.observations()
        self.run_ticks()
        self.follow.drone.warn.assert_not_called()
        self.assertTrue(self.follow.samples)
        self.follow.command.publish.assert_called_once()
        self.follow.cancel.publish.assert_not_called()

    def test_same_stamp_guard_and_error_axes_use_actual_heading(self):
        self.observations(math.pi / 2., math.radians(-14.), lag=.2, turn=.4)
        self.odom.pose.pose.position.x, self.odom.pose.pose.position.y = .08, -.06
        self.run_ticks(2, math.pi / 2. + .05)
        f = self.follow
        self.assertFalse(f.error)
        self.assertEqual(len(f.samples), 1)
        row = f.samples[0]
        self.assertEqual(len(row), 8 + len(TRACK_SAMPLE_COLUMNS))
        np.testing.assert_allclose(row[1:3], [-.06, -.08], atol=1e-9)
        self.assertAlmostEqual(row[8], math.pi / 2.)
        self.assertAlmostEqual(row[11], math.radians(-14.))
        self.assertAlmostEqual(row[12], .1)
        self.assertGreater(f.yaw_reference, row[10])
        self.assertEqual(f.command.publish.call_args.args[0].yaw, f.yaw_reference)

    def test_live_clearance_rollout_bends_with_car_and_includes_braking(self):
        self.observations(speed=.15, turn=.4)
        self.run_ticks()
        self.assertFalse(self.follow.error)
        points = self.follow._check_async.call_args.args[0]
        self.assertGreater(len(points), 11)
        self.assertGreater(points[10][1], .0001)
        self.assertGreater(points[-1][0], points[10][0])

    def test_parked_yaw_uses_short_arc_and_still_checks_real_roof(self):
        self.observations(car_yaw=math.pi - .05)
        self.follow.parked_yaw = -math.pi + .01
        self.follow.parked = np.array([0., 0., .7])
        self.run_ticks(2, math.pi)
        self.assertFalse(self.follow.error)
        self.assertGreater(self.follow.yaw_reference, math.pi)
        self.assertLess(self.follow.yaw_reference, math.pi + .01)

    def test_carried_drone_displacement_including_same_radius(self):
        self.follow.car.roof_offset[0] = .08
        self.observations(car_yaw=math.pi / 2.)
        self.odom.pose.pose.position.y = .08
        self.follow.check_carried(.7)
        self.odom.pose.pose.position.y = -.08
        self.follow.check_carried(.7)
        self.follow.drone.warn.assert_not_called()
        self.assertIn('carry_xy_m', self.follow.input_times)
        self.odom.pose.pose.position.y = .08
        set_yaw(self.odom.pose.pose, 0.)
        self.follow.check_carried(.7)
        self.follow.drone.warn.assert_not_called()
        self.assertIn('carry_xy_m', self.follow.input_times)

    def test_yaw_excursion_kept_in_samples(self):
        self.observations(car_yaw=3.13, error=math.radians(-15.1))
        self.run_ticks()
        self.assertEqual(self.follow.drone.warn.call_args[0][0], '0844')
        self.assertTrue(self.follow.samples)
        self.follow.command.publish.assert_called_once()
        self.follow.cancel.publish.assert_not_called()
        self.assertAlmostEqual(self.follow.input_times['relative_yaw_error_rad'], math.radians(-15.1))

    def test_xy_fault_uses_euclidean_distance(self):
        self.observations()
        self.odom.pose.pose.position.x = self.odom.pose.pose.position.y = .142
        self.run_ticks()
        self.assertEqual(self.follow.drone.warn.call_args[0][0], '0843')
        self.assertTrue(self.follow.samples)
        self.follow.command.publish.assert_called_once()
        self.follow.cancel.publish.assert_not_called()

    def test_stale_car_brakes_and_fresh_data_resumes(self):
        self.observations(speed=.15)
        self.follow.poses.clear()
        self.run_ticks()
        self.assertEqual(self.follow.drone.warn.call_args[0][0], '0161')
        self.assertIsNone(self.follow.drone.warn.call_args.kwargs['actual'])
        self.follow.cancel.publish.assert_not_called()
        self.assertEqual(self.follow.command.publish.call_args[0][0].velocity.x, 0)
        self.observations(speed=.15)
        self.run_ticks(2)
        self.assertGreater(self.follow.command.publish.call_args[0][0].velocity.x, 0)

    def test_carried_sample_recovers_after_missing_telemetry(self):
        self.observations()
        self.follow.poses.clear()
        self.assertFalse(self.follow.check_carried(.7))
        self.assertEqual(self.follow.drone.warn.call_args.args[0], '0161')
        self.assertFalse(self.follow.carry_samples)
        self.observations()
        self.assertTrue(self.follow.check_carried(.7))
        self.assertEqual(len(self.follow.carry_samples), 1)
        self.follow.cancel.publish.assert_not_called()

    def test_pairing_warning_preserves_selected_stamps_and_limit(self):
        from orange_gates import LIMITS
        self.observations()
        self.follow.twists[-1][0].header.stamp = rospy.Time.from_sec(self.now - .16)
        self.run_ticks()
        warning = self.follow.drone.warn.call_args
        self.assertEqual(warning.args[0], '0172')
        self.assertEqual(warning.kwargs['metric'], 'pose_twist_skew')
        self.assertAlmostEqual(warning.kwargs['actual'], .16)
        self.assertEqual(warning.kwargs['limit'], LIMITS['follow']['pose_twist_skew_s'])
        self.follow.cancel.publish.assert_not_called()

    def test_e10_cannot_resume_by_telemetry(self):
        self.observations(speed=.15)
        self.follow.emergency_hold.set()
        self.run_ticks(3)
        self.assertEqual(self.follow.command.publish.call_count, 3)
        self.assertEqual(self.follow.command.publish.call_args[0][0].velocity.x, 0)
        self.follow.cancel.publish.assert_not_called()

    def test_exact_limits_are_allowed(self):
        self.observations(error=math.radians(15.))
        self.odom.pose.pose.position.x = .2
        self.run_ticks()
        self.assertFalse(self.follow.error)
        self.follow.command.publish.assert_called_once()

    def test_test5_keeps_fixed_heading_and_eight_columns(self):
        self.follow.track_heading = False
        self.observations(error=.4)
        self.odom.pose.pose.position.y = .21
        self.run_ticks(2)
        self.assertFalse(self.follow.error)
        self.assertEqual(len(self.follow.samples[0]), 8)
        self.assertEqual(self.follow.command.publish.call_args.args[0].yaw, .05)


if __name__ == '__main__':
    unittest.main()
