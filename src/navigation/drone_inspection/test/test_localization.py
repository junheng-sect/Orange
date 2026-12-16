"""Odometry interpolation used by the shelf and indoor camera tasks."""
import math
import unittest

from drone_inspection.localization import (
    LocalPoseBuffer, interpolate_local_pose, pose_yaw, slerp_quaternion,
    yaw_from_quaternion, yaw_pose,
)


def yaw_quaternion(yaw):
    return (0.0, 0.0, math.sin(yaw * 0.5), math.cos(yaw * 0.5))


class SlerpInterpolationTest(unittest.TestCase):
    def test_midpoint_slerp_yaw(self):
        start = yaw_quaternion(0.0)
        end = yaw_quaternion(1.0)
        middle = slerp_quaternion(start, end, 0.5)
        self.assertTrue(math.isclose(
            yaw_from_quaternion(middle), 0.5, abs_tol=1e-9,
        ))

    def test_slerp_takes_shortest_path_across_sign_flip(self):
        start = yaw_quaternion(3.1)
        end = tuple(-value for value in yaw_quaternion(-3.1))
        middle = slerp_quaternion(start, end, 0.5)
        # Near pi: the shortest path passes through pi, not through 0.
        self.assertTrue(math.isclose(
            abs(yaw_from_quaternion(middle)), math.pi, abs_tol=0.01,
        ))

    def test_interpolate_pose_midpoint(self):
        first = yaw_pose(0.0, (0.0, 0.0, 0.0), 0.0)
        second = yaw_pose(1.0, (1.0, 2.0, 4.0), 0.5)
        blended = interpolate_local_pose(first, second, 0.5)
        for actual, want in zip(blended.position, (0.5, 1.0, 2.0)):
            self.assertTrue(math.isclose(actual, want, abs_tol=1e-9))
        self.assertTrue(math.isclose(pose_yaw(blended), 0.25, abs_tol=1e-9))

    def test_interpolate_rejects_out_of_range_and_bad_gap(self):
        first = yaw_pose(0.0, (0.0, 0.0, 0.0), 0.0)
        second = yaw_pose(1.0, (1.0, 0.0, 0.0), 0.0)
        with self.assertRaises(ValueError):
            interpolate_local_pose(first, second, 1.5)
        with self.assertRaises(ValueError):
            interpolate_local_pose(first, second, -0.1)
        reversed_pair = yaw_pose(1.0, (0.0, 0.0, 0.0), 0.0)
        with self.assertRaises(ValueError):
            interpolate_local_pose(reversed_pair, first, 0.5)


class LocalPoseBufferTest(unittest.TestCase):
    def buffer_with_samples(self):
        buffer = LocalPoseBuffer()
        for stamp in (1.0, 1.05, 1.10, 1.15):
            self.assertIsNone(buffer.accept(
                stamp, 'odom',
                (stamp, 0.0, 0.0), yaw_quaternion(stamp),
            ))
        return buffer

    def test_lookup_exact_and_interpolated(self):
        buffer = self.buffer_with_samples()
        exact = buffer.lookup(1.10, 0.10)
        self.assertEqual(exact.stamp, 1.10)
        middle = buffer.lookup(1.125, 0.10)
        self.assertTrue(math.isclose(middle.position[0], 1.125, abs_tol=1e-9))
        self.assertTrue(math.isclose(pose_yaw(middle), 1.125, abs_tol=1e-6))

    def test_lookup_rejects_gap_above_max(self):
        buffer = LocalPoseBuffer()
        buffer.accept(1.0, 'odom', (0.0, 0.0, 0.0), yaw_quaternion(0.0))
        buffer.accept(1.2, 'odom', (0.2, 0.0, 0.0), yaw_quaternion(0.2))
        # gap 0.2 > 0.1: no interpolation across the hole.
        self.assertIsNone(buffer.lookup(1.1, 0.10))
        # Endpoints themselves remain usable.
        self.assertIsNotNone(buffer.lookup(1.0, 0.10))

    def test_lookup_never_extrapolates(self):
        buffer = self.buffer_with_samples()
        self.assertIsNone(buffer.lookup(0.5, 0.10))
        self.assertIsNone(buffer.lookup(2.0, 0.10))

    def test_invalid_values_clear_cache(self):
        buffer = self.buffer_with_samples()
        reason = buffer.accept(
            1.2, 'odom', (float('nan'), 0.0, 0.0), yaw_quaternion(0.0)
        )
        self.assertIsNotNone(reason)
        self.assertEqual(len(buffer), 0)
        # Old cached poses are gone: lookups fail afterwards.
        self.assertIsNone(buffer.lookup(1.10, 0.10))

    def test_frame_change_clears_cache_and_reports(self):
        buffer = self.buffer_with_samples()
        reason = buffer.accept(
            1.2, 'other_frame', (0.0, 0.0, 0.0), yaw_quaternion(0.0)
        )
        self.assertIn('坐标系变化', reason)
        self.assertEqual(len(buffer), 0)
        # The new frame starts a fresh cache.
        self.assertIsNone(buffer.accept(
            1.3, 'other_frame', (0.0, 0.0, 0.0), yaw_quaternion(0.0)
        ))
        self.assertEqual(len(buffer), 1)

    def test_non_increasing_stamps_are_dropped(self):
        buffer = self.buffer_with_samples()
        self.assertIsNotNone(buffer.accept(
            1.15, 'odom', (0.0, 0.0, 0.0), yaw_quaternion(0.0)
        ))
        self.assertIsNotNone(buffer.accept(
            1.0, 'odom', (0.0, 0.0, 0.0), yaw_quaternion(0.0)
        ))
        self.assertEqual(len(buffer), 4)

    def test_invalid_stamp_and_frame_are_rejected(self):
        buffer = LocalPoseBuffer()
        # Non-finite stamp is rejected without clearing (nothing cached yet).
        self.assertIsNotNone(buffer.accept(
            float('nan'), 'odom', (0.0, 0.0, 0.0), yaw_quaternion(0.0)
        ))
        # Empty frame is rejected.
        self.assertIsNotNone(buffer.accept(
            1.0, '', (0.0, 0.0, 0.0), yaw_quaternion(0.0)
        ))
        # Zero stamp: finite but non-monotonic, dropped by the stamp rule.
        buffer.accept(0.5, 'odom', (0.0, 0.0, 0.0), yaw_quaternion(0.0))
        self.assertIsNotNone(buffer.accept(
            0.5, 'odom', (0.0, 0.0, 0.0), yaw_quaternion(0.0)
        ))
        self.assertEqual(len(buffer), 1)

    def test_capacity_is_bounded(self):
        buffer = LocalPoseBuffer(capacity=10)
        for index in range(30):
            buffer.accept(float(index), 'odom', (0.0, 0.0, 0.0), (0, 0, 0, 1))
        self.assertEqual(len(buffer), 10)
        self.assertEqual(buffer.newest_stamp, 29.0)


if __name__ == '__main__':
    unittest.main()
