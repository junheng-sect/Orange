import sys
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'src'))
from car_bridge.clock import ClockMonitor, estimate, ros_seconds
from car_bridge.node import CarBridgeNode


class ClockTests(unittest.TestCase):
    def test_good_intervals_bound_offset_despite_asymmetric_delays(self):
        samples = [(11.997, 12.006, 10., .009), (12.998, 13.008, 11., .010),
                   (13.996, 14.003, 12., .007), (0., .15, 18., .15)]
        clock = estimate(samples)
        self.assertEqual(clock['samples'], 3)
        self.assertAlmostEqual(clock['offset_s'], 2.0005)
        self.assertAlmostEqual(clock['uncertainty_s'], .0025)

    def test_clock_jump_and_invalid_timestamps(self):
        with self.assertRaises(ValueError):
            estimate([(13.,13.009,10.,.009)]*2 + [(3.,3.01,1.,.01)])
        with self.assertRaises(ValueError):
            estimate([(13.,13.009,10.,.04)]*8)
        for stamp in [dict(secs=0,nsecs=0), dict(secs=2,nsecs=-1), dict(secs=2,nsecs=10**9)]:
            with self.assertRaises(ValueError):
                ros_seconds(stamp)

    def test_bad_pose_does_not_publish(self):
        clock = ClockMonitor('unused', lambda: 0.)
        n = CarBridgeNode.__new__(CarBridgeNode)
        n.bridge = SimpleNamespace(clock=clock, receive_wall=10.)
        n.dynamic = Mock()
        n.pub_pose = Mock()
        n.source_stamp = n.published_stamp = None
        def send(sec):
            n.publish_pose(dict(header=dict(stamp=dict(secs=sec, nsecs=0))))
        with self.assertRaisesRegex(ValueError, 'acquiring'):
            send(1)
        import time
        clock.sample, clock.updated = dict(offset_s=2.), time.monotonic()
        with self.assertRaisesRegex(ValueError, 'stale'):
            send(2)
        with self.assertRaisesRegex(ValueError, 'duplicate'):
            send(2)
        with self.assertRaisesRegex(ValueError, 'future'):
            send(9)
        with self.assertRaisesRegex(ValueError, 'backwards'):
            send(8)
        self.assertIsNone(clock.snapshot()[0])
        n.pub_pose.publish.assert_not_called()
        n.dynamic.sendTransform.assert_not_called()
