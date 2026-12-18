import sys
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'src'))
from ugv_bridge.clock import ClockMonitor, estimate, ros_seconds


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
