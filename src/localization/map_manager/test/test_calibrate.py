from pathlib import Path
import math
import tempfile
import unittest
import sys

import numpy as np

PKG = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PKG / 'src'))
from map_manager import calib
from map_manager.calibration import solve_map_from_ugv_map, write_frames
from map_manager.site import ROOT, load_site
import yaml


class CalibrationTests(unittest.TestCase):
    def test_registration_with_offsets_and_stationary_noise(self):
        site = dict(map_uav=calib.se2(**load_site().uav['map_from_uav_map']))
        expected = calib.se2(-0.7, 1.2, 0, 37)
        raw = calib.se2(4, 2, 0, 141)
        relative = calib.se2(0.13, -0.21, 0, 2)
        uav = np.linalg.inv(site['map_uav']) @ expected @ raw @ relative

        def rows(m):
            return [[*m[:3, 3], calib.yaw(m) + math.radians(n * 0.03)] for n in (-2, -1, 0, 1, 2)]

        result, quality = solve_map_from_ugv_map(
            site['map_uav'], rows(uav), rows(raw), (0.13, -0.21), 2
        )
        np.testing.assert_allclose(expected, calib.se2(**result), atol=1e-12)
        self.assertEqual(quality['ugv']['samples'], 5)
        for x, y, yaw in [(4, 2, 90), (-2, 3, 180)]:
            moved = calib.se2(x, y, 0, yaw)
            np.testing.assert_allclose(calib.se2(**result) @ moved, expected @ moved, atol=1e-12)

    def test_limits_and_write(self):
        src = ROOT / 'config/sites/indoor_fly.yaml'
        old = src.read_bytes()
        with tempfile.TemporaryDirectory() as d:
            dest = Path(d) / 'site.yaml'
            dest.write_bytes(old)
            value = dict(x=1.0, y=2.0, z=0.0, yaw_deg=-90.0)
            write_frames(dest, old, 1792549441088, value)
            self.assertEqual(yaml.safe_load(dest.read_text())['ugv']['map_from_ugv_map'], value)
            with self.assertRaises(ValueError):
                write_frames(dest, old, 42, value)
        rows = [[0, 0, 0, 0] for _ in range(5)]
        rows[-1][0] = 0.05
        with self.assertRaises(ValueError):
            solve_map_from_ugv_map(np.eye(4), rows, rows)
