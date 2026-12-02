from pathlib import Path
import math
import tempfile
import unittest
import sys

import numpy as np

PKG = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PKG / 'src'))
from car_bridge import calib
from car_bridge.calibrate import solve_map_from_car_map, write_frames
from car_bridge.node import car_state

sys.path.insert(0, str(PKG / 'test'))
from test_car_bridge import FakeBridge, pose


class CalibrationTests(unittest.TestCase):
    def test_registration_with_offsets_and_stationary_noise(self):
        site = calib.load(PKG / 'config/map_frame_indoor_fly.yaml')
        expected = calib.se2(-0.7, 1.2, 0, 37)
        raw = calib.se2(4, 2, 0, 141)
        relative = calib.se2(0.13, -0.21, 0, 2)
        drone = np.linalg.inv(site['map_drone']) @ expected @ raw @ relative

        def rows(m):
            return [[*m[:3, 3], calib.yaw(m) + math.radians(n * 0.03)] for n in (-2, -1, 0, 1, 2)]

        result, quality = solve_map_from_car_map(
            site['map_drone'], rows(drone), rows(raw), (0.13, -0.21), 2
        )
        np.testing.assert_allclose(expected, calib.se2(**result), atol=1e-12)
        self.assertEqual(quality['car']['samples'], 5)
        for x, y, yaw in [(4, 2, 90), (-2, 3, 180)]:
            moved = calib.se2(x, y, 0, yaw)
            np.testing.assert_allclose(calib.se2(**result) @ moved, expected @ moved, atol=1e-12)

    def test_limits_and_write(self):
        src = PKG / 'config/map_frame_indoor_fly.yaml'
        old = src.read_bytes()
        with tempfile.TemporaryDirectory() as d:
            dest = Path(d) / 'site.yaml'
            dest.write_bytes(old)
            value = dict(x=1.0, y=2.0, z=0.0, yaw_deg=-90.0)
            write_frames(dest, old, 37, value)
            self.assertEqual(calib.load(dest)['car_map_id'], 37)
            with self.assertRaises(ValueError):
                write_frames(dest, old, 42, value)
        rows = [[0, 0, 0, 0] for _ in range(5)]
        rows[-1][0] = 0.05
        with self.assertRaises(ValueError):
            solve_map_from_car_map(np.eye(4), rows, rows)

    def test_bridge_location_gating(self):
        F = calib.load(PKG / 'config/map_frame_indoor_fly.yaml')
        base = {
            '/tracked_pose': pose(),
            '/current_floormap': {'mapId': F['car_map_id']},
        }
        self.assertIsNone(car_state(FakeBridge(**base), F)[0])
        for code in (None, 1, 2, 3, 13):
            b = FakeBridge(**base, **{'/location_status': {'data': code}})
            self.assertEqual(car_state(b, F)[0] is not None, code in (3, 13))
        for code in (None, 9, 10, 11):
            b = FakeBridge(**base, **{'/androidmsg_locationstatus': {'data': code}})
            self.assertEqual(car_state(b, F)[0] is not None, code == 10)
        self.assertIsNone(
            car_state(
                FakeBridge(
                    **base,
                    **{'/location_status': {'data': 3}, '/androidmsg_locationstatus': {'data': 9}},
                ),
                F,
            )[0]
        )
        self.assertIsNone(
            car_state(
                FakeBridge(
                    **base,
                    **{'/location_status': {'data': 1}, '/androidmsg_locationstatus': {'data': 10}},
                ),
                F,
            )[0]
        )
        self.assertIsNotNone(
            car_state(
                FakeBridge(
                    **base,
                    **{'/location_status': {'data': 3}, '/androidmsg_locationstatus': {'data': 10}},
                ),
                F,
            )[0]
        )
