import math
import unittest
from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np

from mission_sdk.roof_follow import roof_velocity, step_reference, summarize
from mission_sdk.runtime import MissionAbort
from mission_sdk.tether_sync import TetherSyncMission


class RoofFollowTests(unittest.TestCase):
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
        mission.landing_armed = False
        mission._guard()
        self.assertGreater(summarize([[1., -.25, .1, .15]])['max_xy_m'], .25)
        mission.landing_armed = True
        mission.drone.s.phase = 'LAND_REQUEST'
        with self.assertRaisesRegex(MissionAbort, '车顶降落偏差'):
            mission._guard()


if __name__ == '__main__':
    unittest.main()
