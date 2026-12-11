import math
import unittest
from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np

from mission_sdk.roof_follow import roof_velocity, step_reference, summarize
from mission_sdk.roof_reference import RESPONSE_S, RoofEstimate, advance, advance_velocity, stopping_points
from mission_sdk.runtime import MissionAbort
from mission_sdk.tether_sync import TetherSyncMission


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
        mission.landing_armed = False
        mission._guard()
        self.assertGreater(summarize([[1., -.25, .1, .15]])['max_xy_m'], .25)
        mission.landing_armed = True
        mission.drone.s.phase = 'LAND_REQUEST'
        with self.assertRaisesRegex(MissionAbort, '车顶降落偏差'):
            mission._guard()


if __name__ == '__main__':
    unittest.main()
