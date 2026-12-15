from types import SimpleNamespace
import unittest
from unittest.mock import Mock
import numpy as np

from drone_flight_skills.roof_landing import RoofLanding, R, _Drift


class RoofTest(unittest.TestCase):
    def setUp(self):
        self.state = SimpleNamespace(land_requested=True, land_confirmed_at=1, get=lambda *a: 'DESCENDING')
        self.drone = Mock(s=self.state)
        self.ctx = Mock(drone=self.drone, abort_error=RuntimeError)
        self.ctx.journal.flight = {}
        self.roof = RoofLanding(self.ctx, lambda: np.zeros(3), 0, Mock(), 0)

    def test_limit_and_precedence(self):
        self.drone.pose.return_value = (np.array([R['descent_xy_m'], 0, 0]), 0, 0)
        self.roof._guard()
        self.drone.pose.return_value[0][0] += .001
        with self.assertRaises(_Drift):
            self.roof._guard()
        self.state.get = lambda *a: 'PRESSING'
        with self.assertRaisesRegex(RuntimeError, '0848'):
            self.roof._guard()
        event = self.ctx.journal.flight['roof_recovery_error']
        self.assertEqual((event['code'], event['phase'], event['unit']), ('0848', 'LANDING', 'mm'))
        self.assertAlmostEqual(event['actual'] - event['limit'], 1.)
        self.ctx.guard.side_effect = RuntimeError('takeover')
        with self.assertRaisesRegex(RuntimeError, 'takeover'):
            self.roof._guard()
