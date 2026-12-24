"""纯判据回归，含重复车姿、边界及交替超限。"""
import math
from pathlib import Path
import sys
import unittest
from unittest.mock import Mock

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT), str(ROOT/'src/navigation/orange_gates/src')]
from tools.uav.station_gate import StationFault, StationGate, station_limit, station_policy


class StationGateTests(unittest.TestCase):
    def setUp(self):
        self.track = dict(station_profile='scan', points=[None]+[(1.,0.,0.)]*3,
                          stations=[dict(name=k) for k in ('S29','S15','S10')])
        self.policy = station_policy(self.track)
        self.gate = StationGate(self.track,self.policy,1,100)
        self.warn = Mock()

    def sample(self, n, x, deg=0):
        self.gate.observe(100+n, (1+x, 0., math.radians(deg)))
        return self.gate.check(self.warn)

    def test_role_and_legacy(self):
        self.assertEqual([station_limit(self.policy,i,3) for i in range(3)], [.05,.08,.05])
        old = station_policy(dict(self.track,station_profile='pnc'))
        self.assertEqual([station_limit(old,i,3) for i in range(3)], [.05,.05,.05])
        self.assertTrue(self.sample(1,.08,3.))
        self.assertTrue(self.sample(2,-.08,357.))
        for i in (0,2):
            self.gate = StationGate(self.track,self.policy,i,100)
            self.assertTrue(self.sample(1,.05,-3.))
            self.assertFalse(self.sample(2,.05052))

    def test_duplicate_out_of_order_and_recovery(self):
        self.assertFalse(self.sample(1,.081))
        self.assertFalse(self.sample(1,.081))
        self.assertFalse(self.sample(0,0.))
        self.assertFalse(self.sample(2,.081))
        self.assertEqual(self.warn.call_count,2)
        self.assertTrue(self.sample(3,.08))
        self.assertEqual(self.gate.counts, [0,0])
        self.assertTrue(self.sample(4,.05052265))

    def test_independent_counters_and_immutable_first_fault(self):
        for i in range(1,9):
            self.assertFalse(self.sample(i,.1 if i%2 else 0.,0 if i%2 else 4))
        self.assertFalse(self.sample(9,.081,3.1))
        with self.assertRaisesRegex(StationFault, '航向 3/3'):
            self.sample(10,0.,-3.1)
        reason = self.gate.fault
        with self.assertRaises(StationFault):
            self.sample(11,0.)
        self.assertEqual(self.gate.fault, reason)
        self.assertIn('108 ns', reason)
        self.assertIn('110 ns', reason)
        self.gate = StationGate(self.track,self.policy,2,110)
        self.assertFalse(self.sample(10,.10))
        self.assertTrue(self.sample(11,0.))

    def test_adjacent_callbacks_no_poll_and_invalid_data(self):
        for n in range(101,105):
            self.gate.observe(n, (1.09 if n < 104 else 1.,0.,0.))
        with self.assertRaisesRegex(StationFault,'XY 3/3'):
            self.gate.check(self.warn)
        self.gate = StationGate(self.track,self.policy,1,100)
        with self.assertRaisesRegex(StationFault,'无效'):
            self.sample(1, math.nan)
