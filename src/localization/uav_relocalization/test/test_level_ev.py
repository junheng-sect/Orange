"""地面调平分解只影响局部坐标表达。"""
import copy
import unittest

import numpy as np

from uav_relocalization.geometry import exp, level_solution, quat_R, rotz, transform, unpack


class LevelSolution(unittest.TestCase):
    def test_identity_tilt_yaw_lever_and_roundtrip(self):
        for heading in (0., .3, -2., np.pi):
            for tilt in ([0,0,0], [.012,-.008,0], [-.014,.005,0]):
                Q = exp(tilt)
                raw = dict(ok=True, confirmed=True, transform=transform(rotz(heading) @ Q,[1.,2.,3.]))
                before = copy.deepcopy(raw)
                result = level_solution(raw, 'session', 18)
                self.assertEqual(before, raw)
                R, t = unpack(raw)
                Y, u = unpack(result)
                q = quat_R(result['level_ev']['q_xyzw'])
                np.testing.assert_allclose(Y @ q, R, atol=1e-12)
                np.testing.assert_allclose(q, Q, atol=1e-10)
                np.testing.assert_array_equal(Y[2], [0,0,1])
                np.testing.assert_array_equal(t,u)
                self.assertEqual(result['level_ev']['q_xyzw'][2],0.)
                p, body, lever = np.array([26.,.5,1.]), exp([.1,.2,1.]), [.1,.02,.05]
                point = Y @ (q @ p + q @ body @ lever) + u
                np.testing.assert_allclose(point,R @ (p+body @ lever)+t,atol=1e-12)
                np.testing.assert_allclose(q.T @ Y.T @ (point-u),p+body @ lever,atol=1e-12)

    def test_no_lock_on_unconfirmed_result(self):
        for r,stamp in [({},1),({'ok':True},1),({'ok':True,'confirmed':True},0)]:
            with self.assertRaises(ValueError):
                level_solution(r,'session',stamp)
