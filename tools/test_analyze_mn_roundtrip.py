"""无需 ROS。合成几何验证逆变换、沿程符号及转向时的参考点。"""
from types import SimpleNamespace
import unittest

import numpy as np

if __package__:
    from . import analyze_mn_roundtrip as xz
else:
    import analyze_mn_roundtrip as xz


def site(yaw, z):
    return SimpleNamespace(uav={'map_from_uav_map': dict(x=.4, y=.3, z=z, yaw_deg=yaw)})


class RoundtripAnalysis(unittest.TestCase):
    def test_inverse_in_native_map(self):
        sites = {'original':site(-94, .35), 'leveled':site(-92, .15)}
        q = xz.transform([.003,-.006,0,1], [0,0,0])
        lock = xz.transform([.001,.01,.04,1], [-.02,.13,.58])
        a = xz.maps_from_odom(sites, q, 'original', lock)
        b = xz.maps_from_odom(sites, q, 'leveled', q@lock)
        for k in a:
            np.testing.assert_allclose(a[k], b[k], atol=1e-12)
        np.testing.assert_allclose(b['original'],xz.calib.se2(.4,.3,.35,-94)@lock,atol=1e-12)
        np.testing.assert_allclose(b['leveled'],xz.calib.se2(.4,.3,.15,-92)@q@lock,atol=1e-12)

    def test_reference_point_and_turns(self):
        # 去程 10 m，掉头时安装点绕底盘中心转动。两程独立扣除起始偏置。
        t = np.arange(0, 451)/10
        length = 10.
        x = np.interp(t,[5,10,25,30],[0,length,length,0])
        yaw = np.interp(t,[15,20,35,40],[0,np.pi,np.pi,0])
        body = xz.Rotation.from_euler('z',yaw)
        positions = np.column_stack([x, x*0, x*0])
        lever = np.array([-.02,.01,-.05])
        center = positions + body.apply([.08,0,0])
        def stream(p):
            return np.column_stack([t,p,body.as_quat()])
        data = dict(zip(xz.POSES,[stream(center-body.apply(lever)),stream(center),stream(positions)]))
        q = xz.transform([0,-.005,0,1],[0,0,0])
        run = dict(actual='leveled', raw=data, holds=[(i,i+5) for i in range(0,45,10)],
                   legs=[(i,i+5) for i in range(5,45,10)], tf={k:np.eye(4) for k in xz.EDGES},
                   flight={'track':{'points':[[0,0,0],[length,0,0]]}})
        result = xz.summarize(run, {k:site(0,0) for k in xz.SITE},q,lever)
        seg = result['segments']
        leveled = seg[seg.frame=='leveled']
        np.testing.assert_allclose(leveled.x_m,[length,-length])
        np.testing.assert_allclose(leveled.dx_cm,0,atol=1e-11)
        np.testing.assert_allclose(leveled.dz_cm,0,atol=1e-11)
        np.testing.assert_allclose(seg[seg.frame=='original'].slope_cm_m, -1, atol=.0001)
        np.testing.assert_allclose(result['stops'].query('frame=="leveled"').x_m,[0,10,9.84,-.16,0],atol=1e-12)
        run['holds'][-1] = (46,51)
        with self.assertRaisesRegex(ValueError, '缺测'):
            xz.summarize(run,{k:site(0,0) for k in xz.SITE},q,lever)

    def test_incomplete_or_aborted(self):
        for events in [[],[dict(phase='ABORTED')]]:
            with self.assertRaisesRegex(ValueError,'不完整'):
                xz.windows(events,{})


class LevelReview(unittest.TestCase):
    def test_unavailable_raw_is_not_reconstructed(self):
        from collections import Counter
        from tools.mn_level_evidence import LevelEvidence, FORMAL, RAW
        check = LevelEvidence()
        check.rows[FORMAL][77] = (78, np.r_[1.,2.,3.,0.,0.,0.,1.])
        rel = dict(level_ev=dict(session_id='current',gravity_ns=1,q_xyzw=[0,0,0,1]),
                   raw_transform=dict(q_xyzw=[0,0,0,1],translation=[0,0,0]))
        edges = {xz.EDGES[2]:np.eye(4)}
        check.verify('current',rel,edges,Counter(),{})
        self.assertTrue(any(RAW in line for line in check.notes))
        x,z = check.project_raw(np.array([77]),np.zeros(3),np.array([1.,0.]))
        self.assertTrue(np.isnan(x[0]) and np.isnan(z[0]))
        with self.assertRaisesRegex(ValueError,'会话'):
            check.verify('old',rel,edges,Counter(),{})
        rel['raw_transform']['translation'] = [0,0,1]
        with self.assertRaisesRegex(ValueError,'分解'):
            check.verify('current',rel,edges,Counter(),{})

    def test_partial_observations(self):
        from tools.mn_level_evidence import LevelEvidence, RAW
        check = LevelEvidence()
        check.Q = np.eye(3)
        check.rows[RAW][2] = (3,np.r_[1.,2.,3.,0.,0.,0.,1.])
        x,z = check.project_raw(np.array([1,2,3]),np.array([.2,0,-.1]),np.array([1.,0.]))
        np.testing.assert_allclose(x,[np.nan,1.2,np.nan])
        np.testing.assert_allclose(z,[np.nan,2.9,np.nan])

    def test_do_not_infer_ulog_pair_from_filename(self):
        from tools.mn_level_evidence import paired_ulog
        from tempfile import TemporaryDirectory
        from pathlib import Path
        with TemporaryDirectory() as work:
            root = Path(work)
            (root/'raw.ulg').write_bytes(b'not a matched log')
            self.assertIn('无法确认',paired_ulog(root,root/'trip.bag','',root)[0])


if __name__ == '__main__':
    unittest.main()
