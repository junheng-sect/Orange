"""Geometry and publication-time matching for the example review extension."""
import unittest
from pathlib import Path
from types import SimpleNamespace as Obj

import numpy as np
import yaml

from tools.bag_review.extensions import tether_angle
from tools.bag_review.model import Report


def header(frame='map', stamped=True):
    return Obj(frame_id=frame, stamp=Obj(sec=int(stamped), nanosec=0))


def pair(x, y, z, **kw):
    def pose(a, b, c):
        return Obj(position=Obj(x=a, y=b, z=c))
    return Obj(header=header(**kw), poses=[pose(3., -2., .4), pose(3.+x, -2.+y, .4+z)])


def status(distance, valid=True, **kw):
    return Obj(header=header(**kw), input_valid=valid, distance_m=distance)


class TetherAngleTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        path = Path(__file__).resolve().parents[3] / 'scripts/rc_record/profiles/tether_angle.yaml'
        cls.spec = yaml.safe_load(path.read_text())['sections']['tether_angle']

    def review(self, endpoints, states=()):
        r = Report()
        self.assertEqual(self.spec['required'], [tether_angle.ENDPOINTS])
        self.assertEqual(self.spec['optional'], [tether_angle.STATUS])
        rows = {tether_angle.ENDPOINTS: endpoints, tether_angle.STATUS: states}
        tether_angle.analyze(r, rows, self.spec)
        self.assertTrue(all(c['group'] in self.spec['groups'] for c in r.charts + r.metrics))
        self.assertFalse(r.warnings)
        return r

    def test_signed_map_projections_and_total_from_positive_z(self):
        r = self.review([(0, pair(1, 0, 1)), (1, pair(0, -1, 1)), (2, pair(0, 0, -1))])
        np.testing.assert_allclose(r.series['tether_angle.tilt'][1], [45, 45, 180])
        np.testing.assert_allclose(r.series['tether_angle.xz'][1], [45, 0, np.nan])
        np.testing.assert_allclose(r.series['tether_angle.yz'][1], [0, -45, np.nan])
        self.assertEqual(len(r.charts), 1)

    def test_bad_frames_are_gaps_and_missing_endpoints_are_quiet(self):
        invalid = [(0, pair(0, 0, 0)), (1, pair(np.nan, 0, 1)), (2, pair(0, 0, 1, frame='body')),
                   (3, Obj(poses=[]))]
        for rows in ([], invalid):
            self.assertFalse(self.review(rows, [(0, status(1.))]).charts)
        r = self.review(invalid + [(4, pair(0, 0, 1))])
        np.testing.assert_allclose(r.series['tether_angle.tilt'][1], [np.nan]*4+[0])

    def test_ambiguous_invalid_stale_and_future_matches_remain_blank(self):
        ep = [(0., pair(0, 0, 1)), (.2, pair(0, 0, 1)), (.3, pair(0, 0, 2)),
              (.4, pair(0, 0, 3, stamped=False))]
        readings = [(.1, status(1)), (.25, status(1)), (.28, status(2)), (.35, status(2, False)),
                    (.36, status(2, frame='other')), (.37, status(2, stamped=False)),
                    (.38, status(2)), (.45, status(3)), (.81, status(2))]
        r = self.review(ep, readings)
        t, values = r.series['tether_angle.age']
        np.testing.assert_allclose(t, [s for s, _ in readings])
        np.testing.assert_allclose(values, [100]+[np.nan]*5+[80, np.nan, np.nan])
        self.assertIn('启发式', r.charts[-1]['note'])
