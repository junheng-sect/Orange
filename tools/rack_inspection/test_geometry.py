"""离线几何回归。合成非等距跨和缺测，另用本机两张调平图核对端柱和横梁。"""
import json
import unittest

import numpy as np

from tools.rack_inspection.geometry import confirm_beams, measure
from tools.rack_inspection.optics import ROOT, Frame


def rack():
    groups = []

    def panel(a, b, height, ceiling, v=0.):
        u, z = np.meshgrid(np.arange(a, b, .025), np.arange(height, ceiling, .025))
        groups.append(np.stack((u, np.full_like(u, v), z)).reshape(3, -1))

    posts = [0, 2.5, 5.35, 8.35]
    panel(0, posts[-1], 0, .01, v=-.90)
    for x in posts:
        panel(x-.05, x+.06, 0, 6.45)
    for i, (left, right) in enumerate(zip(posts[:-1], posts[1:])):
        for z in (1.04, 2.72, 4.45, 6.17):
            if i != 1 or z != 1.04:
                panel(left, right, z, z+.15)
        if i != 0:
            panel(left+.15, right-.15, 6.32, 7.55, v=.18)
    panel(0, posts[-1], 8.05, 8.20)
    return np.concatenate(groups, axis=1)


class SyntheticGeometry(unittest.TestCase):
    def test_nonuniform_intervals_and_empty_top(self):
        bays = measure(*rack(), 0., 1, -.4, 8.8)
        self.assertEqual(len(bays), 3)
        for i, (b, width) in enumerate(zip(bays, [3., 2.85, 2.5])):
            left, right = b['posts']
            self.assertAlmostEqual((right[0]+right[1]-left[0]-left[1])/2, width, delta=.04)
            self.assertEqual(len(b['beams']), 3 if i == 1 else 4)
            self.assertEqual(len(b['notes']), len(b['beams'])+1)
            self.assertAlmostEqual(b['top'], 8.)
            if i != 2:
                self.assertAlmostEqual(b['echo_top'], 7.55, delta=.05)
        self.assertIn('未见贯通横梁', bays[1]['notes'][0])
        self.assertIsNone(bays[2]['echo_top'])
        self.assertFalse(bays[2]['notes'][-1])
        self.assertFalse(any(bays[0]['notes']))
        json.dumps(bays, allow_nan=False)

    def test_entire_top_row_empty(self):
        p = rack()
        bays = measure(*p[:, p[1] < .1], 0., 1, -.4, 8.8)
        self.assertTrue(all(b['echo_top'] is None for b in bays))
        self.assertTrue(all(b['top'] == 8. and not b['notes'][-1] for b in bays))

    def test_beam_cross_check_requires_an_independent_aligned_observation(self):
        p = rack()
        u, _, z = p
        hidden = (u > .3) & (u < .9) & (z > 1.01) & (z < 1.20)
        ref = measure(*p, 0., 1, -.4, 8.8)
        bays = measure(*p[:, ~hidden], 0., 1, -.4, 8.8)
        frame = Frame(np.zeros(2), 0., dict(x=0., y=0., z=0., yaw_deg=0.))
        weak = bays[-1]
        self.assertIn('遮挡', weak['notes'][0])
        for other, shift in [(bays, [0., 0., 0.]), (ref, [0., .06, 0.]), (ref, [0., 0., .06])]:
            confirm_beams(bays, frame, other, frame, dict(transform=shift, yaw_deg=0.))
            self.assertNotIn('corroborated', weak)
            self.assertIn('遮挡', weak['notes'][1])
        for _ in range(2):
            confirm_beams(bays, frame, ref, frame, dict(transform=[.01, 0., .02], yaw_deg=0.))
        self.assertEqual(len(weak['corroborated']), 1)
        self.assertFalse(any(weak['notes']))
        self.assertIn('未见贯通横梁', bays[1]['notes'][0])
        self.assertLess(weak['beam_support'][0], weak['corroborated'][0]['support'])
        self.assertEqual(weak['beams'][0], ref[-1]['beams'][0])

    def test_lost_post_is_not_a_double_bay(self):
        points = rack()
        with self.assertRaisesRegex(ValueError, '漏柱'):
            measure(*points[:, abs(points[0]-2.5) > .13], 0., 1, -.4, 8.8)

    def test_no_ground_or_no_structure(self):
        points = rack()
        with self.assertRaisesRegex(ValueError, '地面'):
            measure(*points[:, points[1] > -.5], 0., 1, -.4, 8.8)
        with self.assertRaisesRegex(ValueError, '前柱'):
            measure(*points[:, :0], 0., 1, -.4, 8.8)


class MeasuredGeometry(unittest.TestCase):
    def test_six_faces_when_available(self):
        from src.localization.uav_mapping.src.uav_mapping.mapio import read_pcd

        for name, limits, sizes in [('single_aisle', (-2., 29.30), (12, 11)),
                                    ('double_aisle', (-7.10, 24.30), (12, 11, 11, 11))]:
            folder = ROOT/'maps'/name
            if not (folder/'metrics.json').is_file():
                self.skipTest('没有本机调平地图')
            metrics = json.loads((folder/'metrics.json').read_text(encoding='utf8'))
            axis = metrics['axis']
            frame = Frame(np.array(axis['offset_m']), axis['uav_rotation_deg'],
                          metrics['map_from_uav_map'])
            path = folder/'uav'/metrics['uav_map_id']/'map_world.pcd'
            points = frame.unfold(read_pcd(path)[0])
            fronts = axis.get('v_peaks_m') or [b for _, b in axis['lines']]
            self.assertEqual(len(fronts), len(sizes))
            for i, front in enumerate(fronts):
                with self.subTest(aisle=name, face=i):
                    bays = measure(*points, front, 1 if i % 2 else -1, *limits)
                    self.assertEqual(len(bays), sizes[i])
                    for a, b in zip(bays[:-1], bays[1:]):
                        self.assertEqual(a['posts'][0], b['posts'][1])
                    for j, bay in enumerate(bays):
                        a, b = bay['posts']
                        self.assertTrue(2.20 < b[0]-a[1] < 3.05)
                        self.assertEqual(len(bay['beams']), 3 if (i, j) == (0, 9) else 4)
                        self.assertLess(bay['beams'][-1][3], bay['top'])
                        self.assertEqual(bay['top'], 7.6 if i == 0 else 8.)
                        self.assertFalse(bay['notes'][-1])
                        if bay['echo_top'] is not None:
                            self.assertLessEqual(bay['echo_top'], bay['top'])
                        self.assertTrue(1.6 < bay['top']-bay['beams'][-1][3] < 1.76)
                        if i == 3:
                            self.assertTrue(1.48 < bay['beams'][0][2] < 1.65)
                    if i == 0:
                        self.assertIn('未见贯通横梁', bays[9]['notes'][0])
                    if i == 1:
                        for bay in bays[7:10]:
                            a, b = bay['posts']
                            self.assertAlmostEqual((b[0]+b[1]-a[0]-a[1])/2, 3., delta=.05)
