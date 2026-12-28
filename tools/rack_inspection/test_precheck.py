"""离线预检分段测试。合成偏置仅用于验证流程，真实地图存在时另验先验。"""
from pathlib import Path
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import numpy as np

from tools.rack_inspection import precheck as pc


def _points():
    source = pc.plan.preset('uav_mn_four_28')
    return [[dict(id=p['id'], station=s['id'], x=np.float64(p['xyz'][0]),
                  y=p['xyz'][1], z=p['xyz'][2], yaw_deg=p['yaw_deg'],
                  car_x=np.float64(s['x']), car_y=s['y'], car_yaw_deg=s['yaw_deg'],
                  status='eligible', reason='', profile='aisle-high')
             for p in s['targets']] for s in source['stations'][:2]]


class OfflineScreen(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.site = pc.plan.load_site(pc.MN_LEVEL, validate_routes=False)
        cls.folder = pc.plan.ROOT / 'maps/single_aisle/uav' / cls.site.uav['map_id']
        r = pc.rz(np.pi / 2)
        cls.samples = [(np.array([-.07, .01, .45]), (r, -r @ [2.5, 4.5, .71]))] * 6

    def test_missing_history_and_unselected_points(self):
        point = _points()[0][0]
        skip = [dict(status='preview', reason='近地'), dict(status='review', reason='缺测')]
        before = [p.copy() for p in skip]
        pc.screen(pc.MN_LEVEL, self.folder, [point, *skip])
        self.assertEqual(skip, before)
        self.assertEqual(point['status'], 'review')
        self.assertIn('历史资料', point['reason'])
        with self.assertRaisesRegex(ValueError, '配准'):
            list(pc._samples(SimpleNamespace(site_id=pc.BCLEAR), Path('.'), None))

    def test_takeoff_uses_roof_and_all_offsets(self):
        samples = self.samples[:5] + [(np.array([0., 0., .5]), self.samples[0][1])]
        self.assertIn('起飞范围', pc._takeoff_error(self.site, dict(z=.98), samples))
        self.assertIn('起飞范围', pc._takeoff_error(self.site, dict(z=4.), samples))
        self.assertFalse(pc._takeoff_error(self.site, dict(z=1.5), samples))

    def test_out_of_grid_is_different_from_unknown(self):
        grid = dict(resolution=.1, origin=[0, 0], width=30, height=30, data=[0]*900)
        cc = SimpleNamespace(track=dict(grid=grid), pnc=dict(body_radius=.4, obstacle_margin=.1))
        with self.assertRaisesRegex(ValueError, '超出车图裁片'):
            pc._check_footprint(cc, (.1, 1., 0.))
        for state in (-1, 100):
            grid['data'][15 * 30 + 15] = state
            with self.assertRaisesRegex(ValueError, '未知或占据') as result:
                pc._check_footprint(cc, (1.5, 1.5, 0.))
            self.assertEqual(pc._failure(str(result.exception)), 'review')
        self.assertEqual(pc._failure('机体范围存在未观测体素'), 'review')
        self.assertEqual(pc._failure('局部窗口超出边界'), 'preview')

    def test_split_compiles_each_leg_and_reverses_high_start(self):
        groups = _points()
        with patch.object(pc.plan, 'compile_plan', side_effect=[ValueError('转场未观测'), {}, {}]) as compile_, \
                patch.object(pc, 'FourCorridor') as corridor:
            pc._segment(self.site, self.folder, self.samples, groups)
        self.assertEqual([len(call.args[0]['stations']) for call in compile_.call_args_list], [2, 1, 1])
        self.assertEqual(corridor.return_value.check_all.call_count, 12)
        self.assertEqual({p['status'] for g in groups for p in g}, {'pass'})
        self.assertNotEqual(groups[0][0]['segment'], groups[1][0]['segment'])
        self.assertIn('站内反向', groups[1][0]['segment'])
        self.assertEqual(compile_.call_args.args[0]['stations'][0]['targets'][0]['id'], groups[1][-1]['id'])

    def test_single_station_return_conflict_blocks_segment(self):
        groups = _points()[:1]
        with patch.object(pc.plan, 'compile_plan'), patch.object(pc, 'FourCorridor') as corridor:
            corridor.return_value.check_all.side_effect = ValueError('返顶段机体通道存在占用栅格')
            pc._segment(self.site, self.folder, self.samples, groups)
        self.assertTrue(all(p['status'] == 'review' and not p['segment'] for p in groups[0]))

    def test_real_prior_when_available(self):
        if not (self.folder / 'prior_grid_28.bin').is_file():
            self.skipTest('未提供单走廊调平机图')
        first, second = _points()
        low = dict(first[0], id='near-floor', z=.57)
        with patch.object(pc, '_samples', return_value=self.samples):
            pc.screen(pc.MN_LEVEL, self.folder, [low, *first, *second])
        self.assertEqual(low['status'], 'preview')
        self.assertIn('车顶', low['reason'])
        self.assertTrue(all(p['status'] == 'pass' for p in first + second))
        self.assertEqual(len({p['segment'] for p in first + second}), 1)
