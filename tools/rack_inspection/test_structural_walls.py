"""用入库结构墙核对每个通道、旧单廊车轨及独立的原始栅格检查。"""
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

import numpy as np

from .build_virtual_walls import SURVEYS, build, pc
from map_manager.four_stations import FOUR_203, load_four
from map_manager.validator import read
from map_manager.virtual_walls import load

ROOT = pc.plan.ROOT


def resources(name):
    site = pc.plan.load_site(name, validate_routes=False, allow_unbound=True)
    binding = read(ROOT/'config/monitor'/(name+'.yaml'))['virtual_walls']
    return site, binding, load(binding, site)


class StructuralWalls(unittest.TestCase):
    def test_rack_boundary_and_all_clear_rooms(self):
        for name, ids in [(pc.MN_LEVEL, {'S1L', 'S1R', 'end', 'entrance_limit'}),
                          (pc.BCLEAR, {'D1L', 'D2R', 'D1R_D2L', 'end', 'K_outer'})]:
            with self.subTest(site=name):
                site, _, model = resources(name)
                data = model.data
                self.assertEqual(data['front_margin_m'], .1)
                self.assertEqual({b['id'] for b in data['boxes']}, ids)
                self.assertEqual(data['survey_grid_sha256'], pc.plan.resources(site,'aisle-rack')[1]['grid']['sha256'])
                self.assertEqual(len(data['rooms']), len(SURVEYS[name][2]))
                for room, (a,b,c,d) in zip(data['rooms'], SURVEYS[name][2]):
                    self.assertEqual(room['lo'], [a,b,0.])
                    self.assertEqual(room['hi'][:2], [c,d])
                    self.assertGreaterEqual(room['hi'][2], 8.)
                    # 整个净空盒都须可用。墙体或孤立盒侵入任意高度都会失败。
                    model._box(np.array(room['lo'])+1e-6, np.array(room['hi'])-1e-6, '室内')
                for wall in data['boxes']:
                    center = (np.array(wall['lo'])+wall['hi'])/2
                    # 中排同时位于两间净空的补集，最深冲突可能报告为“净空外部”。
                    with self.assertRaisesRegex(ValueError, '冲突'):
                        model._box(center, center, '结构墙')
                xyz = (np.array(room['lo'])+room['hi'])/2
                for z in (-.1, model.hi[2]+.1):
                    xyz[2] = z
                    with self.assertRaises(ValueError):
                        model._box(xyz, xyz, '建筑外')

    def test_single_aisle_full_route_and_independent_grid(self):
        site, binding, model = resources(pc.MN_LEVEL)
        _, track, _ = load_four(site, FOUR_203)
        self.assertEqual(track['labels'][1:], ['S%02d'%i for i in range(29,0,-1)])
        self.assertEqual(model.hi[0], 29.6)
        grid = track['grid']
        pnc = read(ROOT/'tools/ugv/pnc.yaml')
        track = dict(track, planning=dict(virtual_walls=binding, ground_grid_sha256=grid['sha256']))
        for pair in zip(track['points'], track['points'][1:]):
            pc.require_clear(track, pair, pnc)
        last = track['points'][-1]
        # 即便通道内无独立障碍盒，车图的未知或占据单元仍会阻止到站。
        x, y = np.floor(np.subtract(last[:2], grid['origin'])/grid['resolution']).astype(int)
        cells = grid['data'].copy()
        for state in (-1, 100):
            cells[y*grid['width']+x] = state
            with self.assertRaisesRegex(ValueError, '未知或占据'):
                pc.require_clear(dict(track, grid=dict(grid, data=cells)), [last,last], pnc)

    def test_reproduce_from_surveys(self):
        for name,(aisle,version,_) in SURVEYS.items():
            with self.subTest(site=name), TemporaryDirectory() as tmp:
                site, _, model = resources(name)
                if (not (ROOT/'dist'/version/aisle/'data.json').is_file() or
                        not (ROOT/'maps'/aisle/'uav'/site.uav['map_id']/'map_world.pcd').is_file()):
                    self.skipTest('缺少本地测量数据和配套 PCD')
                generated = build(name, ROOT/'maps', ROOT/'dist', Path(tmp))
                self.assertEqual(dict(generated,audited=True), model.data)
                audit = json.loads((Path(tmp)/(name+'.audit.json')).read_text())
                self.assertGreater(audit['residual_points'], 0)
                self.assertGreater(audit['car_cells'], 0)
                if name == pc.MN_LEVEL:
                    self.assertEqual(audit['entrance']['nonfree_cells'], 0)
                    self.assertEqual(audit['entrance']['interior_returns'], 0)
                    self.assertGreater(audit['entrance']['floor_returns'], 0)
                    self.assertGreater(audit['entrance']['roof_returns'], 0)
