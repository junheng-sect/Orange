"""解析几何及单次外扩。合成几何不需要现场地图。"""
import copy
import unittest
import numpy as np
from map_manager.virtual_walls import VirtualWalls, load


def model():
    tf = dict(x=0,y=0,z=0,yaw_deg=0)
    return dict(schema=1, frame='map', audited=True, front_margin_m=.1,
                axis=dict(uav_rotation_deg=0, offset_m=[0,0]),
                map_from_uav_map=tf, map_from_ugv_map=tf,
                boxes=[dict(id='架面',lo=[-1,-2,0],hi=[.1,2,4])],
                rooms=[dict(id='左',lo=[-2,-3,0],hi=[2,3,5]),
                       dict(id='右',lo=[1,-3,0],hi=[4,3,5])])


class Geometry(unittest.TestCase):
    def test_union_and_contact(self):
        walls = VirtualWalls(model())
        walls.check([[.5,0,1],[3,0,1]], [.27,.27,.15], '跨区')
        with self.assertRaisesRegex(ValueError,'架面'):
            walls.check([[-1.4,0,1],[1,0,1]], [.27,.27,.15], '穿架')
        with self.assertRaisesRegex(ValueError,'越出'):
            walls.check([[.5,0,5]], [.27,.27,.15], '过高')
        with self.assertRaises(ValueError):
            walls.check([[.5,np.nan,1]], [.27,.27,.15], '无效')

    def test_capsule(self):
        walls = VirtualWalls(model())
        walls.ground([[.7,-2,0],[.7,2,1]],.536)
        with self.assertRaisesRegex(ValueError,'架面'):
            walls.ground([[-1.6,0,0],[1.6,0,1]],.536)
        with self.assertRaisesRegex(ValueError,'架面'):
            walls.ground([[.4,0,0],[.4,0,1]],.536)
        walls.ground([[.5,2.4,0],[.5,2.4,1]],.536)

    def test_margin_once(self):
        walls = VirtualWalls(model())
        # 货架前缘已外扩，实测距架 1.196。机体与 EGO 各自相对控制点判定。
        self.assertAlmostEqual(1.196-walls.layers[3][2][0,0]-.40,.696)
        walls.check([[.60,0,1]], [.40,.40,.30], 'EGO')
        walls.check([[.60,0,1]], [.27,.27,.15], '机体')
        with self.assertRaisesRegex(ValueError,'架面'):
            walls.check([[.49,0,1]], [.40,.40,.30], 'EGO')

    def test_bad_model(self):
        for override in [dict(schema=2),dict(frame='odom'),dict(audited=False),dict(rooms=[]),
                         dict(boxes=[]),dict(boxes=[dict(id='bad',lo=[0,0,0],hi=[1,1,0])])]:
            with self.assertRaises(ValueError):
                VirtualWalls(dict(model(),**override))
        with self.assertRaisesRegex(ValueError,'指纹'):
            load(dict(file='config/monitor/mn_four_level_walls.json',sha256='0'*64))

    def test_rotated(self):
        data = copy.deepcopy(model())
        data['axis']['uav_rotation_deg'] = 90
        self.assertTrue(np.allclose(VirtualWalls(data).uvz([[1,0,2]]), [[0,1,2]]))
