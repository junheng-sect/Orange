"""简化图仅选原点，编号、坐标、架距及中层顺序保持不变。"""
from copy import deepcopy
import unittest

from .simplify import select


class SimplifiedSelection(unittest.TestCase):
    def test_keep_lower_of_two_in_both_orders(self):
        pts = []
        for i, heights in enumerate(([2, 1, 4, 6, 7, 5], [5, 7, 6, 4, 2])):
            for h in heights:
                pts.append(dict(id=f'{i}-{h}', order=len(pts)+1, station=i, z=h-.053, h=h,
                                slot='top' if h>=6 else 'bottom' if h==1 else 'middle',
                                is_top=h>=6, is_bottom=h==1))
        face = dict(points=pts, slots=[dict(id=name, level=level, box=[0, 1, 2, 3], rows=2)
                                       for level,name in [(1,'bottom'),(2,'middle'),(4,'top')]])
        expected = deepcopy([p for p in pts if p['h'] not in (1,7)])
        self.assertEqual(select(face), {'top'})
        self.assertEqual(face['points'], expected)
        self.assertEqual([s['rows'] for s in face['slots']], [2,1])
        self.assertEqual([s['id'] for s in face['omitted']], ['bottom'])
        self.assertEqual(len(face['transfers']), 1)

    def test_incomplete_top(self):
        with self.assertRaisesRegex(ValueError, '顶层'):
            select(dict(points=[dict(is_top=True, station='A')]))
