"""同名的历史控制点和当前机体原点不能互换。"""
from types import SimpleNamespace as NS
import unittest
from scripts.flight_archive.legacy import normalize, sources


class LegacyTest(unittest.TestCase):
    def test_reference_points(self):
        def row(parent, child):
            return NS(header=NS(frame_id=parent), child_frame_id=child)
        old = normalize('/uav/odom',row('drone_odom','uav_base'),self.fail)
        self.assertEqual((old.header.frame_id,old.child_frame_id), ('uav_odom','uav_control'))
        for parent, child in [('drone_odom','drone_base'), ('uav_odom','uav_base')]:
            item = normalize('/fastlio/odom_world',row(parent,child),self.fail)
            self.assertEqual(item.child_frame_id,'uav_base')
        warnings = []
        self.assertIsNone(normalize('/uav/odom', row('unknown','uav_base'), warnings.append))
        self.assertTrue(warnings)

    def test_no_fill_from_legacy(self):
        names = ['/map/site_config','/car/pose','/ugv/twist_map']
        self.assertNotIn('/car/pose', sources([NS(topic=t,msgcount=1) for t in names]))
