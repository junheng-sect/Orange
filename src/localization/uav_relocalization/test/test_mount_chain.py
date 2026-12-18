"""从原始 IMU 位姿独立构造机体真值，校验安装角与杆臂的使用位置。"""
import math
from pathlib import Path
import unittest
import xml.etree.ElementTree as ET

import numpy as np
import yaml

from uav_relocalization.geometry import exp, mapped_pose, R_quat, transform

ROOT = Path(__file__).resolve().parents[4]


class MountChain(unittest.TestCase):
    def test_fixed_mount_and_reference_points(self):
        launch = ET.parse(str(ROOT/'src/localization/fastlio_gravity_bridge/launch/gravity_bridge.launch'))
        args = {e.get('name'): e.get('default') for e in launch.findall('arg')}
        self.assertEqual(args['mounting_source'], 'fixed')
        self.assertEqual(args['output_child_frame'], 'uav_base')
        roll, pitch, yaw = (math.radians(float(args['mounting_'+key+'_deg'])) for key in ('roll','pitch','yaw'))
        mount = exp([0,0,yaw]) @ exp([0,pitch,0]) @ exp([roll,0,0])
        cfg = yaml.safe_load((ROOT/'tools/uav/uav.yaml').read_text())
        lidar = yaml.safe_load((ROOT/'src/localization/FAST_LIO/config/mid360s.yaml').read_text())['mapping']
        np.testing.assert_allclose(lidar['extrinsic_T'],cfg['sensor_offset_imu'],atol=1e-12)
        np.testing.assert_allclose(np.reshape(lidar['extrinsic_R'],(3,3)),np.eye(3))
        self.assertFalse(lidar['extrinsic_est_en'])
        # 不同航向与倾斜下，重力旋转和安装旋转分别处于左、右侧。
        align = exp([-.19,.31,0])
        correction = exp([0,0,-.6])
        for body in (np.eye(3), exp([.2,.1,-.4])):
            raw = align.T @ body @ mount
            imu = np.array([.3,-.8,1.1])
            p, r = mapped_pose(dict(transform=transform(correction,[0,0,0])),align,
                               np.zeros(3),mount.T,np.zeros(3),np.r_[0.,imu,R_quat(raw)])
            np.testing.assert_allclose(r,correction@body,atol=1e-12)
            np.testing.assert_allclose(p,correction@align@imu,atol=1e-12)
            self.assertGreater(np.linalg.norm(r@mount.T-correction@body),.1)
            origin = p + r @ mount @ cfg['sensor_offset_imu']
            np.testing.assert_allclose(origin,correction@align@(imu+raw@lidar['extrinsic_T']),atol=1e-12)
            control = p + r @ cfg['lever_body']
            self.assertAlmostEqual(np.linalg.norm(control-p),math.sqrt(.016**2+.021**2+.053**2))
