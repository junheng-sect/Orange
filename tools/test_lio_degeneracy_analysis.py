"""Test offline geometry analysis using a bag with its own custom message definition."""

import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace

import numpy as np
from rosbags.rosbag1 import Writer
from rosbags.typesys import Stores, get_types_from_msg, get_typestore

from lio_degeneracy_analysis import (
    DIAGNOSTIC, ODOM, check_input, low_intervals, read_flight, reconstruct_hth, schur_spectra,
)


class GeometryTests(unittest.TestCase):
    def test_upper_triangle_round_trip(self):
        expected = np.arange(36, dtype=float).reshape(6, 6)
        expected = expected + expected.T
        np.testing.assert_array_equal(reconstruct_hth(expected[np.triu_indices(6)]), expected)

    def test_schur_complements_remove_cross_terms(self):
        trans = np.diag([5., 7., 13.])
        rot = np.diag([2., 4., 8.])
        cross = np.diag([2., 4., 8.])
        schur_trans, schur_rot = schur_spectra(np.block([[trans, cross], [cross, rot]]))
        np.testing.assert_allclose(schur_trans, [3, 3, 5])
        np.testing.assert_allclose(schur_rot, [1.2, 12/7, 40/13])

    def test_schur_complements_accept_rank_deficiency_and_scaling(self):
        trans = np.diag([2., 4., 0.])
        rot = np.diag([2., 0., 8.])
        cross = np.diag([2., 0., 0.])
        matrix = np.block([[trans, cross], [cross, rot]])
        for scale in (1, 1000):
            values = schur_spectra(scale * matrix)
            np.testing.assert_allclose(values[0], [0, 0, 4 * scale])
            np.testing.assert_allclose(values[1], [0, 0, 8 * scale])

    def test_low_intervals_break_on_invalid_frame_or_time_gap(self):
        times = [0., .1, .2, .3, 1.3, 1.4, 1.5]
        mask = [False, True, False, True, True, True, True]
        self.assertEqual(low_intervals(times, mask), [(1, 1), (3, 3), (4, 6)])
        self.assertEqual(low_intervals([], []), [])

    def test_input_classification(self):
        self.assertEqual(check_input({DIAGNOSTIC, '/livox/lidar'}), 'diagnostic')
        self.assertEqual(check_input({'/livox/lidar', '/livox/imu'}), 'raw')
        self.assertEqual(check_input({ODOM, '/livox/imu'}), 'unsupported')

    def test_dynamic_message_and_exact_header_time_odometry_join(self):
        msgtype = 'fast_lio/msg/DegeneracyStatus'
        odomtype = 'nav_msgs/msg/Odometry'
        store = get_typestore(Stores.ROS1_NOETIC)
        msgfile = (Path(__file__).resolve().parents[1] / 'src/localization/FAST_LIO/msg'
                   / 'DegeneracyStatus.msg')
        store.register(get_types_from_msg(msgfile.read_text(), msgtype))
        types = store.types
        stamp = types['builtin_interfaces/msg/Time'](sec=12, nanosec=30)
        header = types['std_msgs/msg/Header'](seq=1, stamp=stamp, frame_id='camera_init')
        vec = types['geometry_msgs/msg/Vector3'](x=0., y=1., z=0.)
        pos = types['geometry_msgs/msg/Point'](x=2., y=3., z=4.)
        q = types['geometry_msgs/msg/Quaternion'](x=0., y=0., z=0., w=1.)
        pose = types['geometry_msgs/msg/PoseWithCovariance'](
            pose=types['geometry_msgs/msg/Pose'](position=pos, orientation=q), covariance=np.zeros(36))
        twist = types['geometry_msgs/msg/TwistWithCovariance'](
            twist=types['geometry_msgs/msg/Twist'](linear=vec, angular=vec), covariance=np.zeros(36))
        odom = types[odomtype](header=header, child_frame_id='body', pose=pose, twist=twist)
        diag = types[msgtype](
            header=header, valid=True, downsampled_points=7, effct_feat_num=6, eskf_iterations=2,
            res_mean=.02, eig_pose=np.ones(6), eig_trans=np.ones(3), eig_rot=np.ones(3),
            min_eig_pose=1., min_eig_trans=1., min_eig_rot=1., min_eig_trans_ratio=1./6,
            cond_pose=1., cond_trans=1., cond_rot=1., degen_vec_pose=np.eye(6)[1],
            degen_dir_trans=vec, degen_dir_rot=vec, eig_threshold_trans=2., eig_threshold_rot=.5,
            degenerate_trans=True, degenerate_rot=False, is_degenerate=True,
            hth_upper=np.eye(6)[np.triu_indices(6)])
        args = SimpleNamespace(trans_threshold=.5, rot_threshold=None)
        with tempfile.TemporaryDirectory() as root:
            bag = Path(root) / 'sample.bag'
            with Writer(bag) as writer:
                conn_odom = writer.add_connection(ODOM, odomtype, typestore=store)
                conn_diag = writer.add_connection(DIAGNOSTIC, msgtype, typestore=store)
                writer.write(conn_odom, 1, store.serialize_ros1(odom, odomtype))
                writer.write(conn_diag, 2, store.serialize_ros1(diag, msgtype))
                stamp.nanosec += 100
                diag.valid = False
                writer.write(conn_diag, 3, store.serialize_ros1(diag, msgtype))
            flight = read_flight(bag, 'sample', 'test', args)
        self.assertEqual(flight.stamps.tolist(), [12_000_000_030, 12_000_000_130])
        self.assertEqual(flight.valid.tolist(), [True, False])
        self.assertFalse(flight.flags['any'].any())
        np.testing.assert_array_equal(flight.position[0], [2, 3, 4])
        np.testing.assert_array_equal(flight.rot_axis_world[0], [0, 1, 0])
        np.testing.assert_array_equal(flight.values['schur_trans'][0], [1, 1, 1])
        self.assertTrue(np.isnan(flight.position[1]).all())
        self.assertTrue(np.isnan(flight.values['pose'][1]).all())


if __name__ == '__main__':
    unittest.main()
