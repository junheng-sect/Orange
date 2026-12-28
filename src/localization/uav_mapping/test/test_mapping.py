"""uav_mapping 的离线单元测试（不需要 ROS master、雷达和原始包）：
python3 -m unittest discover -s src/localization/uav_mapping/test"""
import io
import json
import math
import os
import struct
from contextlib import redirect_stdout
from pathlib import Path
import sys
import tempfile
from types import SimpleNamespace
import unittest
from unittest import mock

import numpy as np

sys.dont_write_bytecode = True
sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), 'src'))
from uav_mapping import assemble, build, mapio, prior_grid, voxelslam  # noqa: E402


def rotz(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])


class TestBuildClockAndArgs(unittest.TestCase):
    def test_wait_clock_allow_unsynced_skips_wait(self):
        for status in (None, ('Not synchronised', 0), ('Normal', 0.5), ('Normal', 0.001)):
            with self.subTest(status=status), mock.patch.object(build, 'clock_status', return_value=status) as probe, \
                    mock.patch.object(build.time, 'sleep') as sleep, redirect_stdout(io.StringIO()) as output:
                self.assertTrue(build.wait_clock(True))
                probe.assert_called_once_with()
                sleep.assert_not_called()
                self.assertIn('[OK]' if status == ('Normal', 0.001) else '[WARN]', output.getvalue())

    def test_wait_clock_strict_times_out(self):
        with mock.patch.object(build, 'clock_status', return_value=('Not synchronised', 0)), \
                mock.patch.object(build.time, 'monotonic', side_effect=[0, 0, build.CLOCK_SYNC_TIMEOUT]), \
                mock.patch.object(build.time, 'sleep') as sleep, redirect_stdout(io.StringIO()):
            self.assertFalse(build.wait_clock(False))
            sleep.assert_called_once_with(2)

    def test_no_build_rejects_incompatible_modes(self):
        for args in (['--bag', 'raw.bag'], ['--post', '.'], ['--algo', 'fastlio']):
            with self.subTest(args=args), mock.patch.object(sys, 'argv', ['build_map', '--no-build'] + args), \
                    mock.patch.object(build, 'ensure_ros_env'), redirect_stdout(io.StringIO()) as output:
                self.assertEqual(build.main('build_map'), 2)
                self.assertIn('--no-build 仅适用于', output.getvalue())

    def test_no_build_validates_bag_and_skips_slam(self):
        def record(a, out, launch, run_info):
            Path(out, 'raw.bag').touch()
            return True

        for frames in (build.MIN_LIDAR_MSGS, build.MIN_LIDAR_MSGS - 1):
            rosbag = mock.MagicMock()
            count = rosbag.Bag.return_value.__enter__.return_value.get_message_count
            count.return_value = frames
            with self.subTest(frames=frames), tempfile.TemporaryDirectory() as root, \
                    mock.patch.dict(sys.modules, rosbag=rosbag), mock.patch.object(build, 'git_rev', return_value='test'), \
                    mock.patch.object(build, 'clock_status', return_value=('Normal', 0)), \
                    mock.patch.object(build, 'record', side_effect=record), \
                    mock.patch.object(build, 'slam') as slam, mock.patch.object(build.os, 'sync', create=True) as sync, \
                    mock.patch.dict(build.LOG, f=None), redirect_stdout(io.StringIO()):
                args = SimpleNamespace(bag=None, algo='voxelslam', name='hall', rate=1, sets=[], out_root=root,
                                       no_build=True)
                try:
                    rc = build.run(args)
                finally:
                    if build.LOG['f']:
                        build.LOG['f'].close()
                count.assert_called_once_with('/livox/lidar')
                slam.assert_not_called()
                sync.assert_called()
                meta_path, = Path(root).glob('*/meta.json')
                meta = json.loads(meta_path.read_text())
                if frames >= build.MIN_LIDAR_MSGS:
                    self.assertEqual(rc, 0)
                    self.assertIs(meta['recorded_only'], True)
                    self.assertEqual(meta['source_bag'], str(meta_path.parent / 'raw.bag'))
                    self.assertEqual(meta['lidar_msgs'], frames)
                    self.assertEqual(meta['run']['mode'], 'live')
                else:
                    self.assertEqual(rc, 1)
                    self.assertFalse(meta.get('recorded_only'))


class TestMapio(unittest.TestCase):
    def test_floor_fit_recovers_tilt(self):
        rng = np.random.default_rng(0)
        xy = rng.uniform(-3, 3, (40000, 2))
        a, b = math.tan(math.radians(0.4)), math.tan(math.radians(-0.3))
        z = a * xy[:, 0] + b * xy[:, 1] - 0.16 + rng.normal(0, 0.005, len(xy))
        wall = np.c_[np.full(5000, 3.0), rng.uniform(-3, 3, 5000), rng.uniform(-0.1, 2.5, 5000)]
        fl = mapio.floor_fit(np.r_[np.c_[xy, z], wall])
        self.assertTrue(fl['trusted'])
        self.assertAlmostEqual(fl['height_m'], 0.16, delta=0.003)
        self.assertAlmostEqual(fl['tilt_deg'], math.degrees(math.atan(math.hypot(a, b))), delta=0.02)

    def test_voxel_down_averages(self):
        p = np.array([[0.01, 0.01, 0.01], [0.03, 0.03, 0.03], [0.11, 0.0, 0.0]], np.float32)
        q, qi = mapio.voxel_down(p, np.array([1, 3, 5], np.float32), 0.05)
        self.assertEqual(len(q), 2)
        k = np.argmin(q[:, 0])
        np.testing.assert_allclose(q[k], [0.02, 0.02, 0.02], atol=1e-6)
        self.assertAlmostEqual(float(qi[k]), 2.0)

    def test_gravity_rotation(self):
        g = np.array([0.3, -0.2, -9.7])
        R = mapio.R_from_gravity(g)
        np.testing.assert_allclose(R @ (g / np.linalg.norm(g)), [0, 0, -1], atol=1e-12)
        np.testing.assert_allclose(mapio.quat_R(*mapio.R_quat(R)), R, atol=1e-6)   # R_quat 小角度时开方损失约 1e-8

    def test_read_bag_accepts_old_tf_name(self):
        # 10-21 起重力桥发 uav_odom→camera_init，之前的包叫 world→camera_init，两种都要读到
        import rosbag
        import rospy
        from geometry_msgs.msg import TransformStamped
        from tf2_msgs.msg import TFMessage
        for parent in ('uav_odom', 'world', 'map'):
            tr = TransformStamped()
            tr.header.frame_id, tr.child_frame_id = parent, 'camera_init'
            tr.transform.translation.z = 0.25
            tr.transform.rotation.w = 1.0
            with tempfile.TemporaryDirectory() as d:
                path = os.path.join(d, 'meta.bag')
                with rosbag.Bag(path, 'w') as b:
                    b.write('/tf_static', TFMessage(transforms=[tr]), rospy.Time(1))
                tf, _, _ = mapio.read_bag(path)
            if parent == 'map':
                self.assertIsNone(tf)
            else:
                self.assertEqual(tf, ((0.0, 0.0, 0.0, 1.0), (0.0, 0.0, 0.25)))


class TestAssemble(unittest.TestCase):
    def test_to_world_undistorts_moving_scan(self):
        """匀速平移 + 匀角速度转 yaw 时，各时刻看到的同一个世界点要拼回同一处（插值是精确的）"""
        tt = np.array([0.0, 0.1, 0.2])
        traj = np.zeros((3, 8))
        traj[:, 0] = tt
        for i, t in enumerate(tt):
            traj[i, 1:4] = [0.5 * t, 0.2 * t, 0.0]
            yaw = 0.8 * t
            traj[i, 4:8] = [0, 0, math.sin(yaw / 2), math.cos(yaw / 2)]
        X = np.array([2.0, 1.0, 0.5])
        T = np.linspace(0.0, 0.2, 9)
        body = np.array([rotz(0.8 * t).T @ (X - np.array([0.5 * t, 0.2 * t, 0.0])) for t in T])
        W = assemble.to_world(body, T, traj, np.eye(3))
        np.testing.assert_allclose(W, np.tile(X, (len(T), 1)), atol=1e-12)

    def test_state_and_params(self):
        with tempfile.TemporaryDirectory() as d:
            row = [1.0, 0, 0, 0, 0, 0, 0, 1] + [0] * 9 + [0.01, -0.02, -9.8] + [0] * 6
            np.savetxt(os.path.join(d, 's.txt'), np.array([row, row]))
            traj, g = assemble.read_state(os.path.join(d, 's.txt'))
            self.assertEqual(traj.shape, (2, 8))
            np.testing.assert_allclose(g, [0.01, -0.02, -9.8])
            cfg = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
                               'config', 'voxelslam_mid360s.yaml')
            prm = assemble.load_params(cfg)
            np.testing.assert_allclose(prm['T'], [-0.011, -0.02329, 0.04412])
            np.testing.assert_array_equal(prm['R'], np.eye(3))
            self.assertEqual((prm['blind'], prm['every']), (0.5, 3))

    def test_near_path_matches_segments(self):
        """扁椭球判定和到折线的精确距离一致：加密间隔 r/4 只会在边界上差几毫米，而且只会漏、不会多"""
        rng = np.random.default_rng(1)
        tw = np.cumsum(rng.normal(0, 0.3, (60, 3)) * [1, 1, 0.2], axis=0)
        c = tw[rng.integers(0, 60, 4000)] + rng.uniform(-0.5, 0.5, (4000, 3))
        r, h = 0.25, 0.12
        got = assemble.near_path(c, tw, r, h)
        s = np.array([1, 1, r / h])
        p, a, b = c * s, tw[:-1] * s, tw[1:] * s
        t = np.clip(((p[:, None] - a) * (b - a)).sum(-1) / ((b - a) ** 2).sum(-1), 0, 1)
        d = np.linalg.norm(p[:, None] - (a + t[..., None] * (b - a)), axis=-1).min(1)
        self.assertGreater(got.sum(), 500)
        self.assertFalse((got & (d >= r)).any())
        self.assertTrue(np.all(np.abs(d[got != (d < r)] - r) < 0.005))

    def test_carve_drops_transient_keeps_static(self):
        """沿 x 走 10 s：轨迹上只出现 1 s 的点（人）去掉；全程都看得到的擦边静止物体、
        轨迹下方 0.16 m 的地面（起点离地高度）、水平 0.4 m 外的墙都留下"""
        tw = np.c_[np.linspace(0, 4, 101), np.zeros(101), np.full(101, 1.2)]
        groups = {'person': ([2.0, 0.0, 1.25], np.linspace(5.0, 5.9, 30)),
                  'static': ([3.0, 0.1, 1.2], np.linspace(0.0, 9.9, 30)),
                  'floor': ([1.0, 0.0, 1.04], np.linspace(1.0, 1.9, 30)),
                  'wall': ([1.5, 0.4, 1.2], np.linspace(1.0, 1.9, 30))}
        P = np.concatenate([np.tile(xyz, (30, 1)) for xyz, _ in groups.values()]).astype(np.float32)
        T = np.concatenate([t for _, t in groups.values()]).astype(np.float32)
        keep, cv = assemble.carve(P, T, tw)
        keep = dict(zip(groups, keep.reshape(4, 30)))
        self.assertFalse(keep['person'].any())
        for g in ('static', 'floor', 'wall'):
            self.assertTrue(keep[g].all(), g)
        self.assertEqual((cv['cells_near_path'], cv['cells_dropped'], cv['points_dropped']), (2, 1, 30))

    def test_carve_still_drops_bystander(self):
        """原点放 10 s 再沿 +x 走开：只在静止时出现、后来被看穿的人去掉；没被看穿的（挡住）、
        挨着一直看得到的墙的、地面都留下"""
        tt = np.linspace(0, 30, 301)
        tw = np.c_[np.clip((tt - 10) * 0.2, 0, None), np.zeros_like(tt), np.zeros_like(tt)]
        t_still = np.linspace(0, 9, 30)
        groups = {'person': ([-2.0, 0.0, 1.0], t_still), 'hidden': ([0.0, -3.0, 1.0], t_still),
                  'edge': ([-4.0, 1.0, 1.0], t_still), 'wall': ([-4.0, 1.1, 1.0], np.linspace(0, 29, 30))}
        for name, xy in (('g_person', [-2.0, 0.0]), ('g_hidden', [0.0, -3.0]), ('g_edge', [-4.0, 1.0])):
            groups[name] = (xy + [-0.2], np.linspace(0, 29, 30))
        P = [np.tile(xyz, (len(t), 1)) for xyz, t in groups.values()]
        T = [t for _, t in groups.values()]
        n = sum(len(t) for t in T)
        # 走开以后每 0.05 s 一束激光穿过人和 edge 打到后面 1 m（hidden 那边没有）
        for t in np.arange(15.025, 30, 0.05):
            o = np.array([np.interp(t, tt, tw[:, j]) for j in range(3)])
            for c in ([-2.0, 0.0, 1.0], [-4.0, 1.0, 1.0]):
                u = np.array(c) - o
                P.append([o + u * (1 + 1.0 / np.linalg.norm(u))])
                T.append([t])
        P, T = np.concatenate(P).astype(np.float32), np.concatenate(T).astype(np.float32)
        keep, cs = assemble.carve_still(P, T, tt, tw)
        keep = dict(zip(groups, keep[:n].reshape(len(groups), 30)))
        self.assertFalse(keep['person'].any())
        for g in groups:
            if g != 'person':
                self.assertTrue(keep[g].all(), g)
        self.assertEqual(cs['windows_s'], [[0.0, 9.6]])     # 9.6 s 时往后 0.5 s 只走了 2 cm，还算静止
        self.assertEqual((cs['cells_candidate'], cs['cells_dropped'], cs['points_dropped']), (3, 1, 30))

    def test_carve_transient_removes_moving_noise_keeps_static_and_canopy(self):
        """走动中短暂出现的悬空动态点在其余时间被静态射线跨多秒穿通后去掉；
        贴墙点、地面点、无地面柱的高空树冠点全部保留"""
        tt = np.linspace(0, 20, 201)
        tw = np.c_[tt * 0.2, np.zeros_like(tt), np.full_like(tt, 1.0)]
        P, T = [], []
        # 地面柱 (x=2.0, y=1.5, z=0.0) 放 30 个持续可见点
        for t in np.linspace(0, 19.5, 30):
            P.append([2.0, 1.5, 0.0]); T.append(t)
            P.append([2.0, 1.6, 1.0]); T.append(t)  # 墙面
        # 动态悬空人影 (x=2.0, y=1.0, z=1.0)，只在 t=5.1~5.6 出现（1 个秒），所在地面柱需有地面点
        for t in np.linspace(0, 19.5, 30):
            P.append([2.0, 1.0, 0.0]); T.append(t)
        n_ground_wall = len(P)
        # 1) 动态点（应删）
        dyn_idx = len(P)
        for t in np.linspace(5.1, 5.6, 8):
            P.append([2.0, 1.0, 1.0]); T.append(t)
        dyn_end = len(P)
        # 2) 贴墙短暂边缘点 (x=2.0, y=1.51, z=1.0) 挨着静态墙 (2.0, 1.6, 1.0)（应留）
        edge_idx = len(P)
        for t in np.linspace(5.1, 5.6, 8):
            P.append([2.0, 1.51, 1.0]); T.append(t)
        edge_end = len(P)
        # 3) 无地面柱的高空树冠点 (x=2.0, y=-3.0, z=4.5)（应留）
        canopy_idx = len(P)
        for t in np.linspace(5.1, 5.6, 8):
            P.append([2.0, -3.0, 4.5]); T.append(t)
        canopy_end = len(P)
        # 固定背景墙在 y=2.5，从轨迹沿射线方向延伸到固定背景（真实静止墙面，跨多秒被同一 0.1 m 格观测）
        for t in np.arange(10.025, 14.0, 0.05):
            o = np.array([t * 0.2, 0.0, 1.0])
            for target in ([2.0, 1.0, 1.0], [2.0, 1.51, 1.0], [2.0, -3.0, 4.5]):
                u = np.array(target) - o
                # 背景点定在离目标后方 1.0 m 且量化到固定墙面柱上，确保每格跨多秒可见
                bg = o + u * (1.0 + 1.0 / np.linalg.norm(u))
                P.append(bg); T.append(t)
                # 同一个背景格在另一秒也被扫到，模拟真实静止背景墙
                P.append(bg); T.append(t + 3.0)
                P.append(bg); T.append(t + 6.0)
        P = np.asarray(P, np.float32)
        T = np.asarray(T, np.float32)
        keep, ct = assemble.carve_transient(P, T, tt, tw)
        self.assertTrue(keep[:n_ground_wall].all())
        self.assertFalse(keep[dyn_idx:dyn_end].any())
        self.assertTrue(keep[edge_idx:edge_end].all())
        self.assertTrue(keep[canopy_idx:canopy_end].all())
        self.assertEqual(ct['cells_dropped'], 1)

    def test_prior_grid_auto_bounds_alignment(self):
        traj = np.array([[0.0, 0.12, -0.37, 0.03, 0, 0, 0, 1],
                         [10.0, 26.83, 1.91, 1.48, 0, 0, 0, 1]])
        bounds = prior_grid.auto_bounds(traj, np.eye(3), np.zeros(3))
        limits = np.asarray(bounds).reshape(2, 3) / prior_grid.RESOLUTION
        np.testing.assert_allclose(limits, np.rint(limits), atol=1e-7)
        self.assertLessEqual(bounds[0], 0.12 - 3.0)
        self.assertGreaterEqual(bounds[3], 26.83 + 3.0)

    def test_prior_scan_phases_preserve_original_order_and_time(self):
        # 每帧先按 tag 筛选，盲区、非法点和时间范围在分相后剔除。
        pts = np.zeros(10, dtype=assemble.PT)
        pts['x'] = [1., 2., 3., .2, 5., np.nan, 7., 8., 9., 10.]
        pts['r'] = np.arange(len(pts))
        pts['tag'][1] = 0x20
        pts['tag'][4] = 0x10
        pts['t'][-1] = 200000000
        # 16 字节头、16 字节雷达元数据，紧接 points 数组长度。
        raw = struct.pack('<9I', 0, 10, 0, 0, 0, 0, len(pts), 0, len(pts)) + pts.tobytes()
        traj = np.array([[10.], [10.1]])
        def rows(stride, **kw):
            return [int(x) for _, intensity, _ in assemble.iter_scan_points(
                'unused', traj, dict(blind=.5, every=stride), **kw) for x in intensity]
        with mock.patch.object(assemble, '_iter_lidar_raw', return_value=[raw]):
            parts = [rows(3, phase=p) for p in range(3)]
            self.assertEqual(rows(3), [0, 4, 7])
            self.assertEqual(parts[0], rows(3))
            self.assertEqual(sorted(sum(parts, [])), rows(1))
            with self.assertRaises(ValueError):
                rows(3, phase=3)

    def test_dense_prior_uses_source_cells_not_extra_row_numbers(self):
        # 原流的动态格、人工去人格、补充流自己的动态点均不能贡献穿通证据。
        traj = np.array([[0.,0.,0.,0.,0.,0.,0.,1.], [2.,0.,0.,0.,0.,0.,0.,1.]])
        params = dict(R=np.eye(3), T=np.zeros(3), every=3, blind=.5)
        meta = dict(lidar_msgs_used=1, voxel_m=.05, carve_extra=dict(pcd_count=1))
        excluded = []
        def gather(phase, xs, flags):
            scan = (np.column_stack((xs,np.zeros((len(xs), 2)))), None, np.full(len(xs), .6))
            with mock.patch.object(assemble,'iter_scan_points',return_value=[scan]), \
                 mock.patch.object(assemble,'filter_dynamic',return_value=(np.array(flags, bool),)), \
                 mock.patch.object(prior_grid,'_apply_extra_carve',
                                   side_effect=lambda *args: args[-1].__setitem__(1, False)) as extra, \
                 mock.patch.object(prior_grid,'extra_carve_indices',return_value=[1]), \
                 redirect_stdout(io.StringIO()):
                rays, = prior_grid._ray_batches(None, meta, None, traj, params, np.eye(3),
                                               np.zeros(3), None, .25, phase, True, excluded)
                self.assertEqual(extra.call_count, int(phase == 0))
                np.testing.assert_array_equal(rays[:, 6], np.zeros(len(xs)))
                return rays[:, 7]
        np.testing.assert_array_equal(gather(0, [-1.01, 2.01, 3.01], [0,1,1]), [1,1,0])
        np.testing.assert_array_equal(gather(1, [2.04, 2.07, -1.08, 3.1], [1,1,1,0]), [1,0,1,1])
        with self.assertRaisesRegex(ValueError, '仅用于独立'):
            prior_grid.build(None, None, None, dense_rays=True)

    def test_prior_grid_raycast_carved_vs_static(self):
        """验证 C++ prior_grid_raycast 的 8 字段协议：
        - 动态剔除终点被静态射线跨 ≥2 秒且余量 ≥0.15 m 穿通后恢复空闲 (1)
        - 动态剔除终点仅被短余量 (<0.15 m) 射线穿通时保持未知 (0)
        - 静态未剔除终点哪怕有大量穿透射线也永不判空闲 (0)
        - 动态射线自身不雕刻沿途空闲格"""
        import shutil
        import subprocess
        cxx = shutil.which('clang++') or shutil.which('g++')
        if not cxx:
            self.skipTest('需要 C++ 编译器')
        cpp = Path(__file__).resolve().parents[1] / 'src' / 'prior_grid_raycast.cpp'
        with tempfile.TemporaryDirectory() as tmp:
            exe = Path(tmp) / 'prior_grid_raycast'
            subprocess.run([cxx, '-std=c++14', '-O2', str(cpp), '-o', str(exe)], check=True)
            # 网格 origin=(0, 0, 0), shape=(80, 10, 10) -> X∈[0, 4.0), Y∈[0, 0.5), Z∈[0, 0.5)
            # 全部射线沿 Y=0.225, Z=0.225 (格 iy=4, iz=4)，起点 X=0.025，blind=0.2
            rays = [
                # 1) ix=20 (x=1.025) 放动态剔除点，后在 t=1,2 发射终点 x=2.525 的静态穿透射线（余量 1.5 m >= 0.15 m）
                [0.025, 0.225, 0.225, 1.025, 0.225, 0.225, 0.0, 1.0],
                [0.025, 0.225, 0.225, 2.525, 0.225, 0.225, 1.0, 0.0],
                [0.025, 0.225, 0.225, 2.525, 0.225, 0.225, 2.0, 0.0],
                # 2) ix=48 (x=2.425) 放动态剔除点，穿透终点 2.525 仅余量 0.10 m < 0.15 m -> 应保持未知 0
                [0.025, 0.225, 0.225, 2.425, 0.225, 0.225, 0.0, 1.0],
                # 3) ix=30 (x=1.525) 放未剔除静态点，尽管 t=1,2 射线穿过它 -> 必须保持未知 0
                [0.025, 0.225, 0.225, 1.525, 0.225, 0.225, 3.0, 0.0],
                # 4) 另一条通道 (iy=7) 仅发射 2 秒动态射线到 x=2.525 -> 沿途 ix=20 绝不能被雕为空闲
                [0.025, 0.375, 0.225, 2.525, 0.375, 0.225, 4.0, 1.0],
                [0.025, 0.375, 0.225, 2.525, 0.375, 0.225, 5.0, 1.0],
            ]
            arr = np.asarray(rays, dtype=np.float64)
            res = subprocess.run([str(exe), '0', '0', '0', '80', '10', '10', '0.2'],
                                 input=arr.tobytes(), stdout=subprocess.PIPE, check=True)
            grid = np.frombuffer(res.stdout, dtype=np.uint8).reshape(80, 10, 10)
            self.assertEqual(grid[20, 4, 4], 1, '动态剔除格应被后续高余量静态射线恢复为空闲')
            self.assertEqual(grid[48, 4, 4], 0, '余量不足 0.15 m 的动态剔除格应保持未知')
            self.assertEqual(grid[30, 4, 4], 0, '静态未剔除终点格绝不可判为空闲')
            self.assertEqual(grid[25, 4, 4], 1, '普通无终点穿透格应为空闲')
            self.assertEqual(grid[20, 7, 4], 0, '动态射线自身绝不可雕刻空闲格')

            def long_ray(seconds, *reach):
                data = np.asarray([[0., .225, .225, 9., .225, .225, t, 0.] for t in seconds],dtype=np.float64)
                raw = subprocess.check_output([str(exe), '0','0','0','190','10','10','0.2', *reach],
                                              input=data.tobytes())
                return np.frombuffer(raw, dtype=np.uint8).reshape(190,10,10)[:,4,4]
            self.assertEqual(long_ray([1.,2.])[110],0)
            self.assertEqual(long_ray([1.,1.],'8')[110],0)
            high = long_ray([1.,2.],'8')
            self.assertEqual(high[110],1)
            self.assertEqual(high[161],0)

    def test_launch_xml_well_formed(self):
        """生成的 launch 和包里的 launch 都要是合法 XML（注释里写 -- 会让 roslaunch 解析失败，10-20 踩过）"""
        import xml.etree.ElementTree as ET
        from uav_mapping import build
        for head in ('', build.DRIVER):
            for pcd in ('', build.PCD_SAVE):
                root = ET.fromstring(build.LAUNCH % {'head': head, 'pcd': pcd, 'extra': '  <param name="/a" value="1"/>\n'})
                self.assertEqual(root.tag, 'launch')
        pkg = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
        ET.parse(os.path.join(pkg, 'launch', 'voxelslam.launch'))

    def test_count_frames(self):
        with tempfile.TemporaryDirectory() as d:
            for n in ('0.pcd', '1.pcd', 'alidarState.txt'):
                open(os.path.join(d, n), 'w').close()
            self.assertEqual(voxelslam.count_frames(d), 2)
            self.assertEqual(voxelslam.count_frames(os.path.join(d, 'nope')), 0)


if __name__ == '__main__':
    unittest.main()
