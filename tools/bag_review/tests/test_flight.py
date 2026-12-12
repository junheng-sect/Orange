"""Synthetic ROS-side flight cases. No ROS master or live data required."""
import unittest
from types import SimpleNamespace as Obj

import numpy as np

from tools.bag_review import degeneracy as dg
from tools.bag_review import flight as f
from tools.bag_review.model import Report
from tools.bag_review.sections import ALL


def vec(x=0., y=0., z=0.):
    return Obj(x=x, y=y, z=z)


def quat(yaw=0.):
    a = np.deg2rad(yaw)/2.
    return Obj(x=0., y=0., z=np.sin(a), w=np.cos(a))


def header(frame, n=0):
    return Obj(frame_id=frame, stamp=Obj(sec=120, nanosec=n))


def pose(x=0., yaw=0., frame='px4_map'):
    return Obj(header=header(frame), pose=Obj(position=vec(x, 2., 3.), orientation=quat(yaw)))


def odom(frame, n=0, yaw=0., x=0.):
    return Obj(header=header(frame, n), child_frame_id='body', pose=Obj(pose=pose(x, yaw).pose),
               twist=Obj(twist=Obj(linear=vec(1., 0., .5))))


def sp(mask=2496, x=0., yaw=0., coordinate_frame=1):
    return Obj(header=header('px4_map'), type_mask=mask, coordinate_frame=coordinate_frame,
               position=vec(x, 1., 2.), velocity=vec(.1, .2, .3), acceleration_or_force=vec(8., 7., 6.),
               yaw=np.deg2rad(yaw))


class FlightTest(unittest.TestCase):
    def test_zoh_mask_and_armed_offboard_gate(self):
        times = np.round(np.arange(11)/10, 2)
        rows = {
            f.POSE: [(t, pose(1., -179.)) for t in times],
            f.VELOCITY: [(t, Obj(header=header('drone_base'), twist=Obj(linear=vec(.6, .7, .8)))) for t in times],
            f.STATE: [(0., Obj(armed=True, mode='POSCTL')), (.1, Obj(armed=True, mode='OFFBOARD')),
                      (.9, Obj(armed=False, mode='OFFBOARD'))],
            f.SP: [(0., sp()), (.1, sp(2048, .2, 179.)), (.2, sp(2500, .5)), (.7, sp()), (.8, sp())],
            f.LANDED: [(0., Obj(landed_state=1)), (.2, Obj(landed_state=2)), (.7, Obj(landed_state=1))],
        }
        r = Report(duration=1.)
        f.analyze(r, rows)
        np.testing.assert_allclose(r.series['err.x'][1], [np.nan, .8, .5, .5, .5, .5, np.nan, 1., 1., np.nan, np.nan])
        self.assertTrue(np.isnan(r.series['sp.z'][1][2]))
        self.assertTrue(np.isnan(r.series['err.z'][1][2]))
        self.assertTrue(np.isnan(r.series['err.xyz'][1][2]))
        self.assertAlmostEqual(r.series['err.vz'][1][2], .5)
        self.assertAlmostEqual(r.series['err.yaw'][1][1], 2.)
        np.testing.assert_allclose(r.series['sp.ax'][1], [np.nan, 8., np.nan, np.nan, np.nan])
        self.assertIn(dict(start=.2, end=.7, kind='airborne', label='空中'), r.ranges)
        self.assertIn(dict(start=.1, end=1., kind='mode', label='OFFBOARD'), r.ranges)

    def test_preview_is_not_control_and_bad_quaternion_is_missing(self):
        m = odom('px4_map', yaw=90.)
        bad = odom('px4_map')
        bad.pose.pose.orientation.w = 0.
        r = Report()
        f.analyze(r, {f.ODOM: [(0., m), (.1, bad)], f.PREVIEW: [(0., sp())]})
        self.assertNotIn('err.x', r.series)
        self.assertIn('仅预览', r.info['sp.x']['label'])
        np.testing.assert_allclose(r.series['px4.vx'][1], [0., np.nan], atol=1e-10)
        np.testing.assert_allclose(r.series['px4.vy'][1], [1., np.nan])

    def test_repeated_stamp_unknown_state_and_body_command(self):
        r = Report(duration=1.)
        f.analyze(r, {f.POSE: [(0., pose(1., 179.)), (.1, pose(2., -179.))],
                      f.SP: [(0., sp()), (0., sp(x=.2)), (.1, sp(coordinate_frame=8))]})
        np.testing.assert_allclose(r.series['px4.heading'][1], [179., 181.])
        np.testing.assert_allclose(r.series['err.x'][1], [.8, np.nan])
        self.assertIn('参考差', r.info['err.x']['label'])
        self.assertTrue(any('重复' in w for w in r.warnings))

    def test_incompatible_position_frames_are_not_superimposed(self):
        r = Report()
        f.analyze(r, {f.POSE: [(0., pose(frame='different'))], f.SP: [(0., sp())]})
        self.assertNotIn('err.x', r.series)
        tracks = [c for c in r.charts if c['kind'] == 'xy']
        self.assertEqual(len(tracks), 2)
        self.assertTrue(all(len(c['keys']) == 1 for c in tracks))

    def test_navigation_and_dll_not_mixed_with_px4(self):
        r = Report()
        nav = sp()
        nav.header.frame_id = 'drone_odom'
        f.analyze(r, {f.NAV: [(0., odom('drone_odom', yaw=90.))], f.ROOF: [(0., nav)],
                      f.RELOC: [(0., pose(1., 179., 'drone_map')), (.1, pose(3., frame='drone_map'))],
                      f.DLL: [(0., pose(2., -179., 'drone_map')), (.2, pose(4., frame='drone_map'))]})
        self.assertNotIn('sp.x', r.series)
        self.assertAlmostEqual(r.series['nav.vy'][1][0], 1.)
        self.assertAlmostEqual(r.series['roof_err.vy'][1][0], .8)
        np.testing.assert_allclose(r.series['dll_diff.x'][1], [1.])
        np.testing.assert_allclose(r.series['dll_diff.yaw'][1], [2.])

    def test_coordinate_alignment_speed_and_timesync(self):
        r = Report()
        times = [0., .1, .2]
        aircraft = [pose(10., 90.) for _ in times]
        for t, m in zip(times, aircraft):
            m.pose.position.y += t
        sync = Obj(round_trip_time_ms=1., observed_offset_ns=10**18+123, estimated_offset_ns=10**18)
        f.analyze(r, {f.POSE: list(zip(times, aircraft)), f.SYNC: [(0., sync)],
                      f.NAV: [(t, odom('drone_odom', x=t)) for t in times],
                      f.RAW: [(t, odom('camera_init', x=t)) for t in times]})
        np.testing.assert_allclose(r.series['relative.y'][1], 0., atol=1e-12)
        np.testing.assert_allclose(r.series['diff.vx'][0], [.05, .15])
        np.testing.assert_allclose(r.series['diff.vx'][1], 1.)
        self.assertAlmostEqual(r.series['sync.residual'][1][0], .000123)
        self.assertNotIn('raw.vx', r.series)

    def test_dll_replay_fixes_first_correction_as_reference(self):
        r = Report()
        corrections = [(t, Obj(header=header('drone_map'), child_frame_id='drone_odom',
                               transform=Obj(rotation=quat(), translation=vec(x))))
                       for t, x in [(0., 1.), (1., 2.)]]
        f.analyze(r, {f.CORRECTION: corrections,
                      f.LIO: [(0., odom('drone_odom')), (1., odom('drone_odom'))],
                      f.DLL: [(0., pose(1., frame='drone_map')), (1., pose(2., frame='drone_map'))]})
        np.testing.assert_allclose(r.series['dll_diff.xyz'][1], [0., 1.])


class SectionTest(unittest.TestCase):
    def setUp(self):
        roof = sp()
        roof.header.frame_id = 'drone_odom'
        roof.acceleration = vec(.1)
        self.rows = {
            f.POSE: [(0., pose()), (.1, pose(1., 2.))],
            f.VELOCITY: [(0., Obj(twist=Obj(linear=vec(1., 2., 3.))))],
            f.STATE: [(0., Obj(armed=True, mode='OFFBOARD'))],
            f.LANDED: [(0., Obj(landed_state=2))],
            f.SP: [(0., sp(2048)), (.1, sp())],
            f.NAV: [(0., odom('drone_odom')), (.1, odom('drone_odom', x=1.))],
            f.ROOF: [(0., roof)],
            f.RAW: [(0., odom('camera_init'))],
            f.SYNC: [(0., Obj(round_trip_time_ms=1., observed_offset_ns=120, estimated_offset_ns=110))],
        }

    def analyze(self, selected, restrict=True):
        report = Report(duration=.2)
        topics = f.required_topics(selected)
        rows = {k: v for k, v in self.rows.items() if not restrict or k in topics}
        f.analyze(report, rows, selected)
        return report

    def test_all_sections_match_original_and_keep_timeline(self):
        original = self.analyze(None)
        selected = self.analyze(ALL)
        self.assertEqual(f.required_topics(ALL), f.TOPICS)
        self.assertEqual(original.charts, selected.charts)
        self.assertEqual(original.metrics, selected.metrics)
        self.assertEqual(original.info, selected.info)
        for section in ALL:
            with self.subTest(section=section):
                report = self.analyze({section})
                self.assertEqual(report.ranges, original.ranges)
                self.assertFalse(report.warnings)

    def test_unrelated_sections_only_read_state(self):
        for section in ('lambda', 'px4', 'ekf', 'imu', 'power'):
            with self.subTest(section=section):
                self.assertEqual(f.required_topics({section}), {f.STATE, f.LANDED})
                report = self.analyze({section}, restrict=False)
                self.assertTrue(all(k.startswith('state.') for k in report.series))
                self.assertFalse(report.charts or report.metrics)

    def test_visible_groups_and_excluded_series(self):
        self.assertNotIn(f.VELOCITY, f.required_topics({'position'}))
        self.assertNotIn(f.POSE, f.required_topics({'velocity'}))
        for section, groups, required, absent in [
            ('position', {f.TRACK, '飞行轨迹'}, 'err.xyz', 'px4.vx'),
            ('velocity', {f.TRACK}, 'sp.ax', 'px4.x'),
            ('attitude', {f.ATTITUDE}, 'px4.heading', 'err.x'),
            ('localization', {f.LOCALIZATION}, 'relative.yaw', 'sp.x'),
            ('navigation', {f.NAVIGATION}, 'roof_err.x', 'px4.x'),
            ('status', {f.HEALTH}, 'sync.rtt', 'sp.vz'),
        ]:
            with self.subTest(section=section):
                report = self.analyze({section}, restrict=False)
                self.assertEqual({c['group'] for c in report.charts}, groups)
                self.assertIn(required, report.series)
                self.assertNotIn(absent, report.series)

    def test_hidden_dependencies_have_no_extra_charts(self):
        for section, keys in {
            'spectrum': {'px4.roll', 'px4.heading', 'err.x', 'err.vz'},
            'response': {'px4.vx', 'err.vx', 'sp.vz'},
            'hold': {'px4.x', 'sp.z', 'err.y'},
            'mission': {'nav.x', 'nav.y', 'nav.z'},
            'car': {'nav.x', 'roof.x', 'roof.vy', 'roof.ax'},
            'winch': {'px4.z', 'px4.vz', 'sp.z', 'sp.vz', 'nav.z', 'nav.vz'},
            'landing': {'px4.z', 'px4.vx', 'px4.vy', 'px4.vz', 'sp.vz', 'nav.x'},
        }.items():
            with self.subTest(section=section):
                report = self.analyze({section})
                self.assertFalse(report.charts or report.metrics)
                self.assertTrue(keys <= report.series.keys())
        report = self.analyze({'hold', 'velocity'})
        self.assertIn('err.x', report.series)
        self.assertTrue(all('位置' not in chart['title'] for chart in report.charts))


def diagnostic(n, valid=True, trans=1.):
    # Weakest translation is along Y, intentionally different from sorted index 0.
    a = np.diag([3., trans, 5., 4., 5., 6.])
    return Obj(header=header('camera_init', n), valid=valid, hth_upper=a[np.triu_indices(6)],
               eig_pose=np.linalg.eigvalsh(a), eig_trans=np.linalg.eigvalsh(a[:3, :3]),
               eig_rot=np.linalg.eigvalsh(a[3:, 3:]), degen_dir_trans=vec(0., -1., 0.),
               degen_dir_rot=vec(1.), eig_threshold_trans=2., eig_threshold_rot=4., effct_feat_num=10)


class DegeneracyTest(unittest.TestCase):
    def test_spectrum_axis_strength_and_frame_matching(self):
        ts = [0., .1, .2, .3, .4, 1., 1.1]
        frames = [diagnostic(i, valid=i != 2, trans=2. if i == 6 else 1.) for i in range(len(ts))]
        mount = Obj(header=header('body'), child_frame_id='drone_base', transform=Obj(rotation=quat()))
        align = Obj(header=header('drone_odom'), child_frame_id='camera_init', transform=Obj(rotation=quat()))
        rows = {
            dg.DIAGNOSTIC: list(zip(ts, frames)),
            dg.ODOM: [(t, odom('camera_init' if i != 2 else 'other', i, 90.)) for i, t in enumerate(ts[:-1])],
            dg.TF: [(0., Obj(transforms=[mount, align]))],
            f.LANDED: [(0., Obj(landed_state=1)), (.1, Obj(landed_state=2))],
        }
        r = Report(duration=1.1)
        dg.analyze(r, rows)
        stats = {m['label']: m['value'] for m in r.metrics}
        self.assertEqual(stats['低值区间数'], 3)
        self.assertEqual(stats['平移低值帧'], 5)
        self.assertEqual(stats['旋转低值帧'], 0)
        self.assertEqual(stats['同帧里程计匹配'], 5)
        self.assertAlmostEqual(stats['低值累计观测跨度'], .2)
        self.assertTrue(np.isnan(r.series['lio.pose1'][1][2]))
        self.assertTrue(np.isnan(r.series['lio.x'][1][-1]))
        for key, first in {'trans1': 1., 'native.trans.strength.x': 3., 'native.trans.weak.y': 1.,
                           'flu.trans.strength.x': 1., 'launch.trans.weak.x': 1.,
                           'trans_norm': .1, 'schur0.1': 1.}.items():
            self.assertAlmostEqual(r.series['lio.'+key][1][0], first)

    def test_no_inferred_lambda_without_diagnostic(self):
        r = Report()
        dg.analyze(r, {dg.ODOM: [(0., odom('camera_init'))]})
        self.assertFalse(r.charts)
        self.assertTrue(any(dg.DIAGNOSTIC in w for w in r.warnings))
        dg.analyze(r, {dg.DIAGNOSTIC: [(0., diagnostic(0, valid=False))]})
        self.assertNotIn('lio.trans1', r.series)


if __name__ == '__main__':
    unittest.main()
