"""Regression tests for mission clocks, physical references and optional data."""
import json
import unittest
from types import SimpleNamespace as NS

import numpy as np

from tools.bag_review import tether
from tools.bag_review.model import Report


def pose(x, y=0., z=0.):
    return NS(position=NS(x=x, y=y, z=z), orientation=NS(x=0., y=0., z=0., w=1.))


def twist(speed):
    return NS(linear=NS(x=speed), angular=NS(z=0.))


def metrics(report):
    return {m['label']: m['value'] for m in report.metrics}


class TetherTest(unittest.TestCase):
    def setUp(self):
        self.r = Report(100 * 10**9, 10)

    def test_scan_quality_is_separate_from_completion(self):
        tether._car(self.r, {}, {}, {}, dict(test='tether_test7', end='SUCCEEDED',
                    start_error=dict(xy_m=.06283, yaw_deg=-.08), m65=dict(remaining_m=.063)))
        tether._scans(self.r, dict(test='tether_test7', batches=[dict(status='failed', name='右下', reason='缺帧')]))
        result = metrics(self.r)
        self.assertAlmostEqual(result['P1 标称位置偏差'], 62.83)
        self.assertEqual(result['P2 停车剩余路径'], 63.)
        self.assertEqual(result['缺失观察点'], 1)
        self.assertEqual(result['观察缺失 · 右下'], '缺帧')

    def test_required_topics_exclude_unselected_streams(self):
        self.assertEqual(tether.required_topics(), tether.TOPICS)
        self.assertEqual(tether.required_topics({'mission'}), {'/drone_nav/odom'})
        self.assertEqual(tether.required_topics({'position', 'lambda'}), set())
        self.assertEqual(tether.required_topics(set()), set())
        car = tether.required_topics({'car'})
        self.assertTrue({'/drone_reloc/result', '/tf_static', '/mavros/setpoint_raw/local',
                         '/car/status', '/drone_nav/roof_follow_command', *tether.CAR_TOPICS} <= car)
        self.assertFalse(car & {tether.GATEWAY, tether.WINCH, tether.ENDPOINTS})
        landing = tether.required_topics({'landing'})
        self.assertIn(tether.GATEWAY, landing)
        self.assertNotIn('/drone_nav/executor_status', landing)
        self.assertFalse(landing & tether.CAR_TOPICS)
        self.assertEqual(tether.required_topics({'car', 'landing'}), car | landing)

    def test_only_selected_sections_emit_data(self):
        f = dict(test='demo', phases=[dict(phase='ROUTE', ros=101)], end='SUCCEEDED',
                 follow=dict(samples=[[102., .03, .04]]), landing_max_xy_error_m=.04)
        goal = dict(tag_counts={'read_ok': 1})
        rows = {
            tether.GATEWAY: [(1., NS(data=json.dumps(dict(state='READY', land='DONE', land_command_vz=0))))],
            tether.WINCH: [(1., NS(mode='LOW'))],
            '/car/status': [(1., NS(data=json.dumps(dict(pose_age_s=.03))))],
        }
        for section, expected, event in [
            ('mission', {tether.MISSION}, 'ROUTE'),
            ('landing', {tether.LAND}, '降落 DONE'),
            ('status', set(), '网关 READY'),
            ('car', {tether.CAR, tether.FOLLOW}, '跟随水平误差最大'),
            ('winch', {tether.LINE}, '绞盘 LOW'),
            ('position', set(), ''),
        ]:
            with self.subTest(section=section):
                r = Report(self.r.start_ns, self.r.duration)
                tether.analyze(r, rows, {}, f, goal, {}, sections={section})
                self.assertEqual({v['group'] for v in r.metrics + r.charts}, expected)
                self.assertEqual([s['label'] for s in r.ranges], ['ROUTE'])
                self.assertEqual(len(r.events), int(bool(event)))
                if event:
                    self.assertIn(event, r.events[0]['label'])
                if section in ('status', 'position'):
                    self.assertFalse(r.series)

    def test_abort_result_and_scan_have_independent_sources(self):
        f = dict(test='tether_test4', end='ABORTED', reason='车顶水平误差超过限值', end_ros=109,
                 phases=[dict(phase='ROUTE', ros=99), dict(phase='LANDING', ros=107)],
                 landing_max_xy_error_m=.0816746369257, landing_xy_limit_m=.08)
        goal = dict(legs=[dict(direction='左下', sent_ros=100, end_ros=102, end='SUCCEEDED',
                               goal_odom=[1., 0., 1.], end_error_m=0.)],
                    tag_counts={'discovered': 1, 'read_ok': 1},
                    scans=[dict(id=0, status='success', frame_ns=103_000_000_000, qr='BOX-00')])
        for axis, values in zip('xyz', ([0, 1, 1], [0, 0, 0], [1, 1, 1])):
            self.r.add('nav.' + axis, [0, 2, 3], values, axis)
        tether.analyze(self.r, {}, {}, f, goal, {})
        self.assertEqual([(s['start'], s['end']) for s in self.r.ranges], [(0, 7), (7, 9)])
        self.assertTrue(any(e['level'] == 'error' and '车顶水平误差' in e['label'] for e in self.r.events))
        self.assertTrue(any(e['t'] == 3 and 'BOX-00' in e['label'] for e in self.r.events))
        self.assertAlmostEqual(metrics(self.r)['任务记录的最大车顶水平误差'], 81.6746369257)
        np.testing.assert_allclose(self.r.series['leg.distance'][1], [1, 0, np.nan])

    def test_radial_velocity_and_sending_are_not_physical_feedback(self):
        ep = [(t, NS(poses=[pose(t), pose(3 + 2*t, z=4)])) for t in [0, .1, .2, .3, .4, .9]]
        status = [(0., NS(mode='LOW', target_duty=40., command_valid=True, last_sent_duty=32.)),
                  (.1, NS(mode='FAULT', target_duty=100., command_valid=False, last_sent_duty=32.))]
        tether.analyze(self.r, {tether.WINCH: status, tether.ENDPOINTS: ep}, {}, {}, {}, {})
        self.assertAlmostEqual(self.r.series['line.length'][1][0], 5)
        self.assertAlmostEqual(self.r.series['line.tilt'][1][0], np.degrees(np.arctan2(3, 4)))
        projection = 3.4 / np.hypot(3.4, 4)
        np.testing.assert_allclose(self.r.series['line.radial.car'][1], [-projection, np.nan])
        np.testing.assert_allclose(self.r.series['line.radial.sum'][1], [projection, np.nan])
        np.testing.assert_allclose(self.r.series['winch.target_duty'][1], [40, np.nan])
        np.testing.assert_allclose(self.r.series['winch.last_sent_duty'][1], [32, 32])
        self.assertEqual(metrics(self.r)['绞盘状态切换'], 1)
        self.assertTrue(any(e['level'] == 'error' and 'FAULT' in e['label'] for e in self.r.events))

    def test_follow_projection_no_extrapolation_or_interpolation_across_gaps(self):
        f = dict(routes=[dict(corridor_odom=[[0, 0], [0, 1]])], follow=dict(
            columns=['ros_time', 'along_m', 'cross_m'],
            samples=[[100 + t, -.03, .04] for t in [0, .15, .4, .85, 1.]]))
        for key, value in [('nav.x', -.01), ('nav.y', -.04), ('roof.x', 0.), ('roof.y', 0.)]:
            self.r.add(key, [.1, .2, .8, .9], [value] * 4, key)
        tether.analyze(self.r, {}, {}, f, {}, {})
        self.assertAlmostEqual(metrics(self.r)['跟随 XY P95'], 50.)
        self.assertAlmostEqual(metrics(self.r)['最大滞后'], 30.)
        self.assertEqual(metrics(self.r)['最大超前'], 0.)
        np.testing.assert_allclose(self.r.series['follow.reference.along'][1], [np.nan, 10, np.nan, 10, np.nan])
        np.testing.assert_allclose(self.r.series['follow.reference.cross'][1], [np.nan, 30, np.nan, 30, np.nan])

    def test_m65_start_stop_uses_wheel_feedback_and_explicit_zero(self):
        cmd = [(0., twist(0)), (.1, twist(-.1)), (.6, twist(0))]
        raw = [(i/50, NS(twist=NS(twist=twist(-.1 if 15 <= i < 40 else 0.)),
                         pose=NS(pose=pose(-np.clip(i - 15, 0, 25) * .002)))) for i in range(60)]
        tether.analyze(self.r, {}, {'/raw_odom': raw, '/navi_cmd_vel': cmd}, {}, {}, {})
        self.assertAlmostEqual(metrics(self.r)['首段起步延时'], .2)
        self.assertAlmostEqual(metrics(self.r)['首段发零到纵向停稳'], .2)
        self.assertAlmostEqual(metrics(self.r)['首段发零后纵向余滚'], 20.)
        r = Report()
        tether.analyze(r, {'/raw_odom': raw, '/navi_cmd_vel': cmd[:-1]}, {}, {}, {}, {})
        self.assertNotIn('首段发零后纵向余滚', metrics(r))

    def test_bag_only_state_changes_and_age(self):
        gateway = [(1, NS(data='not-json')), (2, NS(data=json.dumps(dict(land='DESCENDING', land_command_vz=-.1)))),
                   (3, NS(data=json.dumps(dict(land='DONE', land_disarm_result='accepted'))))]
        car = [(2, NS(data=json.dumps(dict(valid=False, pose_age_s=.082))))]
        tether.analyze(self.r, {tether.GATEWAY: gateway, '/car/status': car}, {}, {}, {}, {})
        self.assertAlmostEqual(metrics(self.r)['位姿年龄 P95'], 82.)
        self.assertTrue(any('accepted' in e['label'] for e in self.r.events))
        np.testing.assert_allclose(self.r.series['land_command_vz'][1], [-.1, np.nan])
        self.assertNotIn('land.anchor', self.r.series)
        self.assertNotIn('follow.xy', self.r.series)

    def test_bandpass_excludes_takeoff(self):
        samples = [(t, NS(yaw=0, coordinate_frame=1, type_mask=2048,
                          acceleration_or_force=NS(x=-1 if t < 2 else 1, y=0)))
                   for t in np.r_[np.arange(0, 1, .02), np.arange(3, 6, .02)]]
        flight = dict(phases=[dict(phase='ROUTE', ros=103)], follow={'samples': [[103., .02, .03]]})
        tether.analyze(self.r, {'/mavros/setpoint_raw/local': samples}, {}, flight, {}, {}, sections={'car'})
        self.assertAlmostEqual(metrics(self.r)['前向加速度指令 2–9 Hz RMS'], 0, places=8)
        self.assertEqual(self.r.series['follow.band.ax'][0][0], 3)


if __name__ == '__main__':
    unittest.main()
