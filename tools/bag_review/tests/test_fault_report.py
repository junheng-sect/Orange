"""Offline-only trip reports. No ROS master or board filesystem."""
import json
import unittest

from tools.bag_review import cache, faults, tether
from tools.bag_review.model import Report
from src.navigation.orange_gates.src.orange_gates.events import build_fault_summary


class FaultReportTests(unittest.TestCase):
    def setUp(self):
        self.report = Report(100_000_000_000, 20.)

    def test_v3_journal_and_timeline(self):
        # Replay the original V3 wire data independently of the current recorder's policy.
        entry = dict(code='0803', source='D27', level='WARN', first_message='alignment',
                     metric='elapsed', actual=10.2, peak=10.2, limit=10, excess=.2, unit='s',
                     first_wall=101.5, last_wall=103., count=1)
        flight = dict(error_policy_version=3, end='ABORTED', reason='handover', handover=dict(code='0802', wall=112.),
                      warnings=[entry], info_events=[dict(code='I02', source='J17', wall=105.),
                                                   dict(code='I03', source='S09', wall=106.),
                                                   dict(code='I01', source='F12', wall=90.)])
        summary = build_fault_summary(flight)
        faults.attach(self.report, dict(fault_summary=summary))
        self.assertEqual([e['t'] for e in self.report.events], [12., 1.5, 5., 6.])
        self.assertEqual([e['level'] for e in self.report.events], ['error', 'warn', 'info', 'info'])
        data = json.loads(cache.pack(self.report)['metadata'].tobytes())['fault_report']
        self.assertEqual(data['retry_count'], 1)
        self.assertEqual(data['errors'][0]['code'], '0802')
        self.assertEqual(data['manual_events'][0]['source'], 'J17')
        self.assertEqual(data['warnings'][0]['code'], '0803')
        self.assertAlmostEqual(data['warnings'][0]['excess'], .2)
        self.assertNotIn('t', summary['warnings'][0])

    def test_error_with_multiple_readings_has_one_jump_at_trigger_time(self):
        event = dict(code='E03', node='gateway', source='G05', phase='ROUTE', ros=104., wall=106.,
                     reason='LIO/PX4 frame residual',
                     metrics=[dict(metric='position_residual', label='三维位置残差', actual=18.6,
                                   limit=15., excess=3.6, unit='cm'),
                              dict(metric='yaw_residual', label='航向残差', actual=4.2,
                                   limit=3., excess=1.2, unit='°')])
        flight = dict(end='ABORTED', end_wall=118., reason='cancel', stop_state=dict(
            error_code='E03', error_event=event), errors=[event])
        flight['fault_summary'] = build_fault_summary(flight)
        faults.attach(self.report, flight)
        data = json.loads(cache.pack(self.report)['metadata'].tobytes())['fault_report']
        self.assertEqual(len(self.report.events), 1)
        self.assertEqual(len(data['errors']), 1)
        self.assertEqual(data['errors'][0]['name'], '空中对齐失锁')
        self.assertEqual(data['errors'][0]['t'], 4.)
        self.assertEqual(data['errors'][0]['metrics'], event['metrics'])
        self.assertNotIn('t', event)

    def test_clearance_uses_hit_time_not_parking_or_handover(self):
        hit = dict(source='grid', min_dist_m=.24, threshold_m=.56, wall=103.)
        # V3 used 0703 for a warning. V4 assigns the same code to an error.
        event = dict(code='0703', level='WARN', source='M10', node='car_motion', phase='ROUTE',
                     message='E10 地图净空不足', confirmed=True, report=dict(hit=hit), wall=hit['wall'],
                     metrics=[dict(metric='clearance', actual=.24, limit=.56, unit='m',
                                   minimum=True, excess=.32)])
        flight = dict(error_policy_version=3, end='ABORTED', end_wall=115.,
                      handover=dict(code='0703', reason='已停车', wall=110.), car_clearance_stop=event)
        faults.attach(self.report, flight)
        self.assertEqual(self.report.fault_report['errors'], [])
        row, = self.report.fault_report['warnings']
        self.assertEqual(row['code'], '0703')
        self.assertEqual(row['t'], 3.)
        self.assertEqual(row['node'], 'car_motion')
        self.assertAlmostEqual(row['metrics'][0]['excess'], .32)
        self.assertEqual(row['first_message'], 'E10 地图净空不足')

    def test_legacy_repeated_snapshots_and_drift(self):
        node = dict(code='P24', first_wall=125., count=4, last_message='late')
        flight = dict(end='ABORTED', reason='cancelled', first_fault=dict(reason='original cause', phase='ROUTE'),
                      warnings=[dict(code=x, count=2) for x in ('J17', 'F25', 'G04', 'D06', 'S09', 'F28')],
                      node_warnings=dict(executor=[node, node]), m65=dict(warnings=[dict(code='M24')]),
                      landing_attempts=[dict(error_m=.09, drift_wall=107), dict(error_m=.10, drift_wall=113)])
        faults.attach(self.report, flight)
        data = self.report.fault_report
        self.assertFalse(data['clean'])
        self.assertEqual(data['first_reason'], 'original cause')
        self.assertEqual(data['retry_count'], 1)
        self.assertEqual([(e['code'], e['source']) for e in data['warnings']],
                         [('W01', 'P24'), ('W01', 'M24'), ('W03', 'F28')])
        self.assertEqual(data['warnings'][0]['node'], 'executor')
        self.assertEqual(data['warnings'][0]['count'], 4)
        self.assertEqual([e['t'] for e in self.report.events], [7.])

    def test_error_policy_version_is_independent_of_summary_schema(self):
        for version, expected in (
            (None, [('E01', '主定位失效'), ('E02', '飞控或估计失效'), ('E03', '空中对齐失锁')]),
            (2, [('E01', '定位与状态估计失效'), ('E02', '飞控通信失效')]),
        ):
            for stored in (False, True):
                with self.subTest(version=version, stored=stored):
                    rows = [dict(code=c, ros=101. + i) for i, (c, _) in enumerate(expected)]
                    flight = dict(errors=rows)
                    if version:
                        flight['error_policy_version'] = version
                    if stored:
                        flight['fault_summary'] = dict(version=1, errors=rows, warnings=[], info_events=[])
                    report = Report(100_000_000_000, 20.)
                    faults.attach(report, flight)
                    data = report.fault_report
                    self.assertEqual(data['error_policy_version'], version or 1)
                    self.assertEqual([(row['code'], row['name']) for row in data['errors']], expected)
                    self.assertTrue(all('name' not in row for row in rows))
        self.assertEqual(build_fault_summary(dict(error_policy_version=2, reason='E03 residual'))['errors'], [])

    def test_new_sources_share_class_but_keep_distinct_timeline_entries(self):
        flag = dict(code='E01', source='G11', node='gateway', ros=103., reason='水平速度无效')
        residual = dict(code='E01', source='G05', node='gateway', ros=104., reason='对齐残差超限',
                        metrics=[dict(metric='position_residual', actual=16., limit=15., unit='cm', excess=1.)])
        flight = dict(error_policy_version=2, errors=[flag, residual],
                      stop_state=dict(error_code='E01', error_event=residual))
        faults.attach(self.report, flight)
        rows = self.report.fault_report['errors']
        self.assertEqual([(e['source'], e['t']) for e in rows], [('G11', 3.), ('G05', 4.)])
        self.assertEqual([e['t'] for e in self.report.events], [3., 4.])
        self.assertEqual(rows[1]['metrics'], residual['metrics'])

    def test_old_evidence_requires_trip_limit_and_final_drift(self):
        summary = dict(version=1, errors=[dict(code='E10'), dict(code='E11')], warnings=[], info_events=[])
        flight = dict(fault_summary=summary, landing_attempts=[dict(result='drift', error_m=.091)],
                      car_clearance_stop=dict(report=dict(hit=dict(wall=105., min_dist_m=.31, threshold_m=.5))))
        faults.attach(self.report, flight)
        car, roof = self.report.fault_report['errors']
        self.assertEqual(car['t'], 5.)
        self.assertAlmostEqual(car['metrics'][0]['excess'], .19)
        self.assertNotIn('metrics', roof)
        flight['thresholds'] = dict(values=dict(roof_landing=dict(descent_xy_m=.06)))
        faults.attach(self.report, flight)
        self.assertAlmostEqual(self.report.fault_report['errors'][1]['metrics'][0]['excess'], 31.)
        flight['landing_attempts'].append(dict(result='landed'))
        faults.attach(self.report, flight)
        self.assertNotIn('metrics', self.report.fault_report['errors'][1])
        self.assertEqual(summary['errors'], [dict(code='E10'), dict(code='E11')])

    def test_unknown_is_distinct_from_no_faults(self):
        faults.attach(self.report, {})
        self.assertIsNone(self.report.fault_report)
        for flight in [dict(end='SUCCEEDED'), dict(end='ABORTED', warnings=[]), dict(end='RUNNING', warnings=[])]:
            self.assertFalse(build_fault_summary(flight)['clean'])
        data = build_fault_summary(dict(end='SUCCEEDED', warnings=[]))
        self.assertTrue(data['clean'])
        self.assertIn('本趟无运行期故障或告警', data['conclusion'])

    def test_precision_uses_trip_limits_only(self):
        f = dict(end='SUCCEEDED', warnings=[], home_odom=[0, 0, 0],
                 phases=[dict(phase='TAKEOFF', wall=100), dict(phase='ROUTE', wall=102)],
                 thresholds=dict(values=dict(takeoff=dict(hover_xy_m=.1))),
                 carry_samples=[[101, .01, .02, 3]],
                 m65=dict(goal_wall=101, samples=[[1., 0., 0., [.3, .02, 0.]]],
                          plan_map=[[0, 0], [1, 0]], stop_yaw_error_deg=2.))
        for axis in 'xyz':
            self.report.add('nav.'+axis, [0, 1, 2], [0., .12 if axis == 'x' else 0., 2.], axis)
        tether.analyze(self.report, {}, {}, f, {}, {}, ('mission', 'car'))
        self.assertAlmostEqual(self.report.series['car.plan_distance'][1][0], 20.)
        self.assertAlmostEqual(self.report.series['carry_xy_m'][1][0], 10.)
        self.assertEqual([x['value'] for x in self.report.metrics if '样本占比' in x['label']], [50.])
        self.assertFalse(any(e['level'] == 'warn' for e in self.report.events))
