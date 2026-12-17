"""旧航次只读解码，不依赖现行任务或门限快照。"""
import json
import unittest

from orange_gates.events import build_fault_summary, measurement
from orange_gates.policy import ERROR_NAMES, WARNING_NAMES, LEVELS


class ArchiveTests(unittest.TestCase):
    def test_old_names_and_levels(self):
        self.assertEqual((len(ERROR_NAMES), len(WARNING_NAMES), len(LEVELS)), (73, 192, 265))
        for group, names in [('errors', ERROR_NAMES), ('warnings', WARNING_NAMES)]:
            flight = dict(error_policy_version=4)
            flight[group] = [dict(code=k, level=LEVELS[k]) for k in names]
            rows = build_fault_summary(flight)[group]
            self.assertEqual({r['code']: r['name'] for r in rows}, dict(names))
        for version in (1, 2):
            old = build_fault_summary(dict(error_policy_version=version, warnings=[dict(code='W05')]))
            self.assertEqual(old['warnings'][0]['code'], 'W05')

    def test_reused_codes_are_version_scoped(self):
        stale = dict(code='0804', source='F25', error_policy_version=3, level='WARN')
        current = build_fault_summary(dict(error_policy_version=4, warnings=[
            stale, dict(code='0804', source='F25'), dict(code='0804', level='WARN')],
            node_warnings={'gateway': [dict(code='0703', level='WARN')]}))
        self.assertEqual(current['errors'] + current['warnings'], [])
        old = build_fault_summary(dict(error_policy_version=3, warnings=[stale]))
        self.assertEqual(old['warnings'][0]['name'], '动作执行偏差')

    def test_error_merges_text_and_metrics_but_not_separate_triggers(self):
        first = dict(reason='E03 residual', phase='ROUTE', ros=5.)
        item = dict(code='E03', ros=5., node='gateway')
        pos = dict(item, metric='position', actual=18.6, limit=15., unit='cm')
        yaw = dict(item, metric='yaw', actual=4.2, limit=3., unit='°')
        flight = dict(end='ABORTED', first_fault=first, errors=[pos, yaw, pos, dict(pos, ros=7.)],
                      stop_state=dict(error_code='E03', error_event=yaw))
        rows = build_fault_summary(flight)['errors']
        self.assertEqual(len(rows), 2)
        self.assertEqual((rows[0]['phase'], rows[0]['count']), ('ROUTE', 1))
        self.assertEqual([m['metric'] for m in rows[0]['metrics']], ['position', 'yaw'])
        self.assertAlmostEqual(rows[0]['metrics'][1]['excess'], 1.2)
        self.assertNotIn('excess', yaw)

    def test_same_class_preserves_sources_and_state_only_triggers(self):
        first = dict(code='0109', reason='定位过期', node='inputs', source='P05', ros=5., wall=100.)
        flag = dict(code='0109', reason='速度无效', node='gateway', source='G11', ros=5., wall=100.)
        later = dict(flag, ros=6., wall=101., reason='姿态无效')
        jump = dict(first, reason='定位跳变', source='P02', ros=7., wall=102.,
                    metrics=[measurement('jump', '位移', .30, .28, 'm')])
        flight = dict(error_policy_version=4, first_fault=dict(phase='ROUTE', error_event=first),
                      errors=[first, flag, later, jump], stop_state=dict(error_event=jump, error_code='0109'),
                      reason='E01 任务终止', end_wall=110.)
        summary = build_fault_summary(flight)
        self.assertEqual(summary['first_reason'], '定位过期')
        self.assertEqual([(e['source'], e['ros'], e['first_message']) for e in summary['errors']],
                         [('P05', 5., '定位过期'), ('G11', 5., '速度无效'), ('G11', 6., '姿态无效'),
                          ('P02', 7., '定位跳变')])
        self.assertAlmostEqual(summary['errors'][-1]['excess'], .02)

    def test_explicit_trigger_times_survive_unstamped_stop_and_frozen_ros_clock(self):
        first = dict(code='E02', reason='心跳过期', ros=5., wall=100.)
        second = dict(first, reason='断连', wall=102.)
        flight = dict(error_policy_version=2, errors=[first, second, second],
                      reason='E02 终止', stop_state=dict(error_code='E02'), end_wall=104.)
        rows = build_fault_summary(flight)['errors']
        self.assertEqual([(r['first_wall'], r['first_message']) for r in rows],
                         [(100., '心跳过期'), (102., '断连')])

    def test_signed_clearance_and_invalid_values(self):
        values = [measurement('gap', '净距', -.02, .1, 'm', minimum=True),
                  measurement('speed', '速度', float('nan'), .5, 'm/s')]
        event = dict(code='0302', reason='越界', node='gateway', source='G13', ros=1., metrics=values)
        row = build_fault_summary(dict(error_policy_version=4, stop_state=dict(error_event=event)))['errors'][0]
        self.assertAlmostEqual(row['excess'], .12)
        self.assertEqual(row['actual'], -.02)
        self.assertIsNone(row['metrics'][1]['excess'])
        json.dumps(row, allow_nan=False)

    def test_requested_mode_exit_is_not_a_second_fault(self):
        for mode_exit, when, expected in ((True, 12., ['E10']), (False, 12., ['E10','E07']),
                                           (True, 8., ['E10','E07'])):
            event = dict(code='E07', source='D15', mode_exit=mode_exit, wall=when)
            flight = dict(reason='POSCTL', handover=dict(code='E10', wall=10.),
                          stop_state=dict(error_event=event, error_code='E07'))
            summary = build_fault_summary(flight)
            self.assertEqual([e['code'] for e in summary['errors']], expected)
            self.assertEqual(summary['reason'], 'POSCTL')
            self.assertIs(flight['stop_state']['error_event'], event)
