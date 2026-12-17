"""V4 contract tests. No ROS runtime or live vehicle needed."""
import ast
from collections import defaultdict
import json
from pathlib import Path
import re
import unittest

from orange_gates import LIMITS, SOURCE
from orange_gates.events import (ClearanceStop, WarnTracker, build_fault_summary, clearance_event,
                                 fault_event, format_error, format_warning, record_state,
                                 refusal, refusal_code, update_journal)
from orange_gates.policy import (ERROR_POLICY_VERSION, ERRORS, LEVELS, PNC_FAULTS, PNC_HOLDS,
                                 WARNS, can_abort, policy_matches)

ROOT = SOURCE.resolve().parents[1]
DOC = ROOT / 'doc/错误码与告警速查.md'


class V4ContractTests(unittest.TestCase):
    def test_codes_are_consecutive_within_each_category(self):
        counts = (41, 9, 38, 12, 8, 16, 30, 82, 14, 15)
        expected = [f'{category:02d}{index:02d}'
                    for category, count in enumerate(counts, start=1)
                    for index in range(1, count + 1)]
        self.assertEqual(sorted(LEVELS), expected)
        self.assertEqual((len(ERRORS), len(WARNS)), (73, 192))

    def test_every_registered_code_round_trips_with_no_inferred_sources(self):
        for code, level in LEVELS.items():
            with self.subTest(code=code):
                name, sources = (ERRORS if level == 'ERROR' else WARNS)[code]
                source = sources.split()[0]
                journal = dict(end='ABORTED' if level == 'ERROR' else 'SUCCEEDED')
                tracker = WarnTracker()
                if level == 'ERROR':
                    event = fault_event(code, '状态异常', 'test', source, 2., wall=1.)
                    journal['first_fault'] = dict(phase='ROUTE', error_event=event)
                    self.assertIn(f'[ERROR][{code}/{source}]', format_error(event))
                    self.assertFalse(event['metrics'])
                else:
                    self.assertTrue(tracker.record(code, name, 'ROUTE', source=source))
                    self.assertIn(f'[WARN][{code}/{source}]', format_warning(code, name, source=source))
                update_journal(journal, tracker)
                summary = json.loads(json.dumps(journal['fault_summary'], allow_nan=False))
                self.assertEqual(summary['error_policy_version'], 4)
                self.assertEqual(bool(summary['errors']), can_abort(code))
                row, = summary['errors'] + summary['warnings']
                self.assertEqual((row['code'], row['name'], row['source'], row['level']), (code, name, source, level))

    def test_reused_codes_are_version_scoped(self):
        self.assertEqual(ERROR_POLICY_VERSION, 4)
        self.assertFalse(policy_matches({}))
        self.assertFalse(policy_matches(dict(error_policy_version=3)))
        self.assertTrue(policy_matches(dict(error_policy_version=4)))
        stale = dict(code='0804', source='F25', error_policy_version=3, level='WARN')
        current = build_fault_summary(dict(error_policy_version=4, warnings=[
            stale, dict(code='0804', source='F25'), dict(code='0804', level='WARN')],
            node_warnings={'gateway': [dict(code='0703', level='WARN')]}))
        self.assertEqual(current['errors'] + current['warnings'], [])
        self.assertTrue(can_abort('0804'))
        self.assertFalse(can_abort('0842'))
        self.assertEqual(build_fault_summary(dict(error_policy_version=3, warnings=[stale]))['warnings'][0]['name'],
                         '动作执行偏差')
        with self.assertRaises(ValueError):
            format_warning('0804', 'wrong level')
        with self.assertRaises(ValueError):
            fault_event('0842', 'wrong level', 'node', 'F25', 0)

    def test_merged_controller_reasons_keep_their_meaning(self):
        self.assertEqual(PNC_FAULTS['pose_timeout'], ('0102', 'L02'))
        self.assertEqual(PNC_FAULTS['control_gap'], PNC_FAULTS['control_overrun'])
        self.assertEqual(PNC_FAULTS['unexpected_velocity'], ('0881', 'G23'))
        self.assertEqual(PNC_HOLDS['obstacle'], '0709')
        self.assertEqual(PNC_HOLDS['scan_geometry'], PNC_HOLDS['bad_ranges'])
        self.assertEqual(WARNS[PNC_HOLDS['bad_ranges']][0], '扫描数据或格式校验失败')

    def test_lifecycle_evidence_has_no_fault_level(self):
        journal = dict(end='INTERRUPTED')
        for source in ('D02', 'D02', 'J17', 'S09'):
            record_state(journal, source, '状态', 'LANDING', 1.)
        update_journal(journal, WarnTracker())
        summary = journal['fault_summary']
        self.assertFalse(summary['errors'] or summary['warnings'] or summary['info_events'])
        self.assertEqual(summary['manual_events'][0]['source'], 'J17')
        self.assertEqual(summary['retry_count'], 1)
        self.assertEqual([e['count'] for e in summary['state_events']], [2, 1, 1])
        self.assertTrue(all('code' not in e and 'level' not in e for e in journal['state_events']))

    def test_stage_hold_and_resume_state_events_surface_in_summary(self):
        stage = {}
        record_state(stage, 'M28', 'OrangePNC 停等：obstacle', 'track_lap', 10., kind='hold', cause='obstacle')
        record_state(stage, 'M28', '清障满 2 s 自动续跑', 'track_lap', 12.5, kind='resume', cause='obstacle', hold_duration_s=2.5)
        record_state(stage, 'D14', '人工确认恢复', 'track_lap', 13., kind='manual', action='resume_path')
        journal = dict(error_policy_version=4, end='SUCCEEDED', warnings=[], stages=[stage])
        summary = build_fault_summary(journal)
        self.assertFalse(summary['errors'])
        self.assertFalse(summary['clean'])
        self.assertEqual([e['kind'] for e in summary['state_events']], ['hold', 'resume', 'manual'])
        self.assertEqual(len(summary['manual_events']), 1)
        self.assertEqual(summary['manual_events'][0]['action'], 'resume_path')

    def test_no_ambiguous_aggregation(self):
        tracker = WarnTracker()
        for cause in ('scan_geometry', 'bad_ranges', 'bad_ranges'):
            tracker.record('0724', '停等', source='M11', metric='scan_status', cause=cause)
        journal = dict(end='SUCCEEDED')
        update_journal(journal, tracker)
        rows = journal['fault_summary']['warnings']
        self.assertEqual({row['cause']: row['count'] for row in rows}, {'scan_geometry': 1, 'bad_ranges': 2})
        self.assertEqual(journal['warn_count'], 3)

    def test_refusals_use_machine_tag_not_free_text(self):
        allowed = ('0325', '0326', '0861')
        for code in allowed:
            self.assertEqual(refusal_code(refusal(code, '拒绝'), allowed, '0861'), code)
        for text in ('0325', '偏差 0325', '[V3/0325] 拒绝', '[V4/0325', '[V4/0804] 失效'):
            self.assertEqual(refusal_code(text, allowed, '0861'), '0861')

    def test_clearance_phase_and_evidence(self):
        for source, stage, code in [('boundary', '', '0706'), ('live', '', '0708'), ('grid', '', '0707'),
                                    ('grid', 'prepare', '0729'), ('brake_map', '', '0703')]:
            for confirmed in (True, False):
                stop = ClearanceStop('停车', confirmed=confirmed, report=dict(stage=stage, hit=dict(source=source)))
                evt = clearance_event(stop, 'ROUTE')
                self.assertEqual(evt['code'], code)
                self.assertEqual(evt['level'], 'ERROR' if source == 'brake_map' else 'WARN')
                self.assertEqual(evt['confirmed'], confirmed)

    @unittest.skipUnless(DOC.is_file(), '仅完整源码检出包含速查表')
    def test_registry_matches_reference_and_yaml_comments(self):
        documented, declared = {}, defaultdict(set)
        for line in DOC.read_text(encoding='utf-8').splitlines():
            if not re.match(r'^\| \d{4} \| (?:WARN|ERROR) \|', line):
                continue
            code, level, name, trigger, keys, action, sources = map(str.strip, line[1:-1].split('|'))
            self.assertNotIn(code, documented)
            self.assertTrue(trigger and action)
            documented[code] = level
            self.assertEqual((name, sources.replace('、', ' ')), (ERRORS if level == 'ERROR' else WARNS)[code])
            for key in re.findall(r'`(\w+\.\w+)`', keys):
                declared[key].add(code)
        self.assertEqual(documented, dict(LEVELS))
        self.assertEqual(list(documented), sorted(LEVELS))
        indexed = {}
        for line in SOURCE.read_text(encoding='utf-8').splitlines():
            if re.match(r'^\w+:', line):
                section = line.split(':')[0]
            match = re.match(r'^  (\w+):.*# V4 ([0-9、–]+) · ', line)
            if not match:
                continue
            key, codes = match.groups()
            self.assertIn(key, LIMITS[section])
            values = set()
            for span in codes.split('、'):
                ends = span.split('–')
                values.update(f'{i:04d}' for i in range(int(ends[0]), int(ends[-1])+1))
            indexed[section + '.' + key] = values
        self.assertEqual(dict(declared), indexed)

    @unittest.skipUnless(DOC.is_file(), '需要完整的运行源码')
    def test_runtime_code_references_and_no_legacy_warning_shorthand(self):
        # The registry also describes retired publishers found in archived bags.
        seen = set()
        roots = [ROOT / name for name in ('scripts', 'src/navigation', 'tools/uav', 'tools/ugv',
                                          'tools/winch', 'tools/warehouse_monitor')]
        for root in roots:
            for path in root.rglob('*.py'):
                if path.name.startswith(('integration_', 'test_')) or {'tests', 'test', 'node_modules', '.venv'} & set(path.parts):
                    continue
                if path.name in ('policy.py', 'legacy.py'):
                    continue
                for node in ast.walk(ast.parse(path.read_text(encoding='utf-8'), str(path))):
                    if isinstance(node, ast.Constant) and isinstance(node.value, str) and node.value in LEVELS:
                        seen.add(node.value)
                    if not isinstance(node, ast.Call) or not node.args:
                        continue
                    func = getattr(node.func, 'attr', getattr(node.func, 'id', ''))
                    if func in ('warn', 'warn_gap', 'record_warning', '_warn', 'format_warning', 'refusal'):
                        arg = node.args[0]
                        if isinstance(arg, ast.Constant) and isinstance(arg.value, str) and re.fullmatch(r'(?:\d{4}|[A-Z]\d{2})', arg.value):
                            self.assertIn(arg.value, WARNS, (str(path), node.lineno))
                    if func in ('fault_event', 'format_warning', 'warn_sample', 'require'):
                        idx = 2 if func == 'require' else 0
                        if len(node.args) > idx:
                            arg = node.args[idx]
                            if isinstance(arg, ast.Constant) and re.fullmatch(r'\d{4}', str(arg.value)):
                                self.assertIn(arg.value, WARNS if func in ('format_warning', 'warn_sample')
                                              else ERRORS, (str(path), node.lineno))
        self.assertLessEqual({'0109', '0130', '0701', '0842', '0843', '0848'}, seen)
