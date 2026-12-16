import ast
import json
import re
import runpy
import tempfile
import unittest
from pathlib import Path

from orange_gates import SOURCE, DIGEST, LIMITS, load, snapshot, verify_digest
from orange_gates.events import (WarnTracker, build_fault_summary, capture_node_warnings,
                                 fault_event, format_error, measurement)
from orange_gates.policy import (ERRORS, WARNS, can_abort, normalize_warn_code)


# 车端独立构建的 OrangePNC 将这些键编入 thresholds.hpp。仅此版本和
# 整份门限摘要匹配时，才将它们计入仓库外的使用方。
EXTERNAL_PNC_KEYS = {
    'lower_sparse_timeout_s', 'lower_min_height_m', 'lower_max_height_m',
    'lower_range_m', 'lower_half_angle_deg', 'obstacle_hold_s',
}


class LimitsTest(unittest.TestCase):
    def test_pnc_faults_use_registered_sources_only(self):
        from orange_gates.policy import PNC_FAULTS
        for reason, (code, source) in PNC_FAULTS.items():
            self.assertTrue(can_abort(code))
            self.assertIn(source, ERRORS[code][1].split(), reason)
        for reason, expected in (('brake_map', '0703'), ('other_command', '0405'), ('heartbeat', '0307')):
            self.assertEqual(PNC_FAULTS[reason][0], expected)
        for advisory in ('HELD', 'REJECTED', 'leg_timeout', 'not_at_rest', 'other_activity'):
            self.assertNotIn(advisory, PNC_FAULTS)

    def test_snapshot_and_mismatch(self):
        verify_digest(DIGEST)
        with self.assertRaises(ValueError):
            verify_digest('old')
        previous = LIMITS['landing']['timeout_s']
        snapshot()['values']['landing']['timeout_s'] = -1
        self.assertEqual(LIMITS['landing']['timeout_s'], previous)

    def test_invalid_config(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / 'thresholds.yaml'
            for bad in ['max_retries: -1', 'max_retries: 1.5', 'max_retries: .nan', 'alignment_xy_m: 1.0']:
                path.write_text(SOURCE.read_text().replace('max_retries: 3', bad))
                with self.assertRaises((KeyError, ValueError)):
                    load(path)
            for bad in ['lower_sparse_timeout_s: 0.25', 'lower_sparse_timeout_s: 0.60']:
                path.write_text(SOURCE.read_text().replace('lower_sparse_timeout_s: 0.40', bad))
                with self.assertRaises(ValueError):
                    load(path)

    def test_throttled_prints_preserve_event_counts(self):
        tracker = WarnTracker()
        self.assertTrue(tracker.record('0721', 'drift', 'ROUTE', .3))
        self.assertFalse(tracker.record('0721', 'drift', 'ROUTE', .1))
        self.assertEqual(tracker.summary()[0]['count'], 2)
        self.assertEqual(tracker.summary()[0]['peak'], .3)

    def test_review_partition(self):
        lengths = dict(A=18, D=29, F=32, G=24, J=18, L=25, M=29, O=8, P=26, S=27, X=21)
        ids = {f'{prefix}{i:02}' for prefix, n in lengths.items() for i in range(1, n + 1)}
        self.assertEqual(len(ids), 257)
        from orange_gates.policy import REVIEW_IDS, LEVELS
        self.assertEqual(ids, REVIEW_IDS)
        self.assertEqual((len(ERRORS), len(WARNS), len(LEVELS)), (73, 192, 265))
        self.assertFalse(ERRORS.keys() & WARNS.keys())
        for group in (ERRORS, WARNS):
            for code, (title, sources) in group.items():
                self.assertTrue(sources and set(sources.split()) <= ids, (code, sources))
                self.assertTrue(title)
                self.assertRegex(code, r'^(?:0[1-9]|10)(?!00)[0-9]{2}$')
        for source in ids:
            self.assertEqual(normalize_warn_code(source), (None, ''))
        self.assertEqual(normalize_warn_code('W01'), (None, ''))

    def test_outage_count_duration_and_minimum_peak(self):
        tracker = WarnTracker()
        for stamp, age in ((1., .3), (1., .45), (3., .26)):
            tracker.record('0124', '定位延迟', actual=age, limit=.2, unit='s',
                           episode=stamp, duration_s=age-.2)
        row, = tracker.summary()
        self.assertEqual((row['count'], row['peak']), (2, .45))
        self.assertAlmostEqual(row['duration_s'], .31)
        for gap in (.15, -.04, .22):
            tracker.record('0506', '边界', actual=gap, limit=.3, minimum=True)
        self.assertAlmostEqual(tracker.summary()[1]['excess'], .34)

    def test_all_v4_events_and_legacy_version_isolation(self):
        from orange_gates.policy import LEVELS, ERROR_POLICY_VERSION
        self.assertEqual(ERROR_POLICY_VERSION, 4)
        flight = dict(error_policy_version=4,
                      errors=[fault_event(k, 'e', 'node', 'src', 1.) for k in ERRORS],
                      warnings=[dict(code=k) for k in WARNS])
        summary = build_fault_summary(flight)
        self.assertEqual({row['code'] for key in ('errors', 'warnings', 'info_events')
                          for row in summary[key]}, set(LEVELS))
        for version in (1,2):
            old = build_fault_summary(dict(error_policy_version=version, warnings=[dict(code='W05')]))
            self.assertEqual(old['warnings'][0]['code'], 'W05')
        self.assertEqual(build_fault_summary(dict(error_policy_version=3, reason='0101 text'))['errors'], [])

    def test_only_registered_errors_can_request_abort(self):
        for code in ERRORS:
            self.assertTrue(can_abort(code))
        for code in [*WARNS, 'I01', 'I02', 'I03', 'M23', 'F01', 'F13', 'F18', 'M21', 'F27', 'E03', 'E99', None]:
            self.assertFalse(can_abort(code), code)
        with self.assertRaises(ValueError):
            fault_event('E03', 'retired', 'gateway', 'G05', 1.)

    def test_estimation_and_fcu_communication_sources(self):
        for code in ERRORS:
            event = fault_event(code, '实际原因', 'gateway', 'G05', 1.)
            self.assertEqual(event['level'], 'ERROR')
            self.assertIn('[ERROR][%s/G05]' % code, format_error(event))
        self.assertIn('D15', ERRORS['0401'][1])
        self.assertIn('G24', ERRORS['0805'][1])
        self.assertEqual(format_error(dict(code='E01', name='主定位失效', first_message='旧记录')),
                         '[ERROR][E01] 主定位失效 · 旧记录')

    def test_removed_inactive_limits(self):
        self.assertTrue({'hover_xy_m', 'hover_speed_mps', 'cruise_yaw_deg'}.isdisjoint(LIMITS['follow']))
        self.assertNotIn('hold_warning_mps', LIMITS['inspection'])

    def test_track_warnings_and_config(self):
        for code, source in [('0829', 'F01'), ('0863', 'M21'), ('0814', 'D27'),
                             ('0728', 'F18'), ('0705', 'F27'), ('0873', 'M27')]:
            self.assertIn(source, WARNS[code][1].split())
        values = snapshot()['values']
        follow, car = values['follow'], values['car']
        # The fixed parking reference and the nominal P/P2 tolerance are separate checks.
        self.assertLess(car['rest_pose_m'], car['station_xy_m'])
        self.assertLess(car['rest_yaw_deg'], car['station_yaw_deg'])
        self.assertLessEqual(follow['dispatch_settle_s'], follow['dispatch_timeout_s'])
        self.assertLessEqual(car['correction_limit_m'], car['arrival_distance_m'])
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / 'thresholds.yaml'
            for section, key, bad in (('follow', 'ground_speed_mps', 0), ('follow', 'initial_yaw_deg', 181),
                                      ('follow', 'dispatch_timeout_s', follow['dispatch_settle_s'] / 2),
                                      ('car', 'arrival_distance_m', car['correction_limit_m'] / 2),
                                      ('car', 'arrival_target_m', -1)):
                data = snapshot()['values']
                data[section][key] = bad
                path.write_text(json.dumps(data))
                with self.subTest(key=key), self.assertRaises(ValueError):
                    load(path)

    def test_scan_quality_is_not_a_stop_request(self):
        for code in ('1011', '1007', '1001', '1005', '0863', '0873'):
            self.assertIn(code, WARNS)
            self.assertFalse(can_abort(code))
        self.assertFalse(any('M23' in src.split() for _, src in [*ERRORS.values(), *WARNS.values()]))
        self.assertLess(LIMITS['car']['station_xy_m'], LIMITS['car']['lap_cross_m'])

    def test_metrics_do_not_share_peak(self):
        t = WarnTracker()
        for invalid in ('F26', 'P19', '0804'):
            with self.assertRaises(ValueError):
                t.record(invalid, '非告警编号')
        t.record('0846', 'first', source='F19', metric='offset', actual=-.15, limit=.1, unit='m')
        t.record('0846', 'last', source='F19', metric='offset', actual=.13, limit=.1, unit='m')
        t.record('0846', 'heading', source='F19', metric='offset', actual=12, limit=5, unit='deg')
        t.record('0846', 'other', source='F19', metric='y', actual=.2, limit=.1, unit='m')
        a, b, c = t.summary()
        self.assertEqual((a['first_message'], a['last_message'], a['count']), ('first', 'last', 2))
        self.assertEqual((a['code'], a['source'], a['actual'], a['peak']), ('0846', 'F19', .13, .15))
        self.assertAlmostEqual(a['excess'], .05)
        self.assertEqual((b['excess'], c['peak']), (7, .2))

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
        first = fault_event('0109', '定位过期', 'inputs', 'P05', 5., wall=100.)
        flag = fault_event('0109', '速度无效', 'gateway', 'G11', 5., wall=100.)
        later = dict(flag, ros=6., wall=101., reason='姿态无效')
        jump = fault_event('0109', '定位跳变', 'inputs', 'P02', 7.,
                           [measurement('jump', '位移', .30, .28, 'm')], wall=102.)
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
        event = fault_event('0302', '越界', 'gateway', 'G13', 1., values)
        self.assertIn('低于下限 0.12 m', format_error(event))
        self.assertIn('无有效数值', format_error(event))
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

    def test_node_snapshots_are_trip_scoped(self):
        flight = dict(start_wall=10)
        rows = [dict(code='G17', first_wall=9), dict(code='G10', first_wall=12)]
        for _ in range(2):
            capture_node_warnings(flight, lambda topic, k: rows if topic == 'gateway_status' else [])
        capture_node_warnings(flight, lambda topic, k: [dict(code='G10', first_wall=14, count=2)]
                              if topic == 'gateway_status' else [])
        summary = build_fault_summary(flight)
        self.assertEqual([(e['code'], e['source'], e['node'], e['count']) for e in summary['warnings']],
                         [('W02', 'G10', 'gateway_status', 1), ('W02', 'G10', 'gateway_status', 2)])

    def test_missing_and_inconsistent_v4_limits(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / 'thresholds.yaml'
            for section, key, value in (('navigation','fcu_warn_s', 2.0),
                                        ('navigation','collision_step_s', .10),
                                        ('car','heartbeat_timeout_s', .80),
                                        ('car','loop_warn_s', .5),
                                        ('car','rest_yaw_deg', 5.),
                                        ('car','rest_pose_m', .05),
                                        ('car','lower_min_height_m', 1.1),
                                        ('car','lower_max_height_m', .14),
                                        ('car','lower_half_angle_deg', 90),
                                        ('car','lower_range_m', 0),
                                        ('car','lower_min_bin_points', 2.5),
                                        ('car','lower_min_bin_points', 307201),
                                        ('car','lower_min_bin_points', None),
                                        ('localization','odom_warn_s', .5),
                                        ('localization','cloud_timeout_s', None)):
                data = snapshot()['values']
                if value is None:
                    del data[section][key]
                else:
                    data[section][key] = value
                path.write_text(json.dumps(data))
                with self.subTest(section=section, key=key), self.assertRaises((KeyError, ValueError)):
                    load(path)

    def test_no_unused_threshold_keys(self):
        repo = SOURCE.resolve().parents[1]
        if not all((repo / name).is_dir() for name in ('src', 'scripts', 'tools')):
            self.skipTest('需要完整仓库源码树以校验门限键引用')

        def const_str(node):
            if hasattr(ast, 'Index') and isinstance(node, ast.Index):
                node = node.value
            return node.value if isinstance(node, ast.Constant) and isinstance(node.value, str) else None

        def is_limits(node):
            return ((isinstance(node, ast.Name) and node.id == 'LIMITS')
                    or (isinstance(node, ast.Attribute) and node.attr == 'LIMITS'))

        sections = set(LIMITS.keys())
        used = set()
        reloc_text = '\n'.join(
            p.read_text(errors='ignore')
            for p in (repo / 'src/localization/drone_relocalization').rglob('*.py')
        )
        for key in LIMITS['relocalization']:
            if re.search(r'\b' + re.escape(key) + r'\b', reloc_text):
                used.add(('relocalization', key))

        for root in ('src', 'scripts', 'tools'):
            for path in (repo / root).rglob('*'):
                # Test fixtures must not keep a dead runtime threshold alive.
                if (not path.is_file() or path.name.startswith(('test_', 'integration_'))
                        or {'test', 'tests'}.intersection(path.relative_to(repo).parts)):
                    continue
                if path.suffix in ('.launch', '.sh'):
                    for match in re.finditer(r'threshold\s+(\w+)\.(\w+)', path.read_text(errors='ignore')):
                        used.add((match.group(1), match.group(2)))
                    continue
                if path.suffix != '.py':
                    continue
                try:
                    tree = ast.parse(path.read_text(errors='ignore'), filename=str(path))
                except SyntaxError:
                    continue

                aliases = {}
                for node in ast.walk(tree):
                    if isinstance(node, ast.Assign) and len(node.targets) == 1:
                        target, value = node.targets[0], node.value
                        pairs = (zip(target.elts, value.elts)
                                 if isinstance(target, ast.Tuple) and isinstance(value, ast.Tuple)
                                 else [(target, value)])
                        for lhs, rhs in pairs:
                            if isinstance(lhs, ast.Name) and isinstance(rhs, ast.Subscript) and is_limits(rhs.value):
                                sec = const_str(rhs.slice)
                                if sec in sections:
                                    aliases[lhs.id] = sec

                for node in ast.walk(tree):
                    if isinstance(node, ast.Subscript):
                        if isinstance(node.value, ast.Subscript) and is_limits(node.value.value):
                            sec, key = const_str(node.value.slice), const_str(node.slice)
                            if sec and key:
                                used.add((sec, key))
                        elif isinstance(node.value, ast.Name) and node.value.id in aliases:
                            key = const_str(node.slice)
                            if key:
                                used.add((aliases[node.value.id], key))
                    elif isinstance(node, ast.Call):
                        if (isinstance(node.func, ast.Attribute) and node.func.attr == 'get'
                                and isinstance(node.func.value, ast.Name) and node.func.value.id in aliases
                                and node.args):
                            key = const_str(node.args[0])
                            if key:
                                used.add((aliases[node.func.value.id], key))
                        str_args = [const_str(arg) for arg in node.args]
                        for i in range(len(str_args) - 1):
                            sec, key = str_args[i], str_args[i + 1]
                            if sec in sections and key in LIMITS[sec]:
                                used.add((sec, key))
                    elif isinstance(node, ast.For):
                        secs_in_loop = set()
                        for sub in ast.walk(node):
                            if (isinstance(sub, ast.Subscript) and isinstance(sub.value, ast.Subscript)
                                    and is_limits(sub.value.value)):
                                sec = const_str(sub.value.slice)
                                if sec in sections:
                                    secs_in_loop.add(sec)
                            elif isinstance(sub, ast.Call):
                                for arg in sub.args:
                                    sec = const_str(arg)
                                    if sec in sections:
                                        secs_in_loop.add(sec)
                        if secs_in_loop:
                            for sub in ast.walk(node.iter):
                                key = const_str(sub)
                                if key:
                                    for sec in secs_in_loop:
                                        if key in LIMITS[sec]:
                                            used.add((sec, key))

        wire = runpy.run_path(str(repo / 'src/navigation/car_motion/src/car_motion/orange_path.py'))
        self.assertEqual(wire['VERSION'], 'f3e8249e96773f69')
        self.assertEqual(DIGEST, 'dce2f2562da60933958dd9074e283d631543ace2840baeaec8f79693aa8c5313')
        self.assertTrue(EXTERNAL_PNC_KEYS <= LIMITS['car'].keys())
        used.update(('car', key) for key in EXTERNAL_PNC_KEYS)
        unused = [f'{sec}.{key}' for sec, items in LIMITS.items() for key in items if (sec, key) not in used]
        self.assertEqual(unused, [], 'config/thresholds.yaml 存在未被引用的门限键，请清理或补齐引用')
