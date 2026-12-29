import ast
import json
import re
import tempfile
import unittest
from pathlib import Path

from orange_gates import SOURCE, DIGEST, LIMITS, load, snapshot, verify_digest


class LimitsTest(unittest.TestCase):
    def test_snapshot_and_mismatch(self):
        verify_digest(DIGEST)
        self.assertEqual(snapshot()['values']['photos']['min_free_bytes'], 2 * 1024**3)
        with self.assertRaises(ValueError):
            verify_digest('old')
        previous = LIMITS['landing']['feedback_age_s']
        snapshot()['values']['landing']['feedback_age_s'] = -1
        self.assertEqual(LIMITS['landing']['feedback_age_s'], previous)

    def test_invalid_config(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / 'thresholds.yaml'
            for bad in ['scan_min_points: -1', 'scan_min_points: 1.5', 'scan_min_points: .nan',
                        'scan_min_points: 1\n  scan_min_points: 2', 'invalid_key: 1.0']:
                path.write_text(SOURCE.read_text().replace('scan_min_points: 100', bad))
                with self.assertRaises(ValueError):
                    load(path)

    def test_removed_inactive_limits(self):
        self.assertTrue({'hover_xy_m', 'hover_speed_mps', 'cruise_yaw_deg'}.isdisjoint(LIMITS['follow']))
        self.assertNotIn('hold_warning_mps', LIMITS['inspection'])

        self.assertNotIn('station_xy_m', LIMITS['ugv'])
        self.assertNotIn('dispatch_timeout_s', LIMITS['follow'])
        self.assertNotIn('winch_fixed', LIMITS)

    def test_missing_and_inconsistent_limits(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / 'thresholds.yaml'
            for section, key, value in (('navigation', 'spline_min_s', LIMITS['navigation']['spline_max_s']),
                                        ('prior_fusion', 'window_s', 0),
                                        ('prior_fusion', 'high_ray_range_m', -1),
                                        ('prior_fusion', 'high_ray_range_m', None),
                                        ('prior_fusion', 'return_margin_m', -1),
                                        ('prior_fusion', 'min_pass_windows', 2.5),
                                        ('prior_fusion', 'min_reference_seconds', True),
                                        ('follow', 'handoff_timeout_s', -1.),
                                        ('follow', 'pose_age_s', 0),
                                        ('follow', 'head_skew_s', -1),
                                        ('roof_landing', 'alignment_xy_m', -1.),
                                        ('takeoff', 'min_delay_s', LIMITS['takeoff']['delay_s']+1),
                                        ('landing', 'max_velocity_mps', .001),
                                        ('ugv', 'stopped_s', -1),
                                        ('ugv', 'scan_min_points', 2.5),
                                        ('ugv', 'scan_station_xy_m', 0),
                                        ('ugv', 'scan_station_xy_m', float('nan')),
                                        ('ugv', 'station_exceed_frames', 1.5),
                                        ('ugv', 'station_exceed_frames', True),
                                        ('ugv', 'station_exceed_frames', 0),
                                        ('ugv', 'mn_obstacle_frames', None),
                                        ('ugv', 'mn_obstacle_frames', 0),
                                        ('ugv', 'mn_obstacle_frames', True),
                                        ('ugv', 'mn_obstacle_frames', 2.5),
                                        ('ugv', 'mn_obstacle_frames', 2**31),
                                        ('ugv', 'station_xy_m', .05),
                                        ('photos', 'min_free_bytes', None),
                                        ('photos', 'min_free_bytes', True),
                                        ('photos', 'min_free_bytes', 1.5),
                                        ('photos', 'min_free_bytes', 0),
                                        ('photos', 'min_free_bytes', -1),
                                        ('localization', 'odom_timeout_s', None)):
                data = snapshot()['values']
                if value is None:
                    del data[section][key]
                else:
                    data[section][key] = value
                path.write_text(json.dumps(data))
                with self.subTest(section=section, key=key), self.assertRaises((KeyError, ValueError)):
                    load(path)

    def referenced_thresholds(self):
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
            for p in (repo / 'src/localization/uav_relocalization').rglob('*.py')
        )
        for key in LIMITS['relocalization']:
            if re.search(r'\b' + re.escape(key) + r'\b', reloc_text):
                used.add(('relocalization', key))

        for root in ('src', 'scripts', 'tools'):
            for path in (repo / root).rglob('*'):
                # Test fixtures must not keep a dead runtime threshold alive.
                if ('bag_review' in path.parts or '.venv' in path.parts or 'node_modules' in path.parts
                        or not path.is_file() or path.name.startswith(('test_', 'integration_'))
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
                            if (isinstance(sub, ast.Subscript) and isinstance(sub.value, ast.Name)
                                    and sub.value.id in aliases):
                                secs_in_loop.add(aliases[sub.value.id])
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

        return used

    def test_no_unused_threshold_keys(self):
        used = self.referenced_thresholds()
        unused = [f'{sec}.{key}' for sec, items in LIMITS.items() for key in items if (sec, key) not in used]
        self.assertEqual(unused, [], 'config/thresholds.yaml 存在未被引用的门限键，请清理或补齐引用')
