import tempfile
import unittest
from pathlib import Path

from orange_gates import SOURCE, DIGEST, LIMITS, load, snapshot, verify_digest
from orange_gates.events import WarnTracker, build_fault_summary, capture_node_warnings
from orange_gates.policy import (ERRORS, WARNS, INFOS, OFFLINE_METRICS, normalize_warn_code, review_level)


class LimitsTest(unittest.TestCase):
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

    def test_throttled_prints_preserve_event_counts(self):
        tracker = WarnTracker()
        self.assertTrue(tracker.record('F28', 'drift', 'ROUTE', .3))
        self.assertFalse(tracker.record('F28', 'drift', 'ROUTE', .1))
        self.assertEqual(tracker.summary()[0]['count'], 2)
        self.assertEqual(tracker.summary()[0]['peak'], .3)

    def test_review_partition(self):
        lengths = dict(A=18, D=29, F=32, G=24, J=18, L=25, M=29, O=8, P=26, S=27, X=21)
        ids = {f'{prefix}{i:02}' for prefix, n in lengths.items() for i in range(1, n + 1)}
        self.assertEqual(len(ids), 257)
        self.assertEqual([len(g) for g in (ERRORS, WARNS, INFOS)], [11, 5, 3])
        assigned = []
        for group, expected in ((ERRORS, 31), (WARNS, 63), (INFOS, 19)):
            entries = [(k, src) for k, values in group.items() for src in values[-1].split()]
            self.assertEqual(len(entries), expected)
            for code, source in entries:
                self.assertEqual(review_level(source), code)
                assigned.append(source)
        self.assertEqual(len(OFFLINE_METRICS), 25)
        assigned += list(OFFLINE_METRICS)
        self.assertEqual(len(assigned), len(set(assigned)))
        self.assertTrue(set(assigned) <= ids)
        self.assertEqual(sum(review_level(x) == 'DROP' for x in ids), 119)
        self.assertEqual(normalize_warn_code('D27'), ('W01', 'D27'))
        self.assertEqual(normalize_warn_code('W01'), ('W01', ''))

    def test_metrics_do_not_share_peak(self):
        t = WarnTracker()
        self.assertFalse(t.record('F25', 'offline'))
        self.assertFalse(t.record('P19', 'drop'))
        t.record('F19', 'first', metric='offset', actual=-.15, limit=.1, unit='m')
        t.record('W02', 'last', source='F19', metric='offset', actual=.13, limit=.1, unit='m')
        t.record('F19', 'heading', metric='offset', actual=12, limit=5, unit='deg')
        t.record('F19', 'other', metric='y', actual=.2, limit=.1, unit='m')
        a, b, c = t.summary()
        self.assertEqual((a['first_message'], a['last_message'], a['count']), ('first', 'last', 2))
        self.assertEqual((a['code'], a['source'], a['actual'], a['peak']), ('W02', 'F19', .13, .15))
        self.assertAlmostEqual(a['excess'], .05)
        self.assertEqual((b['excess'], c['peak']), (7, .2))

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
