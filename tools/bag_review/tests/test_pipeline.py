"""Exercise real ROS1 files without a ROS installation or a mounted experiment archive."""
import json
import unittest
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest.mock import patch

import numpy as np
from rosbags.rosbag1 import Writer
from rosbags.typesys import Stores, get_typestore

from scripts.flight_archive.pairing import describe
from scripts.rc_record.recording_audit import finalize
from tools.bag_review.analysis import analyze, recording_summary
from tools.bag_review.archive import catalog, prepare
from tools.bag_review.cache import Cache
from tools.bag_review.server import export_html


class FileTests(unittest.TestCase):
    def setUp(self):
        folder = TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.folder = Path(folder.name)
        self.bag = self.folder / 'demo.bag'
        self.store = get_typestore(Stores.ROS1_NOETIC)

    def test_verified_audit_and_configuration_survive_report_generation(self):
        folder = self.folder/'log'/'2026-12-11'/'230435_demo'
        folder.mkdir(parents=True)
        bag = folder/'demo.bag'
        with Writer(bag) as writer:
            c = writer.add_connection('/other', 'std_msgs/msg/String', typestore=self.store)
            writer.write(c, 10**9, b'\0\0\0\0')
        finalize(dict(path=str(bag), prefix='demo'), dict(closed_ns=2*10**9, counts={'/other': 1}),
                 dict(opened_ns=10**9, board_git_dirty=True, board_git_commit='c'*40, notes=[]))
        files = [dict(describe(f), name=f.name) for f in folder.iterdir()]
        (folder/'manifest.json').write_text(json.dumps(dict(files=files)))
        index = catalog(self.folder)
        report = analyze(prepare(index, path=bag, name='re-upload.bag', sections=['position']))
        self.assertTrue(report.meta['dirty'])
        self.assertEqual(report.meta['commit'], 'c'*12)
        self.assertEqual(report.recording_quality['state'], 'bad')
        self.assertTrue(any('录包检查' in note for note in report.warnings))
        self.assertTrue(any(x['topic'] == '/fastlio/degeneracy' for x in report.recording_quality['topics']))

    def test_setpoint_frequency_in_report_matches_the_audited_window(self):
        quality = dict(state='ok', topics=[dict(required=True, count=100, hz=10., gap_s=3.,
                                                 offboard=dict(windows=1, hz=50., gap_s=.02))])
        row = recording_summary(quality)['topics'][0]
        self.assertEqual((row['count'], row['hz'], row['gap_s']), (100, 50., .02))

    def test_prioritize_header_report_clock_regression_and_skip_unknown_data(self):
        cls = self.store.types
        name = 'geometry_msgs/msg/PoseStamped'
        with Writer(self.bag) as writer:
            conn = writer.add_connection('/mavros/local_position/pose', name, typestore=self.store)
            unused = writer.add_connection('/cloud', 'std_msgs/msg/String', typestore=self.store)
            writer.write(unused, 10**9, b'')
            for i, stamp in enumerate((0, 3, 2, 3)):
                header = cls['std_msgs/msg/Header'](i, cls['builtin_interfaces/msg/Time'](stamp, 0), 'px4_map')
                point = cls['geometry_msgs/msg/Point'](float(i), 0., 1.)
                q = cls['geometry_msgs/msg/Quaternion'](0., 0., 0., 1.)
                msg = cls[name](header, cls['geometry_msgs/msg/Pose'](point, q))
                writer.write(conn, (1+i)*10**9, self.store.serialize_ros1(msg, name))
        raw = self.bag.read_bytes()
        report = analyze(prepare({}, path=self.bag, name='日常记录.bag'))
        t, x = report.series['px4.x']
        np.testing.assert_array_equal(t, [0, 1, 2])
        np.testing.assert_array_equal(x, [0, 2, 3])
        self.assertNotIn('err.x', report.series)
        self.assertEqual(next(d for d in report.topics if d['decoded'])['back'], 1)
        self.assertEqual(raw, self.bag.read_bytes())
        cache = Cache(self.folder/'cache')
        cache.put('f'*64, report)
        html = export_html(cache, ['f'*64])
        self.assertIn(b'window.SNAPSHOT=[', html)
        self.assertNotIn(b'<script defer src=', html)
        self.assertNotIn(b'href="/style.css"', html)

    def test_empty_whitelist_never_visits_all_messages(self):
        with Writer(self.bag) as writer:
            c = writer.add_connection('/unrelated', 'std_msgs/msg/String', typestore=self.store)
            writer.write(c, 10**9, b'')
        with patch('tools.bag_review.analysis.AnyReader.messages', side_effect=AssertionError):
            report = analyze(prepare({}, path=self.bag, name=self.bag.name))
        self.assertEqual(len(report.topics), 1)
        self.assertFalse(report.topics[0]['decoded'])
        self.assertFalse(report.charts)

    def test_reject_malformed_bag(self):
        self.bag.write_bytes(b'not a rosbag')
        with self.assertRaisesRegex(ValueError, 'ROS1'):
            analyze(prepare({}, path=self.bag, name=self.bag.name))
