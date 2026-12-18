"""Exercise offline discovery, fallback handling and a new profile with no application edits."""
import json
import os
import shutil
import subprocess
import sys
import unittest
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest.mock import patch

import numpy as np
from rosbags.rosbag1 import Writer
from rosbags.typesys import Stores, get_typestore

from scripts.rc_record import recording_registry as registry
from tools.bag_review import archive, coverage, extensions, sections
from tools.bag_review.model import Report


class CoverageTests(unittest.TestCase):
    def test_alternatives_partial_and_uncertain(self):
        values = coverage.evaluate({'/mavros/local_position/odom'}, {'@ulog'})
        self.assertEqual(values['position']['state'], 'partial')
        self.assertIn('/mavros/setpoint_raw/local', values['position']['missing'])
        self.assertEqual(values['px4']['state'], 'unknown')
        self.assertEqual(values['hold']['state'], 'unknown')
        self.assertEqual(values['response']['state'], 'unknown')
        self.assertEqual(values['tether_angle']['state'], 'missing')
        solo = coverage.evaluate({'/mavros/local_position/odom'})
        self.assertEqual(solo['response']['state'], 'missing')
        self.assertEqual(solo['hold']['state'], 'missing')

    def test_refused_estimate_and_invalid_spectrum_are_not_success(self):
        report = Report()
        report.metric('控制响应', '窗口', '连续窗口不足')
        report.plot('FAST-LIO 退化', '有效性', ['lio.valid'])
        report.add('lio.valid', [0], [0], '有效性')
        report.add('px4.x', [0], [1], '位置')
        report.plot('位置与速度', '位置', ['px4.x'])
        available = {'/fastlio/degeneracy', '/mavros/state', '/mavros/local_position/odom',
                     '/mavros/setpoint_raw/local'}
        result = coverage.results(report, ['position', 'velocity', 'lambda', 'response'], available, {})
        self.assertEqual(result['position']['state'], 'partial')
        for key in ('lambda', 'velocity', 'response'):
            self.assertEqual(result[key]['state'], 'missing')

    def test_no_decoding_during_preview(self):
        with TemporaryDirectory() as tmp:
            path = Path(tmp)/'flight.bag'
            store = get_typestore(Stores.ROS1_NOETIC)
            with Writer(path) as bag:
                c = bag.add_connection('/mavros/timesync_status', 'std_msgs/msg/String', typestore=store)
                bag.write(c, 500, b'invalid serialized message')
            (path.parent/'flight.ulg').write_bytes(b'no ULog')
            doc = dict(status='paired', files=[dict(name='flight.ulg', sha256='d'*64)])
            entry = archive.Entry('example', path.parent, doc, path, 'a'*64, 'example')
            with patch('rosbags.rosbag1.Reader.messages', side_effect=AssertionError), \
                    patch('pyulog.ULog', side_effect=AssertionError):
                pre = coverage.preview(entry)
            self.assertEqual(pre['sections']['px4']['state'], 'missing')
            self.assertIn('/mavros/timesync_status', pre['sections']['status']['missing'])

    def test_broken_module_isolated(self):
        r = Report()
        def fail(out, rows, spec):
            out.add('unfinished', [0], [1], '信号')
            raise ValueError('bad extension')
        with patch('tools.bag_review.extensions.tether_angle.analyze', fail):
            with self.assertRaises(ValueError):
                extensions.run(r, {}, 'tether_angle', sections.SPECS['tether_angle'])
        self.assertFalse(r.series or r.info or r.charts)

    def test_only_adding_yaml_registers_and_plots_a_new_topic(self):
        with TemporaryDirectory() as tmp:
            root = Path(tmp)
            # Simulate an independent checkout. Keep the real profile list and history unchanged.
            app = root/'tools/bag_review'
            profiles = root/'scripts/rc_record/profiles'
            shutil.copytree(Path(__file__).resolve().parents[1], app,
                            ignore=shutil.ignore_patterns('.venv', 'tests', '__pycache__', 'node_modules'))
            shutil.copytree(registry.PROFILES, profiles)
            shutil.copy(registry.__file__, profiles.parent)
            shutil.copy(app/'examples/tether_tension.yaml', profiles)
            (root/'scripts/flight_archive').mkdir()
            shutil.copy(archive.ROOT/'scripts/flight_archive/legacy.py', root/'scripts/flight_archive')
            shutil.copy(archive.ROOT/'scripts/flight_archive/pairing.py', root/'scripts/flight_archive')
            shutil.copy(archive.ROOT/'tools/lio_degeneracy_analysis.py', root/'tools')
            name = 'std_msgs/msg/Float32'
            store = get_typestore(Stores.ROS1_NOETIC)
            with Writer(root/'test.bag') as bag:
                c = bag.add_connection('/tether/tension', name, typestore=store)
                for i in range(20):
                    msg = store.types[name](float(i))
                    bag.write(c, 10**9 + i * 50000000, store.serialize_ros1(msg, name))
            script = """
import json
from pathlib import Path
from scripts.rc_record import recording_registry as reg
from tools.bag_review import analysis, archive, sections, server
key = 'tether_tension'
assert key in sections.ALL and key in server.page_html()
assert '/tether/tension' in reg.recording_topics([key])
assert reg.quality_rules('tether_test5')['/tether/tension']['required']
assert not reg.quality_rules('handheld')['/tether/tension']['required']
report = analysis.analyze(archive.prepare({}, path=Path('test.bag'), sections=[key]))
assert report.meta['coverage'][key]['state'] == 'ready'
assert [c['title'] for c in report.charts] == ['实测张力']
print(json.dumps([reg.FINGERPRINT, sections.ANALYSIS_HASH, report.series['tether_tension.0.data'][1].tolist()]))
"""
            out = subprocess.check_output([sys.executable, '-B', '-c', script], cwd=root,
                                          env=dict(os.environ, PYTHONPATH=str(root)))
            fingerprint, review_hash, values = json.loads(out)
            self.assertNotEqual(fingerprint, registry.FINGERPRINT)
            self.assertNotEqual(review_hash, sections.ANALYSIS_HASH)
            np.testing.assert_allclose(values, np.arange(20))
