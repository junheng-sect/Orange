"""Small offline fixtures for manifest matching, integrity, clocks and cached reports."""
import base64
import gzip
import hashlib
import json
import unittest
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest.mock import patch

import numpy as np

from tools.bag_review import archive, cache
from tools.bag_review.model import Report


def write(path, value):
    path.parent.mkdir(parents=True, exist_ok=True)
    content = value if isinstance(value, bytes) else json.dumps(value).encode()
    path.write_bytes(content)
    return dict(name=path.name, size=len(content), sha256=hashlib.sha256(content).hexdigest())


class ArchiveTest(unittest.TestCase):
    def setUp(self):
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name).resolve()
        self.logs = self.root / 'log'
        self.run = '2026-01-01/120000_demo'
        self.folder = self.logs / self.run
        self.bag = self.folder / 'flight.bag'
        self.manifest = self.folder / 'manifest.json'
        self.primary = write(self.bag, b'flight-1')
        self.car = write(self.folder / 'car_m65.bag', b'car-1')
        self.doc = dict(
            status='paired', pairing=dict(ulog='px4.ulg'),
            car_pairing=dict(method='paired', name='car_m65.bag', recorder_session='session-1',
                             board_minus_car_offset_s=1.125, source_sha256_matches=True),
            files=[self.primary, self.car, write(self.folder / 'px4.ulg', b'px4-1'),
                   write(self.folder / 'flight_demo.json', dict(end='SUCCEEDED')),
                   write(self.folder / 'goal_demo.json', dict(legs=[])),
                   write(self.folder / 'car_m65_meta.json', dict(session_id='session-1', sha256=self.car['sha256']))])
        write(self.manifest, self.doc)

    def prepare(self, **kwargs):
        return archive.prepare(archive.catalog(self.root), run=self.run, **kwargs)

    def test_recording_sidecars_must_bind_to_this_bag_even_after_upload_rename(self):
        info = dict(schema_version=1, bag_name='flight.bag', bag_sha256=self.primary['sha256'],
                    bag_size=self.primary['size'])
        self.doc['files'] += [
            write(self.folder/'flight.recording_quality.json', dict(info, state='bad', topics=[])),
            write(self.folder/'flight.experiment_config.json', dict(info, bag_sha256='0'*64))]
        write(self.manifest, self.doc)
        data = archive.prepare(archive.catalog(self.root), path=self.bag, name='rename.bag')
        self.assertEqual(data.extras['recording_quality']['state'], 'bad')
        self.assertNotIn('experiment_config', data.extras)
        self.assertIn('主包不匹配', data.notes[0])
        self.assertNotIn('recording_quality', self.prepare(solo=True).extras)
        (self.folder/'flight.recording_quality.json').write_bytes(b'{}')
        self.assertNotIn('recording_quality', self.prepare().extras)

    def test_legacy_bag_reference_is_relative_to_log(self):
        path = 'orange/test_data/mapping/flight.bag'
        original = self.logs / path
        ref = write(original, b'old-recording')
        self.doc['bag_reference'] = dict(ref, base='Log analysis/log', path=path)
        self.doc['files'].remove(self.primary)
        write(self.manifest, self.doc)
        data = self.prepare()
        self.assertEqual(data.bag, original)
        self.assertEqual(data.sha, ref['sha256'])
        self.assertEqual(data.extras['ulog'], self.folder / 'px4.ulg')
        original.write_bytes(b'unexpected')
        with self.assertRaisesRegex(ValueError, 'SHA-256'):
            self.prepare()

    def test_automatic_match_by_content_not_name_and_solo_mode(self):
        index = archive.catalog(self.root)
        upload = self.root / 'renamed.bag'
        write(upload, self.bag.read_bytes())
        data = archive.prepare(index, path=upload, name=upload.name)
        self.assertEqual(data.run, self.run)
        self.assertEqual(data.extras['flight']['end'], 'SUCCEEDED')
        self.assertEqual(set(data.extras), {'flight', 'goal', 'ulog', 'car', 'car_meta'})
        solo = archive.prepare(index, path=upload, name=upload.name, solo=True)
        self.assertFalse(solo.extras)
        self.assertNotEqual(data.cache_key('1'), solo.cache_key('1'))
        self.assertNotEqual(data.cache_key('1'), data.cache_key('2'))
        write(upload, b'different')
        other = archive.prepare(index, path=upload, name=self.bag.name)
        self.assertFalse(other.run)
        self.assertFalse(other.extras)
        self.assertNotEqual(solo.cache_key('1'), other.cache_key('1'))

    def test_ambiguous_matches_do_not_pick_an_arbitrary_experiment(self):
        other = self.logs / '2026-01-02/120000_demo'
        spec = write(other / self.bag.name, self.bag.read_bytes())
        write(other / 'manifest.json', dict(files=[spec]))
        index = archive.catalog(self.root)
        self.assertEqual(len(index), 2)
        upload = archive.prepare(index, path=self.bag, name=self.bag.name)
        self.assertFalse(upload.run)
        self.assertFalse(upload.extras)
        self.assertTrue(upload.notes)
        self.assertIn('flight', archive.prepare(index, run=self.run).extras)

    def test_corrupt_or_ambiguous_optional_files_are_skipped(self):
        before = self.prepare().cache_key('v')
        (self.folder / 'px4.ulg').write_bytes(b'px4-2')
        self.doc['files'].append(write(self.folder / 'flight_other.json', {}))
        write(self.manifest, self.doc)
        data = self.prepare()
        self.assertNotIn('ulog', data.extras)
        self.assertNotIn('flight', data.extras)
        self.assertIn('goal', data.extras)
        self.assertTrue(any('SHA-256' in n for n in data.notes))
        self.assertNotEqual(data.cache_key('v'), before)
        self.bag.write_bytes(b'flight-2')
        with self.assertRaisesRegex(ValueError, 'SHA-256'):
            self.prepare()

    def test_unpaired_ulog_is_never_loaded(self):
        self.doc['status'] = 'pending_ulog'
        write(self.manifest, self.doc)
        data = self.prepare()
        self.assertNotIn('ulog', data.extras)
        self.assertEqual(archive.align(data), (None, 1_125_000_000))

    def test_reject_path_escape_and_symlink_targets(self):
        outside = self.root / 'unrelated.bag'
        spec = write(outside, b'outside')
        (self.logs / 'linked.bag').symlink_to(outside)
        for path in ['../unrelated.bag', 'linked.bag', str(outside), str(self.bag)]:
            with self.subTest(path=path):
                self.doc['bag_reference'] = dict(spec, path=path)
                write(self.manifest, self.doc)
                self.assertNotIn(self.run, archive.catalog(self.root))
        del self.doc['bag_reference']
        write(self.manifest, self.doc)
        link = self.folder / 'flight_demo.json'
        link.rename(self.root / 'original.json')
        link.symlink_to(self.root / 'original.json')
        data = self.prepare()
        self.assertNotIn('flight', data.extras)
        self.assertTrue(any('越界' in n for n in data.notes))
        self.assertIn('goal', data.extras)

    def test_replay_selected_explicitly_and_bound_to_both_hashes(self):
        folder = self.root / 'outputs' / '2026-01-03' / 'replay'
        source = write(folder / 'raw.bag', b'raw')
        diag = write(folder / 'diag.bag', b'diagnostics')
        sample = dict(label='回放', source_sha256=source['sha256'], source_copy=source['name'],
                      diagnostic_bag=diag['name'], diagnostic_sha256=diag['sha256'])
        write(folder / 'manifest.json', dict(samples=[sample]))
        index = archive.catalog(self.root)
        raw = next(k for k in index if k.startswith('raw/'))
        replay = next(k for k in index if k.startswith('replay/'))
        auto = archive.prepare(index, run=raw)
        self.assertEqual([x['run'] for x in auto.choices], [replay])
        self.assertNotIn('replay', auto.extras)
        data = archive.prepare(index, run=raw, replay=replay)
        self.assertEqual(data.extras['replay'], folder / 'diag.bag')
        self.assertNotEqual(auto.cache_key('v'), data.cache_key('v'))
        with self.assertRaisesRegex(ValueError, 'SHA-256'):
            archive.prepare(index, run=self.run, replay=replay)
        write(folder / 'diag.bag', b'other')
        with self.assertRaisesRegex(ValueError, 'SHA-256'):
            archive.prepare(index, run=raw, replay=replay)

    def test_ulog_verifies_timesync_and_overlapping_window(self):
        window = dict(start_ns=100_000_000_000, end_ns=110_000_000_000, offset_ns=50_000_000_000,
                      timesync_samples=8)
        match = dict(matches=True, start_delta_s=.1, end_delta_s=-.1)
        with patch.object(archive, 'bag_window', return_value=window), patch.object(
                archive, 'verify_pair', return_value=match):
            data = self.prepare()
            self.assertEqual(archive.align(data), (window['offset_ns'], 1_125_000_000))
            self.assertEqual(data.extras['sync']['offset_ns'], str(window['offset_ns']))
            match['matches'] = False
            mismatch = self.prepare()
            self.assertIsNone(archive.align(mismatch)[0])
            self.assertNotIn('ulog', mismatch.extras)
            self.doc['pairing'].update(matches=True, method='position_trace_kdtree_and_mavros_timesync')
            write(self.manifest, self.doc)
            self.assertEqual(archive.align(self.prepare())[0], window['offset_ns'])
            match['start_delta_s'] = 12
            self.assertIsNone(archive.align(self.prepare())[0])
            match['start_delta_s'] = .1
            window['offset_ns'] = None
            self.assertIsNone(archive.align(self.prepare())[0])

    def test_car_session_clock_or_hash_mismatch(self):
        for override in [dict(recorder_session='session-2'), dict(source_sha256_matches=False),
                         dict(board_minus_car_offset_s=None), dict(board_minus_car_offset_s=True)]:
            with self.subTest(override=override):
                data = self.prepare()
                data.extras.pop('ulog')
                data.doc['car_pairing'].update(override)
                self.assertEqual(archive.align(data), (None, None))
                self.assertNotIn('car', data.extras)
                self.assertTrue(data.notes)
        for session, sha in [(None, self.car['sha256']), ('session-1', '0' * 64)]:
            with self.subTest(session=session, sha=sha):
                data = self.prepare()
                data.extras.pop('ulog')
                data.doc['car_pairing']['recorder_session'] = session
                data.extras['car_meta'].update(session_id=session, sha256=sha)
                self.assertEqual(archive.align(data), (None, None))
                self.assertNotIn('car', data.extras)


class CacheTest(unittest.TestCase):
    def setUp(self):
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.cache = cache.Cache(Path(tmp.name) / 'history')
        self.key = 'a' * 64
        self.report = Report(1_800_000_000_000_000_001, 12.5)
        self.report.meta = dict(name='实验.bag', mission='测试任务', version='1')
        self.report.add('a', [0., .1, .2], [.3, np.nan, .7], '测量值', 'm')
        self.report.add('b', [0., .1, .2], [1., 2., 3.], '目标值', 'm', step=True)
        self.report.plot('测试', '位置', ['a', 'b'])
        self.report.metric('测试', '最大误差', np.float64(np.inf), 'm')

    def test_npz_browser_payload_and_sqlite_round_trip(self):
        self.cache.put(self.key, self.report)
        reopened = cache.Cache(self.cache.root)
        history = reopened.history()
        self.assertEqual(len(history), 1)
        self.assertEqual(history[0]['name'], '实验.bag')
        self.assertEqual(history[0]['charts'], 1)
        self.assertTrue(reopened.touch(self.key))
        path = reopened.path(self.key)
        with np.load(path, allow_pickle=False) as packed:
            self.assertFalse(any(packed[k].dtype.hasobject for k in packed.files))
        meta = json.loads(gzip.decompress(cache.wire(path)))
        self.assertEqual(meta['start_ns'], str(self.report.start_ns))
        self.assertEqual(meta['series']['a'][0], meta['series']['b'][0])
        self.assertEqual(len(meta['arrays']), 3)
        self.assertIsNone(meta['metrics'][0]['value'])
        self.assertTrue(meta['info']['b']['step'])
        for key, values in self.report.series.items():
            for ref, expected in zip(meta['series'][key], values):
                restored = np.frombuffer(base64.b64decode(meta['arrays'][ref]), dtype='<f8')
                np.testing.assert_equal(restored, expected)

    def test_history_touch_order_replacement_and_deletion(self):
        other = 'b' * 64
        with patch.object(cache.time, 'time', side_effect=[1., 2., 3., 4.]):
            self.cache.put(self.key, self.report)
            self.cache.put(self.key, self.report)
            self.cache.put(other, self.report)
            self.assertEqual([x['id'] for x in self.cache.history()], [other, self.key])
            self.assertTrue(self.cache.touch(self.key))
            self.assertEqual([x['id'] for x in self.cache.history()], [self.key, other])
        self.cache.delete(self.key)
        self.assertFalse(self.cache.path(self.key).exists())
        self.assertFalse(self.cache.touch(self.key))
        self.cache.path(other).unlink()
        self.assertFalse(self.cache.history())

    def test_invalid_identifier_is_never_used_as_a_path(self):
        for key in ['', '../file', 'a' * 63, '/' + 'a' * 63, 'z' * 64]:
            with self.subTest(key=key), self.assertRaises(ValueError):
                self.cache.path(key)


if __name__ == '__main__':
    unittest.main()
