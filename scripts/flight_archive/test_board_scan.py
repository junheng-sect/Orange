"""Offline contracts for the script passed to python3 -B -c on the board."""
import hashlib
import json
import os
from pathlib import Path
import struct
import subprocess
import sys
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

from scripts.flight_archive import board_scan


def _u32(n):
    return struct.pack('<I', n)


def _field(data):
    return _u32(len(data)) + data


def _record(op, data=b'', **fields):
    head = _field(b'op=' + bytes([op]))
    head += b''.join(_field(k.encode() + b'=' + value) for k, value in fields.items())
    return _field(head) + _field(data)


def _bag(path, sealed=True):
    """An index-only fixture with two chunks written out of time order."""
    magic = b'#ROSBAG V2.0\n'
    def header(at):
        return _record(3, index_pos=struct.pack('<Q', at), conn_count=_u32(1), chunk_count=_u32(2))
    body = b'not decoded by inventory'
    pos = len(magic) + len(header(0))
    index = _record(7, conn=_u32(0))
    for n, (first, last) in enumerate(((15, 17), (10, 11))):
        index += _record(6, struct.pack('<II', 0, 2), ver=_u32(1), count=_u32(1),
                         chunk_pos=struct.pack('<Q', pos + n), start_time=struct.pack('<II', first, 7),
                         end_time=struct.pack('<II', last, 23))
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_bytes(magic + header(pos + len(body) if sealed else 0) + body + index)
    return path


def _item(path):
    return dict(name=path.name, size=path.stat().st_size,
                source=str(path), sha256=hashlib.sha256(path.read_bytes()).hexdigest())


def _json(path, **values):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(values))
    return path


class ScanTest(unittest.TestCase):
    def setUp(self):
        location = TemporaryDirectory()
        self.addCleanup(location.cleanup)
        self.home = Path(location.name).resolve()
        self.root = self.home / 'test_data'
        self.folder = self.root / 'nav_test/another_day_task_abcdef01'
        self.bag = _bag(self.folder / 'task_000001.bag')

    def describe(self, path=None, raw=False):
        return board_scan.handle(dict(op='describe', key=str((path or self.bag).relative_to(self.root)),
                                      raw=raw), self.root)

    def test_standalone_scan_no_ros_or_recorder_state_needed(self):
        second = _bag(self.folder / 'task_000002.bag')
        _bag(self.folder / 'ugv_m65_000001.bag')
        _bag(self.folder / '.ugv_m65_000002.bag.part.bag')
        _bag(self.folder / 'temp.tmp.bag')
        _bag(self.root / 'bags/any_000003.bag', sealed=False)
        (self.folder / 'truncated.bag').write_bytes(self.bag.read_bytes()[:-1])
        (self.folder / 'task_000003.bag.active').touch()
        source = Path(board_scan.__file__).read_text()
        response = subprocess.check_output([sys.executable, '-B', '-S', '-c', source, '{"op":"scan"}'],
                                           env=dict(os.environ, HOME=str(self.home)), text=True)
        doc = json.loads(response)
        self.assertEqual(doc['home'], str(self.home))
        rows = {Path(r['key']).name: r for r in doc['rows']}
        self.assertEqual(set(rows), {self.bag.name, second.name, 'truncated.bag', 'any_000003.bag'})
        self.assertTrue(rows['truncated.bag']['error'])
        self.assertIn('未封包', rows['any_000003.bag']['error'])
        for path in (self.bag, second):
            row = rows[path.name]
            self.assertEqual((row['start_ns'], row['end_ns']), (10000000007, 17000000024))
            self.assertEqual((row['error'], row['size']), ('', path.stat().st_size))

    def test_mapping_only_include_raw_explicitly(self):
        rc = _bag(self.root / 'mapping/test_rc_000077.bag')
        raw = _bag(self.root / 'mapping/test_raw_000077.bag')
        _bag(self.root / 'mapping/test_raw_000078.bag')
        rows = board_scan.handle(dict(op='scan'), self.root)['rows']
        self.assertEqual(len(rows), 2)
        self.assertEqual(sum(r['raw'] for r in rows), raw.stat().st_size)
        self.assertEqual(self.describe(rc)['files'], [_item(rc)])
        self.assertEqual(self.describe(rc, True)['files'],
                         [_item(rc), dict(_item(raw), name='raw/' + raw.name)])
        with self.assertRaises(ValueError):
            self.describe(raw)

    def test_reject_links_and_out_of_scope_sources(self):
        (self.folder / 'link.bag').symlink_to(self.bag)
        (self.folder / 'nav_test.log').symlink_to(self.bag)
        (self.root / 'bags').symlink_to(self.folder)
        self.assertEqual(len(board_scan.handle(dict(op='scan'), self.root)['rows']), 1)
        self.assertEqual(self.describe()['files'], [_item(self.bag)])
        for key in ('bags/' + self.bag.name, str(self.bag), 'nav_test/../a.bag', 'mapping/a.bag',
                    'bags/ugv_m65_000001.bag', str((self.folder / 'link.bag').relative_to(self.root))):
            with self.subTest(key=key), self.assertRaises(ValueError):
                board_scan.handle(dict(op='describe', key=key), self.root)

    def test_reject_primary_changed_during_hash(self):
        digest = board_scan._digest
        def change(stream, size):
            item = digest(stream, size)
            with self.bag.open('ab') as f:
                f.write(b'x')
            return item
        with patch.object(board_scan, '_digest', change), self.assertRaisesRegex(ValueError, '变化'):
            self.describe()

    def test_only_bound_metadata_and_unique_overlapping_mission(self):
        main = _item(self.bag)
        audit = dict(schema_version=1, bag_name=main['name'], bag_sha256=main['sha256'], bag_size=main['size'])
        config = _json(self.bag.with_suffix('.experiment_config.json'), **audit, parameters={})
        check = _json(self.bag.with_suffix('.recording_quality.json'), **audit, state='warn', topics=[])
        flight = _json(self.folder / 'flight_task_a.json', test='task', start_wall=5, end_wall=14)
        goal = _json(self.folder / 'goal_task_a.json', test='task')
        _json(self.folder / 'flight_task_b.json', test='task', start_wall=30, end_wall=31)
        _json(self.folder / 'flight_task_c.json', test='other', start_wall=8, end_wall=14)
        log = self.folder / 'nav_test.log'
        log.write_text('test')
        cache = self.home / '.cache/warehouse-monitor/board-tasks/previous-boot'
        identity = 'abcdef01' * 4
        receipt = _json(cache / (identity + '.json'), id=identity, outDir=str(self.folder),
                        bagPrefix='task', expectUgvBag=False)
        doc = self.describe()
        self.assertIs(doc['expect_ugv'], False)
        self.assertEqual(doc['board_task_dir'], str(self.folder))
        self.assertCountEqual(doc['files'], [main, _item(config), _item(check), _item(flight), _item(goal),
                                             _item(log), dict(_item(receipt), name='diagnostics/' + receipt.name)])
        _json(check, **dict(audit, bag_sha256='0' * 64), state='ok', topics=[])
        _json(self.folder / 'flight_task_d.json', test='task', start_wall=10, end_wall=11)
        result = self.describe()
        names = [i['name'] for i in result['files']]
        self.assertTrue(result['notes'])
        for path in (flight, goal, check):
            self.assertNotIn(path.name, names)

    def inspection(self):
        control = self.folder / 'uav.yaml'
        control.write_text('max_vel: 0.50\npress_policy: standard\n')
        task = dict(name='双廊巡检', version='1.3.2', id='D07',
                    stations=[dict(id='S1', targets=[dict(id=i) for i in range(406)])])
        imported = self.folder / 'import_task.json'
        imported.write_text(json.dumps(task, ensure_ascii=False, indent=2))
        digest = hashlib.sha256(json.dumps(task, sort_keys=True, separators=(',', ':')).encode()).hexdigest()
        flight = _json(self.folder / 'flight_task.json', test='task', request_id='abcdef01'*4,
                       start_wall=5, end_wall=18, import_digest=digest)
        return flight, control, imported

    def test_standalone_inspection_collects_control_and_canonical_task(self):
        flight, control, imported = self.inspection()
        request = json.dumps(dict(op='describe', key=str(self.bag.relative_to(self.root))))
        source = Path(board_scan.__file__).read_text()
        response = subprocess.check_output([sys.executable, '-B', '-S', '-c', source, request],
                                           env=dict(os.environ, HOME=str(self.home)), text=True)
        self.assertCountEqual(json.loads(response)['files'],
                              [_item(self.bag), _item(flight), _item(control), _item(imported)])
        # 原生任务未导入签名文件，不取同目录的遗留文件。
        _json(flight, test='task', start_wall=5, end_wall=18)
        self.assertCountEqual(self.describe()['files'], [_item(self.bag), _item(flight), _item(control)])

    def test_inspection_rejects_stale_index_and_ambiguous_control(self):
        flight, control, imported = self.inspection()
        run = '1970-01-01/080010_task_000001'
        index = self.root / 'video_exports/runs' / run / 'manifest.json'
        _json(imported, id='D06')
        _json(index, run_id=run, files=[_item(self.bag), _item(control), _item(imported)])
        other = _json(self.folder / 'flight_other.json', test='other', start_wall=21, end_wall=22)
        result = self.describe()
        self.assertCountEqual(result['files'], [_item(self.bag), _item(flight)])
        self.assertIn('uav.yaml', ' '.join(result['notes']))
        self.assertIn('任务指纹', ' '.join(result['notes']))
        _json(other, test='task', start_wall=10, end_wall=16)
        self.assertEqual(self.describe()['files'], [_item(self.bag)])

    def test_bad_inspection_files_are_optional(self):
        flight, control, imported = self.inspection()
        imported.write_text('{"id":"D06",' + imported.read_text()[1:])
        for data in (b'', b'max_vel: \x00', b'x: ' + b'0' * 1024**2):
            control.write_bytes(data)
            result = self.describe()
            self.assertCountEqual(result['files'], [_item(self.bag), _item(flight)])
            self.assertIn('重复字段', ' '.join(result['notes']))
        control.unlink()
        control.symlink_to(flight)
        imported.unlink()
        self.assertCountEqual(self.describe()['files'], [_item(self.bag), _item(flight)])

    def test_inspection_requires_consistent_trip_identity(self):
        flight, _, _ = self.inspection()
        record = json.loads(flight.read_text())
        record['request_id'] = '12345678'*4
        _json(flight, **record)
        self.assertCountEqual(self.describe()['files'], [_item(self.bag), _item(flight)])

    def test_verify_m65_and_ignore_wrong_segment_or_failed_return(self):
        ugv = _bag(self.folder / 'ugv_m65_000001.bag')
        _bag(self.folder / 'ugv_m65_000002.bag')
        meta = _json(self.folder / 'ugv_m65_000001_meta.json', pulled=True, bag_name=ugv.name,
                     size_bytes=ugv.stat().st_size, sha256=_item(ugv)['sha256'], session_id='session')
        doc = self.describe()
        self.assertIs(doc['expect_ugv'], True)
        self.assertCountEqual(doc['files'], [_item(self.bag), _item(ugv), _item(meta)])
        _json(meta, pulled=True, sha256='0' * 64)
        doc = self.describe()
        self.assertIs(doc['expect_ugv'], True)
        self.assertEqual(doc['files'], [_item(self.bag)])
        self.assertIn('M65', doc['notes'][0])

    def test_ended_flight_prevents_reusing_stale_goal_on_next_segment(self):
        _json(self.folder / 'flight_task_first.json', test='task', start_wall=2, end_wall=8)
        _json(self.folder / 'goal_task_first.json', test='task', start_wall=2, end='RUNNING')
        self.assertEqual(self.describe()['files'], [_item(self.bag)])

    def test_preserve_sealed_snapshot_and_isolate_invalid_export(self):
        run = '1970-01-01/080010_task_000001'
        log = self.folder / 'nav_test.log'
        log.write_text('current')
        saved = self.folder / 'archive_diagnostics' / log.name
        saved.parent.mkdir()
        saved.write_text('archived snapshot')
        index = self.root / 'video_exports/runs' / run / 'manifest.json'
        _json(index, run_id=run, files=[_item(self.bag), _item(saved)], video=dict(complete=True))
        doc = self.describe()
        self.assertTrue(doc['video']['complete'])
        self.assertEqual(doc['files'], [_item(self.bag), _item(saved)])
        _json(index, run_id=run, files=[_item(self.bag)], video=dict(duration=float('nan')))
        doc = self.describe()
        self.assertEqual(doc['files'], [_item(self.bag), _item(log)])
        self.assertNotIn('video', doc)
        self.assertTrue(doc['notes'])

    def test_export_index_bound_to_primary_with_partial_video(self):
        run = '1970-01-01/080010_task_000001'
        video = self.folder / 'task_000001_frames.csv'
        video.write_bytes(b'frame')
        outside = self.home / 'unrelated.log'
        outside.write_bytes(b'outside')
        index = self.root / 'video_exports/runs' / run / 'manifest.json'
        _json(index, run_id=run, files=[_item(self.bag), _item(video), _item(outside)], video=dict(complete=True))
        dest = self.root / 'ulog_exports/runs' / run
        dest.mkdir(parents=True)
        ulog = dest / 'previous.ulg'
        ulog.write_bytes(b'ULog')
        _json(dest / 'manifest.json', run_id=run, files=[_item(self.bag), _item(ulog)])
        doc = self.describe()
        self.assertCountEqual(doc['files'], [_item(self.bag), _item(video), _item(ulog)])
        self.assertFalse(doc['video']['complete'])
        _json(index, run_id=run, files=[dict(_item(self.bag), sha256='0' * 64), _item(video)])
        self.assertNotIn(_item(video), self.describe()['files'])


if __name__ == '__main__':
    unittest.main()
