"""Synthetic CH6 status and ROS1 header regressions. No ROS, network or real bags."""
import json
from pathlib import Path
import struct
from tempfile import TemporaryDirectory
from time import monotonic
import unittest
from unittest.mock import patch

import board_tasks
from recording_status import inspect_trip_bags, module_quality, recorder_snapshot


def write_index_header(path, index=4096):
    """Minimal on-disk header fixture. Only simulates the legacy index marker."""
    fields = [b'op=\x03', b'index_pos=' + struct.pack('<Q', index),
              b'conn_count=' + struct.pack('<I', 1), b'chunk_count=' + struct.pack('<I', 1)]
    block = b''.join(struct.pack('<I', len(k)) + k for k in fields)
    path.write_bytes(b'#ROSBAG V2.0\n' + struct.pack('<I', len(block)) + block + bytes(4200))


class RecordingStatusTest(unittest.TestCase):
    def setUp(self):
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.out = Path(tmp.name) / 'trip'
        self.out.mkdir()
        self.prefix = 'tether_test5'
        self.bag = self.out / 'tether_test5_000001.bag'
        self.report = self.bag.with_suffix('.recording_quality.json')
        self.session = dict(bag_dir=str(self.out), bag_prefix=self.prefix, recording=True, active_bag_path=str(self.bag))
        self.row = dict(topic='/Odometry', label='里程计', required=True, connected=True, hz=9.9,
                        expected_hz=5, received=105, written=104, state='ok', detail='正在写入')
        self.health = dict(schema_version=1, bag_dir=str(self.out), bag_prefix=self.prefix, recording=True,
                           bag_path=str(self.bag), duration_s=10.45, size_bytes=2712, free_bytes=3210,
                           topics=[self.row], state='ok', detail='正在录包', audit='writing')

    def check(self, previous=None, **health):
        return inspect_trip_bags(self.out, self.prefix, session_info=previous, health=health)

    def test_real_filename_does_not_prove_closed_and_latches_expire(self):
        write_index_header(self.bag, index=0)
        self.assertFalse(self.check()['sealed'])
        for health in [dict(rc_session=self.session), dict(rc_path='OPEN ' + str(self.bag))]:
            with self.subTest(health=health):
                r = self.check(**health)
                self.assertEqual(r['state'], 'recording')
                self.assertFalse(r['sealed'])
                self.assertFalse(r['paired'])
                self.assertEqual(self.check(r)['state'], 'recording')
                with patch('recording_status.time.monotonic', return_value=r['seenAt'] + 4):
                    self.assertEqual(self.check(r)['state'], 'warn')
        self.assertEqual(self.check(rc_path='CLOSED ' + str(self.bag))['state'], 'bad')
        write_index_header(self.bag, index=123456)
        self.assertFalse(self.check()['sealed'])

    def test_old_open_does_not_override_newer_idle_or_close(self):
        now = monotonic()
        write_index_header(self.bag)
        stale = dict(rc_path='OPEN ' + str(self.bag), rc_path_at=now-10, rc_session=self.session,
                     rc_session_at=now-10, rc_status='state=IDLE bags=1 last=- rc_valid=True healthy=True')
        self.assertTrue(self.check(**stale)['sealed'])
        failed = self.check(rc_path='CLOSE_FAILED ' + str(self.bag), rc_session=self.session)
        self.assertEqual(failed['state'], 'bad')
        self.assertFalse(self.check(failed)['paired'])
        self.assertTrue(self.check(rc_path='CLOSED ' + str(self.bag), rc_session=self.session)['sealed'])

    def test_session_scoping_pending_and_next_sequence(self):
        old = dict(self.session, bag_dir=str(self.out.parent), pending_bag_dir=str(self.out),
                   pending_bag_prefix=self.prefix, active_bag_path=str(self.out.parent / self.bag.name))
        waiting = self.check(rc_session=old)
        self.assertTrue(waiting['deferred'])
        self.assertFalse(waiting['sessionSwitched'])
        active = self.check(waiting, rc_session=self.session, rc_health=self.health)
        self.assertFalse(active['deferred'])
        self.assertTrue(active['sessionSwitched'])
        self.assertEqual(active['quality']['topics'][0]['received'], 105)
        self.assertTrue(active['quality']['topics'][0]['connected'])
        newer = self.out / 'tether_test5_000002.bag'
        newer.touch()
        fresh = self.check(active, rc_session=dict(self.session, active_bag_path=str(newer)),
                           rc_path='CLOSED ' + str(self.bag), rc_health=self.health)
        self.assertTrue(fresh['recording'])
        self.assertEqual(fresh['droneBag'], newer.name)
        self.assertNotIn('quality', fresh)

    def test_live_quality_and_publisher_connection_distinct_from_writes(self):
        clock = monotonic()
        self.bag.touch()
        self.row.update(state='bad', connected=True, hz=None, received=0, written=0, detail='暂无新消息')
        self.health.update(state='bad', detail='里程计接收异常')
        latest = dict(rc_session=(clock-8, self.session), rc_health=(clock, self.health))
        bad = self.check(**recorder_snapshot(latest, clock))
        self.assertEqual(bad['state'], 'bad')
        self.assertTrue(bad['recording'])
        self.assertIsNone(bad['quality']['topics'][0]['hz'])
        later = clock + 4
        latest['rc_status'] = (later, f'state=REC bags=1 last={self.bag} rc_valid=True healthy=True')
        with patch('recording_status.time.monotonic', return_value=later):
            late = self.check(**recorder_snapshot(latest, later))
            self.assertTrue(late['recording'])
            self.assertEqual(late['state'], 'warn')
            self.assertNotIn('quality', late)
        with patch('recording_status.time.monotonic', return_value=later+5):
            lost = self.check(**recorder_snapshot(latest, later+5))
            self.assertFalse(lost['recording'])
            self.assertFalse(lost['sealed'])

    def test_audit_waits_for_report_and_rejects_different_bag(self):
        write_index_header(self.bag)
        self.health.update(recording=False, audit='checking', state='pending')
        checking = self.check(rc_health=self.health, rc_path='CLOSED ' + str(self.bag))
        self.assertEqual(checking['state'], 'live')
        self.assertFalse(checking['paired'])
        report = dict(schema_version=1, bag_name=self.bag.name, bag_size=self.bag.stat().st_size,
                      bag_sha256='f'*64, state='warn', duration_s=30, detail='间隔异常',
                      topics=[dict(self.row, count=104, gap_s=.76),
                              dict(topic='/mavros/setpoint_raw/local', hz=5, count=100, gap_s=4.2,
                                   offboard=dict(windows=1, count=80, hz=38, gap_s=.09))])
        self.report.write_text(json.dumps(report))
        checked = self.check(checking)
        self.assertEqual(checked['state'], 'warn')
        self.assertEqual(checked['quality']['topics'][0]['count'], 104)
        self.assertEqual(checked['quality']['audit'], 'warn')
        target = checked['quality']['topics'][1]
        self.assertEqual((target['count'], target['hz'], target['gap_s']), (100, 38, .09))
        for mismatch in (dict(bag_size=1), dict(bag_name='other.bag'), dict(bag_sha256='')):
            self.report.write_text(json.dumps(dict(report, **mismatch)))
            self.assertEqual(self.check()['state'], 'bad')

    def test_module_view_marks_rolling_counters_even_after_close(self):
        result = module_quality(dict(self.health, audit='ok', recording=False))
        self.assertTrue(result['live'])
        self.assertTrue(result['topics'][0]['connected'])
        self.assertIsNone(module_quality(dict(self.health, schema_version=2)))

    def test_regular_session_must_belong_to_this_web_request(self):
        value = dict(id='a' * 32)
        with patch.object(board_tasks, 'NAV_OUT_ROOT', self.out.parent):
            self.assertIsNone(board_tasks.regular_recording(value, {'rc_session': self.session}))
            other = self.out.parent / '20260802_105533_test6-aaaaaaaa'
            other.mkdir()
            session = dict(bag_dir=str(other), bag_prefix='test6', recording=False)
            result = board_tasks.regular_recording(value, {'rc_session': session})
            self.assertTrue(result['recording']['sessionSwitched'])
            self.assertEqual(value['outDir'], str(other))


if __name__ == '__main__':
    unittest.main()
