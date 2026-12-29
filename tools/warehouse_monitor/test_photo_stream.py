"""两个真实独立进程和临时目录。仅采集帧为合成数据，绝不启动 ROS。"""
import json
import os
from pathlib import Path
import signal
import socket
import subprocess
from tempfile import TemporaryDirectory
import time
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import photo_stream as ps
from tools.uav.photo_trigger import PhotoTrigger


class StreamTest(unittest.TestCase):
    def setUp(self):
        temp = TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)
        self.s = ps.PhotoStream(self.root, [dict(name=f'A{i}', seconds=.5) for i in range(1, 12)])
        self.addCleanup(self.s.close)
        # Noetic 建立话题连接后，父进程的 socket 默认超时为 60 s。
        previous = socket.getdefaulttimeout()
        try:
            socket.setdefaulttimeout(60.)
            self.s.start(subprocess.DEVNULL, virtual=True)
            self.assertEqual(socket.getdefaulttimeout(), 60.)
        finally:
            socket.setdefaulttimeout(previous)
        self.wait(lambda: self.s.prepared or self.s.error)
        self.s.ready()
        self.assertEqual(os.fstat(self.s.fd).st_size, 8*ps.SLOT)
        self.t = PhotoTrigger(os.dup(self.s.fileno()))
        self.addCleanup(self.t.close)

    def wait(self, test):
        deadline = time.monotonic()+10
        while not test():
            if time.monotonic() > deadline:
                self.fail(self.s.progress())
            time.sleep(.01)

    def point(self, i, window=.5):
        error = self.t.point(i, f'A{i}', time.time_ns(), time.monotonic()+window)
        self.s.observe(dict(phase='POINT', index=i, point=f'A{i}', target=[i, 0, 1.], yaw_deg=30.,
                            **(dict(photo_error=error) if error else {})))
        self.s.observe(dict(phase='POINT_DONE', index=i, point=f'A{i}', actual=[i, 0., 1., 30.]))
        return error

    def done(self):
        self.s.stop_capture()
        self.wait(lambda: self.s.finish() is not None)
        doc = json.loads((self.root/'photos/manifest.json').read_text())
        self.assertEqual(self.s.finish(), doc['summary'])
        return doc

    def test_ros_timeout_workers_wait_between_requests_and_flight_never_blocks(self):
        self.assertFalse(os.get_blocking(self.t.channel.fileno()))
        self.assertEqual(self.t.channel.gettimeout(), 0.)
        time.sleep(.15)  # 预热完成后，两个进程都处于空闲等待状态。
        self.s.ready()
        self.t.probe(lambda: None, .5)
        time.sleep(.15)
        self.s.ready()
        self.assertIsNone(self.point(1))
        self.wait(lambda: self.s.progress()['saved']==1)
        self.assertEqual(self.done()['summary']['saved'], 1)

    def test_probe_checks_ground_without_saving_and_rejects_frozen_camera(self):
        self.t.probe(lambda: None, .5)
        self.assertFalse(list(self.s.folder.iterdir()))
        self.s.worker.send_signal(signal.SIGSTOP)
        checks = []
        with self.assertRaisesRegex(RuntimeError, '禁止发车'):
            self.t.probe(lambda: checks.append(1), .5)
        self.assertGreater(len(checks), 2)
        self.assertEqual(self.s.last, 0)

    def test_pressure_duplicate_expired_and_reuse(self):
        self.t.probe(lambda: None, .5)
        self.s.writer.send_signal(signal.SIGSTOP)
        for i in range(1, 9):
            self.assertIsNone(self.point(i))
            self.wait(lambda: self.s.progress()['pending']==i)
        self.point(8)
        self.assertIsNone(self.point(9))
        self.wait(lambda: self.s.progress()['missed']==1)
        self.assertEqual(self.s.progress()['used'], 8)
        self.assertIn('缓存已满', self.s.rows[8]['reason'])
        self.s.writer.send_signal(signal.SIGCONT)
        self.wait(lambda: self.s.progress()['saved']==8)
        self.point(10, window=-1.)
        self.point(11)
        self.wait(lambda: self.s.progress()['saved']==9)
        doc = self.done()
        self.assertEqual(doc['summary']['missed'], ['A9', 'A10'])
        self.assertEqual(doc['points'][10]['actual'], [11,0.,1.,30.])
        import cv2
        for i in [1,8,11]:
            im = cv2.imread(str(self.s.folder/f'{i:03d}_A{i}.png'), cv2.IMREAD_UNCHANGED)
            self.assertEqual(cv2.minMaxLoc(im)[:2], (i,i))

    def test_takeover_preserves_pending_and_closes_intake(self):
        self.t.probe(lambda: None, .5)
        self.s.writer.send_signal(signal.SIGSTOP)
        self.point(1)
        self.wait(lambda: self.s.progress()['pending']==1)
        self.s.stop_capture()
        self.s.writer.send_signal(signal.SIGCONT)
        doc = self.done()
        self.assertEqual(doc['summary']['saved'], 1)
        self.assertEqual(len(doc['summary']['not_reached']), 10)
        self.assertTrue(self.point(2))

    def test_capture_exit_reports_following_misses_in_flight(self):
        self.s.worker.kill()
        self.wait(lambda: not self.s.thread.is_alive())
        self.assertTrue(self.point(1))
        self.assertEqual(self.s.progress()['missed'], 1)
        self.assertEqual(self.done()['summary']['missed'], ['A1'])

    def test_writer_crash_preserves_saved_and_reports_pending(self):
        self.t.probe(lambda: None, .5)
        self.point(1)
        self.wait(lambda: self.s.progress()['saved']==1)
        self.s.writer.send_signal(signal.SIGSTOP)
        self.point(2)
        self.wait(lambda: self.s.progress()['pending']==1)
        self.s.writer.kill()
        self.wait(lambda: not self.s.thread.is_alive())
        self.assertTrue(self.point(3))
        result = self.done()['summary']
        self.assertEqual(result['saved'], 1)
        self.assertEqual(result['write_failed'], ['A2'])
        self.assertEqual(result['missed'], ['A3'])
        self.assertIn('写盘进程退出', result['error'])

    def test_space_floor_and_unreadable_disk(self):
        limit = ps.LIMITS['photos']['min_free_bytes']
        with patch.object(ps.shutil, 'disk_usage', return_value=SimpleNamespace(free=limit+100)):
            ps._space(self.root, 100)
            with self.assertRaisesRegex(OSError, '预留'):
                ps._space(self.root, 101)
        with patch.object(ps.shutil, 'disk_usage', side_effect=OSError('磁盘不可读')), self.assertRaises(OSError):
            ps._space(self.root, 1)

    def test_manifest_failure_does_not_mask_saved_count(self):
        self.t.probe(lambda: None, .5)
        self.point(1)
        self.wait(lambda: self.s.progress()['saved']==1)
        with patch.object(ps, 'write_file', side_effect=OSError('只读磁盘')):
            self.wait(lambda: self.s.finish() is not None)
        self.assertIn('只读磁盘', self.s.finish()['error'])
        self.assertEqual(self.s.finish()['saved'], 1)
