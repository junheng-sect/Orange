"""独立验证逐点时间窗口、缓存提交及地面保存，不连接 ROS 或相机。"""
import json
import os
from pathlib import Path
from tempfile import TemporaryDirectory, TemporaryFile
import time
from types import SimpleNamespace as NS
import unittest
from unittest.mock import Mock, patch

import point_photos as pp


class Photos(unittest.TestCase):
    def setUp(self):
        folder, cache = TemporaryDirectory(), TemporaryFile()
        self.addCleanup(folder.cleanup)
        self.addCleanup(cache.close)
        self.trip = pp.PhotoTrip(Path(folder.name), [dict(name=n) for n in ('R29-02','R29-03','R28-03')])
        self.fd = self.trip.fd = cache.fileno()
        cache.truncate(pp.SLOT * 3)
        self.start = time.time_ns()
        self.deadline = time.monotonic() + 1.
        self.image = NS(width=pp.WIDTH, height=pp.HEIGHT, encoding='mono8', step=pp.WIDTH,
                        data=bytes(pp.PIXELS), header=NS(stamp=NS(to_nsec=lambda:self.start)))

    def event(self, index=1):
        return dict(phase='POINT', index=index, point=self.trip.rows[index-1]['point'],
                    photo_start_ns=self.start, photo_end_mono=self.deadline)

    def test_first_valid_only_and_no_cross_point(self):
        def subscribe(cb):
            for fields in (dict(width=1280), dict(encoding='rgb8'), dict(step=1),
                           dict(data=b'short'), dict(header=NS(stamp=NS(to_nsec=lambda:self.start-1)))):
                cb(NS(**{**vars(self.image), **fields}))
                self.assertEqual(os.pread(self.fd, pp.STAMP.size, 0), bytes(pp.STAMP.size))
            cb(self.image)
            cb(NS(**{**vars(self.image), 'data':b'X'*pp.PIXELS}))
            return Mock()
        self.trip.observe(self.event())
        self.trip.observe(self.event(2))
        pp.collect(self.fd, 0, self.start, self.deadline, subscribe)
        self.assertFalse(self.trip.folder.exists())
        with patch.object(pp, 'save_png') as save:
            result = self.trip.save()
        self.assertEqual(save.call_count, 1)
        self.assertEqual(save.call_args.args[0].name, '01_R29-02.png')
        self.assertEqual(save.call_args.args[1], self.image.data)
        self.assertEqual(result, dict(saved=1, total=3, missed=['R29-03'], not_reached=['R28-03'], write_failed=[]))
        doc = json.loads((self.trip.folder/'manifest.json').read_text())
        self.assertEqual(doc['points'][0]['stamp_ns'], self.start)
        self.assertNotIn('stamp_ns', doc['points'][1])

    def test_expired_and_late_callback(self):
        subscribe = Mock()
        pp.collect(self.fd, 0, self.start, time.monotonic()-1, subscribe)
        subscribe.assert_not_called()
        with patch.object(pp.time, 'monotonic', side_effect=[1., 3.]):
            pp.collect(self.fd, 0, self.start, 2., subscribe)
        subscribe.call_args.args[0](self.image)
        self.assertEqual(os.pread(self.fd, pp.STAMP.size, 0), bytes(pp.STAMP.size))

    def test_pipe_full_and_missing_start(self):
        self.trip.worker = Mock()
        with patch.object(os, 'write', side_effect=BlockingIOError('busy')) as send:
            self.trip.observe(self.event())
            self.trip.observe(self.event())
            self.trip.observe(dict(self.event(2), phase='POINT_DONE'))
            self.trip.observe(dict(self.event(3), point='wrong'))
            send.assert_called_once()
        self.assertFalse(self.trip.folder.exists())
        self.assertEqual(self.trip.save()['missed'], ['R29-02','R29-03'])

    def test_partial_frame_never_committed_and_disk_error_reported(self):
        for i in range(3):
            self.trip.observe(self.event(i+1))
            os.pwrite(self.fd, self.image.data, i*pp.SLOT + pp.STAMP.size)
            if i:
                os.pwrite(self.fd, pp.STAMP.pack(self.start, self.start), i*pp.SLOT)
        with patch.object(pp, 'save_png', side_effect=[OSError('disk full'), None]):
            result = self.trip.save()
        self.assertEqual(result['saved'], 1)
        self.assertEqual(result['missed'], ['R29-02'])
        self.assertEqual(result['write_failed'], ['R29-03'])
        self.assertEqual(self.trip.rows[2]['file'], '03_R28-03.png')

    def test_no_device_and_unwritable_directory(self):
        self.trip.fd = None
        with patch.object(os, 'memfd_create', create=True, side_effect=OSError('no memory')):
            self.trip.start(None)
        self.trip.observe(self.event())
        self.trip.folder.write_text('not a directory')
        self.trip.finish()
        self.trip.writer.join(5)
        self.assertIn('保存异常', self.trip.finish()['error'])

    def test_sync_failure_does_not_publish_incomplete_photo(self):
        path = self.trip.folder.parent/'01_R29-02.png'
        with patch.object(os, 'fsync', side_effect=OSError('disk full')):
            with self.assertRaises(OSError):
                pp.write_file(path, b'partial')
        self.assertEqual(list(path.parent.iterdir()), [])
