"""Monitor 手持采集。使用本机临时目录和模拟时钟、进程，不访问板端。"""
from contextlib import ExitStack, redirect_stdout
import fcntl
import io
import json
from pathlib import Path
import signal
import sys
import tempfile
from types import SimpleNamespace
import unittest
from unittest import mock

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'src'))
from uav_mapping import build
from uav_mapping.capture import Capture


class CaptureTests(unittest.TestCase):
    def setUp(self):
        self.stack = ExitStack()
        self.addCleanup(self.stack.close)
        self.root = Path(self.stack.enter_context(tempfile.TemporaryDirectory()))
        self.out = self.root / 'absent' / 'mapping'
        self.stack.enter_context(redirect_stdout(io.StringIO()))
        self.patch(build, 'LOCK_FILE', str(self.root / 'build.lock'))
        self.patch(build, 'CLOCK_FREEZE_LOCK', str(self.root / 'clock.lock'))
        self.patch(build, 'clock_status', mock.Mock(return_value=None))
        self.patch(build, 'git_rev', mock.Mock(return_value='test'))
        self.sync = self.patch(build.os, 'sync', mock.Mock())
        self.patch(build.subprocess, 'run', mock.Mock(return_value=SimpleNamespace(returncode=0)))
        self.popen = self.patch(build.subprocess, 'Popen', mock.Mock(side_effect=AssertionError('未隔离进程')))
        self.clock_freeze = build.clock_freeze
        self.patch(build, 'clock_freeze', mock.Mock(side_effect=AssertionError('未隔离时钟')))
        self.patch(build, 'clock_release', mock.Mock(side_effect=AssertionError('未隔离时钟')))
        self.addr = self.patch(build, '_lidar_problem', mock.Mock(return_value=None))
        self.conflicts = self.patch(build, '_conflicts', mock.Mock(return_value=[]))
        self.patch(build, 'core_ip', mock.Mock(return_value='ros0'))
        self.sock = self.patch(build.socket, 'create_connection', mock.MagicMock())
        self.disk = self.patch(build.shutil, 'disk_usage', mock.Mock(return_value=SimpleNamespace(
            free=int(build.MIN_FREE_GB * 1e9))))
        self.access = self.patch(build.os, 'access', mock.Mock(return_value=True))
        self.bag = mock.MagicMock()
        self.topics = {
            '/livox/lidar': SimpleNamespace(msg_type='livox_ros_driver2/CustomMsg', message_count=build.MIN_LIDAR_MSGS),
            '/livox/imu': SimpleNamespace(msg_type='sensor_msgs/Imu', message_count=101),
        }
        self.bag.get_type_and_topic_info.return_value = SimpleNamespace(topics=self.topics)
        self.bag.get_end_time.return_value = 13.5
        self.bag.get_start_time.return_value = 1.
        rosbag = mock.MagicMock()
        rosbag.Bag.return_value.__enter__.return_value = self.bag
        self.stack.enter_context(mock.patch.dict(sys.modules, rosbag=rosbag, rospy=mock.Mock()))
        self.events = []
        self.stop = False
        self.slam = self.patch(build, 'slam', mock.Mock(side_effect=AssertionError('不应建图')))

    def patch(self, obj, name, replacement):
        return self.stack.enter_context(mock.patch.object(obj, name, replacement))

    def invoke(self, name='abc123', update=None):
        return build.monitor_capture(name, update or self.events.append, out_root=self.out,
                                     stop_requested=lambda: self.stop)

    def test_readonly_preflight_checks_each_condition(self):
        self.assertEqual(build.monitor_preflight(self.out), dict(
            lidar=True, available=True, storage=True, freeBytes=int(build.MIN_FREE_GB * 1e9),
            message='雷达、存储和采集环境可用'))
        self.assertFalse(self.out.parent.exists())
        self.assertFalse(Path(build.LOCK_FILE).exists())
        self.addr.side_effect = ValueError('无配置')
        self.disk.return_value.free -= 1
        self.sock.side_effect = OSError()
        self.conflicts.return_value = ['定位进程占用']
        result = build.monitor_preflight(self.out)
        self.assertFalse(any(result[k] for k in ('lidar', 'available', 'storage')))
        for phrase in ('雷达', '磁盘', 'Master', '占用'):
            self.assertIn(phrase, result['message'])
        self.disk.side_effect = OSError()
        self.assertIsNone(build.monitor_preflight(self.out)['freeBytes'])
        self.assertEqual(self.invoke(), 3)
        self.popen.assert_not_called()
        self.assertEqual(self.events[-1]['phase'], 'failed')
        self.assertFalse(self.out.exists())

    def test_build_and_clock_locks_are_respected(self):
        for path in (build.LOCK_FILE, build.CLOCK_FREEZE_LOCK):
            with self.subTest(path=path), open(path, 'a') as lock:
                fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
                self.assertFalse(build.monitor_preflight(self.out)['available'])
                self.assertEqual(self.invoke(), 3)
            self.assertTrue(build.monitor_preflight(self.out)['available'])
        self.popen.assert_not_called()

    def test_canceled_before_record_or_invalid_directory(self):
        with self.assertRaises(ValueError):
            self.invoke('../outside')
        self.stop = True
        self.assertNotEqual(self.invoke(), 0)
        self.popen.assert_not_called()
        self.assertFalse(self.out.exists())
        self.assertEqual(self.events[-1]['phase'], 'failed')

    def test_invalid_partial_and_unreadable_bags(self):
        raw = self.root / 'raw.bag'
        c = Capture(self.events.append, None)
        self.assertEqual(c.audit(self.root, False, build.MIN_LIDAR_MSGS)[0], 'failed')
        raw.write_bytes(b'raw bytes')
        for reason, lidar, imu, recorded in (
                ('提前停止', 100, 20, False), ('未达到', build.MIN_LIDAR_MSGS - 1, 20, True),
                ('IMU', build.MIN_LIDAR_MSGS, 0, True)):
            with self.subTest(reason=reason):
                c = Capture(self.events.append, None)
                self.topics['/livox/lidar'].message_count = lidar
                self.topics['/livox/imu'].message_count = imu
                phase, text = c.audit(self.root, recorded, build.MIN_LIDAR_MSGS)
                self.assertEqual(phase, 'partial')
                self.assertIn(reason, text)
                self.assertEqual(c.state['bytes'], len(b'raw bytes'))
                self.assertEqual(c.state['lidarCount'], lidar)
                self.assertEqual(c.state['imuCount'], imu)
        raw.with_suffix('.bag.active').touch()
        self.topics['/livox/imu'].message_count = 20
        self.assertEqual(Capture(self.events.append, None).audit(self.root, True, build.MIN_LIDAR_MSGS)[0], 'partial')
        self.bag.get_type_and_topic_info.side_effect = IOError()
        c = Capture(self.events.append, None)
        self.assertEqual(c.audit(self.root, True, build.MIN_LIDAR_MSGS)[0], 'failed')
        self.assertIsNone(c.state['lidarCount'])
        self.assertTrue(raw.exists())

    def test_wrong_or_absent_topics_keep_readable_bag_as_partial(self):
        (self.root/'raw.bag').write_bytes(b'example')
        for name in self.topics.copy():
            with self.subTest(name=name), mock.patch.object(self.topics[name], 'msg_type', 'sensor_msgs/PointCloud2'):
                phase, reason = Capture(self.events.append, None).audit(self.root, True, build.MIN_LIDAR_MSGS)
                self.assertEqual(phase, 'partial')
                self.assertIn(name, reason)
                self.assertIn('sensor_msgs/PointCloud2', reason)
            with mock.patch.dict(self.topics):
                del self.topics[name]
                capture = Capture(self.events.append, None)
                self.assertEqual(capture.audit(self.root, True, build.MIN_LIDAR_MSGS)[0], 'partial')
                self.assertEqual(capture.state['imuCount' if name.endswith('imu') else 'lidarCount'], 0)

    def test_clock_freeze_releases_when_status_check_raises(self):
        self.patch(build, 'chrony_active', mock.Mock(side_effect=OSError('模拟时钟服务查询异常')))
        release = self.patch(build, 'clock_release', mock.Mock(side_effect=lambda lease: lease.close()))
        with self.assertRaises(OSError):
            self.clock_freeze()
        release.assert_called_once()
        self.assertTrue(release.call_args[0][0].closed)

    def test_launch_failure_after_freeze_recovers_clock(self):
        lease = mock.Mock(fileno=lambda: 12)
        self.patch(build, 'clock_freeze', lambda: lease)
        release = self.patch(build, 'clock_release', mock.Mock(return_value=True))
        self.popen.side_effect = OSError('模拟启动失败')
        self.assertEqual(self.invoke(), 1)
        release.assert_called_once_with(lease)
        self.assertEqual(self.events[-1]['phase'], 'failed')

    def test_full_log_does_not_prevent_freeze_and_cleanup(self):
        self.patch(build, 'chrony_active', lambda: False)
        full = mock.Mock()
        full.flush.side_effect = OSError('模拟磁盘已满')
        full.close.side_effect = OSError('模拟磁盘已满')
        with mock.patch.dict(build.LOG, f=full):
            with self.clock_freeze() as lease:
                self.assertFalse(lease.closed)
                self.assertIsNone(build.LOG['f'])
            full.close.assert_called_once()

    def simulate(self, *, exits=False, rosbag_rc=0, restored=True, odometry=True, stop_early=False,
                 unregister_fail=False, interrupt=None):
        calls = []
        launch = mock.Mock()
        rec = mock.Mock()
        launch.poll.return_value = None
        rec.poll.return_value = 0 if exits else None
        self.popen.side_effect = [launch, rec]
        self.patch(build, 'clock_freeze', mock.Mock(return_value=mock.Mock(fileno=lambda: 12)))
        self.patch(build, 'clock_release', lambda fd: calls.append('clock') or restored)
        self.patch(build, 'rosnodes', lambda: set(build.NODES + [build.DRIVER_NODE]))
        now = [1000.]
        self.patch(build.time, 'time', lambda: now[0])
        self.patch(build.time, 'sleep', lambda sec: now.__setitem__(0, now[0] + sec))
        self.patch(build.time, 'monotonic', lambda: now[0])
        odo = mock.Mock(first=np.zeros(3) if odometry else None, t_first=now[0],
                        last=np.array([3., 4., 0.]), path=7.5)
        if unregister_fail:
            odo.sub.unregister.side_effect = IOError()
        self.patch(build, 'Odo', lambda: odo)

        def finish(p, _, timeout):
            if p is rec:
                calls.append('bag')
                Path(self.events[-1]['directory'], 'raw.bag').write_bytes(b'example')
                return rosbag_rc
            if p is launch:
                calls.append('launch')
                return 0

        def update(status):
            json.dumps(status, allow_nan=False)
            self.events.append(status)
            if status['phase'] == 'recording' and interrupt:
                self.assertEqual(signal.getsignal(signal.SIGHUP), signal.SIG_IGN)
                # 仅调当前临时处理函数，不向任何进程发送信号。
                signal.getsignal(interrupt)(interrupt, None)
                signal.getsignal(signal.SIGINT)(signal.SIGINT, None)
                return
            if status['phase'] == 'recording' or (stop_early and status['elapsedS'] is not None):
                self.stop = True
            if status['phase'] in ('saved', 'partial'):
                self.sync.assert_called_once()

        self.patch(build, 'stop_proc', finish)
        rc = self.invoke(update=update)
        self.assertEqual(calls, ['bag', 'launch', 'clock'])
        self.slam.assert_not_called()
        return rc

    def test_worker_termination_recovers_clock_and_preserves_readable_bag(self):
        sigs = [signal.SIGHUP, signal.SIGINT, signal.SIGTERM]
        prior = [signal.getsignal(sig) for sig in sigs]
        self.assertEqual(self.simulate(interrupt=signal.SIGTERM), 1)
        self.assertEqual(prior, [signal.getsignal(sig) for sig in sigs])
        last = self.events[-1]
        self.assertEqual(last['phase'], 'partial')
        self.assertIn('SIGTERM', last['message'])
        meta = json.loads((Path(last['directory'])/'meta.json').read_text())
        self.assertEqual(meta['run']['stop'], 'SIGTERM')
        self.assertFalse(meta['recorded_only'])

    def test_full_lifecycle_with_final_bag_validation(self):
        self.assertEqual(self.simulate(), 0)
        phases = [s['phase'] for s in self.events]
        self.assertEqual(list(dict.fromkeys(phases)), ['checking', 'initializing', 'recording', 'stopping', 'saved'])
        self.assertIsNone(self.events[0]['pathM'])
        last = self.events[-1]
        self.assertEqual([last[k] for k in ('elapsedS', 'pathM', 'distanceM', 'bytes')], [12.5, 7.5, 5., 7])
        directory = Path(last['directory'])
        self.assertEqual(directory.parent, self.out)
        self.assertTrue(directory.name.endswith('_abc123'))
        meta = json.loads((directory / 'meta.json').read_text())
        self.assertEqual(meta['capture_status'], 'saved')
        self.assertEqual(meta['imu_msgs'], 101)
        self.assertEqual(meta['lidar_msgs'], build.MIN_LIDAR_MSGS)
        self.assertEqual((directory/'voxelslam.yaml').read_bytes(), Path(build.VS_CONFIG).read_bytes())
        self.assertNotIn('map_world.pcd', [p.name for p in directory.iterdir()])

    def test_readable_after_process_exit_is_not_normal(self):
        self.assertEqual(self.simulate(exits=True), 1)
        self.assertEqual(self.events[-1]['phase'], 'partial')
        self.assertIn('提前退出', self.events[-1]['message'])
        meta = json.loads((Path(self.events[-1]['directory']) / 'meta.json').read_text())
        self.assertFalse(meta['recorded_only'])

    def test_no_odometry_warns_then_stops(self):
        self.assertEqual(self.simulate(odometry=False), 1)
        self.assertTrue(any('尚未收到' in event['message'] for event in self.events))
        self.assertNotIn('recording', [event['phase'] for event in self.events])
        self.assertEqual(self.events[-1]['phase'], 'partial')
        self.assertIn('超时', self.events[-1]['message'])

    def test_early_stop(self):
        self.assertEqual(self.simulate(stop_early=True), 1)
        self.assertEqual(self.events[-1]['phase'], 'partial')

    def test_bad_recorder_exit(self):
        self.assertEqual(self.simulate(rosbag_rc=1), 1)
        self.assertEqual(self.events[-1]['phase'], 'partial')

    def test_cleanup_error_still_stops_launch_and_restores_clock(self):
        self.assertEqual(self.simulate(unregister_fail=True), 1)
        self.assertEqual(self.events[-1]['phase'], 'partial')

    def test_failed_clock_recovery(self):
        self.assertEqual(self.simulate(restored=False), 1)
        self.assertEqual(self.events[-1]['phase'], 'partial')

    def test_telemetry_never_reuses_nonfinite_pose(self):
        c = Capture(self.events.append, None)
        c.begin()
        odo = SimpleNamespace(first=np.zeros(3), last=np.ones(3), path=1.7)
        c.tick(odo, True, {'soft'}, build.SOFT_LIMIT)
        self.assertIn('建议回到起点', self.events[-1]['message'])
        odo.last[0] = np.nan
        c.tick(odo, True, set(), build.SOFT_LIMIT)
        self.assertIsNone(self.events[-1]['pathM'])
        self.assertIsNone(self.events[-1]['distanceM'])


if __name__ == '__main__':
    unittest.main()
