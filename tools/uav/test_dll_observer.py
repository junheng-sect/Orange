"""Process ownership and failure isolation. ROS is always simulated."""
import fcntl
import json
import os
from pathlib import Path
import sys
import tempfile
import time
import unittest
from unittest.mock import Mock, call, patch

import dll_observer as dll


class TripTests(unittest.TestCase):
    def setUp(self):
        root = tempfile.TemporaryDirectory()
        self.addCleanup(root.cleanup)
        self.folder = Path(root.name)
        self.owner = dll.Observer()
        self.mapping = Path(dll.yaml.safe_load((dll.ROOT/'config/routes/indoor_fly/scan.yaml').read_text())['map_id'])
        self.ros = Mock()
        self.pub = self.ros.Publisher.return_value
        imports = patch.dict(sys.modules, {'rospy': self.ros, 'std_msgs.msg': Mock()})
        imports.start()
        self.addCleanup(imports.stop)
        self.addCleanup(self.owner.close)

    def test_stops_only_own_process_once(self):
        with patch.object(dll.subprocess, 'Popen') as launch, patch.object(os, 'killpg') as killpg:
            child = launch.return_value
            child.poll.return_value = None
            self.owner.start('uav_test7', self.folder, self.mapping)
            marker = json.loads(self.pub.publish.call_args.args[0])
            self.assertEqual(marker['run'], str(self.folder))
            self.assertEqual(marker['mode'], 'dll')
            self.assertTrue(marker['pending'])
            (self.folder/'dll_observer.json').write_text('{}')
            self.owner.announce()
            self.assertFalse(json.loads(self.pub.publish.call_args.args[0])['pending'])
            self.owner.close()
            self.owner.close()
            self.assertTrue(launch.call_args.kwargs['start_new_session'])
            killpg.assert_called_once_with(child.pid, dll.signal.SIGINT)
            child.wait.assert_called_once()
            self.assertEqual(json.loads(self.pub.publish.call_args.args[0])['mode'], 'off')
            for task in ('uav_manual_ugv', 'uav_manual_fixed'):
                self.owner.start(task, self.folder, self.mapping)
            launch.assert_called_once()

    def test_group_timeout_and_exit_race(self):
        child = self.owner.process = Mock(pid=12345)
        child.poll.return_value = None
        child.wait.side_effect = [dll.subprocess.TimeoutExpired('probe', 20), 0]
        with patch.object(os, 'killpg', side_effect=[None, ProcessLookupError()]) as killpg:
            self.owner.close()
        self.assertEqual(killpg.call_args_list, [call(child.pid, dll.signal.SIGINT),
                                                 call(child.pid, dll.signal.SIGTERM)])
        self.assertEqual(child.wait.call_args_list, [call(timeout=20), call(timeout=5)])
        self.assertNotIn('note', self.owner.marker)

    @unittest.skipUnless(dll.LAUNCH.is_file() and sys.platform.startswith('linux'), '需要完整的 Linux 旁路脚本')
    def test_cancel_during_rosnode_probe_releases_inherited_lock(self):
        # Use the real launcher with a private lock and a blocking fake rosnode.
        launcher = self.folder/'launch.sh'
        lock = self.folder/'probe.lock'
        launcher.write_text(dll.LAUNCH.read_text().replace(
            '/tmp/fastlio-dll-observation-$(id -u).lock', str(lock)))
        probe = self.folder/'rosnode'
        probe.write_text("""#!/bin/bash
trap 'sleep .05; touch "$PROBE_DIR/interrupted"; exit 130' INT
echo "$$" > "$PROBE_DIR/ready"
sleep 4
exit 1
""")
        probe.chmod(0o700)
        env = dict(PROBE_DIR=str(self.folder), PATH=str(self.folder)+os.pathsep+os.environ['PATH'])
        with patch.dict(os.environ, env), patch.object(dll, 'LAUNCH', launcher):
            self.owner.start('uav_test7', self.folder, self.mapping)
            deadline = time.monotonic()+3
            while not (self.folder/'ready').exists() and time.monotonic() < deadline:
                time.sleep(.01)
            self.assertTrue((self.folder/'ready').exists())
            with lock.open() as handle:
                with self.assertRaises(BlockingIOError):
                    fcntl.flock(handle, fcntl.LOCK_EX | fcntl.LOCK_NB)
                self.owner.close()
                self.assertTrue((self.folder/'interrupted').exists())
                fcntl.flock(handle, fcntl.LOCK_EX | fcntl.LOCK_NB)

    def test_map_mismatch_and_absent_package_do_not_abort(self):
        with patch.object(dll.subprocess, 'Popen', side_effect=FileNotFoundError('missing')) as launch:
            self.owner.start('uav_test7', self.folder, Path('another-map'))
            launch.assert_not_called()
            self.assertIn('不一致', self.owner.marker['note'])
            self.owner.close()
            self.owner.start('uav_test7', self.folder, self.mapping)
            self.assertEqual(self.owner.marker['note'], 'missing')
            self.owner.close()
            self.assertIsNone(self.owner.process)
