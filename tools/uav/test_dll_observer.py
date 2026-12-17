"""Process ownership and failure isolation. All ROS and process calls are simulated."""
import json
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import Mock, patch

import dll_observer as dll


class TripTests(unittest.TestCase):
    def setUp(self):
        root = tempfile.TemporaryDirectory()
        self.addCleanup(root.cleanup)
        self.folder = Path(root.name)
        self.owner = dll.Observer()
        self.mapping = Path(dll.yaml.safe_load((dll.ROOT/'config/indoor3_route.yaml').read_text())['map_id'])
        self.ros = Mock()
        self.pub = self.ros.Publisher.return_value
        imports = patch.dict(sys.modules, {'rospy': self.ros, 'std_msgs.msg': Mock()})
        imports.start()
        self.addCleanup(imports.stop)
        self.addCleanup(self.owner.close)

    def test_stops_only_own_process_once(self):
        with patch.object(dll.subprocess, 'Popen') as launch:
            child = launch.return_value
            child.poll.return_value = None
            self.owner.start('uav_test4', self.folder, self.mapping)
            marker = json.loads(self.pub.publish.call_args.args[0])
            self.assertEqual(marker['run'], str(self.folder))
            self.assertEqual(marker['mode'], 'dll')
            self.assertTrue(marker['pending'])
            (self.folder/'dll_observer.json').write_text('{}')
            self.owner.announce()
            self.assertFalse(json.loads(self.pub.publish.call_args.args[0])['pending'])
            self.owner.close()
            self.owner.close()
            child.send_signal.assert_called_once_with(dll.signal.SIGINT)
            child.wait.assert_called_once()
            self.assertEqual(json.loads(self.pub.publish.call_args.args[0])['mode'], 'off')
            for task in ('uav_manual_car', 'uav_manual_fixed'):
                self.owner.start(task, self.folder, self.mapping)
            launch.assert_called_once()

    def test_map_mismatch_and_absent_package_do_not_abort(self):
        with patch.object(dll.subprocess, 'Popen', side_effect=FileNotFoundError('missing')) as launch:
            self.owner.start('uav_test6', self.folder, Path('another-map'))
            launch.assert_not_called()
            self.assertIn('不一致', self.owner.marker['note'])
            self.owner.close()
            self.owner.start('uav_test7', self.folder, self.mapping)
            self.assertEqual(self.owner.marker['note'], 'missing')
            self.owner.close()
            self.assertIsNone(self.owner.process)
