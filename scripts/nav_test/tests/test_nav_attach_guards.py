"""ROS adapters with synthetic messages: test the same gates used by real attach."""
import json
from pathlib import Path
import sys
import tempfile
import threading
import time
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import numpy as np
import rospy
from geometry_msgs.msg import PoseStamped
from mavros_msgs.msg import ExtendedState, State
from std_msgs.msg import Bool, String

NT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(NT), str(NT.parent)]
import stack_ctl
import tether_base_client as base
from car_motion import m65_core as car
from car_motion.node import CarMotionNode


class AttachGuardTests(unittest.TestCase):
    def test_old_latched_fcu_messages_are_not_ground_confirmation(self):
        state = State(connected=True, armed=False, mode='POSCTL')
        ext = ExtendedState(landed_state=ExtendedState.LANDED_STATE_ON_GROUND)

        def subscribe(topic, cls, callback, **kwargs):
            callback(state if cls is State else ext)
            return Mock()

        with patch.object(rospy.core, 'is_initialized', return_value=True), \
                patch.object(rospy, 'Subscriber', side_effect=subscribe), \
                patch.object(rospy.Time, 'now', return_value=rospy.Time(100)):
            for s, e, allowed in [(50, 100, False), (100, 50, False), (100, 100, True)]:
                state.header.stamp, ext.header.stamp = rospy.Time(s), rospy.Time(e)
                fcu = stack_ctl.probe_fcu_state(timeout_s=0)
                self.assertEqual(stack_ctl.check_stop_guard('winch', {}, fcu_probe=lambda: fcu)[0], allowed)

    def test_ego_requires_prior_ready_unless_explicit_live_only(self):
        with patch.object(rospy.core, 'is_initialized', return_value=True), \
                patch('rosnode.rosnode_ping', return_value=True), patch.object(rospy, 'wait_for_service'), \
                patch.object(rospy, 'get_published_topics', return_value=[('/drone_nav/execute_route/status', '')]), \
                patch.object(stack_ctl, 'module_running', return_value=True), \
                patch.object(stack_ctl, 'load_module_record', return_value={'meta': {'opts': {}}}) as record, \
                patch.object(rospy, 'wait_for_message', return_value=Bool(data=False)) as ready:
            with self.assertRaisesRegex(TimeoutError, 'prior_grid_ready'):
                stack_ctl.wait_module_ready('ego_planner', 0.02)
            ready.assert_called_with('/drone_nav/prior_grid_ready', Bool, timeout=0.5)
            ready.return_value = Bool(data=True)
            self.assertTrue(stack_ctl.wait_module_ready('ego_planner', 1))
            record.return_value['meta']['opts']['live_grid_only'] = True
            ready.reset_mock()
            self.assertTrue(stack_ctl.wait_module_ready('ego_planner', 1))
            ready.assert_not_called()

    def test_map_fingerprint_must_be_available_at_both_ends(self):
        with tempfile.TemporaryDirectory() as tmp:
            status = dict(map_path=tmp, valid=True, state='LOCALIZED')

            def subscribe(topic, cls, callback, **kwargs):
                if topic.endswith('/status'):
                    callback(String(data=json.dumps(status)))
                elif topic.endswith('/pose'):
                    callback(PoseStamped())
                return Mock()

            with patch.object(rospy, 'Subscriber', side_effect=subscribe):
                expected = 'a' * 64
                with self.assertRaisesRegex(ValueError, '缺少'):
                    base.verify_reloc_ready(tmp, '')
                with self.assertRaisesRegex(RuntimeError, '未提供地图指纹'):
                    base.verify_reloc_ready(tmp, expected, 0.02)
                status['map_key'] = 'b' * 64
                with self.assertRaisesRegex(RuntimeError, '指纹不匹配'):
                    base.verify_reloc_ready(tmp, expected, 0.02)
                status['map_key'] = expected
                self.assertEqual(base.verify_reloc_ready(tmp, expected, 1)['map_key'], expected)

            with patch.object(rospy, 'init_node'), patch.object(base, 'verify_reloc_ready') as verify, \
                    patch.object(base, 'switch_recorder_session') as switch:
                # Even a supplied pin cannot substitute for unreadable local map bytes.
                with self.assertRaisesRegex(RuntimeError, '无法计算本地地图指纹'):
                    base.cmd_prepare_run(SimpleNamespace(map=tmp, expected_map_key=expected, reloc_config=''))
                verify.assert_not_called()
                switch.assert_not_called()

    def test_post_arrival_goal_or_activity_revokes_landing_before_car_moves(self):
        node = CarMotionNode.__new__(CarMotionNode)
        node.state_lock = threading.RLock()
        node.state, node.reason, node.stop_confirmed = 'STOPPED', '到点停稳', True
        node.lease_active, node.lease_id = False, ''
        client = base.CarMotionClient.__new__(base.CarMotionClient)
        client.lock = threading.RLock()
        for topic, msg, reason in [(car.GOAL, car.pose_msg([3., 0., 0.]), '其他导航目标'),
                                   (car.NAV, {'status': 1}, '新的导航活动')]:
            with self.subTest(topic=topic), patch.object(rospy.Time, 'now', return_value=rospy.Time(100)):
                now = time.monotonic()
                link = node.link = car.M65Link('ws://mock', 'map-id')
                link.connected = link.sent = link.arrived = True
                link.sent_at = link.quiet = link.pose_since = now - 3
                link.last_pose = link.last_odom = now
                link.start = np.zeros(3)
                link.parked = link.goal = np.ones(3)
                link.latest.update({car.POSE: (now, link.parked), car.ODOM: (now, (0., 0.)),
                                    car.LOC: (now, {'data': 3}), car.ANDROID_LOC: (now, {'data': 10}),
                                    car.FLOOR: (now, {'mapId': 'map-id'})})
                self.assertTrue(node._compute_status_dict()['allow_landing'])
                link.observe(topic, msg, now)
                status = node._compute_status_dict()
                self.assertTrue(status['stopped'])  # No motion sample has arrived yet.
                self.assertFalse(status['allow_landing'])
                self.assertIn(reason, status['reason'])
                client._on_status(String(data=json.dumps(status)))
                for guard in (client.check, client.landing_allowed):
                    with self.assertRaisesRegex(base.TripError, reason):
                        guard()


if __name__ == '__main__':
    unittest.main()
