#!/usr/bin/env python3
"""Check optional cloud subscriptions and standard types without opening a bag."""
import json
import builtins
import os
import tempfile
import unittest
from contextlib import ExitStack
from pathlib import Path
from unittest.mock import Mock, patch
import yaml
import rospy
from std_msgs.msg import String
from geometry_msgs.msg import PoseArray, TransformStamped, Vector3Stamped
from tf2_msgs.msg import TFMessage
from sensor_msgs.msg import PointCloud2
from mavros_msgs.msg import ExtendedState, EstimatorStatus
from bag_recorder_node import DLL_TOPICS, DLL_MODE, DEFAULT_TOPICS, RcBagRecorder, _selection, topic_type_registry
from recording_registry import FINGERPRINT, TOPICS, recording_topics


class TopicTests(unittest.TestCase):
    def test_defaults_resolve_without_historical_control_packages(self):
        cfg = yaml.safe_load(Path(__file__).with_name('rc_record.yaml').read_text())['rc_bag_recorder']
        node, subscribed = self.recorder(topics=cfg['topics'])
        self.assertEqual(node._settings['skipped_topics'], [])
        self.assertCountEqual(subscribed, DEFAULT_TOPICS)
        self.assertFalse(any(t.startswith(('/uav_nav/', '/tether_winch_control/', '/ugv_motion/',
                                           '/tether_test6/', '/tether_test7/')) for t in subscribed))
        self.assertEqual(TOPICS['/uav_nav/command']['type'], 'uav_navigation/NavigationCommand')
        self.assertEqual(TOPICS['/tether_winch_control/status']['type'], 'tether_winch_control/WinchStatus')

    def test_landing_feedback_topics_are_registered_and_in_defaults(self):
        with Path(__file__).with_name('rc_record.yaml').open() as stream:
            topics=yaml.safe_load(stream)['rc_bag_recorder']['topics']
        registry=topic_type_registry()
        self.assertIn('/mavros/extended_state',topics)
        self.assertIn('/mavros/estimator_status',topics)
        self.assertIs(registry['/mavros/extended_state'],ExtendedState)
        self.assertIs(registry['/mavros/estimator_status'],EstimatorStatus)

    def recorder(self, cloud=False, topics=None, nav_cloud=False, sections='', raw=False, latched=None):
        params = {'~record_registered_cloud': cloud, '~record_nav_cloud': nav_cloud,
                  '~record_sections': sections, '~record_raw_cloud': raw}
        if topics is not None:
            params['~topics'] = topics
        if latched is not None:
            params['~latched_topics'] = latched
        with ExitStack() as stack:
            stack.enter_context(patch.object(rospy, 'get_param', side_effect=lambda k, d=None: params.get(k, d)))
            stack.enter_context(patch.object(rospy, 'get_published_topics', return_value=[]))
            subscriber = stack.enter_context(patch.object(rospy, 'Subscriber'))
            for name in ('Publisher', 'Service', 'Timer', 'on_shutdown', 'logwarn', 'loginfo'):
                stack.enter_context(patch.object(rospy, name))
            node = RcBagRecorder()
        return node, [c.args[0] for c in subscriber.call_args_list if 'callback_args' in c.kwargs]

    def test_simple_config_resolves_all_generated_message_types(self):
        path = Path(__file__).resolve().parents[2] / 'tools/uav/rc_record_simple.yaml'
        cfg = yaml.safe_load(path.read_text())['rc_bag_recorder']
        original = builtins.__import__

        def new_only(name, *args, **kwargs):
            self.assertNotIn(name, ('uav_navigation.msg', 'tether_winch_control.msg'))
            return original(name, *args, **kwargs)

        with patch.dict(os.environ, {'RC_RECORD_CONFIG': str(path)}), \
                patch('builtins.__import__', new_only):
            node, subscribed = self.recorder(topics=cfg['topics'], latched=cfg['latched_topics'])
        self.assertEqual(node._settings['skipped_topics'], [])
        self.assertCountEqual(subscribed, cfg['topics'] + list(DLL_TOPICS))
        self.assertCountEqual(node._latched, cfg['latched_topics'] + [DLL_MODE])
        self.assertCountEqual(node._bag_settings()['topics'], cfg['topics'])

    def test_registry_default_union_and_lambda_subset_survive_session_switch(self):
        cfg = yaml.safe_load(Path(__file__).with_name('rc_record.yaml').read_text())['rc_bag_recorder']
        env = {'RC_RECORD_CONFIG': '', 'RC_RECORD_SECTIONS': ''}
        with patch.dict(os.environ, env):
            original, subscribed = self.recorder(topics=cfg['topics'], latched=cfg['latched_topics'])
            self.assertCountEqual(subscribed, recording_topics())
            for status in ('/tether_test6/status', '/tether_test7/status'):
                self.assertNotIn(status, subscribed)
            self.assertEqual(original._settings['selection'], 'default')
            self.assertEqual(original._settings['registry_sha256'], FINGERPRINT)
            for prefix in ('tether_test2', 'tether_test5', 'tether_test6', 'tether_test7'):
                with tempfile.TemporaryDirectory() as folder:
                    ok, _, deferred, _ = original.set_session(folder, prefix)
                self.assertTrue(ok)
                self.assertFalse(deferred)
                self.assertEqual(subscribed, [t for t, _ in original._topics])
            os.environ['RC_RECORD_SECTIONS'] = 'lambda'
            node, subset = self.recorder(topics=cfg['topics'], latched=cfg['latched_topics'])
            self.assertEqual(set(subset), {'/mavros/state', '/mavros/extended_state', '/mavros/timesync_status',
                                           '/Odometry', '/fastlio/degeneracy', '/tf_static'})
            self.assertEqual(node._settings['record_sections'], ['lambda'])
            self.assertEqual(set(node._latched), {'/tf_static'})

    def test_topic_selection_and_explicit_cloud_precedence(self):
        env = {'RC_RECORD_CONFIG': '', 'RC_RECORD_SECTIONS': ''}
        with patch.dict(os.environ, env):
            node, topics = self.recorder(sections=['position', 'velocity', 'position'], raw=0)
            self.assertEqual(topics, recording_topics(['position', 'velocity']))
            self.assertEqual(node._settings['selection'], 'sections')
            self.assertFalse(set(topics) & {'/livox/lidar', '/cloud_registered', '/uav/_ego/cloud'})
            _, topics = self.recorder(sections='lambda', raw=1, nav_cloud=True, cloud=True)
            self.assertEqual(set(topics), set(recording_topics(['lambda'])) |
                             {'/livox/lidar', '/cloud_registered', '/uav/_ego/cloud'})
            with self.assertRaises(ValueError):
                self.recorder(sections='unknown_topic_group')
            os.environ.update(RC_RECORD_CONFIG='custom.yaml', RC_RECORD_SECTIONS='lambda')
            node, topics = self.recorder(topics=['/mavros/state'])
            self.assertEqual(topics, ['/mavros/state'])
            self.assertIsNone(node._settings['record_sections'])
            self.assertEqual(node._settings['selection'], 'topics')

    def test_shipped_yaml_cannot_expand_the_registry_or_duplicate_statuses(self):
        extra = ['/tether_test6/status', '/tether_test7/status', '/livox/lidar', '/mavros/imu/data']
        cfg = dict(topics=DEFAULT_TOPICS + extra)
        with patch.dict(os.environ, {'RC_RECORD_CONFIG': '', 'RC_RECORD_SECTIONS': ''}), \
             patch('yaml.safe_load', return_value={'rc_bag_recorder': cfg}), \
             patch.object(rospy, 'get_param', side_effect=lambda k, d=None: cfg.get(k[1:], d)):
            self.assertCountEqual(_selection()[0], DEFAULT_TOPICS)
            os.environ['RC_RECORD_SECTIONS'] = 'lambda'
            self.assertFalse(set(_selection()[0]) & set(extra))

    def test_additional_registered_message_types_use_generated_ros_class(self):
        added = {'/fixture/text': dict(type='std_msgs/String', source='bag'),
                 '/fixture/missing': dict(type='fixture_missing/NotInstalled', source='bag')}
        with patch.dict(TOPICS, added):
            registry = topic_type_registry()
        self.assertIs(registry['/fixture/text'], String)
        self.assertNotIn('/fixture/missing', registry)

    def test_degeneracy_is_subscribed_by_default_without_cloud(self):
        from fast_lio.msg import DegeneracyStatus

        topic = '/fastlio/degeneracy'
        config = yaml.safe_load(Path(__file__).with_name('rc_record.yaml').read_text())['rc_bag_recorder']
        self.assertIn(topic, config['topics'])
        self.assertIn(topic, DEFAULT_TOPICS)
        self.assertIs(topic_type_registry()[topic], DegeneracyStatus)
        for topics in (DEFAULT_TOPICS, config['topics']):
            _, subscribed = self.recorder(topics=topics)
            self.assertEqual(subscribed.count(topic), 1)
            self.assertNotIn('/livox/lidar', subscribed)

    def test_degeneracy_message_is_optional_on_older_builds(self):
        original = builtins.__import__

        def no_fast_lio(name, *args, **kwargs):
            if name == 'fast_lio.msg':
                raise ImportError('message intentionally unavailable')
            return original(name, *args, **kwargs)

        with patch('builtins.__import__', side_effect=no_fast_lio):
            _, subscribed = self.recorder(topics=DEFAULT_TOPICS)
        self.assertNotIn('/fastlio/degeneracy', subscribed)
        self.assertIn('/Odometry', subscribed)

    def test_ugv_status_is_recorded_once_in_both_topic_lists(self):
        from map_manager.msg import MapStatus
        topic = '/map/status'
        cfg = yaml.safe_load(Path(__file__).with_name('rc_record.yaml').read_text())['rc_bag_recorder']
        self.assertIs(topic_type_registry()[topic], MapStatus)
        for topics in (DEFAULT_TOPICS, cfg['topics']):
            node, subscribed = self.recorder(topics=topics)
            self.assertEqual(subscribed.count(topic), 1)
            node._bag = Mock()
            node._session.bag_opened()
            msg = MapStatus(ready=True,ugv_ready=True)
            with patch.object(rospy.Time, 'now', return_value=rospy.Time(10)):
                node._data_callback(msg, topic)
            node._bag.write.assert_called_once_with(topic, msg, t=rospy.Time(10))

    def test_tether_topics_and_static_edges_at_bag_open(self):
        cfg = yaml.safe_load(Path(__file__).with_name('rc_record.yaml').read_text())['rc_bag_recorder']
        required = {'/ugv/pose_map', '/map/status', '/uav_reloc/pose', '/uav_reloc/status',
                    '/tf', '/tf_static'}
        self.assertTrue(required.issubset(cfg['topics']))
        self.assertIs(topic_type_registry()['/winch/endpoints'], PoseArray)
        self.assertIn('/map/site_config', cfg['latched_topics'])
        self.assertNotIn('/map/status', cfg['latched_topics'])
        node, _ = self.recorder(topics=cfg['topics'])
        for child in ('uav_base','uav_map','ugv_map'):
            edge = TransformStamped(child_frame_id=child)
            node._data_callback(TFMessage(transforms=[edge]), '/tf_static')
        self.assertEqual([t.child_frame_id for t in node._latched['/tf_static'].transforms],
                         ['uav_base','uav_map','ugv_map'])

    def test_cloud_default_off_does_not_subscribe(self):
        _, subscribed = self.recorder()
        self.assertIn('/fastlio/velocity', subscribed)
        self.assertNotIn('/cloud_registered', subscribed)
        with Path(__file__).with_name('rc_record.yaml').open() as stream:
            c = yaml.safe_load(stream)['rc_bag_recorder']
        self.assertFalse(c['record_registered_cloud'])
        self.assertNotIn('/cloud_registered', c['topics'])

    def test_trip_observer_is_scoped_and_lightweight(self):
        node, topics = self.recorder(topics=['/uav/state', '/uav_reloc/pose', '/fastlio/odom_world'])
        self.assertNotIn('/livox/lidar', topics)
        for topic in DLL_TOPICS:
            self.assertEqual(topics.count(topic), 1)
        with tempfile.TemporaryDirectory() as folder:
            for task in ('uav_test7', 'uav_manual_ugv', 'uav_manual_fixed'):
                self.assertTrue(node.set_session(folder, task)[0])
                self.assertFalse(node._bag_settings()['dll_observer'])
                for run in (folder+'-stale', folder):
                    marker = String(data=json.dumps(dict(task=task, run=run, mode='dll')))
                    node._data_callback(marker, DLL_MODE)
                    expected = task.startswith('uav_test') and run == folder
                    self.assertEqual(node._bag_settings()['dll_observer'], expected)
                    self.assertEqual(node._latched[DLL_MODE] is not None, expected)
            node.set_session(folder, 'manual_ugv')
            msg = String(data=json.dumps(dict(task='uav_test7', run=folder, mode='dll', cli=True)))
            node._data_callback(msg, DLL_MODE)
            self.assertTrue(node._observing())
            node._observer_at -= 10.
            self.assertFalse(node._bag_settings()['dll_observer'])

    def test_unavailable_observer_does_not_record_another_publishers_data(self):
        node, _ = self.recorder(topics=['/uav/state'])
        with tempfile.TemporaryDirectory() as folder, patch.object(rospy.Time, 'now', return_value=rospy.Time(10)):
            node.set_session(folder, 'uav_test7')
            node._bag = Mock()
            node._session.bag_opened()
            for fields in (dict(pending=True), dict(note='已有其他 DLL 节点')):
                marker = dict(mode='dll', task='uav_test7', run=folder, **fields)
                node._data_callback(String(data=json.dumps(marker)), DLL_MODE)
                node._data_callback(TransformStamped(), '/dll_localization/correction')
                node._data_callback(String(data='IDLE'), '/uav/state')
            topics = [c.args[0] for c in node._bag.write.call_args_list]
            self.assertEqual(topics, [DLL_MODE, '/uav/state'] * 2)

    def test_bag_readback_across_automatic_and_manual_trips(self):
        import rosbag
        node, _ = self.recorder(topics=['/uav/state'])
        registry = topic_type_registry(DLL_TOPICS)
        with tempfile.TemporaryDirectory() as root, patch('recording_health.AuditJob'), \
                patch.object(rospy.Time, 'now', return_value=rospy.Time(10)):
            for task in ('uav_test7', 'uav_manual_ugv'):
                folder = Path(root)/task
                folder.mkdir()
                self.assertTrue(node.set_session(str(folder), task)[0])
                automatic = task != 'uav_manual_ugv'
                if automatic:
                    marker = dict(mode='dll', run=str(folder), task=task, map_sha256='a'*64)
                    node._data_callback(String(data=json.dumps(marker)), DLL_MODE)
                node._open_bag()
                path = node._bag_path
                try:
                    node._data_callback(String(data='IDLE'), '/uav/state')
                    for topic in DLL_TOPICS:
                        if topic != DLL_MODE:
                            node._data_callback(registry[topic](), topic)
                finally:
                    node._close_bag()
                with rosbag.Bag(path) as bag:
                    rows = {t: m for t, m, _ in bag.read_messages()}
                self.assertEqual(set(rows), {'/uav/state'} | (set(DLL_TOPICS) if automatic else set()))
                if automatic:
                    self.assertEqual(json.loads(rows[DLL_MODE].data), marker)

    def test_nav_cloud_follows_its_own_switch_and_explicit_topics(self):
        topic = '/uav/_ego/cloud'
        with Path(__file__).with_name('rc_record.yaml').open() as stream:
            config = yaml.safe_load(stream)['rc_bag_recorder']
        self.assertFalse(config['record_nav_cloud'])
        for enabled, topics, expected in [(False, config['topics'], 0), (True, config['topics'], 1),
                                          (False, [topic], 1), (True, [topic, topic], 1)]:
            _, subscribed = self.recorder(nav_cloud=enabled, topics=topics)
            self.assertEqual(subscribed.count(topic), expected)

    def test_cloud_enabled_adds_one_subscription(self):
        _, subscribed = self.recorder(cloud=True)
        self.assertEqual(subscribed.count('/cloud_registered'), 1)
        _, subscribed = self.recorder(cloud=True, topics=['/cloud_registered'])
        self.assertEqual(subscribed.count('/cloud_registered'), 1)

    def test_explicit_custom_topic_list_can_request_cloud(self):
        _, subscribed = self.recorder(topics=['/cloud_registered'])
        self.assertIn('/cloud_registered', subscribed)

    def test_standard_types_survive_missing_navigation_messages(self):
        original = builtins.__import__
        def no_navigation(name, *args, **kwargs):
            if name in ('traj_utils.msg', 'uav_navigation.msg'):
                raise ImportError('navigation intentionally unavailable')
            return original(name, *args, **kwargs)
        with patch('builtins.__import__', side_effect=no_navigation), patch.object(rospy, 'logwarn'):
            registry = topic_type_registry()
        self.assertIs(registry['/fastlio/velocity'], Vector3Stamped)
        self.assertIs(registry['/cloud_registered'], PointCloud2)
        self.assertNotIn('/uav_nav/bspline', registry)


if __name__ == '__main__':
    unittest.main()
