#!/usr/bin/env python3
"""Check optional cloud subscriptions and standard types without opening a bag."""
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
from bag_recorder_node import DEFAULT_TOPICS, RcBagRecorder, _selection, topic_type_registry
from recording_registry import FINGERPRINT, TOPICS, recording_topics


class TopicTests(unittest.TestCase):
    def test_follow_inputs_commands_and_cancel_have_subscribers(self):
        from drone_navigation.msg import NavigationCommand
        from geometry_msgs.msg import TwistStamped
        from std_msgs.msg import Empty

        topics = yaml.safe_load(Path(__file__).with_name('rc_record.yaml').read_text())['rc_bag_recorder']['topics']
        _, subscribed = self.recorder(topics=topics)
        registry = topic_type_registry()
        for topic, kind in (('/car/twist', TwistStamped), ('/drone_nav/roof_follow_command', NavigationCommand),
                            ('/drone_nav/cancel', Empty), ('/tether_test6/status', String),
                            ('/tether_test7/status', String)):
            self.assertIs(registry[topic], kind)
            self.assertIn(topic, DEFAULT_TOPICS)
            self.assertEqual(subscribed.count(topic), 1)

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
            self.assertNotIn(name, ('drone_navigation.msg', 'tether_winch_control.msg'))
            return original(name, *args, **kwargs)

        with patch.dict(os.environ, {'RC_RECORD_CONFIG': str(path), 'NAV_TEST_DLL_TASK': ''}), \
                patch('builtins.__import__', new_only):
            node, subscribed = self.recorder(topics=cfg['topics'], latched=cfg['latched_topics'])
        self.assertEqual(node._settings['skipped_topics'], [])
        self.assertCountEqual(subscribed, cfg['topics'])
        self.assertCountEqual(node._latched, cfg['latched_topics'])

    def test_registry_default_union_and_lambda_subset_survive_session_switch(self):
        cfg = yaml.safe_load(Path(__file__).with_name('rc_record.yaml').read_text())['rc_bag_recorder']
        env = {'RC_RECORD_CONFIG': '', 'RC_RECORD_SECTIONS': '', 'NAV_TEST_DLL_TASK': ''}
        with patch.dict(os.environ, env):
            original, subscribed = self.recorder(topics=cfg['topics'], latched=cfg['latched_topics'])
            self.assertCountEqual(subscribed, recording_topics())
            for status in ('/tether_test6/status', '/tether_test7/status'):
                self.assertEqual(subscribed.count(status), 1)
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

    def test_first_test6_lap_cloud_is_scoped_to_one_sealed_follow_bag(self):
        node, _ = self.recorder()
        with patch.object(rospy, 'Subscriber') as subscribe:
            for prefix in ('tether_test5', 'tether_test7'):
                node._bag_prefix = prefix
                self.assertIs(node._test6_settings(), node._settings)
            node._bag_prefix = 'tether_test6'
            node._bag = Mock()
            self.assertTrue(node._test6_settings()['record_nav_cloud'])
            self.assertIn('/drone_nav/cloud', node._health.requested)
            node._end_test6_cloud(True)
            self.assertFalse(node._test6_recorded)
            node._health.written.update(['/drone_nav/cloud', '/drone_nav/roof_follow_command'])
            self.assertEqual(node._test6_settings()['topics'].count('/drone_nav/cloud'), 1)
            node._end_test6_cloud(True)
            self.assertTrue(node._test6_recorded)
            self.assertNotIn('/drone_nav/cloud', node._health.requested)
            self.assertFalse(node._test6_settings()['record_nav_cloud'])
            self.assertEqual(subscribe.call_count, 2)
            self.assertEqual(subscribe.return_value.unregister.call_count, 2)

    def test_topic_selection_and_explicit_cloud_precedence(self):
        env = {'RC_RECORD_CONFIG': '', 'RC_RECORD_SECTIONS': '', 'NAV_TEST_DLL_TASK': ''}
        with patch.dict(os.environ, env):
            node, topics = self.recorder(sections=['position', 'velocity', 'position'], raw=0)
            self.assertEqual(topics, recording_topics(['position', 'velocity']))
            self.assertEqual(node._settings['selection'], 'sections')
            self.assertFalse(set(topics) & {'/livox/lidar', '/cloud_registered', '/drone_nav/cloud'})
            _, topics = self.recorder(sections='lambda', raw=1, nav_cloud=True, cloud=True)
            self.assertEqual(set(topics), set(recording_topics(['lambda'])) |
                             {'/livox/lidar', '/cloud_registered', '/drone_nav/cloud'})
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

    def test_car_motion_status_is_recorded_once_in_both_topic_lists(self):
        topic = '/car_motion/status'
        cfg = yaml.safe_load(Path(__file__).with_name('rc_record.yaml').read_text())['rc_bag_recorder']
        self.assertIs(topic_type_registry()[topic], String)
        for topics in (DEFAULT_TOPICS, cfg['topics']):
            node, subscribed = self.recorder(topics=topics)
            self.assertEqual(subscribed.count(topic), 1)
            node._bag = Mock()
            node._session.bag_opened()
            msg = String(data='{"stopped":false,"allow_landing":false}')
            with patch.object(rospy.Time, 'now', return_value=rospy.Time(10)):
                node._data_callback(msg, topic)
            node._bag.write.assert_called_once_with(topic, msg, t=rospy.Time(10))

    def test_tether_topics_and_static_edges_at_bag_open(self):
        cfg = yaml.safe_load(Path(__file__).with_name('rc_record.yaml').read_text())['rc_bag_recorder']
        required = {'/car/pose', '/car/status', '/drone_reloc/pose', '/drone_reloc/status',
                    '/tf', '/tf_static', '/tether_winch_control/endpoints', '/tether_winch_control/status'}
        self.assertTrue(required.issubset(cfg['topics']))
        self.assertIs(topic_type_registry()['/tether_winch_control/endpoints'], PoseArray)
        self.assertIn('/car/status', cfg['latched_topics'])
        node, _ = self.recorder(topics=cfg['topics'])
        for child in ('drone_base','drone_map','car_map'):
            edge = TransformStamped(child_frame_id=child)
            node._data_callback(TFMessage(transforms=[edge]), '/tf_static')
        self.assertEqual([t.child_frame_id for t in node._latched['/tf_static'].transforms],
                         ['drone_base','drone_map','car_map'])

    def test_cloud_default_off_does_not_subscribe(self):
        _, subscribed = self.recorder()
        self.assertIn('/fastlio/velocity', subscribed)
        self.assertNotIn('/cloud_registered', subscribed)
        with Path(__file__).with_name('rc_record.yaml').open() as stream:
            c = yaml.safe_load(stream)['rc_bag_recorder']
        self.assertFalse(c['record_registered_cloud'])
        self.assertNotIn('/cloud_registered', c['topics'])

    def test_dll_topics_are_opt_in_and_lightweight(self):
        with patch.dict(os.environ, {'NAV_TEST_DLL_TASK': ''}):
            _, before = self.recorder()
        self.assertNotIn('/dll_localization/pose', before)
        with patch.dict(os.environ, {'NAV_TEST_DLL_TASK': 'test_indoor3_1'}):
            node, topics = self.recorder(topics=['/fastlio/odom_world', '/dll_localization/pose'])
        for topic in ('/drone_reloc/pose', '/dll_localization/pose', '/dll_localization/status',
                      '/dll_localization/correction', '/nav_test/observer'):
            self.assertEqual(topics.count(topic), 1)
        self.assertIn('/nav_test/observer', node._latched)
        self.assertNotIn('/livox/lidar', topics)

    def test_nav_cloud_follows_its_own_switch_and_explicit_topics(self):
        topic = '/drone_nav/cloud'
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
            if name in ('traj_utils.msg', 'drone_navigation.msg'):
                raise ImportError('navigation intentionally unavailable')
            return original(name, *args, **kwargs)
        with patch('builtins.__import__', side_effect=no_navigation), patch.object(rospy, 'logwarn'):
            registry = topic_type_registry()
        self.assertIs(registry['/fastlio/velocity'], Vector3Stamped)
        self.assertIs(registry['/cloud_registered'], PointCloud2)
        self.assertNotIn('/drone_nav/bspline', registry)


if __name__ == '__main__':
    unittest.main()
