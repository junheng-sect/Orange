#!/usr/bin/env python3
"""Check optional cloud subscriptions and standard types without opening a bag."""
import builtins
import os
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
from bag_recorder_node import DEFAULT_TOPICS, RcBagRecorder, topic_type_registry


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

    def recorder(self, cloud=False, topics=None, nav_cloud=False):
        params = {'~record_registered_cloud': cloud, '~record_nav_cloud': nav_cloud,
                  '~topics': topics if topics is not None else ['/fastlio/velocity']}
        with ExitStack() as stack:
            stack.enter_context(patch.object(rospy, 'get_param', side_effect=lambda k, d=None: params.get(k, d)))
            stack.enter_context(patch.object(rospy, 'get_published_topics', return_value=[]))
            subscriber = stack.enter_context(patch.object(rospy, 'Subscriber'))
            for name in ('Publisher', 'Service', 'Timer', 'on_shutdown', 'logwarn', 'loginfo'):
                stack.enter_context(patch.object(rospy, name))
            node = RcBagRecorder()
        return node, [c.args[0] for c in subscriber.call_args_list]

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
