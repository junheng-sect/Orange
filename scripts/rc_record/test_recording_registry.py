"""Profile validation and recording policy checks, independent of ROS."""
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

import yaml

if __package__:
    from . import recording_registry as registry
else:
    import recording_registry as registry


class ProfileTests(unittest.TestCase):
    def setUp(self):
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.folder = Path(tmp.name)
        self.spec = self.folder / 'base.yaml'
        self.spec.write_text("""schema_version: 1
timeline: [/demo]
topics:
  /demo: {type: std_msgs/Float32, record: true, hz: 2}
sections:
  example:
    name: 信号
    module: fields
    groups: [示例]
    required: [/demo]
    plots: [{topic: /demo, fields: {data: 实测}, title: 实测}]
""", encoding='utf8')

    def test_cross_file_and_default_policy(self):
        topics, sections, timeline = registry.load_profiles(self.folder)
        self.assertEqual(timeline, ('/demo',))
        self.assertEqual(sections['example']['module'], 'fields')
        self.assertTrue(topics['/demo']['record'])
        self.assertFalse(topics['/demo']['latched'])
        original = yaml.safe_load(Path(__file__).with_name('rc_record.yaml').read_text())['rc_bag_recorder']
        defaults = set(registry.recording_topics())
        self.assertLessEqual(set(original['topics']), defaults)
        self.assertTrue({'/tether_test6/status', '/tether_test7/status'}.isdisjoint(defaults))
        self.assertFalse(set(registry.recording_topics()) & registry.CLOUDS)

    def test_phase3_roles(self):
        def required(prefix):
            return {k for k,v in registry.quality_rules(prefix).items() if v['required']}
        self.assertLessEqual({'/map/site_config','/map/status','/map/frame_status','/ugv/pose_map',
                              '/ugv/twist_map','/uav/pose_map','/winch/endpoints'},required('uav_test7'))
        self.assertNotIn('/tether_winch_control/endpoints',required('uav_test7'))
        self.assertFalse(any(k.startswith(('/ugv/','/map/')) for k in required('uav_manual_fixed')))
        self.assertFalse(any(k.startswith('/ugv/') for k in required('uav_only')))
        mn = required('uav_mn_four_56')
        for suffix in ('','_15','_20','_28','_40','_42','_56','_70','_203',
                       '_left8','_left20','_left28','_rl16','_rl56'):
            with self.subTest(suffix=suffix):
                self.assertEqual(required('uav_mn_four'+suffix), mn)
        for prefix in ('uav_mn_follow','uav_mn_roundtrip','uav_test7'):
            self.assertNotIn('/ugv/mn_roof_state',required(prefix))
        self.assertLessEqual({'/map/site_config','/map/status','/map/frame_status','/ugv/pose_map',
                              '/ugv/twist_map','/uav/pose_map','/winch/endpoints','/ugv/mn_roof_state'}, mn)

    def test_simple_manual_topics_cover_recording_and_archive(self):
        path = Path(__file__).resolve().parents[2] / 'tools/uav/rc_record_simple.yaml'
        cfg = yaml.safe_load(path.read_text())['rc_bag_recorder']
        topics = set(cfg['topics'])
        self.assertEqual(len(topics), len(cfg['topics']))
        self.assertLessEqual(topics, {t for t, s in registry.TOPICS.items() if s['source'] == 'bag'})
        self.assertLessEqual(set(cfg['latched_topics']), topics)
        for prefix in ('manual','uav_mn_four_56'):
            rules = registry.quality_rules(prefix, requested=topics)
            self.assertLessEqual({t for t, rule in rules.items() if rule['required']}, topics)
        self.assertFalse(topics & registry.CLOUDS)
        signals = {cfg['rc_topic']: 'mavros_msgs/RCIn', '/winch/state': 'std_msgs/String',
                   '/winch/duty': 'std_msgs/Int32', '/winch/distance': 'std_msgs/Float32'}
        signals.update({'/ugv/mn_roof_path': 'nav_msgs/Path', '/ugv/mn_roof_state': 'std_msgs/String',
                        '/uav/follow': 'uav_msgs/FollowCommand',
                        '/uav/follow_status': 'uav_msgs/FollowStatus',
                        '/uav/follow_pose': 'geometry_msgs/PoseStamped',
                        '/uav/align_goal': 'geometry_msgs/PoseStamped',
                        '/uav/align_land': 'std_msgs/Float32'})
        signals.update({'/uav/row_goal': 'geometry_msgs/PoseStamped',
                        '/uav/row_timed_goal': 'geometry_msgs/PoseStamped',
                        '/uav/first_goal': 'geometry_msgs/PoseStamped',
                        '/uav/entry_goal': 'geometry_msgs/PoseStamped',
                        '/uav/entry_release': 'std_msgs/String',
                        '/uav/pace_status': 'std_msgs/String',
                        '/ugv/mn_pace_state': 'std_msgs/String',
                        '/ugv/mn_transfer_path': 'nav_msgs/Path'})
        for name, kind in signals.items():
            self.assertIn(name, topics)
            self.assertEqual(registry.TOPICS[name]['type'], kind)
            self.assertNotIn(name, registry.recording_topics())

    def test_duplicate_key_or_duplicate_id(self):
        other = self.folder/'other.yaml'
        for text in (self.spec.read_text(), 'schema_version: 1\ntopics: {}\ntopics: {}'):
            other.write_text(text)
            with self.assertRaisesRegex(ValueError, '重复'):
                registry.load_profiles(self.folder)

    def test_malformed_declarations_are_rejected(self):
        original = self.spec.read_text()
        for before, after in [('std_msgs/Float32', 'sensor_msgs/PointCloud2'), ('std_msgs/Float32', '../foo'),
                              ('hz: 2', 'hz: .nan'), ('hz: 2', 'required_for: [unkown]'),
                              ('record: true', 'record: "false"'), ('fields: {data', 'fields: {__class__'),
                              ('required: [/demo]', 'required: [/typo]'), ('module: fields', 'module: ../eval')]:
            with self.subTest(after=after):
                self.spec.write_text(original.replace(before, after))
                with self.assertRaises(ValueError):
                    registry.load_profiles(self.folder)

    def test_scopes_and_common_signals(self):
        plan = registry.recording_plan(['lambda', 'lambda'])
        self.assertEqual({r['topic'] for r in plan['topics']},
                         {'/mavros/state', '/mavros/extended_state', '/mavros/timesync_status',
                          '/fastlio/degeneracy', '/Odometry', '/tf_static'})
        self.assertEqual(plan['variable'], 'RC_RECORD_SECTIONS=lambda')
        self.assertEqual(plan['external'], [])
        self.assertIn('配对 ULog', registry.recording_plan(['power'])['external'])
        self.assertNotIn('/ugv/pose_map', registry.quality_rules('tether_test5', sections=['lambda']))
        self.assertIn('/tether_winch_control/endpoints', registry.recording_plan(['tether_angle'])['manual'])
        self.assertTrue(registry.quality_rules('tether_test5')['/tether_winch_control/endpoints']['required'])
        for selection in ([], ['does_not_exist'], 'lambda'):
            with self.assertRaises(ValueError):
                registry.recording_plan(selection)
