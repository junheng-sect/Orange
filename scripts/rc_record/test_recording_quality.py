"""Offline rosbag writer/reader contracts. Run with rosbags or Noetic installed."""
from importlib.util import find_spec
import json
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest

if __package__:
    from .recording_quality import NS, SETPOINT, STATE, _Audit, _check, inspect_bag, rules_for
else:
    from recording_quality import NS, SETPOINT, STATE, _Audit, _check, inspect_bag, rules_for


def row(result, topic):
    return next(entry for entry in result['topics'] if entry['topic'] == topic)


class ProfileTests(unittest.TestCase):
    def test_prefixes_match_actual_recorder_sessions(self):
        for prefix in ('continuous_follow', 'inspection_shuttle'):
            profile = rules_for(prefix)
            for topic in ('/ugv/pose_map', '/map/status', '/ugv_motion/status', '/uav_nav/odom',
                          '/tether_winch_control/endpoints', '/tether_winch_control/status'):
                self.assertTrue(profile[topic]['required'], (prefix, topic))
            self.assertFalse(profile['/ugv/twist_map']['required'])
        for prefix in ('test1', 'test6', 'test11', 'test_indoor_takeoff_land'):
            profile = rules_for(prefix)
            self.assertTrue(profile['/uav_nav/odom']['required'])
            self.assertFalse(profile['/tether_winch_control/status']['required'])
        self.assertFalse(rules_for('test12')['/uav_nav/odom']['required'])
        self.assertFalse(rules_for('tether_test6')['/tether_test6/status']['required'])
        self.assertFalse(rules_for('tether_fixed')['/uav_nav/odom']['required'])
        self.assertTrue(rules_for('tether_fixed')['/tether_winch_control/status']['required'])
        self.assertTrue(rules_for('handheld')[STATE]['required'])
        self.assertFalse(rules_for('handheld')['/livox/imu']['required'])
        self.assertTrue(rules_for('noprop')['/livox/imu']['required'])
        self.assertTrue(rules_for('mapping_rc')[STATE]['required'])

    def test_tasks_and_optional_streams(self):
        def required(prefix):
            return {k for k, rule in rules_for(prefix).items() if rule['required']}

        self.assertEqual(required('debug_lidar'), {'/livox/imu', '/Odometry'})
        self.assertEqual(required('mapping_raw'), {'/livox/imu', '/livox/lidar'})
        self.assertIn('/tether_winch_control/status', required('tether_test1'))
        self.assertNotIn('/tether_winch_control/endpoints', required('tether_fixed'))
        self.assertNotIn('/ugv/pose_map', required('tether_test1'))
        for n in range(2, 8):
            topics = required('tether_test%d' % n)
            self.assertTrue({'/fastlio/degeneracy', '/mavros/timesync_status', '/ugv/pose_map',
                             '/tether_winch_control/endpoints'} <= topics)
            self.assertEqual('/ugv/twist_map' in topics, n >= 5)
            self.assertFalse({SETPOINT, '/mavros/odometry/out', '/mavros/vision_pose/pose_cov'} & topics)

    def test_long_offboard_requires_actual_setpoints_only_inside_windows(self):
        def run(states, commands):
            audit = _Audit(rules_for('tether_test5'))
            for t, kind in sorted([(t, STATE) for t in states]+[(t, SETPOINT) for t in commands]):
                m = SimpleNamespace(connected=True, armed=True, mode=states[t]) if kind == STATE else None
                audit.add(kind, round(t*NS), m)
            audit.offboard.finish()
            return _check(SETPOINT, audit, None)

        self.assertFalse(run({0: 'POSCTL', 1: 'OFFBOARD', 2: 'OFFBOARD'}, [])['required'])
        self.assertFalse(run({0: 'OFFBOARD', 5: 'OFFBOARD'}, [])['required'])
        states = {i: 'OFFBOARD' for i in (1, 2, 3, 8, 9, 10)}
        states.update({0: 'POSCTL', 4: 'POSCTL', 11: 'POSCTL'})
        first = [1+i/20 for i in range(40)]
        second = [8+i/20 for i in range(40)]
        self.assertEqual(run(states, first)['state'], 'bad')
        self.assertEqual(run(states, first+second[20:])['state'], 'warn')
        valid = run(states, first+second)
        self.assertEqual(valid['state'], 'ok')
        self.assertEqual(valid['offboard']['windows'], 2)
        self.assertLess(valid['offboard']['gap_s'], .1)

    def test_head_tail_rate_duplicates_and_optional_absence(self):
        audit = _Audit(rules_for('debug_lidar'))
        for t in (0, 1, 1.1, 1.1, 2, 4):
            audit.add('/other' if t in (0, 4) else '/livox/imu', round(t*NS), None)
        result = _check('/livox/imu', audit, None)
        self.assertEqual(result['state'], 'warn')
        self.assertEqual((result['head_s'], result['tail_s'], result['gap_s']), (1., 2., .9))
        self.assertEqual(result['duplicates'], 1)
        for reason in ('开头', '末尾', '最大间隔', '采样', '重复'):
            self.assertIn(reason, result['detail'])
        self.assertEqual(_check('/Odometry', audit, {})['state'], 'bad')
        self.assertEqual(_check('/ugv/pose_map', audit, {})['state'], 'ok')
        self.assertEqual(_check('/other', audit, {'/other': 3})['state'], 'bad')

    def test_scoped_rules_do_not_require_unselected_setpoints(self):
        audit = _Audit(rules_for('tether_test5', sections=['lambda']))
        self.assertNotIn(SETPOINT, audit.rules)
        self.assertTrue(audit.rules['/fastlio/degeneracy']['required'])
        state = SimpleNamespace(connected=True, armed=True, mode='OFFBOARD')
        for i in range(3):
            audit.add(STATE, i*NS, state)
            audit.add(SETPOINT, i*NS, None)
        audit.offboard.finish()
        target = _check(SETPOINT, audit, None)
        self.assertFalse(target['required'])
        self.assertEqual(target['state'], 'ok')
        self.assertEqual(target['count'], 3)


class ReaderChecks:
    def setUp(self):
        root = TemporaryDirectory()
        self.addCleanup(root.cleanup)
        self.path = Path(root.name)/'flight.bag'

    def inspect(self, **kw):
        result = inspect_bag(self.path, 'debug_lidar', backend=self.backend, **kw)
        json.dumps(result, allow_nan=False)
        return result

    def test_closed_bag_counts_and_immutability(self):
        self.write()
        before = self.path.read_bytes()
        valid = self.inspect(counts={'/Odometry': 11, '/livox/imu': 201})
        self.assertEqual(valid['state'], 'ok', valid['detail'])
        self.assertEqual(valid['message_count'], 212)
        self.assertEqual(valid['duration_s'], 1.)
        self.assertEqual(row(valid, '/livox/imu')['hz'], 200)
        self.assertEqual(row(valid, '/Odometry')['gap_s'], .1)
        wrong = self.inspect(counts={'/Odometry': 10})
        self.assertEqual(wrong['state'], 'bad')
        self.assertIn('写入', row(wrong, '/Odometry')['detail'])
        self.assertEqual(row(wrong, '/livox/imu')['written'], 0)
        self.assertEqual(row(wrong, '/livox/imu')['state'], 'bad')
        self.assertEqual(before, self.path.read_bytes())

    def test_empty_and_truncated_index(self):
        self.path.write_bytes(b'')
        self.assertEqual(self.inspect()['state'], 'bad')
        self.path.unlink()
        self.write()
        self.path.write_bytes(self.path.read_bytes()[:-19])
        self.assertEqual(self.inspect()['state'], 'bad')


@unittest.skipUnless(find_spec('rosbags'), 'offline rosbags is not installed')
class OfflineTests(ReaderChecks, unittest.TestCase):
    backend = 'rosbags'

    def write(self, corrupt=False):
        from rosbags.rosbag1 import Writer
        from rosbags.typesys import Stores, get_typestore
        with Writer(self.path) as bag:
            store = get_typestore(Stores.ROS1_NOETIC)
            imu, odom = [bag.add_connection(k, 'std_msgs/msg/UInt32', typestore=store)
                         for k in ('/livox/imu', '/Odometry')]
            for i in range(201):
                t = NS+i*5000000
                bag.write(imu, t, b'X' if corrupt and i == 120 else b'IMU!')
                if i % 20 == 0:
                    bag.write(odom, t, b'ODOM')

    def test_corrupt_payload_with_valid_index(self):
        self.write(corrupt=True)
        result = self.inspect()
        self.assertEqual(result['state'], 'bad')
        self.assertIn('封包检查失败', result['detail'])


@unittest.skipUnless(find_spec('rosbag'), 'native ROS1 rosbag is not installed')
class NativeTests(ReaderChecks, unittest.TestCase):
    backend = 'rosbag'

    def write(self):
        import rosbag
        import rospy
        from std_msgs.msg import UInt32
        with rosbag.Bag(str(self.path), 'w') as bag:
            for i in range(201):
                stamp = rospy.Time(1, i*5000000)
                bag.write('/livox/imu', UInt32(i), t=stamp)
                if i % 20 == 0:
                    bag.write('/Odometry', UInt32(i), t=stamp)


if __name__ == '__main__':
    unittest.main()
