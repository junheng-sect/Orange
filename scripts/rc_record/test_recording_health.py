"""健康检查、独立段落、归档绑定。无真实 ROS Master、板端或飞控连接。"""
import hashlib
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import time
from types import SimpleNamespace
import unittest
from unittest.mock import patch

if __package__:
    from . import recording_audit as audit
    from . import recording_health as health
    from .sequence_allocator import SequenceAllocator
else:
    import recording_audit as audit
    import recording_health as health
    from sequence_allocator import SequenceAllocator


class HealthChecks(unittest.TestCase):
    def test_audit_only_outlives_aux_cleanup(self):
        with patch.dict(health.os.environ, MID360S_RUN='test:aux', MID360S_CLOCK_FROZEN='1',
                        ROS_MASTER_URI='http://127.0.0.1:1'), patch.object(health.subprocess, 'Popen') as popen:
            popen.return_value.__enter__.return_value.wait.return_value = 1
            audit_job = health.AuditJob('/unused.bag', 'uav_mn_four', {})
            audit_job.finish({}, [], {}, {})
            self.assertTrue(audit_job.done.wait(3))
            env = popen.call_args.kwargs['env']
            self.assertNotIn('MID360S_RUN', env)
            self.assertNotIn('MID360S_CLOCK_FROZEN', env)
            self.assertEqual(env['ROS_MASTER_URI'], health.os.environ['ROS_MASTER_URI'])
            self.assertEqual(health.os.environ['MID360S_RUN'], 'test:aux')
            self.assertEqual(health.os.environ['MID360S_CLOCK_FROZEN'], '1')

    def setUp(self):
        self.topic = '/Odometry'
        self.h = health.Health([self.topic, '/livox/imu', health.STATE, health.TARGET])
        self.h.started = 0

    def snapshot(self, now, prefix='debug_lidar', connected=True):
        return self.h.snapshot('/logs', prefix, {k: connected for k in self.h.topics}, now)

    def test_frequency_stale_and_connected_but_silent(self):
        for i in range(401):
            t = i/100.
            self.h.receive('/livox/imu', None, t)
            if i % 10 == 0:
                self.h.receive(self.topic, None, t)
        live = self.snapshot(4)
        self.assertEqual(live['state'], 'ok', live)
        odom = next(r for r in live['topics'] if r['topic'] == self.topic)
        self.assertEqual((odom['hz'], odom['received'], odom['written']), (10, 41, 0))
        self.assertEqual(self.snapshot(4, connected=False)['state'], 'bad')
        self.assertEqual(self.snapshot(5)['state'], 'bad')
        self.assertEqual(self.snapshot(5, 'tether_test5')['state'], 'bad')

    def test_offboard_disconnect_and_reconnect(self):
        state = SimpleNamespace(armed=True, connected=True, mode='OFFBOARD')
        def required(t):
            return next(r['required'] for r in self.snapshot(t)['topics'] if r['topic'] == health.TARGET)
        for t in [1, 2, 3]:
            self.h.receive(health.STATE, state, t)
        self.assertTrue(required(3))
        self.assertFalse(required(8))
        self.h.receive(health.STATE, state, 9)
        self.assertFalse(required(9))

    def test_requested_cloud_without_message_definition(self):
        self.h.requested.add('/livox/lidar')
        row = next(r for r in self.snapshot(4)['topics'] if r['topic'] == '/livox/lidar')
        self.assertTrue(row['required'])
        self.assertEqual(row['state'], 'bad')

    def test_scoped_health_and_immutable_rules_per_file(self):
        self.h = health.Health([health.STATE, '/fastlio/degeneracy'], sections=['lambda'])
        config = dict(selection='sections')
        selected = self.snapshot(4, prefix='tether_test5')
        self.assertEqual(selected['record_sections'], ['lambda'])
        self.assertFalse(any(r['topic'] in (health.TARGET, '/ugv/pose_map') for r in selected['topics']))
        with patch.object(health, 'AuditJob') as job:
            self.h.begin('/recordings/first.bag', 'tether_test5', config)
            first = job.call_args.args[2]
            self.h.finish()
            self.h.switch()
            self.h.begin('/recordings/second.bag', 'debug_lidar', config)
            second = job.call_args.args[2]
        self.assertNotIn('quality_rules', config)
        self.assertTrue(first['quality_rules'][health.STATE]['required'])
        self.assertFalse(second['quality_rules'][health.STATE]['required'])
        self.assertEqual(first['record_sections'], ['lambda'])
        self.assertEqual(first['registry_sha256'], health.FINGERPRINT)

    def test_late_readback_cannot_mark_next_session(self):
        with patch.object(health, 'AuditJob') as job:
            job.return_value.result = None
            self.h.begin('/logs/old.bag', 'old', {})
            self.h.receive(self.topic, None, 2)
            self.h.written[self.topic] = 1
            self.h.finish()
            self.h.receive(self.topic, None, 3)
            self.assertEqual(self.h.received[self.topic], 1)
            self.assertEqual(self.snapshot(time.monotonic())['audit'], 'checking')
            self.h.switch()
            job.return_value.result = dict(state='ok', detail='old')
            current = self.snapshot(time.monotonic())
            self.assertEqual(current['audit'], 'idle')
            self.assertEqual(current['bag_path'], '')
            self.assertFalse(self.h.written)

    def test_no_background_worker_cannot_disable_recording(self):
        with patch.object(health, 'AuditJob', side_effect=OSError('failed')):
            self.h.begin('/logs/bad.bag', 'demo', {})
            self.assertTrue(self.h.active)
            self.h.finish()
        info = self.snapshot(time.monotonic())
        self.assertEqual(info['state'], 'bad')
        self.assertIn('无法启动', info['detail'])


class AuditChecks(unittest.TestCase):
    def setUp(self):
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.path = Path(tmp.name)/'test5_000001.bag'

    def test_redaction_and_no_server(self):
        data = audit.safe_values({'transport': {'host': 'private', 'secret': 'private'},
                                  'gain': 1.2, 'vec': [2., -3.], 'map_id': '/dir/run'})
        self.assertNotIn('private', json.dumps(data))
        self.assertEqual(data['map_id'], 'run')
        self.assertEqual(data['vec'], [2., -3.])
        self.assertEqual(audit.read_parameters(None), {})

    def test_inspection_readback_is_scoped_and_preserves_other_results(self):
        calls = []
        data = {
            '/map_manager/virtual_walls_active_sha256': 'a'*64,
            '/uav/_ego/config': {'max_vel_z': .3},
            '/uav/loaded_config': {'path': '/private/uav.yaml', 'press_policy': 'standard'},
            '/uav_ego/row_profile': {'enabled': True, 'z_only': True, 'max_vel_z': .43},
            '/uav_ego/grid_map': {'nav_radius': .5, 'column_inflation': False, 'incremental_active': True,
                                  'incremental_layers': 85, 'virtual_walls_active_sha256': 'a'*64,
                                  'prior_grid_file': 'private', 'unrelated': [1]*512},
        }

        def get_param(caller, key):
            self.assertEqual(caller, '/rc_record_audit')
            calls.append(key)
            if key == '/uav/pace_profile':
                raise TimeoutError('private')
            return (1, '', data[key]) if key in data else (-1, '', None)

        start = dict(recorder={}, opened_ns=12, prefix='uav_mn_four_203')
        with patch.object(audit, 'ServerProxy') as proxy, patch.object(audit, 'git_snapshot', return_value={}), \
                patch.dict(audit.os.environ, ROS_MASTER_URI='mock'):
            proxy.return_value.__enter__.return_value.getParam.side_effect = get_param
            result = audit.capture(start)
            self.assertEqual(calls, list(audit.PARAM_KEYS) + list(audit.INSPECTION_KEYS))
            self.assertIn('/uav/pace_profile', str(result['notes']))
            self.assertNotIn('private', str(result))
            params = result['parameters']
            self.assertEqual(params['/uav/_ego/config']['max_vel_z'], .3)
            self.assertEqual(params['/uav_ego/row_profile'], data['/uav_ego/row_profile'])
            self.assertEqual(params['/uav/loaded_config'], {'press_policy': 'standard'})
            self.assertEqual(params['/map_manager/virtual_walls_active_sha256'], 'a'*64)
            self.assertEqual(params['/uav_ego/grid_map'], dict(nav_radius=.5, column_inflation=False,
                incremental_active=True, incremental_layers=85, virtual_walls_active_sha256='a'*64))
            calls.clear()
            audit.capture(dict(start, prefix='manual'))
            self.assertEqual(calls, list(audit.PARAM_KEYS))

    def test_legacy_nodes_can_omit_individual_readbacks(self):
        def get_param(caller, key):
            if key == '/uav/pace_profile':
                return 1, '', dict(mode='fast', level=2, ugv_level=3, velocity_only=True, follow_max_vel=.675)
            return -1, '', None
        notes = []
        with patch.object(audit, 'ServerProxy') as proxy:
            proxy.return_value.__enter__.return_value.getParam.side_effect = get_param
            data = audit.read_parameters('mock', inspection=True, notes=notes)
        self.assertEqual(data['/uav/pace_profile']['level'], 2)
        self.assertNotIn('/uav_ego/row_profile', data)
        self.assertIn('/uav_ego/row_profile', str(notes))

    def test_reserve_old_reports(self):
        self.path.with_suffix('.experiment_config.json').write_text('old')
        self.assertEqual(Path(SequenceAllocator(str(self.path.parent), 'test5').allocate()).name,
                         'test5_000002.bag')

    def test_profile_and_options_saved_in_both_snapshots(self):
        self.path.write_bytes(b'dummy')
        frozen = {'/fixture': dict(required=True, hz=2., label='fixture')}
        settings = dict(registry_sha256='a'*64, selection='sections', record_sections=['lambda'],
                        quality_rules=frozen)
        with patch.object(audit, 'inspect_bag', return_value=dict(topics=[], state='ok')) as inspect:
            audit.finalize(dict(path=str(self.path), prefix='test5', recorder=settings),
                           dict(closed_ns=25*10**9), dict(opened_ns=12*10**9, notes=[], recorder=settings))
        self.assertEqual(inspect.call_args.kwargs['rules'], frozen)
        for suffix in ('.experiment_config.json', '.recording_quality.json'):
            doc = json.loads(self.path.with_suffix(suffix).read_text())
            self.assertEqual(doc['registry_sha256'], 'a'*64)
            self.assertEqual(doc['record_sections'], ['lambda'])
            self.assertEqual(doc['selection'], 'sections')

    def test_failed_write_preserves_original_and_flags_error(self):
        data = b'bad index'
        self.path.write_bytes(data)
        flight = dict(test='test5', start_wall=10, end_wall=30, height_m=.8, map_id='/maps/demo')
        (self.path.parent/'flight_1.json').write_text(json.dumps(flight))
        (self.path.parent/'flight_2.json').write_text(json.dumps(dict(flight, end_wall=11, height_m=1.)))
        audit.finalize(dict(path=str(self.path), prefix='test5'),
                       dict(closed_ns=25*10**9, errors=['写失败']),
                       dict(opened_ns=12*10**9, notes=[]))
        result = json.loads(self.path.with_suffix('.recording_quality.json').read_text())
        config = json.loads(self.path.with_suffix('.experiment_config.json').read_text())
        self.assertEqual(result['bag_sha256'], hashlib.sha256(data).hexdigest())
        self.assertEqual(result['state'], 'bad')
        self.assertEqual(result['detail'], '写失败')
        self.assertEqual(config['task_parameters']['height_m'], .8)
        self.assertEqual(config['map_id'], 'demo')
        self.assertEqual(self.path.read_bytes(), data)


if __name__ == '__main__':
    unittest.main()
