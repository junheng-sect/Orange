"""在本机用模拟反馈验证派发前的缺帧处理，不创建 ROS 节点。"""
import importlib.util
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
from types import SimpleNamespace as NS
import unittest
from unittest.mock import Mock, patch

import console_session as cs
from base_inputs import FeedbackUnavailable, Inputs
from test_console_session import Simulator


class TerminalRecovery(unittest.TestCase):
    def test_only_first_unsent_submit_after_recovery(self):
        from contextlib import redirect_stdout
        from io import StringIO
        from threading import Event
        import mn_four
        from mn_four_sim import simulation

        with simulation() as api, redirect_stdout(StringIO()), patch.object(mn_four.time, 'sleep'):
            stop, calls, rpc = Event(), [], api.rpc
            api.hw.inputs = NS(ttl={'/uav/odom': 1.})

            def observe(verb, body):
                calls.append(verb)
                self.assertLess(len(calls), 110)
                view = rpc(verb, body)
                if verb == 'prepare':
                    # 在终端下一次轮询前，底座曾就绪，随后发现里程计缺帧。
                    api.app.tick()
                    with patch.object(api.hw, 'ready', side_effect=FeedbackUnavailable('/uav/odom')):
                        api.app.tick()
                    self.assertEqual(api.app.active['state'], 'preparing')
                if view.get('recent'):
                    stop.set()
                return view

            with patch.object(api, 'rpc', observe):
                self.assertEqual(mn_four.run(8, stop, api, mn_four.Display(True)), 0)
            self.assertEqual([v for v in calls if v != 'status'], ['prepare', 'submit', 'down'])
            self.assertEqual(len(api.hw.executions), 1)


class ReadyRecovery(unittest.TestCase):
    def setUp(self):
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        paths = patch.multiple(cs, STATE=Path(tmp.name), TRIPS=Path(tmp.name)/'trips')
        paths.start()
        self.addCleanup(paths.stop)
        self.hw = Simulator()
        self.hw.inputs = NS(ttl={'/uav/odom': 1.})
        self.hw.ugv_gen = 7
        self.hw.ready = Mock(wraps=self.hw.ready)
        self.app = cs.Session(self.hw, 'ugv', 'f'*32)
        item = next(t for t in self.app.data['tasks'] if t['id'] == 'uav_test7')
        self.body = dict(protocol=cs.PROTOCOL, session=self.app.session, id='a'*32,
                         taskId=item['id'], mapKey=item['mapKey'], revision=item['revision'], confirmed=True)
        self.app.command('prepare', self.body)
        self.app.tick()
        self.assertEqual(self.app.active['state'], 'prepared')

    def miss(self):
        self.hw.ready.side_effect = FeedbackUnavailable('/uav/odom')
        self.app.tick()
        self.hw.ready.side_effect = None

    def test_recovery_reuses_resources_and_requires_first_submit(self):
        deadline = self.app.deadline
        for _ in range(2):
            self.miss()
            self.assertEqual(self.app.active['state'], 'preparing')
            self.assertIn('/uav/odom', self.app.active['message'])
            with self.assertRaises(ValueError):
                self.app.command('submit', self.body)
            self.app.tick()
            self.assertEqual(self.app.active['state'], 'prepared')
            self.assertEqual(self.app.deadline, deadline)
        self.assertEqual(len(self.hw.starts), 1)
        self.assertFalse(self.hw.executions)
        self.app.command('submit', self.body)
        with self.assertRaises(ValueError):
            self.app.command('submit', self.body)
        self.app.tick()
        self.assertEqual(self.hw.executions, ['uav_test7'])

    def test_prepared_can_wait_but_cannot_restart_deadline(self):
        with patch.object(cs.time, 'monotonic', return_value=self.app.deadline + 1):
            self.app.tick()
            self.assertEqual(self.app.active['state'], 'prepared')
            self.miss()
            self.assertEqual(self.app.finishing[0], 'failed')

    def test_late_good_sample_does_not_release(self):
        self.miss()
        with patch.object(cs.time, 'monotonic', return_value=self.app.deadline):
            self.app.tick()
        self.assertEqual(self.app.finishing[0], 'failed')

    def test_unclassified_error_never_recovers(self):
        self.hw.ready.side_effect = RuntimeError('/uav/odom缺少反馈')
        self.app.tick()
        self.assertEqual(self.app.finishing[0], 'failed')

    def test_unknown_topic_cannot_trigger_recovery(self):
        self.hw.ready.side_effect = FeedbackUnavailable('/other')
        self.app.tick()
        self.assertEqual(self.app.finishing[0], 'failed')

    def test_failed_switch_does_not_execute_later(self):
        with patch.object(self.hw, 'switch', side_effect=RuntimeError('写出未确认')):
            with self.assertRaisesRegex(RuntimeError, '写出未确认'):
                self.app.command('submit', self.body)
        self.app.tick()
        self.assertEqual(self.app.finishing[0], 'failed')
        self.assertFalse(self.hw.executions)

    def test_hard_error_during_recovery(self):
        self.miss()
        self.hw.ready.side_effect = ValueError('EGO 处于紧急状态')
        self.app.tick()
        self.assertEqual(self.app.finishing, ('failed', 'EGO 处于紧急状态'))

    def test_generation_change_after_gap(self):
        self.miss()
        self.hw.ugv_gen += 1
        self.app.tick()
        self.assertIn('车桥连接已变化', self.app.finishing[1])

    def test_cancel_during_recovery(self):
        self.miss()
        self.app.command('cancel', dict(protocol=cs.PROTOCOL, session=self.app.session, id=self.body['id']))
        self.app.tick()
        self.assertEqual(self.app.finishing[0], 'cancelled')
        self.assertFalse(self.hw.executions)

    def test_gap_at_submit_is_not_retried(self):
        self.hw.ready.side_effect = FeedbackUnavailable('/uav/odom')
        with self.assertRaises(FeedbackUnavailable):
            self.app.command('submit', self.body)
        self.hw.ready.side_effect = None
        self.app.tick()
        self.assertEqual(self.app.finishing[0], 'failed')
        self.assertFalse(self.hw.executions)

    def test_static_resource_change_invalidates_prepared_trip(self):
        from map_manager.validator import version
        config = self.app.folder/'config.yaml'
        config.write_text('v1')
        self.app.resource_versions[config] = version(config)
        self.miss()
        replacement = config.with_suffix('.new')
        replacement.write_text('v2')
        replacement.replace(config)
        self.app.tick()
        self.assertEqual(self.app.finishing[0], 'failed')
        self.assertIn('config.yaml', self.app.finishing[1])
        self.assertFalse(self.hw.executions)

    def test_gap_after_submit_is_not_retried(self):
        self.app.command('submit', self.body)
        self.miss()
        self.app.tick()
        self.assertEqual(self.app.finishing[0], 'failed')
        self.assertFalse(self.hw.executions)


def adapter():
    # 用空消息类型替代 ROS 的模块级导入。只调用 Hardware 的纯判定逻辑。
    from tools.uav import missions
    spec = importlib.util.spec_from_file_location('ready_adapter', Path(__file__).with_name('console_hardware.py'))
    module = importlib.util.module_from_spec(spec)
    deps = {name: Mock() for name in (
        'rosgraph', 'rosnode', 'rospy', 'rosservice', 'std_msgs.msg', 'nav_msgs.msg',
        'recorder_msgs.srv', 'geometry_msgs.msg', 'uav_mapping.prior_grid')}
    with patch.dict(sys.modules, deps), patch.object(missions, 'base_session', Mock(), create=True):
        spec.loader.exec_module(module)
    return module


class ReadinessChecks(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.h = adapter()

    def setUp(self):
        path = patch.object(sys, 'path', [str(cs.ROOT/'src/drivers/ugv_bridge/src'), *sys.path])
        path.start()
        self.addCleanup(path.stop)
        self.clock = patch.object(cs.time, 'monotonic', return_value=100.)
        self.now = self.clock.start()
        self.addCleanup(self.clock.stop)
        self.h.base.site.ugv = dict(map_id='map', floor_id='floor')
        self.h.base.map_valid.return_value = True
        self.h.rosgraph.Master.return_value.getSystemState.return_value = [[('/mavros/setpoint_raw/local',['/uav'])]]
        hw = self.hw = self.h.Hardware.__new__(self.h.Hardware)
        hw.fixed, hw.camera, hw.aux = False, None, {}
        hw.inputs = Inputs.__new__(Inputs)
        hw.inputs.mapping = Path('demo')
        hw.ugv_gen, hw.rest_since, hw.rest_gap = 1, 90., None
        hw.trip_directory = Path('/trip')
        self.task = dict(id='uav_test7', automatic=True)
        hw.record = dict(rc_session=(100., dict(bag_prefix=self.task['id'], bag_dir=str(hw.trip_directory))))
        msg = {
            '/ugv/status': NS(connection_gen=1, ws_connected=True, ugv_alive=True, pose_fresh=True,
                              odom_fresh=True, location_ok=True, map_id='map', floor_id='floor'),
            '/ugv/state': NS(data='IDLE'),
            '/ugv/pose': NS(pose=NS(position=NS(x=0.,y=0.,z=0.), orientation=NS(x=0.,y=0.,z=0.,w=1.))),
            '/ugv/odom': NS(twist=NS(twist=NS(linear=NS(x=0., y=0.), angular=NS(z=0.)))),
            '/mavros/state': NS(connected=True,armed=False,mode='POSCTL'),
            '/mavros/extended_state': NS(landed_state=1),
            '/rc_record/status': NS(data='state=IDLE healthy=True rc_valid=True'),
            '/fastlio/odom_world': NS(), '/winch/state': NS(data='LOW'),
            '/winch/duty': NS(data=0), '/winch/distance': NS(data=1.),
            '/uav_reloc/status': NS(data='{"state":"LOCALIZED","valid":true,"map":"demo"}'),
            '/map/status': NS(), '/ugv/twist_map': NS(), '/ugv/pose_map': NS(),
            '/uav/state': NS(data='IDLE'), '/uav/ready': NS(data=True),
            '/uav/odom': NS(child_frame_id='uav_control'), '/uav/_ego/status': NS(data='2')}
        hw.inputs.latest = {name: (100., value) for name, value in msg.items()}
        hw.inputs.ttl = dict.fromkeys(msg, 10.)
        hw.ready(self.task)

    def test_unavailable_only_for_missing_and_expired(self):
        for name, value in self.hw.inputs.latest.copy().items():
            with self.subTest(name=name), self.assertRaises(FeedbackUnavailable) as result:
                self.hw.inputs.latest[name] = (1., value[1])
                self.hw.ready(self.task)
            self.hw.inputs.latest[name] = value
            self.hw.rest_since = 90.
            self.assertEqual(result.exception.topic, name)

    def test_parking_must_accumulate_again(self):
        topic = '/ugv/odom'
        sample = self.hw.inputs.latest.pop(topic)
        self.assertFalse(self.hw.parked())
        with self.assertRaises(FeedbackUnavailable):
            self.hw.ready(self.task)
        self.hw.inputs.latest[topic] = sample
        self.assertFalse(self.hw.parked())
        with self.assertRaisesRegex(FeedbackUnavailable, '连续停车'):
            self.hw.ready(self.task)
        self.now.return_value += self.h.UGV['stopped_s']
        self.hw.ready(self.task)
        self.assertTrue(self.hw.parked())

    def test_known_faults_win_over_concurrent_gap(self):
        self.hw.inputs.latest.pop('/ugv/odom')
        for topic, change in (
                ('/mavros/state', dict(armed=True)), ('/ugv/state', dict(data='MOVING')),
                ('/ugv/status', dict(map_id='other')), ('/ugv/status', dict(location_ok=False)),
                ('/uav_reloc/status', dict(data='{"valid":false}')), ('/uav/_ego/status', dict(data='5')),
                ('/winch/duty', dict(data=-1)), ('/uav/ready', dict(data=False))):
            with self.subTest(topic=topic), patch.multiple(self.hw.inputs.latest[topic][1], **change):
                with self.assertRaises((RuntimeError, ValueError)) as exc:
                    self.hw.ready(self.task)
                self.assertNotIsInstance(exc.exception, FeedbackUnavailable)
        self.hw.aux['uav'] = Mock()
        with self.assertRaisesRegex(ValueError, '进程已退出'):
            self.hw.ready(self.task)
