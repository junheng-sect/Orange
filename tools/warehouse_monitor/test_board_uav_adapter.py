"""Noetic only, synthetic messages & processes. No Master or device connection."""
from contextlib import ExitStack
import json
import signal
from pathlib import Path
import tempfile
import time
from types import SimpleNamespace as NS
import unittest
from unittest.mock import Mock, call, patch

try:
    import rospy
except ImportError:
    rospy = None


@unittest.skipIf(rospy is None, '仅隔离 Noetic')
class BoardAdapter(unittest.TestCase):
    def test_arm_prompt_uses_map_only_on_mobile_base(self):
        import console_session
        import console_hardware as h
        hw = h.Hardware.__new__(h.Hardware)
        hw.fixed, hw.aux = True, {}
        hw.ground, hw.winch = Mock(return_value=True), Mock(return_value=('LOW', 0, 1.))
        hw.inputs = Mock()
        state = NS(mode='POSCTL')
        feedback = {'/mavros/state': state, '/uav/state': NS(data='IDLE'), '/uav/ready': NS(data=True)}
        hw.inputs.get.side_effect = feedback.__getitem__
        self.assertTrue(hw.arm_ready())
        hw.inputs.localized.assert_not_called()
        state.mode = 'MANUAL'
        self.assertFalse(hw.arm_ready())
        state.mode = 'POSCTL'
        hw.fixed, hw.parked = False, Mock(return_value=True)
        hw.inputs.localized.return_value = True
        self.assertFalse(hw.arm_ready())
        feedback['/map/status'] = Mock()
        with patch.object(h.base, 'map_valid', side_effect=[False, True]):
            self.assertFalse(hw.arm_ready())
            self.assertTrue(hw.arm_ready())

    def test_ugv_recheck_exits_on_disconnect(self):
        import console_session  # Load the board's Python search paths.
        from console_hardware import base
        base.select_site()
        status = NS(ws_connected=True, ugv_alive=True, location_ok=True, floor_id=base.site.ugv["floor_id"],
                    map_id=str(base.site.ugv['map_id']), connection_gen=1)
        lost = NS(ws_connected=False, pose_fresh=False, odom_fresh=False)
        with patch.object(rospy, 'wait_for_message', side_effect=[status, NS(data='IDLE'), lost]) as read:
            with self.assertRaisesRegex(RuntimeError, '车桥未连接'):
                base.check_ugv()
            self.assertEqual(read.call_count, 3)

    def test_base_progress_follows_evidence(self):
        import console_session  # Load the board's Python search paths.
        import console_hardware as h
        base = h.base
        base.select_site()
        for fixed, reuse in ((True, False), (False, True), (False, False)):
            with self.subTest(fixed=fixed, reuse=reuse), ExitStack() as ctx:
                ctx.enter_context(patch.dict(h.os.environ, RC_RECORD_CONFIG='mock', UGV_HOST='localhost'))
                ctx.enter_context(patch.object(Path, 'is_file', return_value=True))
                ctx.enter_context(patch.object(h, 'fingerprint', return_value='match'))
                ctx.enter_context(patch.object(h.rosnode, 'get_node_names', return_value=[]))
                ctx.enter_context(patch.object(rospy, 'Publisher'))
                ctx.enter_context(patch.object(rospy, 'loginfo'))
                ctx.enter_context(patch.object(base, 'own_ugv', False))
                for name in ('launch', 'banner', 'ground', 'show_pair', 'check_ugv', 'wait_for'):
                    ctx.enter_context(patch.object(base, name))
                deploy = ctx.enter_context(patch.object(base, 'manage_ugv'))
                base.check_ugv.side_effect = [reuse, True, True]
                base.show_pair.return_value = '距离 0.3 m'
                events = []
                def wait(topic, *args, **kwargs):
                    events.append(('wait', topic))
                    if topic == '/map/frame_status':
                        return NS(configured=True)
                base.wait_for.side_effect = wait
                hw = h.Hardware.__new__(h.Hardware)
                hw.fixed = fixed
                data = dict(maps={base.mapping.name: dict(sha256='match')})
                hw.start(data, lambda level, message: events.append((level, message)))
                def index(text):
                    return next(i for i, (_, value) in enumerate(events) if text in value)
                self.assertLess(index('等待首帧'), index('/fastlio/odom_world'))
                self.assertLess(index('/fastlio/odom_world'), index('已输出里程计'))
                self.assertLess(index('/rc_record/status'), index('CH6 录包器就绪'))
                self.assertEqual(events[-2], ('wait', '/winch/duty'))
                self.assertIn('AUTO 和写出反馈已确认', events[-1][1])
                self.assertEqual(deploy.call_count, int(not fixed and not reuse))
                self.assertEqual(any('重定位成功' in text for _, text in events), not fixed)
                self.assertEqual(any('复用空闲' in text for _, text in events), reuse)
                self.assertEqual(hw.mode.publish.call_args_list[0][0], ('OFF',))
                self.assertEqual(hw.mode.publish.call_args_list[1][0], ('AUTO',))
                if fixed:
                    events.clear()
                    base.wait_for.side_effect = RuntimeError('未收到绞盘反馈')
                    with self.assertRaises(RuntimeError):
                        hw.start(data, lambda level, message: events.append((level, message)))
                    self.assertFalse(any('已确认' in text for _, text in events))

    def test_real_prepare_and_release(self):
        import console_session as cs
        import console_hardware as h
        from console_protocol import PROTOCOL, SCAN
        import uuid

        with ExitStack() as ctx:
            root = Path(ctx.enter_context(tempfile.TemporaryDirectory()))
            ctx.enter_context(patch.multiple(cs, TRIPS=root/'nav_test', STATE=root))
            ctx.enter_context(patch.object(rospy,'Subscriber'))
            ctx.enter_context(patch.object(rospy,'Publisher'))
            ctx.enter_context(patch.object(rospy,'Timer'))
            ctx.enter_context(patch.object(h.rosnode,'get_node_names',return_value=[]))
            ctx.enter_context(patch.object(h.rosservice,'get_service_list',return_value=list(h.SERVICES)))
            ctx.enter_context(patch('map_manager.site.Site.verify_map', return_value=Path('prior_grid.bin')))
            ctx.enter_context(patch.object(h.base,'map_valid', return_value=True))
            ctx.enter_context(patch.object(h,'verify'))
            cam = ctx.enter_context(patch.object(h,'CameraScanTelemetry'))
            cam.return_value.snapshot.return_value = {'ok':True}
            master = ctx.enter_context(patch.object(h.rosgraph,'Master'))
            proc = ctx.enter_context(patch.object(h.subprocess,'Popen'))
            killpg = ctx.enter_context(patch('tools.uav.dll_observer.os.killpg'))
            hw = h.Hardware('ugv',uuid.uuid4().hex)
            hw.mode = Mock()
            hw.ugv_gen = 1
            status = NS(connection_gen=1, ws_connected=True, ugv_alive=True, location_ok=True,
                        pose_fresh=True, odom_fresh=True, map_id=str(h.base.site.ugv['map_id']),
                        floor_id=h.base.site.ugv['floor_id'], why='')
            bridge = {'/ugv/status':status, '/ugv/state':NS(data='IDLE'),
                      '/ugv/odom':NS(twist=NS(twist=NS(linear=NS(x=0.,y=0.),angular=NS(z=0.)))),
                      '/ugv/pose':NS(pose=NS(position=NS(x=0.,y=0.,z=0.),orientation=NS(x=0.,y=0.,z=0.,w=1.)))}
            app = cs.Session(hw,'ugv',uuid.uuid4().hex)
            launched = []
            def launch(cmd, **kwargs):
                launched.append(cmd)
                p = Mock()
                p.poll.return_value = None
                return p
            proc.side_effect = launch
            def recorder(folder,prefix):
                hw.recording(NS(data=json.dumps(dict(bag_dir=folder,bag_prefix=prefix))), 'rc_session')
                return NS(success=True, deferred=False, active_bag_dir=folder, active_bag_prefix=prefix)
            ctx.enter_context(patch.object(rospy,'ServiceProxy',return_value=recorder))
            def signals():
                for key in hw.inputs.ttl:
                    hw.receive(NS(data='LOW',child_frame_id='uav_control'),key)
                hw.receive(NS(connected=True,armed=False,mode='POSCTL'),'/mavros/state')
                hw.receive(NS(landed_state=1),'/mavros/extended_state')
                hw.receive(NS(data='IDLE'),'/uav/state')
                hw.receive(NS(data=True),'/uav/ready')
                hw.receive(NS(data='1'),'/uav/_ego/status')
                hw.receive(NS(data=0),'/winch/duty')
                hw.receive(NS(data=1.),'/winch/distance')
                hw.receive(NS(data='OFF' if hw.mode.publish.called and hw.mode.publish.call_args.args[0] == 'OFF' else 'LOW'),'/winch/state')
                hw.receive(NS(data='state=IDLE bags=0 last=- rc_valid=True healthy=True'),'/rc_record/status')
                hw.receive(NS(data=json.dumps(dict(valid=True,state='LOCALIZED',map=h.base.mapping.name))),'/uav_reloc/status')
                for key, msg in bridge.items():
                    hw.receive(msg, key)
                hw.rest_since = time.monotonic()-h.UGV['stopped_s']
            tasks = {task['id']: task for task in app.data['tasks']}
            signals()
            hw.ugv_state = 'IDLE'
            rest = hw.rest_since
            healthy = hw.module_states()
            self.assertEqual(hw.rest_since, rest)
            self.assertTrue(all(level == 'ok' for level, _ in healthy.values()))
            hw.receive(NS(data='HIGH'), '/winch/state')
            self.assertEqual(hw.module_states(), healthy)
            hw.receive(NS(data=-1), '/winch/duty')
            self.assertEqual(hw.module_states()['绞盘'][0], 'error')
            hw.inputs.latest.pop('/fastlio/odom_world')
            self.assertEqual(hw.module_states()['定位融合'][0], 'warn')
            for task_id in ('uav_test7',)*2:
                t = tasks[task_id]
                signals()
                launched.clear()
                killpg.reset_mock()
                track = t.get('ugvTrack')
                if track:
                    status.map_id, status.floor_id = str(track['map_id']), str(track['floor_id'])
                master.return_value.getSystemState.return_value = [[],[],[]]
                b = dict(taskId=t['id'],revision=t['revision'],id=uuid.uuid4().hex,session=app.session,
                         mapKey=t['mapKey'],protocol=PROTOCOL,confirmed=True)
                app.command('prepare',b)
                self.assertEqual(app.active['state'],'preparing',app.active)
                self.assertEqual(len(launched),3 if t['id'] in SCAN else 2)
                self.assertTrue(t['dllObserver'])
                self.assertIn('start_observer.sh', launched[0][4])
                observer = hw.observer.process
                exited = cam.call_count == 1
                if exited:
                    observer.poll.return_value = 1  # Optional process can exit before READY.
                    hw.observer.announce()
                    self.assertIn('note', hw.observer.marker)
                self.assertEqual(hw.observer.marker['run'], str(hw.trip_directory))
                self.assertIn('relative_follow:='+('true' if t['id']=='uav_test7' else 'false'),launched[-1])
                self.assertFalse(any(a.startswith('roof_follow:') for a in launched[-1]))
                self.assertEqual(hw.record['rc_session'][1]['bag_prefix'],t['id'])
                master.return_value.getSystemState.return_value = [[('/mavros/setpoint_raw/local',['/uav'])],[],[]]
                app.tick()
                self.assertEqual(app.active['state'],'prepared',app.active)
                app.command('submit',b)
                signals()
                app.tick()
                self.assertEqual(launched[-1][-1],t['id'],app.active)
                app.child.poll.return_value = 0
                modules = list(hw.aux.values())
                app.tick()
                signals()
                app.tick()
                signals()
                app.tick()
                self.assertIsNone(app.active)
                self.assertFalse(hw.aux)
                self.assertIsNone(hw.observer.process)
                if exited:
                    killpg.assert_not_called()
                else:
                    killpg.assert_called_once_with(observer.pid, signal.SIGINT)
                    observer.wait.assert_called_once()
                self.assertEqual(hw.record['rc_session'][1]['bag_prefix'],'manual_ugv')
                for process in modules:
                    process.send_signal.assert_called_once()
                    process.wait.assert_called_once()
            self.assertEqual(cam.call_count,2)
            for manual in (tasks['uav_manual_ugv'], tasks['uav_manual_fixed']):
                self.assertFalse(manual['dllObserver'])
                hw.fixed = manual['attachProfile'] == 'fixed'
                with patch.object(hw, 'ready'), patch.object(hw, 'recorder'):
                    master.return_value.getSystemState.return_value = [[], [], []]
                    size = len(launched)
                    hw.prepare(manual, root)
                    hw.release()
                    self.assertEqual(len(launched), size)


@unittest.skipIf(rospy is None, '仅隔离 Noetic')
class MapSwitch(unittest.TestCase):
    def setUp(self):
        import console_session
        from console_hardware import base
        self.base = base
        ctx = ExitStack()
        self.addCleanup(ctx.close)
        self.now = 10.
        self.initial = self.health(10.)
        self.loaded = self.health(12.75, floor_id='2')
        ctx.enter_context(patch.multiple(base, own_ugv=False, site=NS(ugv=dict(map_id='1', floor_id='2')),
                                         time=NS(monotonic=lambda: self.now, sleep=lambda _: None)))
        self.manage = ctx.enter_context(patch.object(base, 'manage_ugv'))
        self.ros = ctx.enter_context(patch.object(base, 'rospy'))
        self.ros.is_shutdown.return_value = False
        self.ros.get_time.side_effect = lambda: self.now
        self.ros.wait_for_message.side_effect = [self.initial, self.loaded]
        self.request = self.ros.ServiceProxy.return_value
        self.request.return_value = NS(accepted=True)
        self.stream = ctx.enter_context(patch.object(base, 'Queue')).return_value
        self.stream.empty.return_value = True
        self.events = self.samples()
        def advance(timeout):
            topic, self.now, msg = next(self.events)
            return topic, self.now, msg
        self.stream.get.side_effect = advance

    @staticmethod
    def health(t, **changes):
        fields = dict(header=NS(stamp=rospy.Time.from_sec(t)), connection_gen=3, ws_connected=True,
                      ugv_alive=True, odom_fresh=True, location_ok=True, map_id='1', floor_id='1')
        fields.update(changes)
        return NS(**fields)

    @staticmethod
    def odom(t, speed=0.):
        return NS(header=NS(stamp=rospy.Time.from_sec(t)),
                  twist=NS(twist=NS(linear=NS(x=speed, y=0.), angular=NS(z=0.))))

    def samples(self, fault=None):
        for i in range(12):
            t = 10.+i/4
            if fault and i == 5:
                yield fault
            if i % 2 == 0:
                yield '/ugv/status', t, self.health(t)
            yield '/ugv/state', t, NS(data='IDLE')
            yield '/ugv/odom', t, self.odom(t)
            if i % 4 == 0:
                yield '/mavros/state', t, NS(connected=True, armed=False)
        # 首条着地回执比连续停稳完成晚 0.75 s，期间仍有新轮速。
        yield '/mavros/extended_state', t, NS(landed_state=1)

    def test_confirmed_map_and_generation(self):
        seen = dict(mapId='1', floorId='1', generation=3)
        for field, value in [('generation', 1), ('mapId', '2'), ('floorId', '3')]:
            with self.subTest(field=field):
                self.ros.wait_for_message.side_effect = [self.initial]
                with self.assertRaisesRegex(RuntimeError, '连接已变化|确认时'):
                    self.base.set_map_once(dict(seen, **{field:value}))
        self.ros.wait_for_message.side_effect = [self.loaded]
        self.now = 12.75
        self.base.set_map_once(seen)
        self.request.assert_not_called()

    def test_confirmed_switch_requires_localization(self):
        self.loaded.location_ok = False
        # 已完成加载但定位无效，模拟等待至原有超时。
        self.base.time.sleep = lambda _: setattr(self, "now", self.now + self.base.LIMITS["readiness"]["startup_s"] + 1)
        with self.assertRaisesRegex(RuntimeError, "/ugv/status 未就绪"):
            self.base.set_map_once(dict(mapId="1", floorId="1", generation=3))
        self.request.assert_called_once_with("1", "2", 0)

    def test_late_ground_evidence_and_reuse(self):
        self.base.set_map_once()
        self.request.assert_called_once_with('1', '2', 0)
        self.manage.assert_not_called()
        self.assertFalse(self.base.own_ugv)
        self.assertEqual(self.ros.Subscriber.return_value.unregister.call_count, 5)

    def test_abort_even_if_next_sample_recovers(self):
        for fault, reason in [
                (('/ugv/state', 11.1, NS(data='MOVING')), '未空闲'),
                (('/ugv/odom', 11.1, self.odom(11.1, .2)), '未停稳'),
                (('/ugv/odom', 11.1, self.odom(10.)), '时间戳'),
                (('/ugv/odom', 11.6, self.odom(11.6)), '反馈中断'),
                (('/ugv/status', 11.1, self.health(11.1, floor_id='3')), '楼层已变化'),
                (('/ugv/status', 11.1, self.health(11.1, connection_gen=4)), '连接已变化'),
                (('/ugv/status', 11.1, self.health(11.1, odom_fresh=False)), '轮速失效'),
                (('/mavros/state', 11.1, NS(connected=True, armed=True)), '上锁'),
                (('/mavros/extended_state', 11.1, NS(landed_state=2)), '着地')]:
            with self.subTest(reason=reason):
                self.now = 10.
                self.ros.wait_for_message.side_effect = [self.initial]
                self.events = self.samples(fault)
                with self.assertRaisesRegex(RuntimeError, reason):
                    self.base.set_map_once()
                self.request.assert_not_called()
                self.manage.assert_not_called()

    def test_rejected_once_and_cleanup_only_owned_ugv(self):
        self.initial.ugv_alive = False
        self.request.return_value = NS(accepted=False, reason='拒绝切图')
        with self.assertRaisesRegex(RuntimeError, '拒绝切图'):
            self.base.set_map_once()
        self.assertTrue(self.base.own_ugv)
        self.request.assert_called_once()
        with patch.object(self.base.signal, 'signal'), patch.object(self.base, 'banner'):
            self.assertTrue(self.base.cleanup())
        self.assertEqual(self.manage.call_args_list, [call('start'), call('stop')])

    def test_accepted_does_not_bypass_generation_check(self):
        self.loaded.connection_gen += 1
        with self.assertRaisesRegex(RuntimeError, '连接已变化'):
            self.base.set_map_once()
        self.request.assert_called_once()
