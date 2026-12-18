"""Noetic only, synthetic messages & processes. No Master or device connection."""
from contextlib import ExitStack
import json
import signal
from pathlib import Path
import tempfile
import time
from types import SimpleNamespace as NS
import unittest
from unittest.mock import Mock, patch

try:
    import rospy
except ImportError:
    rospy = None


@unittest.skipIf(rospy is None, '仅隔离 Noetic')
class BoardAdapter(unittest.TestCase):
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
