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
            ctx.enter_context(patch.object(h,'preflight'))
            ctx.enter_context(patch.object(h,'verify'))
            cam = ctx.enter_context(patch.object(h,'CameraScanTelemetry'))
            cam.return_value.snapshot.return_value = {'ok':True}
            master = ctx.enter_context(patch.object(h.rosgraph,'Master'))
            proc = ctx.enter_context(patch.object(h.subprocess,'Popen'))
            killpg = ctx.enter_context(patch('tools.uav.dll_observer.os.killpg'))
            hw = h.Hardware('car')
            hw.mode = Mock()
            hw.car = Mock()
            ctx.enter_context(patch.object(h,'car_state',return_value=({'pose':1},'')))
            bridge = {'/ugv/state':dict(data='IDLE'),
                      '/ugv/odom':{'twist':{'twist':dict(linear=dict(x=0.,y=0.),angular=dict(z=0.))}},
                      '/ugv/pose':dict(pose=dict(position=dict(x=0.,y=0.,z=0.),orientation=dict(x=0.,y=0.,z=0.,w=1.)))}
            hw.car.get.side_effect = lambda key,*args: bridge.get(key)
            app = cs.Session(hw,'car',uuid.uuid4().hex)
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
                    hw.receive(NS(data='LOW',child_frame_id='uav_base'),key)
                hw.receive(NS(connected=True,armed=False,mode='POSCTL'),'/mavros/state')
                hw.receive(NS(landed_state=1),'/mavros/extended_state')
                hw.receive(NS(data='IDLE'),'/uav/state')
                hw.receive(NS(data=True),'/uav/ready')
                hw.receive(NS(data='1'),'/uav/_ego/status')
                hw.receive(NS(data=0),'/winch/duty')
                hw.receive(NS(data=1.),'/winch/distance')
                hw.receive(NS(data='OFF' if hw.mode.publish.called and hw.mode.publish.call_args.args[0] == 'OFF' else 'LOW'),'/winch/state')
                hw.receive(NS(data='state=IDLE bags=0 last=- rc_valid=True healthy=True'),'/rc_record/status')
                hw.receive(NS(data=json.dumps(dict(valid=True,state='LOCALIZED',map=h.base.mapping.name))),'/drone_reloc/status')
                hw.rest_since = time.monotonic()-h.CAR['stopped_s']
            tasks = {task['id']: task for task in app.data['tasks']}
            for task_id in ('uav_test5', 'uav_test6', 'uav_test4', 'uav_test7'):
                t = tasks[task_id]
                signals()
                launched.clear()
                killpg.reset_mock()
                track = t.get('carTrack')
                if track:
                    bridge['/current_floormap']=dict(mapId=track['map_id'],floorId=track['floor_id'])
                master.return_value.getSystemState.return_value = [[],[],[]]
                b = dict(taskId=t['id'],revision=t['revision'],id=uuid.uuid4().hex,session=app.session,
                         mapKey=t['mapKey'],protocol=PROTOCOL,confirmed=True)
                app.command('prepare',b)
                self.assertEqual(app.active['state'],'preparing',app.active)
                self.assertEqual(len(launched),3 if t['id'] in SCAN else 2)
                self.assertTrue(t['dllObserver'])
                self.assertIn('start_observer.sh', launched[0][4])
                observer = hw.observer.process
                exited = task_id in ('uav_test5', 'uav_test6')
                if exited:
                    observer.poll.return_value = 1  # Optional process can exit before READY.
                    hw.observer.announce()
                    self.assertIn('note', hw.observer.marker)
                self.assertEqual(hw.observer.marker['run'], str(hw.trip_directory))
                self.assertIn('roof_follow:='+('true' if t['id']=='uav_test5' else 'false'),launched[-1])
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
                self.assertEqual(hw.record['rc_session'][1]['bag_prefix'],'manual_car')
                for process in modules:
                    process.send_signal.assert_called_once()
                    process.wait.assert_called_once()
            self.assertEqual(cam.call_count,2)
            for manual in (tasks['uav_manual_car'], tasks['uav_manual_fixed']):
                self.assertFalse(manual['dllObserver'])
                hw.fixed = manual['attachProfile'] == 'fixed'
                with patch.object(hw, 'ready'), patch.object(hw, 'recorder'):
                    master.return_value.getSystemState.return_value = [[], [], []]
                    size = len(launched)
                    hw.prepare(manual, root)
                    hw.release()
                    self.assertEqual(len(launched), size)
