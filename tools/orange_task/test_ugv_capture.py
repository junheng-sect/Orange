"""本机隔离回归。模拟 M65 与板端，绝不启动 ROS 节点或接触硬件。"""
from contextlib import ExitStack, nullcontext
from hashlib import sha256
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace as NS
from unittest.mock import Mock, patch
import json
import os
import subprocess
import sys
import time
import unittest

from . import capture, gateway, ugv_capture as ugv, ugv_capture_device as device

SID = '9'*32
OTHER = '1'*32
READY = dict(available=True, vehicle=True, lidar=True, imu=True, odom=True, tf=True,
             storage=True, freeBytes=65536, message='就绪')
PAYLOAD = b'mock robot native ROS sensor stream'


def fake_collect(out, update, stopping, recovering):
    mode = os.environ['SIMULATE_UGV']
    state = out/'state.json'
    if not recovering:
        state.write_text('{"recording":true}')
        if mode == 'crash':
            os._exit(9)
        if mode == 'unknown':
            raise RuntimeError('启动回执丢失')
    if not recovering or mode == 'unknown':
        if not stopping():
            update('recording', '正在录制', elapsedS=2, pathM=2.5, distanceM=1, bytes=123)
        until = time.monotonic()+10
        while not stopping():
            if time.monotonic() > until:
                raise RuntimeError('模拟等待超时')
            time.sleep(.01)
        update('stopping', '正在封包')
        (out/'stop_once').open('x').close()
        state.write_text('{"completed_stop":{"size_bytes":123}}')
        if mode == 'retry':
            raise RuntimeError('模拟回传失败')
    update('pulling', '正在回传')
    time.sleep(.05)
    (out/'newmap.bag').write_bytes(PAYLOAD)
    (out/'ugv_bag_meta.json').write_text(json.dumps(dict(
        sha256=sha256(PAYLOAD).hexdigest(), size_bytes=len(PAYLOAD),
        session_id=out.name, pulled=True)))
    (out/'secret').write_bytes(b'not for download')
    state.unlink()
    return 'saved', '已完成', dict(lidarCount=8, imuCount=72, odomCount=32)


class GatewayTests(unittest.TestCase):
    def setUp(self):
        stack = ExitStack()
        self.addCleanup(stack.close)
        self.tmp = Path(stack.enter_context(TemporaryDirectory())).resolve()
        self.root = self.tmp/'.local/share/orange-monitor/ugv-v1'
        self.mapping = self.tmp/'test_data/m65_mapping'
        self.proc = []
        self.mode = 'normal'
        self.base = 'stopped'
        def rpc(name, params):
            self.assertEqual((name, params), ('status', {}))
            return dict(state=self.base)
        stack.enter_context(patch.multiple(ugv, ROOT=self.root, MAPPING=self.mapping,
                                           preflight=lambda: dict(READY)))
        stack.enter_context(patch.multiple(capture, ROOT=self.tmp/'handheld', BASE_LOCK=self.tmp/'base.lock'))
        stack.enter_context(patch.multiple(gateway.board, STATE=self.tmp/'state', rpc=rpc))
        popen = subprocess.Popen

        def spawn(argv, **opts):
            self.assertEqual(argv[:2], ['bash', '-c'])
            self.assertIn('tools.orange_task.ugv_capture', argv[2])
            self.assertTrue(opts['start_new_session'])
            self.assertEqual(len(opts['pass_fds']), 4)
            proc = popen([sys.executable, '-uB', '-m', 'tools.orange_task.test_ugv_capture', argv[-1]],
                         env=dict(os.environ, HOME=str(self.tmp), SIMULATE_UGV=self.mode), **opts)
            self.proc.append(proc)
            return proc
        stack.enter_context(patch.object(subprocess, 'Popen', spawn))
        self.a, self.b = gateway.Gateway(), gateway.Gateway()
        stack.callback(self.a.close)
        stack.callback(self.b.close)
        stack.callback(self.finish_children)

    def finish_children(self):
        for proc in self.proc:
            if proc.poll() is None:
                proc.terminate()
            proc.wait(timeout=5)

    def call(self, op, **params):
        return self.a.call('ugvCapture'+op, params)

    def wait(self, phase):
        for _ in range(500):
            v = self.call('Status', id=SID)
            if v['phase'] == phase:
                return v
            time.sleep(.01)
        self.fail(str(v)+(self.root/SID/'worker.log').read_text())

    def test_protocol_locks_and_pending(self):
        self.assertIn(ugv.FEATURE, self.a.call('capabilities', {})['features'])
        self.assertEqual(self.call('Check'), READY)
        self.assertFalse(self.root.exists())
        for bad in ({'id': '../', 'name': ''}, {'id': SID, 'name': '..'},
                    {'name': 'test', 'id': SID, 'host': 'test'}):
            with self.assertRaises(ValueError):
                self.call('Start', **bad)
        self.base='running'
        self.assertFalse(self.call('Check')['available'])
        with self.assertRaises(ValueError):
            self.call('Start', id=SID, name='')
        self.base='stopped'
        self.mapping.mkdir(parents=True)
        for lock in (self.mapping/'.record.lock', capture.BASE_LOCK, 'mn_four.lock', 'start.lock'):
            with gateway.locked(lock):
                self.assertFalse(self.call('Check')['available'])
                with self.assertRaises(ValueError):
                    self.call('Start', id=SID, name='')
        (self.mapping/'06').mkdir()
        (self.mapping/'06/state.json').write_text('{}')
        with self.assertRaisesRegex(ValueError, '未收尾'):
            self.call('Start', id=SID, name='')
        self.assertFalse(self.proc)

    def test_disconnect_attach_stop_and_download(self):
        self.a.preview = {'planId': 'previous'}
        one = self.call('Start', id=SID, name='  第一廊  ')
        self.assertIsNone(self.a.preview)
        self.assertEqual(one['name'], '第一廊')
        self.assertTrue(one['attached'])
        pos = self.wait('recording')
        self.assertEqual((pos['pathM'],pos['distanceM']),(2.5,1))
        self.assertEqual(self.call('History'), [])
        self.assertFalse(self.call('Check')['available'])
        for op, payload in [('ugvCaptureStart', dict(id=OTHER, name='')),
                            ('captureStart',dict(id=SID,name='')), ('captureStop',dict(id=SID)),
                            ('import',dict(archive='')), ('ugvCaptureRetry',dict(id=SID))]:
            with self.assertRaises(ValueError):
                self.a.call(op,payload)
        with self.assertRaises(ValueError):
            self.b.call('ugvCaptureAttach',{'id':SID})
        self.a.close()
        self.a, self.b = self.b, self.a
        self.assertFalse(self.call('Start',id=SID,name='')['attached'])
        self.assertIsNone(self.proc[0].poll())
        with self.assertRaises(ValueError):
            self.call('Stop',id=SID)
        self.assertTrue(self.call('Attach',id=SID)['attached'])
        self.call('Stop',id=SID)
        self.call('Stop',id=SID)
        self.proc[0].wait(timeout=5)
        done=self.wait('saved')
        self.assertEqual((done['imuCount'],done['lidarCount'],done['odomCount']),(72,8,32))
        self.assertEqual(done['files'][0]['sha256'],sha256(PAYLOAD).hexdigest())
        self.assertEqual(tuple(f['name'] for f in done['files']),ugv.FILES)
        self.assertEqual(self.call('History'),[done])
        self.assertEqual(len(self.proc),1)
        self.assertIsNone(self.call('Status',id=''))
        bag=Path(done['directory'])/'newmap.bag'
        bag.unlink()
        bag.symlink_to(self.tmp/'unlisted')
        self.assertEqual(self.call('History')[0]['files'],[])

    def test_retry_after_sealing(self):
        self.mode='retry'
        self.call('Start',id=SID,name='')
        self.wait('recording')
        self.call('Stop',id=SID)
        self.wait('retry')
        self.a.close()
        with self.assertRaises(ValueError):
            self.call('Retry',id=SID)
        self.assertTrue(self.call('Attach',id=SID)['attached'])
        self.call('Retry',id=SID)
        self.wait('saved')
        self.assertEqual(len(self.proc),1)

    def test_lost_start_response_does_not_replay(self):
        self.mode='unknown'
        self.call('Start',id=SID,name='')
        self.wait('unknown')
        self.call('Retry',id=SID)
        self.wait('recording')
        self.call('Stop',id=SID)
        self.wait('saved')
        self.assertEqual(len(self.proc),1)

    def test_worker_crash_then_explicit_recovery(self):
        self.mode='crash'
        self.call('Start',id=SID,name='')
        self.proc[0].wait(timeout=5)
        self.assertEqual(self.wait('unknown')['files'],[])
        self.a.close()
        self.assertFalse(self.call('Check')['available'])
        with self.assertRaises(ValueError):
            self.a.call('captureStart',dict(id=OTHER,name=''))
        self.call('Attach',id=SID)
        self.call('Retry',id=SID)
        self.wait('saved')
        self.assertEqual(len(self.proc),2)


class DeviceTests(unittest.TestCase):
    def test_probe(self):
        with patch.object(device, 'endpoints', return_value=['unit-test:9090']), \
             patch.object(device, 'MappingRecorder') as factory, \
             patch.object(device.shutil, 'disk_usage',return_value=NS(free=2**32)):
            ssh=factory.return_value.ssh
            for free,sensors,want in [(900,'lidar imu odom tf/scan tf/imu_link',True),
                                      (0,'lidar imu odom tf/scan tf/imu_link',False),
                                      (900,'lidar imu odom tf/scan',False),
                                      (900,'lidar odom tf/scan tf/imu_link',False)]:
                ssh.run.side_effect=[(0,'M65_FREE='+str(free)),(0,'M65_INPUTS='+sensors)]
                chk,rec=device.probe(Path.cwd())
                self.assertEqual(chk['available'],want)
                self.assertEqual(bool(rec),want)

    def test_native_topics_and_status_identity(self):
        r=device.MappingRecorder('offline:9090',ssh_client=Mock())
        self.assertEqual(r.topics,('/scan','/imu/data','/raw_odom','/tf','/tf_static'))
        self.assertEqual(r.duration_s,1800)
        self.assertEqual(r.cleanup_stale(),0)
        r.ssh.run.assert_not_called()
        r.ssh.run.return_value=(0,'M65_PID=112\nM65_ST=111\nM65_SIZE=90')
        state=dict(remote_dir='/var/tmp/test',remote_bag='/var/tmp/test/newmap.bag',pid=112,starttime='111')
        self.assertEqual(r.inspect(state)[0],'active')
        with self.assertRaises(ValueError):
            r.inspect(dict(state,pid=123))
        r.ssh.run.return_value=(0,'M65_SEALED=1\nM65_SHA='+'f'*64+'\nM65_SIZE=312')
        self.assertEqual(r.inspect(state)[1]['size_bytes'],312)

    def test_distance_loss(self):
        def msg(t,x,y):
            return dict(header=dict(stamp=dict(secs=t,nsecs=1)),pose=dict(pose=dict(position=dict(x=x,y=y))))
        d=device.Distance()
        self.assertEqual(d.sample(None),(None,None))
        self.assertEqual(d.sample(msg(1,0,0)),(0,0))
        self.assertEqual(d.sample(msg(2,3,4)),(5,5))
        self.assertEqual(d.sample(msg(3,3,0)),(9,3))
        self.assertEqual(d.sample(None),(None,None))
        self.assertEqual(d.sample(msg(4,3,1)),(None,None))

    def test_growth_and_manual_ending(self):
        rec=Mock(duration_s=1800,endpoint='mock:9090')
        rec.inspect.side_effect=[('active',dict(size_bytes=1024)),('active',dict(size_bytes=2048))]
        checks=[]
        with patch.object(device, 'Bridge') as bridge, patch.object(device,'time') as tm:
            bridge.return_value.get.return_value=None
            tm.monotonic.side_effect=[10,10,15,16]
            tm.time.return_value=50
            outcome=device._monitor(rec,dict(start_board_wall_s=50),
                                    lambda phase,*a,**kw:checks.append((phase,kw['bytes'])),
                                    lambda: len(checks)==2,False)
        self.assertEqual(checks,[('initializing',1024), ('recording',2048)])
        self.assertEqual(outcome,('stop',{},''))
        rec.stop.assert_not_called()
        bridge.return_value.stop.set.assert_called_once()

    def test_no_growth(self):
        rec=Mock(duration_s=1800,endpoint='mock:9090')
        rec.inspect.return_value=('active',dict(size_bytes=1024))
        with patch.object(device, 'Bridge') as bridge, patch.object(device,'time') as tm:
            bridge.return_value.get.return_value=None
            tm.monotonic.side_effect=[10,10,15,10,10,15]
            tm.time.return_value=50
            args=(rec,dict(start_board_wall_s=50),Mock(),lambda:False)
            self.assertEqual(device._monitor(*args,False)[0],'stop')
            with self.assertRaisesRegex(ValueError,'未继续增长'):
                device._monitor(*args,True)
        rec.stop.assert_not_called()

    def test_lost_start_ack_retains_intent_and_never_restarts(self):
        with TemporaryDirectory() as root:
            out=Path(root)
            rec=device.MappingRecorder('offline:9090',ssh_client=Mock())
            rec.ssh.run.side_effect=TimeoutError('回执丢失')
            with patch.object(device,'probe',return_value=(READY,rec)):
                with self.assertRaises(TimeoutError):
                    device.collect(out,Mock(),lambda:False,False)
            state=json.loads((out/'state.json').read_text())
            self.assertEqual(state['remote_bag'],device.REMOTE+'/'+out.name+'/newmap.bag')
            rec.ssh.run.side_effect=None
            rec.ssh.run.return_value=(0,'M65_PID=104\nM65_ST=5432\nM65_SIZE=100')
            with patch.object(device,'MappingRecorder',return_value=rec), \
                 patch.object(rec,'start') as start, patch.object(rec,'stop') as stop, \
                 patch.object(device,'_monitor',side_effect=RuntimeError('继续观察')) as monitor:
                with self.assertRaisesRegex(RuntimeError,'继续观察'):
                    device.collect(out,Mock(),lambda:False,True)
                start.assert_not_called()
                stop.assert_not_called()
                self.assertEqual(monitor.call_args.args[1]['pid'],104)

    def test_recover_sealed_does_not_signal_process(self):
        with TemporaryDirectory() as root:
            out=Path(root)
            rec=device.MappingRecorder('offline:9090',ssh_client=Mock(),verify_bag_fn=None)
            state=out/'state.json'
            remote=device.REMOTE+'/'+out.name
            info=dict(session_id=out.name,endpoint=rec.endpoint,ugv_host=rec.host,
                      remote_dir=remote,remote_bag=remote+'/newmap.bag',bag_name=device.BAG,
                      start_board_wall_s=time.time())
            device.write_json_atomic(state,info)
            rec.ssh.run.return_value=(0,'M65_SEALED=1\nM65_SIZE=%d\nM65_SHA=%s'%(len(PAYLOAD),sha256(PAYLOAD).hexdigest()))
            events=[]
            def http(*a,**kw):
                rec.on_pull()
                return 3001,1,'1'
            rec.download_fn=lambda url,p,*_: p.write_bytes(PAYLOAD)
            with patch.object(device,'MappingRecorder',return_value=rec),patch.object(rec,'_start_remote_http',http), \
                 patch.object(rec,'_stop_remote_http'),patch.object(rec,'_stop_remote_recorder') as stop, \
                 patch.object(device,'audit',return_value=('partial','ok',{})):
                phase,_,_=device.collect(out,lambda phase,msg:events.append(phase),lambda:False,True)
            self.assertEqual(phase,'partial')
            self.assertFalse(state.exists())
            self.assertIn('pulling',events)
            self.assertEqual((out/'newmap.bag').read_bytes(),PAYLOAD)
            self.assertEqual(json.loads((out/device.DEFAULT_META_NAME).read_text())['remote_bag_preserved'],info['remote_bag'])
            stop.assert_not_called()

    def test_verify_closed_data(self):
        bag=Mock()
        bag.get_type_and_topic_info.return_value=NS(topics={
            k:NS(msg_type=t,message_count=4) for k,t in zip(device.TOPICS,(*device.EXPECTED,'tf2_msgs/TFMessage'))})
        bag.get_end_time.return_value=5.
        bag.get_start_time.return_value=2.
        def tf(name):
            return NS(header=NS(frame_id='base_footprint'),child_frame_id=name)
        def transforms(*names):
            return [('tf',NS(transforms=list(map(tf,names))),0)]
        with patch.dict(sys.modules,rosbag=Mock(Bag=Mock(return_value=nullcontext(bag)))):
            bag.read_messages.return_value=transforms('scan')
            self.assertEqual(device.audit('mock')[0],'partial')
            bag.read_messages.return_value=transforms('scan','imu_link')
            self.assertEqual(device.audit('mock'),('saved','封包与回传校验通过，车端原包保留。未执行建图',
                                                  dict(elapsedS=3,lidarCount=4,imuCount=4,odomCount=4)))
            del bag.get_type_and_topic_info.return_value.topics['/imu/data']
            self.assertEqual(device.audit('mock')[0],'partial')


if __name__ == '__main__':
    ugv.worker(sys.argv[1],fake_collect)
