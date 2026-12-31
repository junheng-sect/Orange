"""任务协议、跨进程锁、签名及只读接回回归。所有资源均为临时目录或模拟硬件。"""
import base64
from contextlib import ExitStack
import json
import os
from pathlib import Path
import socket
import subprocess
import sys
from tempfile import TemporaryDirectory
import time
from types import SimpleNamespace as NS
import unittest
from unittest.mock import patch

from . import archive, gateway, job, plan, telemetry
from .simulate import simulate
from map_manager.validator import read
from tools.uav.mn_pace import Pace


class Packages(unittest.TestCase):
    def setUp(self):
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        self.keys = self.root/'keys'
        archive.keygen(self.keys)
        self.public = self.keys/'publisher.pem'
        self.source = read(Path(__file__).with_name('example.yaml'))
        self.task = plan.prepare(self.source)
        self.payload = archive.sign(self.task, self.keys/'publisher.key')

    def test_package(self):
        self.assertEqual(archive.verify(self.payload, self.public), self.task)
        self.assertEqual(archive.sign(self.task, self.keys/'publisher.key'), self.payload)
        self.assertEqual((self.keys/'publisher.key').stat().st_mode & 0o077, 0)
        archive.keygen(self.root/'other')
        with self.assertRaisesRegex(ValueError, '签名'):
            archive.verify(self.payload, self.root/'other/publisher.pem')
        for broken in (self.payload[:-1], self.payload+b'data',
                       self.payload.replace(b'A1', b'P1'), b'', b'x'*(archive.MAX_ARCHIVE+1)):
            with self.assertRaises(ValueError):
                archive.verify(broken, self.public)

    def test_unknown_or_ambiguous_fields(self):
        for extra in [dict(command='ignored'), dict(frame='uav_map'), dict(stations=[]),
                      dict(site='mn_four'), dict(id=True), dict(version=2.0)]:
            with self.assertRaises(ValueError):
                plan.prepare(dict(self.source, **extra))
        point = self.source['stations'][1]['targets'][0]
        for k,v in [('id','A1'),('hover_s',0),('hover_s',True),('xyz',[1,2,float('nan')]),
                    ('yaw_deg',float('inf'))]:
            with patch.dict(point,{k:v}), self.assertRaises(ValueError):
                plan.prepare(self.source)
        for field in ('siteSignature','mapSha256','profileRevision','schema'):
            with self.assertRaises(ValueError):
                plan.prepare(dict(self.task, **{field:'bad'}),signed=True)

    def test_speed_scope(self):
        fast = plan.preset('uav_mn_four_15',Pace('fast',4,4))
        plan.prepare(fast)
        fast['stations'][0]['x'] += .001
        with self.assertRaises(ValueError):
            plan.prepare(fast)
        with self.assertRaises(ValueError):
            plan.prepare(dict(self.source, pace=Pace('fast',4,4).as_dict()))

    def test_demo_roundtrip(self):
        execution = plan.compile_plan(self.task)
        self.assertEqual(execution['transfers'][0]['points'][-2][2], 1.85)
        self.assertEqual(execution['transfers'][0]['points'][-1][2], 1.66)
        self.assertEqual(simulate(execution)['progress'], 5)

    def test_pose(self):
        msg = NS(header=NS(frame_id='uav_map'), pose=NS(position=NS(x=2,y=0,z=3),
                                                       orientation=NS(w=1,x=0,y=0,z=0)))
        pose = telemetry.pose(msg, 'uav_map', dict(x=1,y=2,z=3,yaw_deg=90))
        self.assertAlmostEqual(pose['x'],1)
        self.assertEqual((pose['y'],pose['z'],pose['yaw_deg']), (4,6,90))
        self.assertIsNone(telemetry.pose(msg,'map'))
        msg.pose.position.x = float('nan')
        self.assertIsNone(telemetry.pose(msg,'uav_map'))

    def test_arm_deadline_and_airborne_finish(self):
        run = job.Job(plan.compile_plan(self.task),'a'*32)
        stale = time.monotonic()-job.FRESH-1
        view = dict(session='b'*32, state='ready',active=dict(state='running',phase='WAIT_ARM',
                    message='等待人工解锁',canCancel=True), armPrompt=True,
                    armFreshMs=int(job.FRESH*1000),monitor={'ground':True})
        run.update(view,stale)
        self.assertEqual(run.snapshot()['armFreshMs'],0)
        self.assertFalse(run.snapshot()['canFinish'])
        run.update(view,time.monotonic())
        self.assertGreater(run.snapshot()['armFreshMs'],0)
        view['monitor']['ground'] = False
        view['active']['phase'] = 'TAKEOFF'
        run.update(view,time.monotonic())
        self.assertEqual(run.snapshot()['armFreshMs'],0)
        with self.assertRaises(ValueError):
            run.snapshot(job.identity(run.snapshot()))
        self.assertFalse(run.stop.is_set())

    def test_capture_invalidates_other_gateway_preview(self):
        # 两个连接不共享内存。模拟录包进程已收尾，任务进程只能由替身接收。
        board, handheld, ugv = gateway.board, gateway.capture, gateway.ugv_capture
        verify = archive.verify
        with ExitStack() as stack:
            stack.enter_context(patch.multiple(board, STATE=self.root, rpc=lambda *_: dict(state='stopped')))
            stack.enter_context(patch.multiple(handheld, ROOT=self.root/'handheld', BASE_LOCK=self.root/'base.lock'))
            stack.enter_context(patch.multiple(ugv, ROOT=self.root/'ugv', MAPPING=self.root/'m65'))
            stack.enter_context(patch.object(archive, 'verify', lambda raw: verify(raw, self.public)))
            stack.enter_context(patch.object(plan, 'check_map'))
            stack.enter_context(patch.object(gateway, 'running', side_effect=job.status))
            spawn = stack.enter_context(patch.object(gateway, 'spawn', return_value=None))
            operator, mapper = gateway.Gateway(), gateway.Gateway()
            stack.callback(operator.close)
            stack.callback(mapper.close)
            params = dict(archive=base64.b64encode(self.payload).decode())
            for prefix, spec in [('capture', handheld), ('ugvCapture', ugv)]:
                with self.subTest(capture=prefix):
                    preview = operator.call('import', params)
                    request = dict(planId=preview['planId'], requestId='7'*32, confirmed=True)
                    with patch.object(spec, 'spawn', return_value=None):
                        # 工作进程未录到有效数据便退出，设备重新空闲，原预检同样应失效。
                        done = mapper.call(prefix+'Start', dict(id='a'*32, name=''))
                    self.assertEqual(done['phase'], 'failed')
                    self.assertIsNone(mapper.call(prefix+'Status', dict(id='')))
                    self.assertEqual(board.read(spec.current_file()), done['id'])
                    with self.assertRaisesRegex(ValueError, '重新核验'):
                        operator.call('start', request)
                    self.assertIsNone(operator.preview)
                    self.assertIsNone(operator.payload)
                    spawn.assert_not_called()
            preview = operator.call('import', params)
            operator.call('start', dict(request, planId=preview['planId']))
            spawn.assert_called_once()

    def test_import_and_reconnect(self):
        # 使用真实进程及 Unix socket，子进程只允许模拟底座。进程在第一个网关退出后仍能收尾。
        with ExitStack() as stack:
            mock = lambda target, **kwargs: stack.enter_context(patch.multiple(target, **kwargs))
            mock(job.board, STATE=self.root, SOCKET=str(self.root/'no_ros'),
                 rpc=lambda op,body: {'state':'stopped'} if op=='status' else self.fail(op))
            mock(gateway, SOCKET=self.root/'monitor.sock')
            mock(plan, check_map=lambda *args:None)
            verify = archive.verify
            mock(archive, verify=lambda raw:verify(raw,self.public))
            popen = subprocess.Popen
            children = []
            def simulator(argv, **kwargs):
                self.assertIn('tools.orange_task.job', argv)
                argv[argv.index('tools.orange_task.job')] = 'tools.orange_task.test_task'
                children.append(popen(argv, env=dict(os.environ,HOME=str(self.root)), **kwargs))
                return children[-1]
            mock(subprocess,Popen=simulator)
            a, b = gateway.Gateway(), gateway.Gateway()
            stack.callback(a.close)
            stack.callback(b.close)
            params = dict(archive=base64.b64encode(self.payload).decode())
            preview = a.call('import',params)
            self.assertFalse(children)
            request = dict(planId=preview['planId'],requestId='7'*32,confirmed=True)
            for extra in [dict(confirmed=False),dict(requestId='../path'),dict(planId='stale')]:
                with self.assertRaises(ValueError):
                    a.call('start',dict(request,**extra))
            self.assertFalse(children)
            def wait_until(predicate):
                for _ in range(300):
                    current = b.call('status',{})
                    if predicate(current):
                        return current
                    time.sleep(.04)
                self.fail(str(current)+(self.root/'monitor-worker.log').read_text())
            try:
                start = a.call('start',request)
                self.assertEqual(start['tripId'],request['requestId'])
                with self.assertRaises(ValueError):
                    a.call('start',request)
                current = wait_until(lambda s:s['session'])
                identity = job.identity(current)
                self.assertFalse(current['attached'])
                self.assertEqual(b.call('current',identity),preview)
                with self.assertRaises(ValueError):
                    b.call('attach',identity)
                a.close()
                with self.assertRaises(ValueError):
                    b.call('attach',dict(identity,tripId='8'*32))
                # 无操作员期间工作进程继续采集。查询不附着、不取得地面许可。
                observed = wait_until(lambda s:s['progress'] and s.get('diagnostics', {}).get('latest'))
                self.assertTrue(all(isinstance(line, str) for line in observed['logs']))
                before = b.call('events', dict(identity, after=0))
                self.assertEqual(before['planId'],preview['planId'])
                self.assertFalse(b.call('status',{})['attached'])
                self.assertFalse(b.call('status',{})['canFinish'])
                self.assertTrue(b.call('attach',identity)['attached'])
                ready = wait_until(lambda s:s['phase']=='DONE' and s['canFinish'])
                self.assertEqual(ready['progress'],5)
                b.call('finish',identity)
                end = wait_until(lambda s:s['state']=='done')
                self.assertEqual(end['progress'],5)
                self.assertEqual(len(children),1)
                children[0].wait(timeout=2)
                last = b.call('events',dict(identity,after=before['events'][-1]['seq']))
                events = before['events']+last['events']
                self.assertEqual([e['seq'] for e in events],list(range(1,end['diagnostics']['latest']+1)))
                self.assertEqual(sum(e.get('phase')=='POINT_DONE' for e in events),5)
                self.assertEqual(end['diagnostics']['outcome'],'done')
                self.assertFalse(end['diagnostics'].get('incomplete'))
                self.assertEqual(end['diagnostics']['warnings'], 1)
                self.assertEqual(end['diagnostics']['errors'], 0)
                self.assertEqual(sum(e['level']=='warn' for e in events), 1)
                b.call('import',params)
                with self.assertRaises(FileExistsError):
                    b.call('start',request)
            finally:
                for child in children:
                    if child.poll() is None:
                        child.terminate()
                        child.wait(timeout=3)

    def test_jsonl(self):
        api = NS(call=lambda op, params: {'op':op})
        row = gateway.respond(api, b'{"op":"status","params":{},"id":"a"}')
        self.assertTrue(row['ok'])
        self.assertFalse(gateway.respond(api, b'{"id":"a","op":"start","op":"status","params":{}}')['ok'])


if __name__ == '__main__':
    # 不导入真实硬件。仅供本测试中替换的 Popen 子进程使用。
    from mn_four_sim import simulation
    with socket.socket(fileno=int(sys.argv[1])) as server, simulation(plan.SITE) as hw:
        root = Path.home()
        execution = json.loads((root/'monitor-plan.json').read_text())
        run = job.Job(execution, sys.argv[2], simulated=True)
        # 模拟硬件没有真实导航子进程。补齐其输出文件，验证告警不改变模拟任务结果。
        execute = hw.hw.execute
        def simulate_output(task, folder, **kwargs):
            (folder/'nav_test.log').write_text('WARN: 模拟任务反馈，保留原始等级\n', encoding='utf-8')
            return execute(task, folder, **kwargs)
        hw.hw.execute = simulate_output
        import threading
        threading.Thread(target=job.listen,args=(server,run),daemon=True).start()
        result = run.run(hw,execution['task'],event_root=root)
        assert len(hw.hw.executions) == 1
        job.board.write(root/'monitor-result.json',result)
