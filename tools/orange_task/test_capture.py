"""手持采集网关回归。临时 HOME、模拟预检和替代 worker，绝不启动设备与 ROS。"""
from contextlib import ExitStack
import hashlib
import json
import os
from pathlib import Path
import subprocess
import sys
from tempfile import TemporaryDirectory
import time
import unittest
from unittest.mock import patch

from . import capture, gateway

SID = 'a'*32
OTHER = 'b'*32
READY = dict(lidar=True, storage=True, available=True, freeBytes=5400000000, message='可用')


def fake_record(sid, update, *, out_root, stop_requested):
    path = out_root/('20261231_000000_'+sid)
    path.mkdir(parents=True)
    update(dict(phase='initializing', message='等待初始化', directory=str(path)))
    (path/'raw.bag.active').write_bytes(b'not closed')
    update(dict(phase='recording', message='已开始', elapsedS=2.5, pathM=3., distanceM=1.))
    deadline = time.monotonic()+10
    while not stop_requested():
        if time.monotonic()>deadline:
            raise RuntimeError('模拟超时')
        time.sleep(.01)
    update(dict(phase='stopping', message='准备关包'))
    time.sleep(.12)
    (path/'raw.bag.active').rename(path/'raw.bag')
    (path/'meta.json').write_text('{}')
    (path/'private.key').write_text('测试用非白名单')
    (path/'nested').mkdir()
    (path/'nested/raw.bag').write_bytes(b'file')
    update(dict(phase='saved', message='已保存', lidarCount=120, imuCount=450))
    return 0


class Handheld(unittest.TestCase):
    def setUp(self):
        stack = ExitStack()
        self.addCleanup(stack.close)
        self.tmp = Path(stack.enter_context(TemporaryDirectory())).resolve()
        self.root = self.tmp/'.local/share/orange-monitor/handheld-v1'
        self.mapping = self.tmp/'test_data/mapping'
        self.state = self.tmp/'runtime'
        self.proc = []
        self.base = 'stopped'
        self.cmd = [sys.executable, '-uB', '-m', 'tools.orange_task.test_capture']
        def local(op, params):
            self.assertEqual((op,params), ('status',{}))
            return dict(state=self.base)
        stack.enter_context(patch.multiple(capture, ROOT=self.root, MAPPING=self.mapping,
                                          BASE_LOCK=self.tmp/'base.lock', preflight=lambda: dict(READY)))
        stack.enter_context(patch.multiple(gateway.board, STATE=self.state, rpc=local, SOCKET=str(self.tmp/'no-socket')))
        stack.enter_context(patch.object(gateway, 'channel', side_effect=FileNotFoundError))
        popen = subprocess.Popen

        def spawn(argv, **opts):
            self.assertEqual(argv[:2], ['bash', '-c'])
            self.assertIn('tools.orange_task.capture', argv[2])
            self.assertRegex(argv[-1], '^[a-f0-9]{32}$')
            self.assertTrue(opts['start_new_session'])
            self.assertEqual(len(opts['pass_fds']), 3)
            child = popen(self.cmd+[argv[-1]], env=dict(os.environ, HOME=str(self.tmp)), **opts)
            self.proc.append(child)
            return child
        stack.enter_context(patch.object(subprocess,'Popen', spawn))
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
        return self.a.call('capture'+op, params)

    def wait(self, sid, phase):
        for _ in range(400):
            view=self.call('Status',id=sid)
            if view['phase']==phase:
                return view
            time.sleep(.015)
        self.fail(str(view)+(self.root/sid/'worker.log').read_text())

    def test_protocol_and_legacy(self):
        self.assertIn(capture.FEATURE, self.a.call('capabilities', {})['features'])
        self.assertEqual(self.a.call('status', {})['state'], 'idle')
        self.assertEqual(self.call('Check'), READY)
        self.assertFalse(capture.BASE_LOCK.exists())
        self.assertIsNone(self.call('Status', id=''))
        self.assertIsNone(self.call('Status', id=OTHER))
        self.assertEqual(self.call('History'), [])
        self.assertFalse(self.root.exists())
        for op, body in [('captureStart', dict(id=SID, name='仓库', path='fake')),
                         ('captureAttach', dict(id='')),('captureHistory', dict(id=SID)),
                         ('captureStatus', dict(id='X'*32)), ('captureStop', dict(id='../')),
                         ('captureCheck', []), ('captureStart', {'name':True,'id':SID})]:
            result = gateway.respond(self.a, json.dumps(dict(op=op,id='1',params=body)))
            self.assertFalse(result['ok'], result)
        for name in (' ../test ', 'x\\y', 'a\nb', '\t', 'x\u0000y', '人'*65, '..'):
            with self.assertRaises(ValueError):
                self.call('Start',id=SID,name=name)
        self.assertFalse(self.proc)

    def test_real_subprocess_disconnect_attach_stop_and_history(self):
        first = self.call('Start', id=SID, name='  手持 A 区  ')
        self.assertEqual(first['name'],'手持 A 区')
        self.assertTrue(first['attached'])
        self.assertEqual(self.a.call('status', {})['state'], 'idle')
        self.assertTrue(self.call('Status',id='')['attached'])
        self.wait(SID, 'recording')
        self.assertEqual(self.call('History'), [])
        with self.assertRaises(ValueError):
            self.call('Start',id=OTHER,name='')
        with self.assertRaises(ValueError):
            self.a.call('import',dict(archive=''))
        for lock in ('mn_four.lock',capture.BASE_LOCK):
            with self.assertRaises(ValueError), gateway.locked(lock):
                pass
        self.assertFalse(self.call('Check')['available'])
        with self.assertRaisesRegex(ValueError,'已有采集操作员'):
            self.b.call('captureAttach',{'id':SID})
        self.a.close()
        self.assertIsNone(self.proc[0].poll())
        observer=self.b.call('captureStart',dict(id=SID,name='手持 A 区'))
        self.assertFalse(observer['attached'])
        self.assertEqual(observer['pathM'],3.)
        self.assertEqual(observer['files'],[])
        with self.assertRaisesRegex(ValueError,'先接回'):
            self.b.call('captureStop',dict(id=SID))
        with self.assertRaises(ValueError):
            self.b.call('captureAttach',dict(id=OTHER))
        self.assertTrue(self.b.call('captureAttach',dict(id=SID))['attached'])
        with self.assertRaises(ValueError):
            self.b.call('captureStop',dict(id=OTHER))
        with patch.object(capture.archive, 'exclusive', wraps=capture.archive.exclusive) as stop:
            for _ in range(2):
                self.assertEqual('stopping',self.b.call('captureStop',dict(id=SID))['phase'])
            self.assertEqual(stop.call_count,1)
        self.proc[0].wait(timeout=8)
        done=self.wait(SID,'saved')
        self.assertEqual((done['lidarCount'],done['imuCount']),(120,450))
        self.assertFalse(done['attached'])
        self.assertEqual(done['bytes'], len(b'not closed'))
        self.assertEqual([item['name'] for item in done['files']],['raw.bag','meta.json'])
        self.assertEqual(done['files'][0]['sha256'],hashlib.sha256(b'not closed').hexdigest())
        self.assertEqual(self.call('Stop',id=SID), done)
        self.assertIsNone(self.call('Status',id=''))
        with patch.object(capture.board,'STATE',self.tmp/'another-boot'):
            self.assertEqual(self.call('History'), [done])
            self.assertEqual(self.call('Start',id=SID,name=done['name']),done)
        self.assertEqual(len(self.proc),1)
        with self.assertRaises(ValueError):
            self.call('Start', id=SID, name='不同名称')
        self.assertTrue(self.call('Check')['available'])
        saved = Path(done['directory'])/'raw.bag'
        saved.rename(saved.with_suffix('.old'))
        saved.symlink_to(saved.with_suffix('.old'))
        moved = self.call('History')[0]
        self.assertEqual((moved['phase'], moved['files']), ('failed',[]))

    def test_locks_both_directions_and_abnormal_exit(self):
        for lock in ('mn_four.lock', capture.BASE_LOCK, 'start.lock'):
            with gateway.locked(lock), self.assertRaises(ValueError):
                self.call('Start',id=SID,name='')
        self.base='ready'
        self.assertFalse(self.call('Check')['available'])
        with self.assertRaises(ValueError):
            self.call('Start',id=SID,name='')
        self.assertFalse(self.proc)
        self.base='stopped'
        self.cmd=[sys.executable,'-B','-c','raise SystemExit(3)']
        self.assertIn('手持采集',self.call('Start',id=SID,name=' ')['name'])
        self.proc[0].wait(timeout=5)
        failed=self.wait(SID,'failed')
        self.assertEqual(self.call('History'),[failed])
        self.assertFalse(failed['attached'])
        self.assertEqual(self.call('Start',id=SID,name=''),failed)
        self.assertEqual(len(self.proc),1)
        with self.assertRaises(ValueError):
            self.call('Attach',id=SID)

    def test_immediate_stop_before_worker_ready(self):
        self.call('Start',id=SID,name='')
        self.assertEqual(self.call('Stop',id=SID)['phase'],'stopping')
        self.assertEqual(self.call('Status',id=SID)['files'],[])
        self.proc[0].wait(timeout=8)
        self.assertEqual(self.call('Status',id=SID)['phase'],'saved')

    def test_partial_and_untrusted_outputs(self):
        def simulate(mode,phase):
            folder=self.root/SID
            folder.mkdir(parents=True,exist_ok=True)
            capture.board.write(folder/'capture.json',capture.initial(SID,'测试'))
            dst=self.mapping/('20261231_000000_'+SID)
            dst.mkdir(parents=True,exist_ok=True)
            def record(sid,update,**kw):
                path=dst/'raw.bag'
                if mode=='link':
                    path.symlink_to(self.tmp/'secret')
                elif mode=='ordinary':
                    path.write_bytes(b'test')
                update(dict(phase=phase, message='模拟结果', directory=str(self.tmp if mode=='escape' else dst),
                            elapsedS=float('nan'), bytes=4))
                return int(phase!='saved')
            capture.worker(SID,record)
            return self.call('Status',id=SID)
        for mode in ['escape','missing','link']:
            self.assertEqual(simulate(mode,'saved')['phase'],'failed')
        (self.mapping/('20261231_000000_'+SID)/'raw.bag').unlink()
        partial=simulate('ordinary','partial')
        self.assertIsNone(partial['elapsedS'])
        self.assertEqual(partial['phase'],'partial')
        self.assertEqual(partial['files'][0]['size'],4)


if __name__ == '__main__':
    capture.worker(sys.argv[1],fake_record)
