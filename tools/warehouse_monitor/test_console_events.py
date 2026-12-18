"""临时目录模拟板端启动、运行和退出。无 ROS、SSH、tmux 或设备操作。"""
from pathlib import Path
from tempfile import TemporaryDirectory
from threading import Event
import time
import unittest
from unittest.mock import patch

import console_rpc as rpc
import console_session as cs
from console_dispatch import Dispatch, TRACK_POLL_S
from console_events import BaseEvents, diagnostic
from console_protocol import PROTOCOL
from test_console_session import Simulator


class TerminalTests(unittest.TestCase):
    def setUp(self):
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        self.raw = self.root/'base.log'
        self.raw.touch()
        for scope in (cs, rpc):
            paths = patch.multiple(scope, STATE=self.root, SOCKET=str(self.root/'no-control-socket'))
            paths.start()
            self.addCleanup(paths.stop)
        self.session = 'a'*32
        rpc.write(self.root/'generation', self.session)
        self.log = BaseEvents(self.root, self.session, 'ugv', cs.LIMITS['warnings']['print_interval_s'])

    def rows(self):
        return rpc.terminal(self.root, self.session)['logs']

    def test_progress_before_socket_and_after_shutdown(self):
        with patch.object(rpc, 'running', side_effect=[False, True]), patch.object(rpc.subprocess, 'run') as run:
            first = rpc.rpc('up', dict(protocol=PROTOCOL, id='b'*32, session=self.session,
                                       confirmed=True, profile='fixed'))
            run.assert_called_once()
        self.assertEqual(first['state'], 'starting')
        self.assertIn('固定系留', first['logs'][0]['text'])
        self.session = first['session']
        with patch.object(rpc, 'running', return_value=True), BaseEvents(self.root, self.session, 'fixed', 2) as view:
            view.report('phase', '等待定位')
            until = time.monotonic() + 3
            while time.monotonic() < until and len(self.rows()) < 2:
                time.sleep(.02)
            starting = rpc.rpc('status', {})
            self.assertEqual(starting['logs'][-1]['text'], '等待定位')
            dispatch = Dispatch({}, self.root, 'unused', [], Event(), '~')
            dispatch.board, dispatch.received = starting, time.monotonic()
            snapshot = dispatch.stack.snapshot()
            self.assertEqual(snapshot['readyProfiles'], [])
            self.assertFalse(snapshot['canOperate'])
            self.assertFalse(snapshot.get('manualAllowed'))
            self.assertFalse(snapshot.get('driveAllowed'))
            with self.assertRaises(ValueError):
                rpc.rpc('down', dict(protocol=PROTOCOL, id='c'*32, session=self.session,
                                     confirmed=True, profile='fixed'))
            self.assertEqual(cs.Session(Simulator(), 'fixed', self.session).status()['logs'], starting['logs'])
            view.report('ok', '已关闭底座')
        with patch.object(rpc, 'running', return_value=False):
            self.assertEqual(rpc.idle()['logs'][-1]['text'], '已关闭底座')
            rpc.write(self.root/'generation', 'c'*32)
            self.assertEqual(rpc.idle()['logs'], [])

    def test_startup_failure_survives_exit(self):
        with self.assertRaisesRegex(RuntimeError, '地图指纹'):
            with self.log:
                self.log.report('phase', '检查地图')
                raise RuntimeError('地图指纹不一致')
        with patch.object(rpc, 'running', return_value=False):
            stopped = rpc.rpc('status', {})
        self.assertEqual(stopped['state'], 'stopped')
        self.assertIsNone(stopped['profile'])
        self.assertEqual(stopped['logs'][-1]['level'], 'error')
        self.assertIn('地图指纹不一致', stopped['logs'][-1]['text'])

    def test_livox_noise_partial_lines_recording_and_alerts(self):
        self.log.report('ok', '底座启动完成')
        self.log.collect()
        initial = self.rows()
        pair = ('[2026-12-17 14:14:17.123] [console] [info] Handle detection data\n'
                '[console] [info] Receive Command: Id 258 Seq 7214\n')
        self.raw.write_text(pair*300 + '[14:14:15] 运行中 · state=IDLE\n')
        self.log.collect()
        self.assertEqual(self.rows(), initial)
        with self.raw.open('ab') as out:
            out.write('[WARN] [1797488052.941976]: 触发位已释放'.encode()[:-1])
            out.flush()
            self.log.collect()
            self.assertEqual(self.rows(), initial)
            out.write('放'.encode()[-1:] + b'\n')
            out.write(('\x1b[31m[ERROR] [1797488054.133022]: 关包失败\x1b[0m\n'
                       '[14:14:18] [FAIL] 启动失败\n'
                       '[2026-12-17 14:14:19.123] [console] [warning] SDK 超时\n'
                       '[WARN] 开关已拨到触发位：开始录包 /tmp/manual.bag\n'
                       '[WARN] 开关已离开触发位：已收尾 /tmp/manual.bag\n').encode())
        raw = self.raw.read_bytes()
        self.log.collect()
        self.log.collect()
        after = self.rows()[1:]
        self.assertEqual([e['level'] for e in after], ['warn', 'error', 'error', 'warn', 'phase', 'phase'])
        self.assertEqual(after[0]['text'], '触发位已释放')
        self.assertEqual(after[3]['time'], '14:14:19')
        self.assertIn('开始录包', after[4]['text'])
        self.assertIn('已关包', after[5]['text'])
        self.assertEqual(self.raw.read_bytes(), raw)
        self.assertEqual(diagnostic('[core_watch 03:00:38] STALE /Odometry')[1], 'warn')
        self.assertEqual(diagnostic('[core_watch 03:00:39] RESUMED /Odometry')[1], 'ok')

    def test_repeat_counts_peak_and_state_transitions(self):
        states = {'定位融合': ('ok', '反馈正常')}
        self.log.observe = lambda: states.copy()
        with patch('console_events.time.monotonic', return_value=0):
            self.log.collect()
            states['定位融合'] = ('warn', '等待里程计')
            self.log.collect()
            self.log.collect()
            states['定位融合'] = ('ok', '反馈正常')
            self.log.collect()
            self.raw.write_text(''.join(f'[WARN] 延迟，实测 {v} ms，门限 20 ms\n' for v in (23, 41, 26)))
            self.log.collect()
        self.assertEqual(len(self.rows()), 3)
        self.assertIn('等待里程计', self.rows()[0]['text'])
        self.assertEqual(self.rows()[1]['level'], 'ok')
        with patch('console_events.time.monotonic', return_value=self.log.interval):
            self.log.collect()
        self.assertIn('共 3 次', self.rows()[-1]['text'])
        self.assertIn('峰值 41 ms', self.rows()[-1]['text'])

    def test_display_failure_keeps_controls_and_other_events(self):
        (self.root/'base.events').write_bytes(b'{')
        app = cs.Session(Simulator(), 'ugv', self.session)
        app.tick()
        self.assertTrue(app.status()['available'])
        self.assertEqual(app.status()['logs'], [])
        self.log.observe = lambda: 1/0
        self.log.report('phase', '收尾')
        self.log.collect()
        self.assertEqual(self.rows()[0]['text'], '收尾')

    def test_poll_during_start_and_stop(self):
        for state in ('starting', 'stopping', 'ready'):
            d = Dispatch({}, self.root, 'unused', [], Event(), '~')
            d.board, d.viewed = dict(state=state), time.monotonic()
            with patch.object(d, 'update') as update, patch.object(d.wake, 'wait', side_effect=lambda _: d.stopped.set()) as wait:
                d.run()
            update.assert_called_once_with('status', {})
            wait.assert_called_once_with(1.5 if state == 'ready' else TRACK_POLL_S)
