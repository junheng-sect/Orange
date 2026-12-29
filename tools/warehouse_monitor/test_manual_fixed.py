"""用网页会话状态机、模拟硬件和真实 SIGINT 验证手飞入口。无 ROS 和设备操作。"""
import copy
import io
from contextlib import redirect_stdout
from pathlib import Path
import signal
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import Mock, patch

import console_session as cs
import manual_fixed as cli
from console_protocol import PROTOCOL, catalog, validate
from test_console_session import Simulator


class Disconnect(Exception):
    pass


class FixedTerminalTests(unittest.TestCase):
    def setUp(self):
        temp = TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        root = Path(temp.name)
        for scope in (patch.multiple(cs, STATE=root, TRIPS=root/'nav_test'),
                      patch.object(cli, 'STATE', root)):
            scope.start()
            self.addCleanup(scope.stop)
        self.hw = Simulator()
        self.app = None
        self.sent = []
        self.addCleanup(signal.signal, signal.SIGINT, signal.getsignal(signal.SIGINT))

    def rpc(self, verb, body):
        if verb != 'status':
            self.sent.append(verb)
        if verb == 'up':
            validate(catalog(fixed_only=True), verb, body)
            self.assertEqual(body['profile'], 'fixed')
            self.assertEqual(body['session'], 'a'*32)
            self.app = cs.Session(self.hw, 'fixed', 'b'*32)
            return dict(protocol=PROTOCOL, state='starting', session=self.app.session,
                        profile='fixed', message='等待底座', active=None)
        if not self.app:
            return dict(protocol=PROTOCOL, state='stopped', session='a'*32, message='底座未启动')
        if verb == 'status':
            self.app.tick()
            if self.app.stop:
                return dict(protocol=PROTOCOL, state='stopped', session=self.app.session,
                            message='已关闭底座')
        return copy.deepcopy(self.app.command(verb, body))

    def terminal(self, poll=None, *, status=False, rc=0):
        output = io.StringIO()
        ticks = 0

        def sleep(_):
            nonlocal ticks
            ticks += 1
            self.assertLess(ticks, 20, '等待超出模拟进度')
            if poll:
                poll()

        args = ['manual_fixed.py'] + (['--status'] if status else [])
        with patch.object(cli, 'rpc', side_effect=self.rpc), patch.object(cli.sys, 'argv', args), \
                patch.object(cli.sys.stdin, 'isatty', return_value=True), patch.object(cli.time, 'sleep', sleep), \
                patch('builtins.input', side_effect=AssertionError('不允许交互输入')), \
                redirect_stdout(output), patch.object(cli.sys, 'stderr', output):
            self.assertEqual(cli.main(), rc, output.getvalue())
        return output.getvalue()

    def state(self):
        if self.app.active:
            return self.app.active['state']
        return self.app.state

    def test_auto_start_one_ctrl_c(self):
        def interrupt():
            if self.state() == 'running':
                self.assertEqual(self.hw.mode, 'AUTO')
                signal.raise_signal(signal.SIGINT)

        text = self.terminal(interrupt)
        self.assertIn('固定系留手飞已就绪', text)
        self.assertIn('已关闭底座', text)
        self.assertNotIn('输入 ', text)
        self.assertNotIn('等待新一趟', text)
        self.assertEqual(self.sent, ['up', 'prepare', 'submit', 'stop', 'down'])
        self.assertEqual(self.hw.executions, ['uav_manual_fixed'])
        self.assertEqual(self.hw.releases, ['uav_manual_fixed'])
        self.assertEqual(self.app.recent[0]['state'], 'done')

    def test_simulation_uses_no_real_rpc_or_state(self):
        output = io.StringIO()
        ticks = 0

        def interrupt(_):
            nonlocal ticks
            ticks += 1
            self.assertLess(ticks, 20)
            if '模拟手飞已就绪' in output.getvalue() and '已请求结束' not in output.getvalue():
                signal.raise_signal(signal.SIGINT)

        with patch.object(cli, 'rpc', side_effect=AssertionError('禁止连接板端控制接口')), \
                patch.object(cli.sys, 'argv', ['manual_fixed.py', '--simulate']), \
                patch.object(cli.sys.stdin, 'isatty', return_value=True), \
                patch.object(cli.time, 'sleep', interrupt), redirect_stdout(output):
            self.assertEqual(cli.main(), 0)
        self.assertIn('【模拟】 已关闭底座', output.getvalue())
        self.assertTrue(all(line.startswith('【模拟】') for line in output.getvalue().splitlines()))
        self.assertFalse(list(cli.STATE.iterdir()))

    def test_wait_for_ground_zero_and_recording(self):
        def interrupt():
            if self.state() == 'running':
                self.hw.landed = self.hw.closed = self.hw.written = False
                signal.raise_signal(signal.SIGINT)
            elif self.state() == 'finishing':
                signal.raise_signal(signal.SIGINT)
                self.assertFalse(self.hw.releases)
                self.assertNotIn('down', self.sent)
                msg = self.app.active['message']
                if '保持定位' in msg and not self.hw.landed:
                    self.assertEqual(self.hw.mode, 'AUTO')
                    self.hw.landed = True
                elif '写零' in msg:
                    self.assertEqual(self.hw.mode, 'OFF')
                    self.hw.written = True
                elif '拨低' in msg:
                    self.hw.closed = True

        text = self.terminal(interrupt)
        for word in ('保持定位', '写零确认', '拨低关包'):
            self.assertIn(word, text)
        self.assertEqual(self.sent, ['up', 'prepare', 'submit', 'stop', 'down'])

    def test_ctrl_c_during_base_start(self):
        self.terminal(lambda: signal.raise_signal(signal.SIGINT))
        self.assertEqual(self.sent, ['up', 'down'])

    def test_ctrl_c_before_dispatch(self):
        def interrupt():
            if self.state() == 'preparing':
                signal.raise_signal(signal.SIGINT)
        self.terminal(interrupt)
        self.assertEqual(self.sent, ['up', 'prepare', 'cancel', 'down'])
        self.assertFalse(self.hw.executions)

    def test_reconnect_idle_never_prepares(self):
        with self.assertRaises(Disconnect):
            self.terminal(Mock(side_effect=Disconnect))
        self.assertEqual(self.sent, ['up'])
        text = self.terminal(lambda: signal.raise_signal(signal.SIGINT))
        self.assertIn('仅接回', text)
        self.assertEqual(self.sent, ['up', 'down'])
        self.assertFalse(self.hw.starts)

    def test_reconnect_prepared_never_submits(self):
        def disconnect():
            if self.state() == 'preparing':
                raise Disconnect
        with self.assertRaises(Disconnect):
            self.terminal(disconnect)
        self.terminal(lambda: signal.raise_signal(signal.SIGINT))
        self.assertEqual(self.sent, ['up', 'prepare', 'cancel', 'down'])
        self.assertFalse(self.hw.executions)

    def test_reconnect_uncertain_submit_allows_only_cleanup(self):
        rpc = self.rpc
        def lose_submit(verb, body):
            if verb == 'submit':
                self.sent.append(verb)
                raise Disconnect
            return rpc(verb, body)
        with patch.object(self, 'rpc', lose_submit), self.assertRaises(Disconnect):
            self.terminal()
        self.assertEqual(self.state(), 'prepared')
        self.terminal(lambda: signal.raise_signal(signal.SIGINT))
        self.assertEqual(self.sent, ['up', 'prepare', 'submit', 'cancel', 'down'])
        self.assertFalse(self.hw.executions)

    def test_reconnect_does_not_repeat_or_stop(self):
        def disconnect():
            if self.state() == 'running':
                raise Disconnect
        with self.assertRaises(Disconnect):
            self.terminal(disconnect)
        self.assertEqual(self.hw.mode, 'AUTO')
        self.assertIn('running', self.terminal(status=True))
        self.assertEqual(self.sent, ['up', 'prepare', 'submit'])
        text = self.terminal(lambda: signal.raise_signal(signal.SIGINT))
        self.assertIn('接回', text)
        self.assertNotIn('手飞已就绪', text)
        self.assertEqual(self.sent, ['up', 'prepare', 'submit', 'stop', 'down'])

    def test_reconnect_during_shutdown_only_finishes(self):
        def interrupt():
            if self.state() == 'running':
                signal.raise_signal(signal.SIGINT)
            if self.state() == 'finishing':
                raise Disconnect
        with self.assertRaises(Disconnect):
            self.terminal(interrupt)
        self.assertIn('已关闭底座', self.terminal())
        self.assertEqual(self.sent, ['up', 'prepare', 'submit', 'stop', 'down'])

    def test_foreign_or_stale_session(self):
        self.assertIn('stopped', self.terminal(status=True))
        self.app = cs.Session(self.hw, 'ugv', 'c'*32)
        self.assertIn('并非固定', self.terminal(rc=1))
        self.app = cs.Session(self.hw, 'fixed', 'd'*32)
        self.assertIn('其他入口', self.terminal(rc=1))
        self.assertFalse(self.sent)
        self.app = None

        def change():
            if self.state() == 'preparing':
                self.app.active['revision'] = 'obsolete'
        self.assertIn('版本已变化', self.terminal(change, rc=1))
        self.assertEqual(self.sent, ['up', 'prepare'])
        self.app.active['id'] = 'a'*32
        self.assertIn('趟次已变更', self.terminal(rc=1))
        self.assertEqual(self.sent, ['up', 'prepare'])

    def test_failed_prepare_cleans_up_without_retry(self):
        with patch.object(self.hw, 'prepare', side_effect=ValueError('录包器不可用')):
            text = self.terminal(rc=1)
        self.assertIn('录包器不可用', text)
        self.assertNotIn('手飞已就绪', text)
        self.assertEqual(self.sent, ['up', 'prepare', 'down'])


if __name__ == '__main__':
    unittest.main()
