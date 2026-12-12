"""Real automatic + desktop TCP writers, isolated board state, no hardware."""
from contextlib import ExitStack
from pathlib import Path
import sys
import tempfile
import threading
import time
import unittest
from unittest.mock import patch

from manual_control import ManualControl, ROOT
from tether_winch_control.ownership import Authority
from tether_winch_control.transport import TcpTransport
from winch import WinchClient

sys.path.insert(0, str(ROOT/'src/drivers/tether_winch_control/test'))
from test_transport import Server, state, wait_for


class Handoff(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.path = Path(tmp.name)
        self.board = Authority(self.path/'board')
        self.server = Server()
        self.addCleanup(self.server.close)
        self.auto = TcpTransport(host='127.0.0.1', port=self.server.port,
                                 authority=self.board, resend_sec=.08)
        self.controller = ExitStack()
        self.addCleanup(self.controller.close)
        self.controller.enter_context(self.board.controller_session())
        self.auto.start()
        self.controller.callback(self.auto.close)
        self.auto.update(state(130), time.monotonic())
        wait_for(lambda: b'DUTY=130#' in self.server.messages)
        self.manual = ManualControl(WinchClient('127.0.0.1',self.server.port), self.board.command,
                                    self.path/'desktop.json')
        self.addCleanup(self.manual.close)
        self.seq = 0

    def take(self):
        code, result = self.manual.command('take', {'page':'系留联合页'})
        self.assertEqual(code, 200, result)
        self.session = result['session']

    def send(self, action, **body):
        self.seq += 1
        return self.manual.command(action, dict(session=self.session, seq=self.seq, **body))

    def test_exclusive_and_expiry_across_board_disconnect_restart_and_shutdown(self):
        self.take()
        wait_for(lambda: self.server.messages[-1] == b'DUTY=0#')
        self.assertEqual(self.manual.command('take', {'page':'小车控制台'})[0],409)
        self.manual.board = lambda *args: self.fail('manual output must not contact the board')
        press = self.send('press')[1]['press']
        self.assertEqual(self.send('duty', duty=220, press=press)[0],200)
        wait_for(lambda: self.server.messages[-1] == b'DUTY=220#')
        mark = len(self.server.messages)
        self.auto.close()
        restarted = TcpTransport(host='127.0.0.1', port=self.server.port, authority=Authority(self.board.directory),
                                 resend_sec=.05)
        restarted.start()
        restarted.update(state(140), time.monotonic())
        restarted.close()
        time.sleep(.15)
        self.assertEqual(self.server.messages[mark:], [])
        wait_for(lambda: self.server.messages[mark:] == [b'DUTY=0#'], timeout=1)
        self.assertEqual(self.send('renew',press=press)[0],409)
        self.assertEqual(self.send('duty',duty=220,press=press)[0],409)
        self.assertEqual(self.manual.command('duty', {'duty':100})[0],409)

    def test_mac_and_ubuntu_separate_brokers_share_board_authority(self):
        # Each computer has a private token. Only the original one may hand back.
        mac = ManualControl(WinchClient('127.0.0.1', self.server.port),
                            self.board.command, self.path/'mac.json')
        self.addCleanup(mac.close)
        self.take()
        self.assertNotEqual(mac.token, self.manual.token)
        mac.probe(owner=True)
        wait_for(lambda: mac.probe()['remote_manual'])
        self.assertEqual(mac.command('take', {'page':'空地控制台'})[0], 409)
        self.assertEqual(mac.command('restore', {'session':self.session, 'seq':1})[0], 409)
        self.send('leave')
        self.assertEqual(mac.command('take', {'page':'空地控制台'})[0], 409)
        self.take()
        self.auto.close()
        self.controller.close()
        self.assertEqual(self.send('restore')[0], 200)
        code, grant = mac.command('take', {'page':'空地控制台'})
        self.assertEqual(code, 200)
        self.assertFalse(grant['remote_manual'])
        self.assertEqual(self.manual.command('take', {'page':'小车控制台'})[0], 409)
        self.assertEqual(mac.command('restore', {'session':grant['session'], 'seq':1})[0], 200)
        self.assertEqual(self.board.read()['mode'], 'auto')

    def test_late_release_order_and_takeover_epoch(self):
        self.take()
        old = self.session
        press = self.send('press')[1]['press']
        self.send('release')
        self.assertEqual(self.manual.command('duty',dict(duty=300,press=press,seq=1,session=old))[0],409)
        self.send('leave')
        self.take()
        self.assertNotEqual(old,self.session)
        self.assertEqual(self.manual.command('duty',dict(duty=300,press=press,seq=100,session=old))[0],409)

    def test_uncertain_takeover_never_enables_output(self):
        def lost(action, token, rev):
            reply = self.board.command(action, token, rev)
            if action == 'take':
                raise TimeoutError('回执丢失')
            return reply
        self.manual.board = lost
        code, status = self.manual.command('take', {'page':'系留联合页'})
        self.assertEqual((code,status['control']), (503,'unknown'))
        self.assertEqual(self.manual.command('duty',{'duty':220})[0],409)
        self.manual.board = self.board.command
        self.take()

    def test_handoff_waits_for_inflight_write(self):
        started, release = threading.Event(), threading.Event()
        original = self.auto._write
        def slow(duty, generation=None):
            if duty == 140:
                started.set()
                release.wait(2)
            return original(duty,generation)
        with patch.object(self.auto, '_write', slow):
            self.auto.update(state(140),time.monotonic())
            self.assertTrue(started.wait(1))
            finished = threading.Event()
            worker = threading.Thread(target=lambda: (self.take(), finished.set()))
            worker.start()
            self.assertFalse(finished.wait(.1))
            release.set()
            worker.join(2)
            self.assertTrue(finished.is_set())
        wait_for(lambda: self.server.messages[-1] == b'DUTY=0#')
        self.assertLess(self.server.messages.index(b'DUTY=140#'), len(self.server.messages)-1)

    def test_restore_probe_failure_preserves_manual_but_lost_commit_requires_reconciliation(self):
        self.take()
        with patch.object(self.manual,'board',side_effect=TimeoutError('SSH 断开')):
            code, result = self.send('restore')
        self.assertEqual((code,result['control']), (503,'manual'))
        self.assertEqual(self.send('press')[0],200)
        def response_lost(action,token,revision):
            if action == 'restore':
                raise TimeoutError('restore ack lost')
            return self.board.command(action,token,revision)
        with patch.object(self.manual,'board',side_effect=response_lost):
            code, result = self.send('restore')
        self.assertEqual((code,result['control']), (503,'unknown'))
        self.assertEqual(self.send('press')[0],409)
        self.take()

    def test_manual_to_auto_writes_zero_before_automatic_restarts(self):
        self.take()
        press = self.send('press')[1]['press']
        self.send('duty',press=press,duty=200)
        wait_for(lambda: self.server.messages[-1] == b'DUTY=200#')
        before = len(self.server.messages)
        def resume_node():
            wait_for(lambda:self.board.read()['mode']=='restoring')
            with self.board.locked(exclusive=True) as pending:
                self.auto.restore_zero()
                self.board.change(pending,'auto','')
            self.auto.update(state(130),time.monotonic())
        thread = threading.Thread(target=resume_node)
        thread.start()
        code, result = self.send('restore')
        thread.join(2)
        self.assertEqual((code,result['control']), (200,'board'))
        wait_for(lambda:self.server.messages[-1]==b'DUTY=130#')
        self.assertEqual(self.server.messages[before:before+2], [b'DUTY=0#']*2)
        self.assertEqual(self.send('renew',press=press)[0],409)

    def test_idle_handback_confirms_zero_and_revokes_manual_only(self):
        self.take()
        self.controller.close()
        press = self.send('press')[1]['press']
        self.send('duty', press=press, duty=100)
        wait_for(lambda: self.server.messages[-1] == b'DUTY=100#')
        before = len(self.server.messages)
        with patch.object(self.manual.device, 'send_duty', return_value={'online':False}):
            self.assertEqual(self.send('restore')[0], 503)
        self.assertEqual(self.board.read()['mode'], 'manual')
        granted = self.board.read()
        for token, revision in [('other', granted['revision']), (granted['token'], granted['revision']-1)]:
            with self.assertRaises(ValueError):
                self.board.command('restore', token, revision)
        code, result = self.send('restore')
        self.assertEqual((code, result['control']), (200, 'board'))
        returned = Authority(self.board.directory).read()
        self.assertEqual((returned['mode'], returned['token'], returned['handoffs']), ('auto', '', 1))
        self.assertEqual(returned['revision'], granted['revision']+1)
        self.assertEqual(self.send('duty', press=press, duty=220)[0], 409)
        wait_for(lambda: len(self.server.messages) > before)
        self.assertTrue(all(frame == b'DUTY=0#' for frame in self.server.messages[before:]))

    def test_unresponsive_live_controller_cannot_use_idle_handback(self):
        self.take()
        code, result = self.send('restore')
        self.assertEqual((code, result['control']), (409, 'manual'))
        self.assertIn('没有完成就绪检查', result['control_error'])
        self.assertEqual(self.board.read()['mode'], 'manual')

    def test_link_loss_requires_confirmed_zero_and_new_press(self):
        self.take()
        press = self.send('press')[1]['press']
        with patch.object(self.manual.device,'send_duty',return_value={'online':False}):
            self.assertEqual(self.send('duty',press=press,duty=100)[0],503)
            self.assertTrue(self.manual.probe()['zero_pending'])
        wait_for(lambda: not self.manual.probe()['zero_pending'])
        self.assertEqual(self.send('renew',press=press)[0],409)
        self.assertEqual(self.manual.device.status()['last_sent_duty'],0)


if __name__ == '__main__':
    unittest.main()
