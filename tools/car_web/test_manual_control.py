"""Real automatic + desktop TCP writers, isolated board state, no hardware."""
from contextlib import ExitStack
from pathlib import Path
import sys
import tempfile
import threading
import time
import unittest
from unittest.mock import patch

from manual_control import Board, BoardUnreachable, ManualControl, PAGE_SECONDS, ROOT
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

    def take(self, offline=False):
        body = {'page':'系留联合页', 'offline':offline} if offline else {'page':'系留联合页'}
        code, result = self.manual.command('take', body)
        self.assertEqual(code, 200, result)
        self.session = result['session']
        return result

    def send(self, action, **body):
        self.seq += 1
        return self.manual.command(action, dict(session=self.session, seq=self.seq, **body))

    def test_exclusive_sustained_output_across_board_disconnect_and_restart(self):
        self.take()
        wait_for(lambda: self.server.messages[-1] == b'DUTY=0#')
        self.assertEqual(self.manual.command('take', {'page':'小车控制台'})[0],409)
        self.manual.board = lambda *args: self.fail('manual output must not contact the board')
        self.assertEqual(self.send('duty', duty=220)[0], 200)
        wait_for(lambda: self.server.messages[-1] == b'DUTY=220#')
        mark = len(self.server.messages)
        self.auto.close()
        restarted = TcpTransport(host='127.0.0.1', port=self.server.port, authority=Authority(self.board.directory),
                                 resend_sec=.05)
        restarted.start()
        restarted.update(state(140), time.monotonic())
        restarted.close()
        time.sleep(.7)
        # Sustained manual output stays latched without any hold-to-renew heartbeat.
        self.assertEqual(self.server.messages[mark:], [])
        self.assertEqual(self.manual.probe()['requested_duty'], 220)
        self.assertEqual(self.send('release')[0], 200)
        wait_for(lambda: self.server.messages[mark:] == [b'DUTY=0#'], timeout=1)
        self.assertEqual(self.manual.command('duty', {'duty':100})[0], 409)

    def test_late_release_order_and_takeover_epoch(self):
        self.take()
        old = self.session
        self.assertEqual(self.send('duty', duty=220)[0], 200)
        self.send('release')
        self.assertEqual(self.manual.command('duty', dict(duty=300, seq=1, session=old))[0], 409)
        self.send('leave')
        self.take()
        self.assertNotEqual(old, self.session)
        self.assertEqual(self.manual.command('duty', dict(duty=300, seq=100, session=old))[0], 409)

    def test_uncertain_takeover_never_enables_output(self):
        def lost(action, token, rev):
            reply = self.board.command(action, token, rev)
            if action == 'take':
                raise TimeoutError('回执丢失')
            return reply
        self.manual.board = lost
        code, status = self.manual.command('take', {'page':'系留联合页'})
        self.assertEqual((code, status['control'], status['board_offline']), (503, 'unknown', False))
        self.assertEqual(self.manual.command('duty', {'duty':220})[0], 409)
        self.manual.board = self.board.command
        self.take()

    def test_board_offline_offers_local_direct_control_and_clean_exit(self):
        self.auto.close()
        self.controller.close()
        self.manual.board = lambda *args: (_ for _ in ()).throw(BoardUnreachable('ssh: connect refused'))
        code, status = self.manual.command('take', {'page':'小车控制台'})
        self.assertEqual((code, status['control'], status['board_offline']), (503, 'board', True))
        self.assertEqual(self.manual.command('duty', {'duty':100})[0], 409)
        granted = self.take(offline=True)
        self.assertEqual((granted['control'], granted['board_offline']), ('local', False))
        wait_for(lambda: self.server.messages[-1] == b'DUTY=0#')
        self.assertEqual(self.manual.command('take', {'page':'小车控制台', 'offline':True})[0], 409)
        self.assertEqual(self.send('duty', duty=180)[0], 200)
        wait_for(lambda: self.server.messages[-1] == b'DUTY=180#')
        self.assertEqual(self.manual.probe()['requested_duty'], 180)
        # Restore in local mode writes zero and returns to board phase without touching SSH.
        code, exited = self.send('restore')
        self.assertEqual((code, exited['control'], exited['requested_duty']), (200, 'board', 0))
        wait_for(lambda: self.server.messages[-1] == b'DUTY=0#')
        self.assertEqual(self.send('duty', duty=100)[0], 409)
        # Leaving (page close) in local mode also zeroes and resets to board phase.
        self.take(offline=True)
        self.assertEqual(self.send('duty', duty=220)[0], 200)
        code, left = self.send('leave')
        self.assertEqual((code, left['control'], left['requested_duty']), (200, 'board', 0))
        wait_for(lambda: self.server.messages[-1] == b'DUTY=0#')

    def test_board_script_rejection_does_not_mark_board_offline(self):
        self.manual.board = lambda *args: (_ for _ in ()).throw(OSError('电脑与板端的绞盘地址不同'))
        code, status = self.manual.command('take', {'page':'小车控制台'})
        self.assertEqual((code, status['control'], status['board_offline']), (503, 'board', False))
        with patch('subprocess.run', side_effect=__import__('subprocess').TimeoutExpired('ssh', 8)):
            with self.assertRaises(BoardUnreachable):
                Board('orange', '~/orange', ['127.0.0.1', 8080])('sync', 'a'*64, 0)

    def test_crashed_page_timeout_zeroes_output_and_releases_session(self):
        now = [100.0]
        self.manual.clock = lambda: now[0]
        self.take(offline=True)
        self.assertEqual(self.send('duty', duty=200)[0], 200)
        wait_for(lambda: self.server.messages[-1] == b'DUTY=200#')
        # Presence refreshes the deadline; staying under PAGE_SECONDS keeps output active.
        now[0] += PAGE_SECONDS - 10
        code, snap = self.manual.command('presence', {'session': self.session})
        self.assertEqual((code, snap['requested_duty']), (200, 200))
        # Exceeding PAGE_SECONDS without presence zeroes and cleans up the dead session.
        now[0] += PAGE_SECONDS + 1
        snap = self.manual.probe()
        self.assertEqual((snap['control'], snap['owner_page'], snap['requested_duty']), ('board', '', 0))
        wait_for(lambda: self.server.messages[-1] == b'DUTY=0#')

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
        self.assertEqual(self.send('duty', duty=100)[0], 200)
        def response_lost(action,token,revision):
            if action == 'restore':
                raise TimeoutError('restore ack lost')
            return self.board.command(action,token,revision)
        with patch.object(self.manual,'board',side_effect=response_lost):
            code, result = self.send('restore')
        self.assertEqual((code,result['control']), (503,'unknown'))
        self.assertEqual(self.send('duty', duty=100)[0], 409)
        self.take()

    def test_manual_to_auto_writes_zero_before_automatic_restarts(self):
        self.take()
        self.send('duty', duty=200)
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
        self.assertEqual(self.send('duty', duty=100)[0], 409)

    def test_idle_handback_confirms_zero_and_revokes_manual_only(self):
        self.take()
        self.controller.close()
        self.send('duty', duty=100)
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
        self.assertEqual(self.send('duty', duty=220)[0], 409)
        wait_for(lambda: len(self.server.messages) > before)
        self.assertTrue(all(frame == b'DUTY=0#' for frame in self.server.messages[before:]))

    def test_unresponsive_live_controller_cannot_use_idle_handback(self):
        self.take()
        code, result = self.send('restore')
        self.assertEqual((code, result['control']), (409, 'manual'))
        self.assertIn('没有完成就绪检查', result['control_error'])
        self.assertEqual(self.board.read()['mode'], 'manual')

    def test_link_loss_retries_zero_before_accepting_new_duty(self):
        self.take()
        with patch.object(self.manual.device,'send_duty',return_value={'online':False}):
            self.assertEqual(self.send('duty', duty=100)[0], 503)
            self.assertTrue(self.manual.probe()['zero_pending'])
            self.assertEqual(self.send('duty', duty=100)[0], 409)
        wait_for(lambda: not self.manual.probe()['zero_pending'])
        self.assertEqual(self.manual.device.status()['last_sent_duty'], 0)
        self.assertEqual(self.send('duty', duty=100)[0], 200)
        wait_for(lambda: self.server.messages[-1] == b'DUTY=100#')


if __name__ == '__main__':
    unittest.main()
