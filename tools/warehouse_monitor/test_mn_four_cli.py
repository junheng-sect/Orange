"""终端入口、单次派发与 Ctrl+C。临时目录中的真实会话，禁止访问 ROS 和真实控制接口。"""
from contextlib import redirect_stdout
from io import StringIO
import json
import signal
from threading import Event
import time
import unittest
from unittest.mock import patch

import mn_four as cli
from mn_four_sim import simulation
from console_protocol import captures_photos


class TerminalTests(unittest.TestCase):
    def setUp(self):
        self.sim = simulation()
        self.api = self.sim.__enter__()
        self.addCleanup(self.sim.__exit__, None, None, None)
        for obj, name in ((cli.board, 'rpc'), (cli.board, 'start'), (cli, 'observed_map')):
            guard = patch.object(obj, name, side_effect=AssertionError('禁止访问真实板端'))
            guard.start()
            self.addCleanup(guard.stop)
        self.log = []
        self.text = StringIO()
        self.stop = Event()

    def run_trip(self, points=20, hook=None):
        rpc = self.api.rpc
        ticks = 0
        def observe(verb, body):
            nonlocal ticks
            ticks += 1
            self.assertLess(ticks, 110, self.text.getvalue())
            if verb != 'status':
                self.log.append((verb, dict(body)))
            view = rpc(verb, body)
            if hook:
                hook(verb, view)
            if view.get('recent') and view['state'] == 'ready':
                self.assertFalse(self.api.app.stop)
                self.stop.set()
            return view
        with patch.object(self.api, 'rpc', observe), patch.object(cli.time, 'sleep'), redirect_stdout(self.text):
            return cli.run(points, self.stop, self.api, cli.Display(True))

    def assert_one_trip(self, points):
        self.assertEqual(self.run_trip(points), 0)
        self.assertEqual(self.api.hw.executions, [cli.POINT_TASKS[points]])
        self.assertEqual([verb for verb,_ in self.log], ['prepare', 'submit', 'down'])
        self.assertEqual(self.log[0][1], self.log[1][1])
        if points == 20:
            self.assertIs(self.log[0][1]['capturePhotos'], False)
        app = self.api.app
        self.assertFalse(app.flight['parameters']['capturePhotos'])
        self.assertNotIn('photos', app.flight)
        self.assertFalse((app.folder/'photos').exists())
        self.assertEqual(app.recent[0]['state'], 'done')
        self.assertTrue(app.stop)
        output = self.text.getvalue()
        self.assertIn(f'{points}/{points} · ', output)
        self.assertIn('底座继续运行', output)
        self.assertIn('已关闭底座', output)

    def test_8(self):
        self.assert_one_trip(8)

    def test_20(self):
        self.assert_one_trip(20)

    def test_28(self):
        self.assert_one_trip(28)

    def test_no_photo_flag_is_per_trip_and_frozen(self):
        data, task = cli.selection(20)
        opts = dict(protocol=cli.PROTOCOL, session='b'*32, id='1'*32, taskId=task['id'],
                    revision=task['revision'], mapKey=task['mapKey'], confirmed=True)
        for bad in (0, True, 'false', None):
            with self.assertRaises(ValueError):
                cli.validate(data, 'prepare', dict(opts, capturePhotos=bad))
        self.assertFalse(captures_photos(cli.validate(data, 'prepare', dict(opts, capturePhotos=False))))
        self.assertTrue(captures_photos(cli.validate(data, 'prepare', opts)))
        def mismatch(verb, view):
            if (view.get('active') or {}).get('state') == 'prepared':
                web = self.log[-1][1].copy()
                web.pop('capturePhotos')
                with self.assertRaises(ValueError):
                    self.api.app.command('submit', web)
        self.run_trip(hook=mismatch)
        self.assertEqual(len(self.api.hw.executions), 1)

    def test_wrong_map_floor_or_generation_before_up(self):
        site = cli.selection(20)[0]['site']
        actual = self.api.observed_map(site)
        for change in (dict(mapId='123'), dict(floorId='123'), dict(generation=False)):
            with patch.object(self.api, 'observed_map', return_value=dict(actual, **change)), self.assertRaises(ValueError):
                self.run_trip()
        self.assertIsNone(self.api.app)

    def test_ctrl_c_before_submit(self):
        def stop(verb, view):
            if verb == 'prepare':
                self.stop.set()
        self.run_trip(hook=stop)
        self.assertEqual([v for v,_ in self.log], ['prepare','cancel_ground','down'])
        self.assertFalse(self.api.hw.executions)

    def test_cancel_while_grounded(self):
        def stop(verb, view):
            if (view.get('active') or {}).get('phase') == 'WAIT_RECORD':
                self.stop.set()
        self.run_trip(hook=stop)
        self.assertEqual(self.api.app.recent[0]['state'], 'cancelled')
        self.assertEqual([v for v,_ in self.log], ['prepare','submit','cancel_ground','down'])

    def test_ctrl_c_airborne_not_deferred(self):
        def stop(verb, view):
            if verb == 'status' and (view.get('active') or {}).get('phase') == 'TAKEOFF':
                self.stop.set()
            if verb == 'cancel_ground':
                self.assertTrue(view['cancelDenied'])
                self.api.app.child.send_signal.assert_not_called()
                self.assertNotIn('closing', json.loads((self.api.STATE/'mn_four.json').read_text()))
        self.run_trip(hook=stop)
        self.assertIn('未确认着地上锁，未取消', self.text.getvalue())
        self.assertIn('底座继续运行', self.text.getvalue())
        self.assertEqual(self.api.app.recent[0]['state'], 'done')

    def test_lost_response_reconnect_and_reject_other_points(self):
        def lost(verb, view):
            if verb == 'submit':
                raise ConnectionError()
        with self.assertRaises(ConnectionError):
            self.run_trip(hook=lost)
        with self.assertRaisesRegex(ValueError, '不能接管'):
            self.run_trip(8)
        with self.assertRaisesRegex(ValueError, '不能接管'):
            with patch.object(cli.board, 'read', return_value={}):
                self.run_trip()
        self.assertEqual(self.run_trip(), 0)
        self.assertIn('接回原趟', self.text.getvalue())
        self.assertEqual([v for v,_ in self.log], ['prepare','submit','down'])
        self.assertEqual(len(self.api.hw.executions), 1)

    def test_reconnect_after_trip_only_waits_for_shutdown(self):
        def lost(verb, view):
            if view.get('recent'):
                raise ConnectionError()
        with self.assertRaises(ConnectionError):
            self.run_trip(hook=lost)
        self.assertEqual(self.run_trip(), 0)
        self.assertEqual([v for v,_ in self.log], ['prepare','submit','down'])

    def test_no_resend_after_unknown_request(self):
        original = self.api.rpc
        def timeout(verb, body):
            if verb == 'submit':
                raise TimeoutError()
            return original(verb, body)
        with patch.object(self.api, 'rpc', timeout), self.assertRaises(TimeoutError):
            self.run_trip()
        def close(verb, view):
            if '禁止重复请求' in self.text.getvalue():
                self.stop.set()
        self.run_trip(hook=close)
        self.assertEqual([v for v,_ in self.log], ['prepare','submit','cancel_ground','down'])
        self.assertFalse(self.api.hw.executions)

    def test_status_never_starts(self):
        with patch.object(cli.board, 'rpc', return_value=self.api.rpc('status', {})) as rpc, \
                patch('sys.argv', ['mn_four.py','--status']), redirect_stdout(self.text):
            self.assertEqual(cli.main(), 0)
            rpc.assert_called_once_with('status', {})

    def test_lock_prevents_parallel_up(self):
        self.addCleanup(signal.signal, signal.SIGINT, signal.getsignal(signal.SIGINT))
        with (self.api.STATE/'mn_four.lock').open('a') as lock, patch.object(cli.board, 'STATE', self.api.STATE), \
                patch.object(cli.sys.stdin, 'isatty', return_value=True), patch('sys.argv', ['mn_four.py','--points','8']), \
                redirect_stdout(self.text):
            cli.fcntl.flock(lock, cli.fcntl.LOCK_EX)
            self.assertEqual(cli.main(), 1)
        self.assertIn('重复启动', self.text.getvalue())

    def test_arm_permission_expires_even_when_rpc_stalls(self):
        display = cli.Display(False)
        view = dict(active=dict(phase='WAIT_ARM', state='running', message='旧消息'), armPrompt=True, armFreshMs=50)
        with redirect_stdout(self.text), patch.object(cli, 'Timer', wraps=cli.Timer) as timer:
            display.update(view, time.monotonic()-1)
            self.assertNotIn('实时有效', self.text.getvalue())
            timer.assert_not_called()
            display.update(view, time.monotonic())
            self.assertIsNotNone(display.timer)
            display.timer.join(1)
            self.assertIsNone(display.timer)
        self.assertNotIn('旧消息', self.text.getvalue())
        self.assertIn('回执过期', self.text.getvalue())


if __name__ == '__main__':
    unittest.main()
