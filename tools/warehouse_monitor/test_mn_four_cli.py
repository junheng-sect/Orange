"""终端入口、单次派发与 Ctrl+C。临时目录中的真实会话，禁止访问 ROS 和真实控制接口。"""
from contextlib import redirect_stderr, redirect_stdout
from io import StringIO
import json
import signal
import socket
from threading import Event
import time
import unittest
from unittest.mock import call, patch

import mn_four as cli
from mn_four_sim import simulation
from console_protocol import captures_photos


class PrepareReplyTests(unittest.TestCase):
    def test_only_prepare_read_uses_service_timeout(self):
        for verb in ('prepare', 'status', 'submit', 'cancel', 'cancel_ground', 'winch', 'down'):
            with self.subTest(verb=verb), patch.object(socket, 'socket') as factory:
                client = factory.return_value.__enter__.return_value
                reply = client.makefile.return_value.__enter__.return_value
                reply.readline.return_value = b'{"ok":true}\n'
                self.assertEqual(cli.board.exchange(verb, {}), {'ok': True})
                calls = [call.settimeout(3), call.connect(cli.board.SOCKET),
                         call.sendall(json.dumps([verb, {}]).encode() + b'\n')]
                if verb == 'prepare':
                    calls.append(call.settimeout(10))
                self.assertEqual(client.method_calls, calls + [call.makefile('rb')])

    def test_prepare_timeout_is_not_retried(self):
        with patch.object(socket, 'socket') as factory:
            client = factory.return_value.__enter__.return_value
            client.gettimeout.return_value = 10
            client.makefile.return_value.__enter__.return_value.readline.side_effect = socket.timeout()
            with self.assertRaisesRegex(TimeoutError, '准备回执等待超过 10 s'):
                cli.board.rpc('prepare', {})
            factory.assert_called_once()
            client.sendall.assert_called_once()


class TerminalTests(unittest.TestCase):
    site_id = 'mn_four'
    level_ev = False

    def setUp(self):
        self.sim = simulation(self.site_id)
        self.api = self.sim.__enter__()
        self.addCleanup(self.sim.__exit__, None, None, None)
        for obj, name in ((cli.board, 'rpc'), (cli.board, 'start'), (cli, 'observed_map')):
            guard = patch.object(obj, name, side_effect=AssertionError('禁止访问真实板端'))
            guard.start()
            self.addCleanup(guard.stop)
        self.log = []
        self.text = StringIO()
        self.stop = Event()

    def run_trip(self, points=20, hook=None, *, attach=False):
        rpc = self.api.rpc
        ticks = 0
        def observe(verb, body):
            nonlocal ticks
            ticks += 1
            self.assertLess(ticks, 320 if points == 203 else 110, self.text.getvalue())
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
            if attach:
                return cli.run(None, self.stop, self.api, cli.Display(True), attach_only=True)
            return cli.run(points, self.stop, self.api, cli.Display(True), self.site_id, level_ev=self.level_ev)

    def test_custody_display(self):
        for detail in ('绞盘 AUTO · LOW · DUTY 0', '定位保护，已写零', '绞盘写出失败', '绞盘 OFF，已写零'):
            a = dict(state='running', phase='POINT', message='到位', winchStatus=detail)
            self.assertIn(detail, cli.description(dict(active=a)))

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
        self.assertIn(f'、{points} 个航点', output)
        self.assertRegex(output, r'准备回执耗时 \d+\.\d{2} s · 等待 EGO 和设备就绪')
        self.assertIn(f'{points}/{points} · ', output)
        self.assertIn('激光连续命中 3 帧时停车取消，确认前继续行驶', output)
        self.assertIn('底座继续运行', output)
        self.assertIn('已关闭底座', output)

    def test_8(self):
        self.assert_one_trip(8)

    def test_20(self):
        self.assert_one_trip(20)

    def test_28(self):
        self.assert_one_trip(28)

    def test_signed_aisle_preview_and_fixed_options(self):
        from tools.orange_task.aisle import RELEASES
        self.assertIn('D07', RELEASES)
        with patch.object(cli, 'terminal_plan') as preview:
            for code in RELEASES:
                with self.subTest(code=code), patch('sys.argv', ['mn_four.py', '--aisle', code, '--preview']):
                    self.assertEqual(cli.main(), 0)
                    preview.assert_called_once_with(code, None)
                    preview.reset_mock()
            for extra in (['--pace', 'standard'], ['--site', 'mn_four_level'], ['--points', '203']):
                with self.subTest(extra=extra), patch('sys.argv', ['mn_four.py', '--aisle', 'D07',
                                                                  '--preview', *extra]), redirect_stderr(self.text):
                    with self.assertRaises(SystemExit) as error:
                        cli.main()
                    self.assertEqual(error.exception.code, 2)
            preview.assert_not_called()

    def test_stage_17_cannot_start_from_terminal(self):
        for code in ('D05P17', 'D05E17'):
            with patch('sys.argv', ['mn_four.py', '--aisle', code, '--photos']), redirect_stderr(self.text):
                with self.assertRaises(SystemExit):
                    cli.main()
                self.assertIn('取消现场测试', self.text.getvalue())

    def test_full_scans_reject_explicit_camera_before_loading(self):
        with patch.object(cli, 'terminal_plan') as preview, redirect_stderr(self.text):
            for code in ('S203E18', 'D07E19', 'S203P18', 'D07P19'):
                for mode in ([], ['--preview'], ['--simulate']):
                    with patch('sys.argv', ['mn_four.py', '--aisle', code, '--photos', *mode]):
                        with self.assertRaises(SystemExit) as error:
                            cli.main()
                        self.assertEqual(error.exception.code, 2)
            preview.assert_not_called()

    def test_40(self):
        self.assert_one_trip(40)
        self.assertIn('40/40 · R10-02', self.text.getvalue())
        self.assertEqual(self.api.app.flight['track']['planning']['press_policy'], 'fast_depth')

    def test_70(self):
        self.assert_one_trip(70)
        self.assertIn('70/70 · R20-02', self.text.getvalue())
        app = self.api.app
        saved = json.loads((app.folder/'flight_uav_mn_four_70.json').read_text())
        self.assertEqual(saved['track']['planning']['press_policy'], 'fast_depth')
        self.assertEqual(saved['track']['planning']['prior_grid'], 'prior_grid_28.bin')
        self.assertEqual(saved['track']['labels'][-1], 'S20')
        self.assertEqual(saved['stationPolicy'], cli.selection(40)[1]['stationPolicy'])
        self.assertEqual(saved['parameters']['rows'], [1.33,2.09,2.85,3.61,4.37,5.13,5.89])
        self.assertEqual(saved['parameters']['dwell'], 1.)
        self.assertEqual(saved['parameters']['hover'], 3.)
        self.assertEqual(saved['parameters']['delay'], 3.)
        self.assertEqual(saved['parameters']['landVel'], .1)

    def test_70_ctrl_c_during_last_column_never_queues_ground_cancel(self):
        def stop(verb, view):
            active = view.get('active') or {}
            if verb == 'status' and '64/70' in active.get('message', ''):
                self.stop.set()
            if verb == 'cancel_ground':
                self.assertTrue(view['cancelDenied'])
                self.api.app.child.send_signal.assert_not_called()
        self.assertEqual(self.run_trip(70, hook=stop), 0)
        self.assertEqual([v for v,_ in self.log], ['prepare','submit','cancel_ground','down'])
        self.assertIn('70/70 · R20-02', self.text.getvalue())
        self.assertEqual(self.api.app.recent[0]['state'], 'done')

    def test_70_website_cannot_dispatch_even_with_terminal_revision(self):
        from console_dispatch import Dispatch
        terminal, task = cli.selection(70)
        web = cli.catalog(site_id='mn_four')
        self.assertEqual(terminal['site'], web['site'])
        self.assertNotIn(task['id'], web['site']['taskIds'])
        self.assertNotIn(task['id'], [t['id'] for t in web['tasks']])
        dispatch = Dispatch(None, None, [], self.stop, '')
        dispatch.board = dict(session='a'*32, profile='ugv', siteId='mn_four',
                              siteRevision=web['site']['revision'], siteSignature=web['siteSignature'])
        dispatch.received = time.monotonic()
        request = dict(protocol=cli.PROTOCOL, session='a'*32, id='b'*32, taskId=task['id'],
                       revision=task['revision'], mapKey=task['mapKey'], confirmed=True)
        with patch.object(dispatch, 'update') as send:
            for verb in ('prepare','submit'):
                self.assertEqual(cli.validate(terminal, verb, request), task)
                with self.assertRaisesRegex(ValueError, '请选择新版任务'):
                    dispatch.control(request, verb)
            send.assert_not_called()

    def test_70_broken_config_keeps_other_routes_and_blocks_submit(self):
        from map_manager.validator import read
        web = cli.catalog(site_id='mn_four')
        def corrupt(path):
            data = read(path)
            if path.name == 'four_70.yaml':
                section = data if key == 'grid_digest' else data['planning']
                section[key] = value
            return data
        for key,value in [('grid_digest','0'*64), ('prior_grid','prior_grid_20.bin'),
                          ('prior_sha256','0'*64), ('press_policy','standard')]:
            with self.subTest(key=key), patch('map_manager.four_stations.read',side_effect=corrupt):
                self.assertEqual(cli.catalog(site_id='mn_four'), web)
                data = cli.catalog(site_id='mn_four', include_terminal=True)
                self.assertEqual([t for t in data['tasks'] if t['id'] != cli.POINT_TASKS[70]], web['tasks'])
                with self.assertRaisesRegex(ValueError,'禁止启动'):
                    cli.selection(70)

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

    def test_attach_stopped_and_conflicting_options(self):
        with patch.object(cli.board, 'STATE', self.api.STATE), patch.object(cli.board, 'rpc', self.api.rpc), \
                patch.object(cli.sys.stdin, 'isatty', return_value=True), patch.object(cli.signal, 'signal'), \
                patch('sys.argv', ['mn_four.py','--attach']), redirect_stdout(self.text):
            self.assertEqual(cli.main(), 0)
        self.assertIn('未启动新任务', self.text.getvalue())
        self.assertIsNone(self.api.app)
        for extra in (['--points','20'], ['--route','left8'], ['--roundtrip'], ['--level-ev'],
                      ['--site','mn_four'], ['--simulate']):
            with patch('sys.argv', ['mn_four.py','--attach',*extra]), redirect_stderr(self.text):
                with self.assertRaises(SystemExit):
                    cli.main()

    def test_attach_prepared_never_submits(self):
        def lost(verb, view):
            if (view.get('active') or {}).get('state') == 'prepared':
                raise ConnectionError()
        with self.assertRaises(ConnectionError):
            self.run_trip(hook=lost)
        def close(verb, view):
            if '仅接回原趟' in self.text.getvalue() and (view.get('active') or {}).get('state') == 'prepared':
                self.stop.set()
        with patch.object(self.api, 'start', side_effect=AssertionError('禁止新建底座')):
            self.assertEqual(self.run_trip(hook=close, attach=True), 0)
        self.assertEqual([v for v,_ in self.log], ['prepare','cancel_ground','down'])
        self.assertFalse(self.api.hw.executions)

    def test_attach_idle_base_does_not_prepare(self):
        # 断线发生在启动底座后、准备本趟前。接回不能自动进入准备或派发。
        start = self.api.start
        def disconnect(*args, **kwargs):
            start(*args, **kwargs)
            raise ConnectionError()
        with patch.object(self.api, 'start', disconnect), self.assertRaises(ConnectionError):
            self.run_trip()
        def close(verb, view):
            if '仅接回原趟' in self.text.getvalue():
                self.stop.set()
        self.assertEqual(self.run_trip(hook=close, attach=True), 0)
        self.assertEqual([v for v,_ in self.log], ['down'])
        self.assertFalse(self.api.hw.executions)

    def test_attach_running_checks_session_and_keeps_airborne_guard(self):
        def lost(verb, view):
            if (view.get('active') or {}).get('phase') == 'TAKEOFF':
                raise ConnectionError()
        with self.assertRaises(ConnectionError):
            self.run_trip(15 if self.level_ev else 20, hook=lost)
        owner = self.api.STATE/'mn_four.json'
        with patch.object(cli.board, 'read', return_value=dict(cli.board.read(owner), session='different')):
            with self.assertRaisesRegex(ValueError, '不能接管'):
                self.run_trip(attach=True)
        self.stop.set()
        self.assertEqual(self.run_trip(attach=True), 0)
        self.assertIn('未确认着地上锁，未取消', self.text.getvalue())
        self.assertEqual([v for v,_ in self.log], ['prepare','submit','cancel_ground','down'])
        self.assertEqual(len(self.api.hw.executions), 1)
        self.assertEqual(self.api.app.recent[0]['state'], 'done')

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


class LevelFlightTests(TerminalTests):
    site_id = 'mn_four_level'
    level_ev = True

    def test_all_bind_one_flight(self):
        from console_protocol import start_catalog, validate
        for target, task_id in cli.PATROL_TASKS.items():
            with self.subTest(target=target):
                data, task = cli.selection(target, self.site_id, level_ev=True)
                if task_id in cli.LEVEL_ONLY_TASKS:
                    normal = cli.catalog(site_id=self.site_id, include_terminal=True)
                    wrong_revision = '0'*64
                    with self.assertRaisesRegex(ValueError, 'level-ev'):
                        cli.selection(target, self.site_id)
                else:
                    normal, old = cli.selection(target, self.site_id)
                    wrong_revision = old['revision']
                    self.assertEqual(old['routeRevision'], task['routeRevision'])
                    self.assertNotEqual(old['revision'], task['revision'])
                    for key in ('ugvTrack','stationPolicy','points','stops','rows','height','hover','dwell'):
                        self.assertEqual(task[key],old[key])
                self.assertEqual(normal['site'], data['site'])
                self.assertEqual([t for t in data['tasks'] if t.get('levelEv')], [task])
                flight = dict(id='a'*32, taskId=task['id'], revision=task['revision'])
                site = data['site']
                body = dict(protocol=cli.PROTOCOL, session='c'*32, id='b'*32, levelEv=True, profile='ugv',
                            siteId=self.site_id, siteRevision=site['revision'], siteSignature=site['siteSignature'],
                            switchMap=False, observedMap=self.api.observed_map(site), confirmed=True, levelFlight=flight)
                validate(start_catalog(body), 'up', body)
                with self.assertRaises(ValueError):
                    validate(normal, 'up', body)
                with self.assertRaises(ValueError):
                    validate(data, 'up', dict(body, levelFlight=dict(flight, revision=wrong_revision)))
                for verb in ('prepare','submit'):
                    req = dict(flight, session=body['session'], protocol=cli.PROTOCOL,
                               mapKey=task['mapKey'], confirmed=True, levelEv=True)
                    if target == 20:
                        req['capturePhotos'] = False
                    self.assertEqual(validate(data,verb,req), task)
                    with self.assertRaises(ValueError):
                        validate(normal,verb,req)
                    with self.assertRaises(ValueError):
                        validate(data,verb,dict(req,revision=wrong_revision))
                    del req['levelEv']
                    with self.assertRaises(ValueError):
                        validate(data,verb,req)

    def test_full_face_attach_during_recovery_never_dispatches_again(self):
        def disconnect(verb, view):
            if (view.get('active') or {}).get('phase') == 'RETURN_ROW':
                raise ConnectionError()
        with self.assertRaises(ConnectionError):
            self.run_trip(203, hook=disconnect)
        self.assertEqual(self.run_trip(attach=True), 0)
        self.assertEqual(self.api.hw.executions, ['uav_mn_four_203'])
        self.assertEqual([v for v,_ in self.log], ['prepare', 'submit', 'down'])
        self.assertIn('203/203 · R01-08', self.text.getvalue())
        self.assertIn('接回原趟', self.text.getvalue())

    def test_route_status_and_attach_never_alias_right_56(self):
        def lost(verb, view):
            if (view.get('active') or {}).get('phase') == 'CROSSOVER':
                raise ConnectionError()
        with self.assertRaises(ConnectionError):
            self.run_trip('rl56', hook=lost)
        with patch.object(cli.board, 'rpc', self.api.rpc), patch('sys.argv', ['mn_four.py','--status']), \
                redirect_stdout(self.text):
            self.assertEqual(cli.main(), 0)
        self.assertIn('uav_mn_four_rl56', self.text.getvalue())
        self.assertIn('本趟目录', self.text.getvalue())
        with self.assertRaisesRegex(ValueError, '不能接管'):
            self.run_trip(56)
        self.assertEqual(self.run_trip(attach=True), 0)
        self.assertIn('接回原趟', self.text.getvalue())
        self.assertEqual([verb for verb,_ in self.log], ['prepare','submit','down'])
        self.assertEqual(self.api.hw.executions, ['uav_mn_four_rl56'])
        self.assertIn('56/56 · L29-02', self.text.getvalue())

    def test_15(self):
        self.assert_one_trip(15)
        self.assertTrue(self.api.app.flight['level_ev'])
        self.assertIn('15/15 · R21-07', self.text.getvalue())

    def test_42(self):
        self.assert_one_trip(42)
        self.assertTrue(self.api.app.flight['level_ev'])
        self.assertIn('42/42 · R03-03', self.text.getvalue())
        self.assertNotIn('S01', self.api.app.flight['track']['labels'])

    def test_56(self):
        self.assert_one_trip(56)
        self.assertTrue(self.api.app.flight['level_ev'])
        self.assertIn('56/56 · R02-02', self.text.getvalue())

    def test_no_other_mode_or_second_trip(self):
        def stop(verb, view):
            if verb == 'prepare':
                raise ConnectionError()
        with self.assertRaises(ConnectionError):
            self.run_trip(8, stop)
        app = self.api.app
        with self.assertRaisesRegex(ValueError,'模式不符'):
            cli.run(8,self.stop,self.api,cli.Display(True),self.site_id)
        with self.assertRaisesRegex(ValueError,'趟次'):
            app.prepare(app.task, 'b'*32)
        with self.assertRaisesRegex(ValueError,'趟次'):
            app.prepare(dict(app.task,id=cli.ROUNDTRIP),app.active['id'])
        self.assertFalse(self.api.hw.executions)
        self.assertEqual(self.run_trip(8), 0)
        self.assertEqual(len(self.api.hw.executions), 1)

    def test_70(self):
        self.assert_one_trip(70)
        self.assertEqual(self.api.app.flight['track']['planning']['press_policy'], 'fast_depth')
        self.assertIn('70/70 · R20-02', self.text.getvalue())

    def test_wrong_map_floor_or_generation_before_up(self):
        site = cli.selection(20, self.site_id)[0]['site']
        with patch.object(self.api, 'observed_map', return_value=dict(self.api.observed_map(site),floorId='123')):
            with self.assertRaises(ValueError):
                self.run_trip()
        self.assertIsNone(self.api.app)


if __name__ == '__main__':
    unittest.main()
