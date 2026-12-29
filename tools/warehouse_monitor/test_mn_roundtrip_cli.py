"""点 1 载机往返终端。隔离底座会话，不接触 ROS、车桥或实机。"""
from contextlib import redirect_stderr, redirect_stdout
from io import StringIO
import json
from threading import Event
import unittest
from unittest.mock import patch

import mn_four as cli
from mn_four_sim import simulation


class GroundTerminal(unittest.TestCase):
    def setUp(self):
        self.out = StringIO()
        self.stop = Event()
        self.calls = []
        self.site = 'mn_four_level'
        sim = simulation(self.site)
        self.api = sim.__enter__()
        self.addCleanup(sim.__exit__, None, None, None)
        for obj, key in [(cli.board, 'rpc'), (cli.board, 'start'), (cli, 'observed_map')]:
            guard = patch.object(obj, key, side_effect=AssertionError('禁止实机接口'))
            guard.start()
            self.addCleanup(guard.stop)

    def trip(self, hook=None, *, attach=False):
        real = self.api.rpc
        def once(verb, body):
            self.calls.append(verb)
            self.assertLess(len(self.calls), 130, self.out.getvalue())
            view = real(verb, body)
            if hook:
                hook(verb, view)
            if view.get('recent') and view['state'] == 'ready':
                self.stop.set()
            return view
        with patch.object(self.api, 'rpc', once), patch.object(cli.time, 'sleep'), redirect_stdout(self.out):
            if attach:
                return cli.run(None, self.stop, self.api, cli.Display(True), attach_only=True)
            return cli.run(cli.ROUNDTRIP, self.stop, self.api, cli.Display(True), self.site, level_ev=getattr(self,"level_ev",False))

    def test_preview_and_exclusion(self):
        for site in cli.SITES:
            with patch('sys.argv', ['mn_four.py','--roundtrip','--site',site,'--preview']), redirect_stdout(self.out):
                self.assertEqual(cli.main(), 0)
        self.assertEqual(self.out.getvalue().count('单程 27.76 m'), 2)
        self.assertEqual(self.out.getvalue().count('静止 5 秒'), 10)
        with patch('sys.argv', ['mn_four.py','--points','8','--roundtrip']), redirect_stderr(self.out):
            with self.assertRaises(SystemExit):
                cli.main()

    def test_session(self):
        self.assertEqual(self.trip(), 0)
        app = self.api.app
        self.assertEqual([v for v in self.calls if v != 'status'], ['prepare','submit','down'])
        self.assertEqual(self.api.hw.executions, [cli.ROUNDTRIP])
        self.assertTrue(self.api.hw.landed and self.api.hw.still and self.api.hw.closed and app.stop)
        self.assertEqual(self.api.hw.mode, 'OFF')
        self.assertIsNone(app.custody)
        data = json.loads((app.folder/'flight_uav_mn_roundtrip.json').read_text())
        self.assertEqual(data['end'], 'SUCCEEDED')
        self.assertEqual(data.get("level_ev", False), getattr(self, "level_ev", False))
        if data.get('level_ev'):
            self.assertAlmostEqual(data['track']['length_m'], 40.)
            self.assertIn('单程 20.00 m', self.out.getvalue())
            self.assertNotIn('第 1 列', self.out.getvalue())
        else:
            self.assertAlmostEqual(data['track']['length_m'], 55.523615, places=5)
            self.assertTrue(data['route_revision'].startswith('75734eb89c'))
        self.assertEqual(data['site_id'], self.site)
        self.assertIn('nominal_points', data['track'])
        self.assertNotIn('capturePhotos', data['parameters'])
        phases = [m['phase'] for m in data['phases']]
        for key in ('OUTBOUND','TURN','INBOUND','RESTORE','PARKED'):
            self.assertEqual(phases.count(key), 1)
        self.assertEqual(phases.count('SAMPLE'), 5)
        self.assertEqual(phases.count('SAMPLE_DONE'), 5)
        for msg in ('预紧','人工解锁','实时有效','模拟起飞','激光连续命中'):
            self.assertNotIn(msg, self.out.getvalue())

    def test_cancel_outbound(self):
        def stop(verb, view):
            if (view.get('active') or {}).get('phase') == 'OUTBOUND':
                self.stop.set()
        self.trip(stop)
        self.assertEqual(self.api.app.recent[0]['state'], 'cancelled')
        self.assertEqual([v for v in self.calls if v != 'status'], ['prepare','submit','cancel','down'])
        self.assertTrue(self.api.hw.still and self.api.hw.closed)
        self.assertNotIn('恢复出发朝向', self.out.getvalue())

    def test_attach_after_disconnect_while_driving(self):
        def disconnect(verb, view):
            if (view.get('active') or {}).get('phase') == 'OUTBOUND':
                raise ConnectionError()
        with self.assertRaises(ConnectionError):
            self.trip(disconnect)
        self.stop.set()
        self.assertEqual(self.trip(attach=True), 0)
        self.assertEqual([v for v in self.calls if v != 'status'], ['prepare','submit','cancel','down'])
        self.assertTrue(self.api.hw.still and self.api.hw.closed and self.api.app.stop)
        self.assertEqual(self.api.hw.mode, 'OFF')
        self.assertEqual(self.api.hw.executions, [cli.ROUNDTRIP])

    def test_lost_submit_reply(self):
        def lost(verb, view):
            if verb == 'submit':
                raise ConnectionError()
        with self.assertRaises(ConnectionError):
            self.trip(lost)
        with self.assertRaisesRegex(ValueError, '不能接管'):
            cli.run(8, self.stop, self.api, cli.Display(True), self.site)
        self.assertEqual(self.trip(), 0)
        self.assertEqual(self.calls.count('submit'), 1)
        self.assertEqual(self.api.hw.executions, [cli.ROUNDTRIP])
        self.assertIn('接回原趟', self.out.getvalue())

    def test_moving_failure(self):
        def fail(verb, view):
            if (view.get('active') or {}).get('phase') == 'INBOUND':
                self.api.hw.still = True
                self.api.app.child.poll.return_value = 1
        self.assertEqual(self.trip(fail), 1)
        self.assertEqual(self.api.app.recent[0]['state'], 'failed')
        self.assertEqual(self.calls.count('submit'), 1)

    def test_status(self):
        view = dict(protocol=cli.PROTOCOL, active=dict(taskId=cli.ROUNDTRIP, outDir='/trip',
                    state='running', phase='SAMPLE', message='正在采样'), state='ready')
        with patch.object(cli.board,'rpc', return_value=view) as rpc, redirect_stdout(self.out), \
                patch('sys.argv', ['mn_four.py','--roundtrip','--status']):
            self.assertEqual(cli.main(), 0)
            rpc.assert_called_once_with('status', {})
        self.assertIn('/trip', self.out.getvalue())


class LevelTerminal(GroundTerminal):
    """以同一组准备、派发、取消和断线重接用例验证实验会话。"""
    level_ev = True

    def test_level_base_rejects_unavailable_ground_track(self):
        from console_protocol import start_catalog
        data, _ = cli.selection(cli.ROUNDTRIP, self.site, level_ev=True)
        site = data['site']
        up = dict(confirmed=True, levelEv=True, siteId=self.site, profile='ugv', switchMap=False,
                  id='a'*32, session='b'*32, protocol=cli.PROTOCOL, siteRevision=site['revision'],
                  siteSignature=site['siteSignature'], observedMap=self.api.observed_map(site))
        cli.validate(start_catalog(up), 'up', up)
        with patch('console_protocol.load_roundtrip', side_effect=ValueError('模拟缺少车图')):
            with self.assertRaisesRegex(ValueError, '往返任务'):
                cli.validate(start_catalog(up), 'up', up)

    def test_distance_is_bound_to_task_and_session(self):
        normal, original = cli.selection(cli.ROUNDTRIP, self.site)
        level, short = cli.selection(cli.ROUNDTRIP, self.site, level_ev=True)
        self.assertEqual(normal['site'], level['site'])
        self.assertNotEqual(short['routeRevision'], original['routeRevision'])
        self.assertNotEqual(short['revision'], original['revision'])
        self.assertEqual([t for t in normal['tasks'] if t['id'] != cli.ROUNDTRIP],
                         [t for t in level['tasks'] if t['id'] != cli.ROUNDTRIP])
        request = dict(id='a'*32, session='b'*32, protocol=cli.PROTOCOL, confirmed=True,
                       taskId=cli.ROUNDTRIP, mapKey=short['mapKey'], revision=short['revision'], levelEv=True)
        for verb in ('prepare', 'submit'):
            self.assertEqual(cli.validate(level, verb, request), short)
            with self.assertRaises(ValueError):
                cli.validate(level, verb, dict(request, revision=original['revision']))
            with self.assertRaises(ValueError):
                cli.validate(normal, verb, dict(request, revision=original['revision']))
        with redirect_stdout(self.out):
            cli.preview(cli.ROUNDTRIP, self.site, level_ev=True)
        self.assertIn('单程 20.00 m，往返 40.00 m', self.out.getvalue())

    def test_level_preview_only_verifies_localization(self):
        from pathlib import Path
        from map_manager.site import Site
        folder = Path('synthetic')
        with patch.object(Site, 'verify_map', side_effect=ValueError('缺少任务先验')), \
                patch.object(Site, 'verify_localization') as verify, redirect_stdout(self.out):
            cli.preview(cli.ROUNDTRIP, self.site, folder, level_ev=True)
            verify.assert_called_once_with(folder, check_cache=True)
            with self.assertRaisesRegex(ValueError, '缺少任务先验'):
                cli.preview(cli.ROUNDTRIP, self.site, folder)

    def test_isolation(self):
        for options in (['--roundtrip'], ['--site','mn_four','--points','8']):
            with patch('sys.argv',['mn_four.py','--level-ev','--preview',*options]), redirect_stderr(self.out):
                with self.assertRaises(SystemExit):
                    cli.main()
        def interrupted(verb,view):
            if verb=='prepare':
                raise ConnectionError()
        with self.assertRaises(ConnectionError):
            self.trip(interrupted)
        self.assertTrue(self.api.app.status()['levelEv'])
        with self.assertRaisesRegex(ValueError, '模式不符'):
            cli.run(cli.ROUNDTRIP, self.stop, self.api, cli.Display(True), self.site)
        with self.assertRaisesRegex(ValueError, '地面往返'):
            self.api.app.prepare(dict(id='uav_mn_four'), 'another')
        self.assertEqual(self.api.hw.executions, [])
