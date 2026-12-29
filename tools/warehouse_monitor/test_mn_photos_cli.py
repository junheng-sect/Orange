"""D05S2C3T 本趟拍照选项。只用临时站点、内存中的测试身份和模拟回执。"""
from contextlib import ExitStack, redirect_stderr, redirect_stdout
from io import StringIO
import json
import os
from pathlib import Path
from tempfile import TemporaryDirectory
from threading import Event
import unittest
from unittest.mock import Mock, patch

import console_protocol as protocol
import import_route
import mn_four as cli
from map_manager import site
from map_manager.validator import read
from tools.orange_task import aisle, archive, plan
from tools.uav import mn_pace
from trip_entry import check_flight


class TerminalPhotos(unittest.TestCase):
    def setUp(self):
        stack = ExitStack()
        self.addCleanup(stack.close)
        self.root = Path(stack.enter_context(TemporaryDirectory()))
        for obj, name in ((cli.board, 'rpc'), (cli.board, 'start'), (cli, 'observed_map')):
            stack.enter_context(patch.object(obj, name, side_effect=AssertionError('禁止访问设备')))
        path = self.root/'binding.json'
        path.write_bytes(archive.encode(site.replacement_binding()))
        stack.enter_context(patch.object(site, 'registration_path', return_value=path))
        source = dict(read(Path(plan.__file__).with_name('example.yaml')), site=site.BCLEAR,
                      profile='aisle-rack', id='demo-D05S2C3T', pace=mn_pace.TIMED.as_dict())
        # 只在生成样例身份时跳过发行件摘要检查。后续按样例摘要执行全部校验。
        with patch.object(mn_pace.Pace, 'check_scope'):
            self.source = plan.prepare(source)
        digest = site.digest(self.source)
        stack.enter_context(patch.object(mn_pace, 'D05S2C3T_DIGEST', digest))
        stack.enter_context(patch.dict(aisle.RELEASES, D05S2C3T=digest))
        self.data, self.selected = import_route.build(self.source, photos=True)
        self.flight = protocol.expected_flight(self.selected, 'a'*32)
        self.request = dict(protocol=cli.PROTOCOL, session='b'*32, confirmed=True, levelEv=True,
                            mapKey=self.selected['mapKey'],
                            **{k:v for k,v in self.flight.items() if k != 'importDigest'})

    def test_only_timed_terminal_may_opt_in(self):
        with patch.object(cli, 'terminal_plan') as preview, redirect_stderr(StringIO()):
            for args in (['--points', '56'], ['--aisle', 'D05'], ['--aisle', 'D05S2C3'],
                         ['--aisle', 'D06'], ['--attach'], ['--status']):
                with patch('sys.argv', ['mn_four.py', '--photos', *args]), self.assertRaises(SystemExit):
                    cli.main()
            preview.assert_not_called()
            with patch('sys.argv', ['mn_four.py', '--aisle', 'D05S2C3T', '--photos', '--preview']), \
                    redirect_stdout(StringIO()) as out:
                self.assertEqual(cli.main(), 0)
                self.assertIn('逐点拍照', out.getvalue())
        with self.assertRaises(ValueError):
            import_route.build(dict(self.source, name='伪造'), photos=True)
        with self.assertRaises(ValueError):
            import_route.build(self.source, photos=1)
        with self.assertRaises(ValueError):
            protocol.captures_photos(dict(self.selected, ugvTrack={}))

    def test_photo_mode_frozen_both_ways_without_changing_plan(self):
        regular, plain = import_route.build(self.source)
        self.assertEqual(self.selected, dict(plain, capturePhotos=True))
        self.assertNotIn('capturePhotos', self.source)
        ordinary = protocol.expected_flight(plain, self.flight['id'])
        self.assertEqual(self.flight, dict(ordinary, capturePhotos=True))
        for mode, other in ((self.flight, ordinary), (ordinary, self.flight)):
            root = self.root/('on' if 'capturePhotos' in mode else 'off')
            import_route.freeze(root, mode, self.source)
            data, original = import_route.frozen(root, mode)
            self.assertEqual(original, self.source)
            self.assertEqual(data, self.data if mode is self.flight else regular)
            with self.assertRaises(ValueError):
                import_route.frozen(root, other)
        body = dict(siteId=site.BCLEAR, profile='ugv', levelEv=True, levelFlight=self.flight)
        with self.assertRaisesRegex(ValueError, '验签入口'):
            protocol.start_catalog(body, state=self.root)
        for bad in (1, 'true', False, None):
            with self.assertRaises(ValueError):
                protocol.flight_binding(dict(self.flight, capturePhotos=bad))
        for verb in ('prepare', 'submit'):
            self.assertEqual(protocol.validate(self.data, verb, self.request), self.selected)
            with self.assertRaises(ValueError):
                protocol.validate(regular, verb, self.request)
            plain_request = {k:v for k,v in self.request.items() if k != 'capturePhotos'}
            for changed in (plain_request, dict(self.request, capturePhotos=False),
                            dict(self.request, capturePhotos=1)):
                with self.assertRaises(ValueError):
                    protocol.validate(self.data, verb, changed)

    def test_child_requires_matching_snapshot_and_photo_channel(self):
        task = self.selected
        flight = dict(level_ev=True, end='RUNNING', test=task['id'], site_id=site.BCLEAR,
                      request_id=self.flight['id'], session_id=self.request['session'],
                      revision=task['revision'], route_revision=task['routeRevision'],
                      site_signature=task['siteSignature'], import_digest=task['importDigest'],
                      pace=task['pace'], parameters={k:task[k] for k in ('capturePhotos','dwell','hover')})
        (self.root/'import_task.json').write_text(json.dumps(self.source))
        record = self.root/('flight_'+task['id']+'.json')
        record.write_text(json.dumps(flight))
        env = dict(ORANGE_TRIP_FOLDER=str(self.root), ORANGE_BASE_SESSION=flight['session_id'],
                   ORANGE_TRIP_ID=flight['request_id'], ORANGE_LEVEL_EV='1', ORANGE_SITE=site.BCLEAR,
                   ORANGE_CAPTURE_PHOTOS='1', ORANGE_IMPORT_DIGEST=task['importDigest'],
                   ORANGE_MN_PACE=json.dumps(task['pace']), ORANGE_ROUTE_REVISION=task['routeRevision'],
                   ORANGE_TASK_REVISION=task['revision'])
        with patch.dict(os.environ, env):
            os.environ.pop('ORANGE_PHOTO_FD', None)
            with self.assertRaises(ValueError):
                check_flight(task['id'])
            for fd in ('', '2', '-1', '5x', '５'):
                with patch.dict(os.environ, ORANGE_PHOTO_FD=fd), self.assertRaises(ValueError):
                    check_flight(task['id'])
            with patch.dict(os.environ, ORANGE_PHOTO_FD='8'):
                self.assertTrue(callable(check_flight(task['id'])))
                with patch.dict(os.environ, ORANGE_CAPTURE_PHOTOS='0'), self.assertRaises(ValueError):
                    check_flight(task['id'])
                flight['parameters']['capturePhotos'] = False
                record.write_text(json.dumps(flight))
                with self.assertRaises(ValueError):
                    check_flight(task['id'])

    def test_attach_preserves_photo_mode_and_never_resubmits(self):
        owner = dict(self.flight, siteId=site.BCLEAR, levelEv=True, mapKey=self.selected['mapKey'],
                     session=self.request['session'], submit=True)
        cli.board.write(self.root/'mn_four.json', owner)
        progress = dict(captured=3, saved=2, pending=1, used=1, capacity=8, missed=0, write_failed=0, error='')
        active = dict(owner, phase='POINT', state='running', message='已到位', photoProgress=progress)
        view = dict(protocol=cli.PROTOCOL, siteId=site.BCLEAR, session=owner['session'], profile='ugv',
                    state='ready', levelEv=True, levelFlight=self.flight, active=active)
        for bad in (dict(view, active=dict(active, capturePhotos=False)),
                    dict(view, levelFlight=dict(self.flight, capturePhotos=1))):
            api = Mock(STATE=self.root)
            api.rpc.return_value = bad
            with self.assertRaises(ValueError):
                cli.run(None, Event(), api, cli.Display(True), attach_only=True)
            api.rpc.assert_called_once_with('status', {})
        api = Mock(STATE=self.root)
        api.rpc.side_effect = [view, ConnectionError()]
        with patch.object(cli.time, 'sleep'), redirect_stdout(StringIO()) as text, self.assertRaises(ConnectionError):
            cli.run(None, Event(), api, cli.Display(True), attach_only=True)
        self.assertIn('缓存 1/8', text.getvalue())
        self.assertEqual([call.args[0] for call in api.rpc.call_args_list], ['status', 'status'])
        api.start.assert_not_called()
