"""模拟 KIOXIA、板端索引与本地拷贝，禁止访问真实设备。"""
from contextlib import nullcontext, redirect_stderr, redirect_stdout
from io import StringIO
import json
import os
import unittest
from unittest.mock import Mock, patch

from . import __main__ as cli
from . import test_batch as fixture
from .pairing import describe, run_identity


class CommandTest(unittest.TestCase):
    def setUp(self):
        fixture.BatchTest.setUp(self)
        path = self.root.parent / '.env'
        path.write_text(f'LOG_ANALYSIS_DIR="{self.root}" # 实验卷\nORANGE_SSH_HOST=fixture\n')
        self.stream = Mock()
        self.stream.line.return_value = True
        self.board.command = Mock(return_value=nullcontext(self.stream))
        self.factory = Mock(return_value=self.board)
        for mock in (patch.object(cli, 'Board', self.factory), patch.object(cli, 'ENV_FILE', path),
                     patch.dict(os.environ, LOG_ANALYSIS_DIR='', ORANGE_SSH_HOST='')):
            mock.start()
            self.addCleanup(mock.stop)

    def invoke(self, *args, code=0):
        output = StringIO()
        with redirect_stdout(output), redirect_stderr(output):
            result = cli.main(args)
        self.assertEqual(result, code, output.getvalue())
        return output.getvalue()

    def trip(self, tag='abcd1234', seq=1, stamp=fixture.MIDNIGHT):
        directory = self.board.root / 'nav_test' / ('uav_mn_four_' + tag)
        bag = fixture.write_bag(directory / f'uav_mn_four_{seq:06d}.bag', stamp)
        flight = dict(test='uav_mn_four', request_id=tag+'0'*24, start_wall=stamp/1e9,
                      end_wall=stamp/1e9+8, end='SUCCEEDED', parameters=dict(capturePhotos=True),
                      photos=dict(total=56, saved=55, missed=['A'], write_failed=[], not_reached=[]))
        (directory/'flight_uav_mn_four.json').write_text(json.dumps(flight))
        (directory/'goal_uav_mn_four.json').write_text(json.dumps(dict(test=flight['test'])))
        return bag, run_identity(bag, dict(start_ns=stamp))

    def test_read_only_list_then_request_and_retry_single_run(self):
        bag, run = self.trip()
        _, other = self.trip('abcd5678', stamp=fixture.MIDNIGHT+30*fixture.NS)
        text = self.invoke('--list')
        self.assertIn(run, text)
        self.assertIn('abcd1234', text)
        self.assertFalse(self.board.calls)
        self.assertEqual(list(self.lib.logs.iterdir()), [])
        self.assertEqual(self.factory.call_args.args[0], 'fixture')
        ident = next(line.split()[0] for line in text.splitlines() if run in line)
        text = self.invoke('--run', 'abcd1234', '--host', 'test-alias', '--root', str(self.root), code=3)
        self.assertIn('待补取', text)
        self.assertEqual(self.factory.call_args.args[0], 'test-alias')
        self.assertFalse((self.lib.logs/other).exists())
        self.assertIn('saved | 55 | 张', (self.lib.logs/run/'参数表.md').read_text())
        export = self.board.root / 'ulog_exports/runs' / run
        export.mkdir(parents=True)
        log = export / 'saved.ulg'
        log.write_bytes(fixture.ulog(fixture.MIDNIGHT))
        (export/'manifest.json').write_text(json.dumps(dict(run_id=run, files=[describe(bag), describe(log)])))
        self.assertIn('已配对', self.invoke('--run', ident))
        self.invoke('--run', run)
        self.assertEqual(self.board.calls.count(bag.name), 1)
        self.assertNotIn('PX4', self.board.calls)
        self.assertFalse((self.lib.meta / 'warehouse-batches.json').exists())

    def test_invalid_actions_and_mount_never_contact_board(self):
        for args in ([], ['--list', '--run', 'abcde123'], ['--run', 'abc'], ['--run', '../bad/path'],
                     ['--run', 'a'*8, '--run', 'b'*8]):
            with redirect_stderr(StringIO()), self.assertRaises(SystemExit):
                cli.main(args)
        self.invoke('--list', '--host=-oProxyCommand=bad', code=1)
        self.invoke('--list', '--root', 'relative', code=1)
        self.mounted.return_value = False
        self.assertIn('KIOXIA', self.invoke('--list', code=1))
        self.factory.assert_not_called()

    def test_busy_or_unknown_session_stops_before_scan(self):
        with patch.object(self.board, 'scan') as scan:
            self.stream.line.return_value = False
            self.assertIn('会话', self.invoke('--run', 'abcd1234', code=1))
            self.stream.line.side_effect = TimeoutError()
            self.assertIn('无法确认', self.invoke('--list', code=1))
            scan.assert_not_called()

    def test_reject_ambiguous_trip_and_output_collisions(self):
        _, run = self.trip()
        self.trip(seq=2, stamp=fixture.MIDNIGHT+10*fixture.NS)
        self.assertIn('多个实验', self.invoke('--run', 'abcd1234', code=1))
        self.trip('abcd5678')
        self.assertIn('同名实验', self.invoke('--run', 'abcd5678', code=1))
        self.assertIn('多个实验', self.invoke('--run', run, code=1))
        self.assertIn('不存在', self.invoke('--run', 'ffffeeee', code=1))
        self.assertFalse(self.board.calls)

    def test_conflict_does_not_replace_existing_original(self):
        bag, run = self.trip()
        original = self.lib.logs/run/bag.name
        original.parent.mkdir(parents=True)
        original.write_bytes(b'original')
        self.assertIn('冲突', self.invoke('--run', run, code=1))
        self.assertEqual(original.read_bytes(), b'original')
        self.assertFalse(self.board.calls)
