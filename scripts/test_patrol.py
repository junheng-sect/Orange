"""SSH 入口仅选择既有终端任务。测试拦截进程替换，不访问设备。"""
from contextlib import redirect_stderr, redirect_stdout
from io import StringIO
from itertools import product
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

from scripts import patrol


class Patrol(unittest.TestCase):
    def command(self, *argv, tty=True):
        with patch.object(patrol.os, 'execv') as run, patch.object(patrol.sys.stdin, 'isatty', return_value=tty), \
                redirect_stdout(StringIO()), redirect_stderr(StringIO()):
            try:
                status = patrol.main(argv)
            except SystemExit as exc:
                status = exc.code
        if status:
            run.assert_not_called()
            return None
        run.assert_called_once()
        exe, cmd = run.call_args.args
        self.assertEqual((exe, cmd[:3]), (patrol.sys.executable,
                         [patrol.sys.executable, '-uB', str(patrol.TERMINAL)]))
        return cmd[3:]

    def test_preview_by_default_and_explicit_run(self):
        candidate = ['--aisle', 'D05P15', '--photos']
        self.assertEqual(self.command('D05'), candidate + ['--preview'])
        self.assertEqual(self.command('d05', '--simulate'), candidate + ['--simulate'])
        self.assertEqual(self.command('D05', '--run'), candidate)
        self.assertIsNone(self.command('D05', '--run', tty=False))
        self.assertEqual(self.command('D05', '--ego', 'column', '--run'),
                         ['--aisle', 'D05S2C3T', '--photos'])
        for route in ('D06', 'D07'):
            self.assertEqual(self.command(route), ['--aisle', route, '--preview'])

    def test_fixed_d05_stages_and_list(self):
        releases = {'14': 'D05E14', '15': 'D05P15', '16': 'D05P16', '17': 'D05P17'}
        for stage, code in releases.items():
            expected = ['--aisle', code, '--photos']
            for action in ('', '--preview', '--simulate', '--run'):
                with self.subTest(stage=stage, action=action):
                    if stage == '17' and action == '--run':
                        self.assertIsNone(self.command('D05', '--stage', stage, action))
                        continue
                    suffix = [] if action == '--run' else [action or '--preview']
                    self.assertEqual(self.command('d05', '--stage', stage, *action.split()), expected + suffix)
            self.assertIsNone(self.command('D05', '--stage='+stage, '--run', tty=False))
        with patch.object(patrol.os, 'execv') as run, redirect_stdout(StringIO()) as stdout:
            self.assertEqual(patrol.main(['--list']), 0)
        run.assert_not_called()
        self.assertIn('地图并发（仅离线）', stdout.getvalue())
        for stage, label in zip(releases, ('柱状膨胀', '固定窗口增量', '滚动窗口增量', '滚动窗口增量＋地图并发')):
            source = '虚拟墙' if stage == '14' else '点云先验'
            self.assertIn(f'{stage} 号 · S2/C3 · 计时开 · 拍照开 · {source}＋{label}', stdout.getvalue())

    def test_stage_cannot_be_mixed_or_inferred(self):
        for line in ('D05 --stage', 'D05 --stage=18', 'D05 --stage 014', '--stage 14', 'D05 --stag 14',
                     'D05 --stage 14 --stage=15', 'D06 --stage 16', 'D07 --stage 17', '--status --stage 17',
                     'D05 --stage 15 --list', 'D05 --stage 16 --attach', 'D05 --stage 14 --status'):
            with self.subTest(line=line):
                self.assertIsNone(self.command(*line.split()))
        for option in ('--speed s2c3', '--timing', '--no-timing', '--photos', '--no-photos', '--ego virtual'):
            self.assertIsNone(self.command('D05', '--stage', '15', '--run', *option.split()))
        with patch.object(patrol, 'defaults', return_value={'D05': dict(
                speed='standard', timing=False, photos=False, ego='column')}):
            self.assertEqual(self.command('D05', '--stage=14'), ['--aisle', 'D05E14', '--photos', '--preview'])

    def test_full_scan_stages_are_explicit_and_camera_free(self):
        for route, stage, code in [('S203', '18', 'S203P18'), ('D07', '19', 'D07P19')]:
            args = [route, '--stage', stage]
            self.assertIn('滚动窗口增量（串行）', patrol.stage_description(stage))
            expected = ['--aisle', code]
            self.assertEqual(self.command(*args), expected + ['--preview'])
            self.assertEqual(self.command(*args, '--simulate'), expected + ['--simulate'])
            self.assertEqual(self.command(*args, '--run'), expected)
            self.assertIsNone(self.command(*args, '--run', tty=False))
            for extra in ('--photos', '--no-photos', '--no-timing', '--ego=column', '--speed=standard'):
                self.assertIsNone(self.command(*args, extra))
            self.assertIn('拍照关', patrol.stage_description(stage))
        for line in ('S203', 'S203 --run', 'D05 --stage 19', 'D07 --stage 18', 'S203 --stage 19',
                     'D07 --stage 17', 'S203 --stage 17', '--attach --stage 19'):
            self.assertIsNone(self.command(*line.split()))
        self.assertEqual(self.command('D07'), ['--aisle', 'D07', '--preview'])

    def test_only_existing_combinations(self):
        accepted = []
        for route, speed, timing, photos, ego in product(patrol.ROUTES, patrol.SPEED, (False, True),
                                                         (False, True), patrol.EGO):
            args = [route, '--speed', speed, '--timing' if timing else '--no-timing',
                    '--photos' if photos else '--no-photos', '--ego', ego, '--run']
            cmd = self.command(*args)
            if cmd:
                accepted.append((route, speed, timing, photos, ego, cmd[1]))
                self.assertEqual(cmd, ['--aisle', cmd[1]] + (['--photos'] if photos else []))
        cases = [('D05', 'standard', False, False, 'column', 'D05'),
                 ('D05', 's2c3', False, False, 'column', 'D05S2C3'),
                 ('D06', 'approach', False, False, 'column', 'D06'),
                 ('D07', 'standard', False, False, 'column', 'D07')]
        cases.append(('D05', 's2c3', True, True, 'incremental', 'D05P15'))
        for photos in (False, True):
            cases.extend([('D05', 's2c3', True, photos, 'column', 'D05S2C3T'),
                          ('D05', 's2c3', True, photos, 'virtual', 'D05S2C3TV')])
        self.assertCountEqual(accepted, cases)

    def test_no_implicit_start_or_option_passthrough(self):
        for line in ('', '--run', 'D05 --ru', 'D05 --run --simulate', 'D05 --run --preview',
                     'D05 --run --run', 'D05 --photos --no-photos', 'D05 --speed s2c3 --speed=s2c3',
                     'D05 --ego rolling', 'D05 --ego concurrent', 'D05 --no-timing', 'D05 --attach',
                     '--status --no-photos', '--attach --run', '--attach --speed standard',
                     'D05S2C3T --run', 'D05 -- --run', 'D05 --map-dir /tmp', 'D06 --photos'):
            with self.subTest(line=line):
                self.assertIsNone(self.command(*line.split()))

    def test_bad_next_trip_config_does_not_block_reconnect(self):
        with TemporaryDirectory() as tmp, patch.object(patrol, 'CONFIG', Path(tmp)/'patrol.yaml'):
            for data in ('D05: {}', 'D05: {}\nD05: {}', 'D05: [', '!!python/object:bad {}'):
                patrol.CONFIG.write_text(data)
                self.assertIsNone(self.command('D05', '--run'))
            for action in ('--status', '--attach'):
                self.assertEqual(self.command(action), [action])

    def test_config_and_one_trip_overrides(self):
        config = patrol.CONFIG.read_text()
        with TemporaryDirectory() as tmp, patch.object(patrol, 'CONFIG', Path(tmp)/'patrol.yaml'):
            patrol.CONFIG.write_text(config.replace('ego: incremental', 'ego: column'))
            self.assertEqual(self.command('D05', '--no-photos'), ['--aisle', 'D05S2C3T', '--preview'])
            self.assertEqual(self.command('D05'), ['--aisle', 'D05S2C3T', '--photos', '--preview'])
            for setting in ('photos: 1', 'photos: "false"', 'extra: 3, photos: true', 'photos: on, photos: off'):
                patrol.CONFIG.write_text(config.replace('photos: true', setting))
                self.assertIsNone(self.command('D05', '--run'))


if __name__ == '__main__':
    unittest.main()
