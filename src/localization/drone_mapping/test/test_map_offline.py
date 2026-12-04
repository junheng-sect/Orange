"""现场入口的离线回归，不依赖 ROS、tmux 或硬件。"""
import json
import os
from pathlib import Path
import pty
import shlex
import shutil
import subprocess
import sys
import tempfile
import time
import unittest

SCRIPT = Path(__file__).resolve().parents[4] / 'scripts' / 'map_offline.sh'

# 所有调用写到一个文件。new-session 在独立的模拟 pane 中实际执行收到的命令，
# 这样可以从底层入口核对经过 bash 与 tmux 边界后的参数。
STUB = """
import json
import os
from pathlib import Path
import subprocess
import sys

bin_name = Path(sys.argv[0]).name
args = sys.argv[1:]
with open(os.environ['CALLS'], 'a') as f:
    f.write(json.dumps([bin_name, args, os.environ.get('ORANGE_MAP_OFFLINE_IN_TMUX')]) + '\\n')
if bin_name != 'tmux':
    sys.exit(int(os.environ.get('CORE_RC', '0')))
state = os.environ.get('PANE_STATE', 'missing')
if args[0] == 'kill-session':
    args = args[args.index(';') + 1:]
cmd = args[0]
if cmd == 'has-session':
    sys.exit(state == 'missing')
if cmd == 'list-panes':
    if state == 'missing':
        sys.exit(1)
    print('$42 ' + ('0' if state == 'running' else '1'))
if cmd == 'new-session':
    index = args.index('-c') + 2
    subprocess.run(args[index:], cwd=args[index-1], env=dict(os.environ, TMUX='mock', TMUX_PANE='%9'))
if cmd == 'display-message':
    if args[-1] == '#{session_name}':
        print('operator')
    else:
        print('0  ' if state == 'running' else '1 7 ')
if cmd == 'capture-pane':
    for i in range(30):
        print('line %02d' % i)
    print('\\n' * 24)
"""


class TestMapOffline(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name).resolve()
        self.calls = self.root / 'calls'
        stub = self.root / 'stub.py'
        stub.write_text('#!' + sys.executable + '\n' + STUB)
        stub.chmod(0o755)
        for name in ('build_map', 'map_flight', 'tmux'):
            (self.root / name).symlink_to(stub)
        self.env = dict(os.environ, CALLS=str(self.calls), ORANGE_BUILD_MAP_BIN=str(self.root / 'build_map'),
                        ORANGE_MAP_FLIGHT_BIN=str(self.root / 'map_flight'), ORANGE_TMUX_BIN=str(self.root / 'tmux'),
                        ORANGE_MAP_OUT_ROOT=str(self.root / 'first run' / 'mapping'))
        for key in ('TMUX', 'TMUX_PANE', 'ORANGE_MAP_OFFLINE_IN_TMUX'):
            self.env.pop(key, None)

    def invoke(self, *args, rc=0, tty=False):
        self.calls.write_text('')
        cmd = [str(SCRIPT), *args]
        if tty:
            master, slave = pty.openpty()
            try:
                p = subprocess.run(cmd, stdin=slave, stdout=slave, stderr=subprocess.PIPE, cwd=self.root,
                                   env=self.env, text=True, timeout=10)
            finally:
                os.close(slave)
                os.close(master)
        else:
            p = subprocess.run(cmd, stdin=subprocess.DEVNULL, capture_output=True, cwd=self.root, env=self.env,
                               text=True, timeout=10)
        self.assertEqual(p.returncode, rc, (cmd, p.stdout, p.stderr))
        self.history = [json.loads(line) for line in self.calls.read_text().splitlines()]
        return (p.stdout or '') + p.stderr

    def test_handheld(self):
        self.invoke('handheld', '--name', 'warehouse', '--no-build', '--no-tmux', '--', '--carve', '0')
        self.assertEqual(self.history, [['build_map', ['--allow-unsynced-clock', '--name', 'warehouse',
                                                       '--no-build', '--carve', '0'], None]])

    def test_flight(self):
        for name_flag in ('--name', '--prefix'):
            self.invoke('flight', name_flag, 'hall', '--no-build', '--no-winch', '--no-camera', '--no-tmux')
            self.assertEqual(self.history, [['map_flight', ['--allow-unsynced-clock', '--prefix', 'hall',
                                                            '--no-build', '--no-winch', '--no-camera'], None]])

    def test_rebuild(self):
        bag = self.root / 'old map.bag'
        bag.touch()
        self.invoke('rebuild', bag.name, '--name', 'hall_v2', '--no-tmux', '--', '--voxel', '0.1')
        self.assertEqual(self.history, [['build_map', ['--bag', str(bag), '--name', 'hall_v2', '--voxel', '0.1'], None]])

    def test_managed_session_preserves_args_and_attaches_on_tty(self):
        value = "folder with spaces/'quoted'/literal $var;"
        self.invoke('handheld', '--session', 'hall', '--', '--out-root', value, tty=True)
        self.assertEqual(self.history[-4:], [
            ['tmux', ['set-option', '-w', '-t', '%9', 'remain-on-exit', 'on'], '1'],
            ['build_map', ['--allow-unsynced-clock', '--out-root', value], '1'],
            ['tmux', ['set-option', '-w', '-t', '%9', '@orange_map_rc', '0'], '1'],
            ['tmux', ['attach', '-t', '=hall'], None]])
        self.assertEqual(self.history[1][1][:6], ['new-session', '-d', '-s', 'hall', '-c', str(self.root)])

    def test_refuses_active_session_recycles_dead_session(self):
        self.env['PANE_STATE'] = 'running'
        self.assertIn('attach --session hall', self.invoke('flight', '--session', 'hall', rc=1))
        self.assertEqual([args[0] for _, args, _ in self.history], ['list-panes'])
        self.env['PANE_STATE'] = 'dead'
        self.invoke('flight', '--session', 'hall')
        self.assertEqual(self.history[1][1][:5], ['kill-session', '-t', '$42', ';', 'new-session'])
        self.assertEqual(self.history[-2][0], 'map_flight')  # 非交互终端留在后台

    def test_missing_tmux_requires_explicit_foreground(self):
        self.env['ORANGE_TMUX_BIN'] = str(self.root / 'missing')
        self.assertIn('--no-tmux', self.invoke('handheld', rc=1))
        self.assertFalse(self.history)
        self.env['CORE_RC'] = '9'
        self.invoke('handheld', '--no-tmux', rc=9)

    def test_existing_tmux_runs_in_current_pane(self):
        self.env.update(TMUX='already-inside', TMUX_PANE='%17')
        self.assertIn('operator', self.invoke('handheld'))
        self.assertEqual([args[0] for _, args, _ in self.history], ['display-message', '--allow-unsynced-clock'])

    def test_status_and_attach(self):
        for cmd in ('status', 'attach'):
            self.assertIn('not found', self.invoke(cmd, '--session', 'hall', rc=1))
        for state, label in [('running', 'running'), ('dead', 'exited (rc=7)')]:
            self.env['PANE_STATE'] = state
            output = self.invoke('status', '--session', 'hall').splitlines()
            self.assertEqual(output, ['hall: ' + label] + ['line %02d' % i for i in range(10, 30)])
            self.invoke('attach', '--session', 'hall')
            self.assertEqual(self.history[-1][1], ['attach', '-t', '=hall'])

    def test_invalid_args(self):
        for args in (['unknown'], ['flight', '--name', '../hall'], ['handheld', '--name'], ['rebuild', 'absent.bag'],
                     ['handheld', '--session', 'a:b'], ['handheld', '--no-camera'], ['status', '--no-build'],
                     ['flight', '--', '--voxel', '0.1'], ['handheld', '--typo']):
            with self.subTest(args=args):
                self.invoke(*args, rc=2)
                self.assertFalse(self.history)

    @unittest.skipUnless(shutil.which('tmux'), '真实会话测试需要 tmux')
    def test_real_tmux_disconnect_interrupt_and_restart(self):
        # 使用专用 socket。每次 invoke 都是独立的客户端，前一个退出后采集应仍然存活。
        mux = self.root / 'isolated-tmux'
        mux.write_text('#!/bin/sh\nexec tmux -f /dev/null -S %s "$@"\n' % shlex.quote(str(self.root / 'socket')))
        mux.chmod(0o755)
        self.addCleanup(subprocess.run, [str(mux), 'kill-server'], stderr=subprocess.DEVNULL, timeout=5)
        recorder = self.root / 'recorder'
        recorder.write_text("""#!/bin/sh
trap 'echo RECORD_CLOSED; exit 7' INT
if [ -e "$0.done" ]; then echo RESTARTED; exit 0; fi
echo RECORD_READY
while :; do sleep 0.1; done
""")
        recorder.chmod(0o755)
        self.env.update(ORANGE_TMUX_BIN=str(mux), ORANGE_BUILD_MAP_BIN=str(recorder))

        def wait_status(*markers):
            until = time.monotonic() + 5
            while True:
                report = self.invoke('status')
                if all(marker in report for marker in markers):
                    return
                if time.monotonic() >= until:
                    self.fail(report)
                time.sleep(0.05)

        self.invoke('handheld')
        wait_status('running', 'RECORD_READY')
        self.assertIn('仍在运行', self.invoke('handheld', rc=1))
        subprocess.run([str(mux), 'send-keys', '-t', '=orange_map_offline:', 'C-c'], check=True, timeout=5)
        wait_status('exited (rc=7)', 'RECORD_CLOSED', 'Ctrl+B')
        (self.root / 'recorder.done').touch()
        self.invoke('handheld')
        wait_status('exited (rc=0)', 'RESTARTED', 'Ctrl+B')


if __name__ == '__main__':
    unittest.main()
