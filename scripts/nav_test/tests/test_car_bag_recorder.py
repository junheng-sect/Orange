"""Offline tests for M65 car-side rosbag recording, HTTP pull, verification and test2 hooks."""
import hashlib
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import patch
from urllib.error import HTTPError
from urllib.request import urlopen

NAV_DIR = Path(__file__).resolve().parents[1]
SCRIPTS_DIR = NAV_DIR.parent
sys.path.insert(0, str(NAV_DIR))
import car_bag_recorder as cbr


class LocalShellSsh:
    """Execute /robot_ssh shell commands locally inside a temp sandbox with a fake rosbag bin."""

    def __init__(self, fake_bin_dir, fail_on=None):
        self.fake_bin_dir = str(fake_bin_dir)
        self.fail_on = fail_on or set()
        self.commands = []

    def run(self, instruction, timeout=15.0):
        self.commands.append(instruction)
        for marker in self.fail_on:
            if marker in instruction:
                raise cbr.CarBagError('injected failure: ' + marker)
        env = dict(os.environ, PATH=self.fake_bin_dir + ':' + os.environ.get('PATH', ''))
        proc = subprocess.run(['bash', '-c', instruction], env=env, capture_output=True, text=True, timeout=timeout)
        return proc.returncode, proc.stdout + proc.stderr


def make_fake_rosbag(bin_dir, payload=b'FAKE-ROSBAG-LZ4-CONTENT' * 4096):
    script = Path(bin_dir) / 'rosbag'
    script.write_text(f"""#!/usr/bin/env python3
import os, signal, sys, time
args = sys.argv[1:]
if args and args[0] == 'info':
    path = args[1]
    data = open(path, 'rb').read()
    if data.startswith(b'FAKE-ROSBAG'):
        print('path: ' + path)
        sys.exit(0)
    sys.stderr.write('corrupt bag\\n')
    sys.exit(1)
bag_path = args[args.index('-O') + 1]
active = bag_path + '.active'
with open(active, 'wb') as fh:
    fh.write({payload!r})
    fh.flush()
stop = False
def on_int(signum, frame):
    global stop
    stop = True
signal.signal(signal.SIGINT, on_int)
while not stop:
    time.sleep(0.05)
os.replace(active, bag_path)
sys.exit(0)
""", encoding='utf-8')
    script.chmod(0o755)
    return payload


class CarBagRecorderTests(unittest.TestCase):
    def setUp(self):
        self.tmp = Path(tempfile.mkdtemp(prefix='car_bag_test_'))
        self.addCleanup(shutil.rmtree, self.tmp, True)
        self.fake_bin = self.tmp / 'bin'
        self.fake_bin.mkdir()
        self.remote_base = self.tmp / 'remote_bags'
        self.out_dir = self.tmp / 'out'
        self.state_path = self.tmp / 'run' / 'car_bag_state.json'

    def _recorder(self, ssh, **kwargs):
        kwargs.setdefault('clock_probe', lambda: dict(offset_s=122.5, uncertainty_s=.004))
        return cbr.CarBagRecorder(
            '127.0.0.1:9090',
            ssh_client=ssh,
            remote_base=str(self.remote_base),
            min_free_mb=1,
            http_ttl_s=30,
            verify_bag_fn=lambda p: self._verify_fake(p),
            **kwargs,
        )

    def _verify_fake(self, path):
        proc = subprocess.run([str(self.fake_bin / 'rosbag'), 'info', str(path)], capture_output=True, text=True)
        if proc.returncode != 0:
            raise cbr.CarBagError('invalid bag')
        return proc.stdout

    def test_start_stop_pull_verify_and_clean_remote(self):
        payload = make_fake_rosbag(self.fake_bin)
        expected_sha = hashlib.sha256(payload).hexdigest()
        ssh = LocalShellSsh(self.fake_bin)
        rec = self._recorder(ssh)

        state = rec.start(self.state_path, out_dir=self.out_dir, session_id='sess_ok_01')
        self.assertTrue(self.state_path.is_file())
        self.assertEqual(state['car_host'], '127.0.0.1')
        self.assertTrue((self.remote_base / 'sess_ok_01' / 'car_m65.bag.active').is_file())

        meta = rec.stop(self.state_path, out_dir=self.out_dir)
        final_bag = self.out_dir / 'car_m65.bag'
        self.assertTrue(meta['pulled'])
        self.assertTrue(meta['remote_cleaned'])
        self.assertIsNone(meta['remote_bag_preserved'])
        self.assertEqual(meta['size_bytes'], len(payload))
        self.assertEqual(meta['sha256'], expected_sha)
        self.assertTrue(final_bag.is_file())
        self.assertEqual(final_bag.read_bytes(), payload)
        self.assertFalse((self.remote_base / 'sess_ok_01').exists())
        self.assertFalse(self.state_path.exists())
        saved_meta = json.loads((self.out_dir / cbr.DEFAULT_META_NAME).read_text(encoding='utf-8'))
        self.assertTrue(saved_meta['pulled'])
        self.assertEqual(saved_meta['clock_offset_s'], 122.5)
        for prefix in ['start', 'end']:
            self.assertAlmostEqual(saved_meta[prefix+'_board_wall_s'] - saved_meta[prefix+'_car_wall_s'], 122.5)

    def test_missing_probe_keeps_bag(self):
        make_fake_rosbag(self.fake_bin)
        def unavailable():
            raise TimeoutError('clock RPC unavailable')
        rec = self._recorder(LocalShellSsh(self.fake_bin), clock_probe=unavailable)
        state = rec.start(self.state_path, out_dir=self.out_dir, session_id='sess_clock')
        self.assertIsNone(state['start_clock_offset_s'])
        meta = rec.stop(self.state_path, out_dir=self.out_dir)
        self.assertTrue(meta['pulled'])
        self.assertIsNone(meta['clock_offset_s'])
        self.assertIn('unavailable', meta['end_clock_error'])


    def test_http_server_rejects_wrong_token(self):
        make_fake_rosbag(self.fake_bin)
        ssh = LocalShellSsh(self.fake_bin)
        rec = self._recorder(ssh)
        state = rec.start(self.state_path, out_dir=self.out_dir, session_id='sess_tok')
        rec._stop_remote_recorder(state)
        port, hpid, hst = rec._start_remote_http(state, 'validtoken123')
        try:
            with self.assertRaises(HTTPError) as ctx:
                urlopen(f'http://127.0.0.1:{port}/wrongtoken/car_m65.bag', timeout=3)
            self.assertEqual(ctx.exception.code, 404)
        finally:
            rec._stop_remote_http(hpid, hst)

    def test_corrupt_download_preserves_remote_bag_and_cleans_part(self):
        payload = make_fake_rosbag(self.fake_bin)
        ssh = LocalShellSsh(self.fake_bin)

        def bad_download(url, dest_part, expected_size, expected_sha):
            Path(dest_part).write_bytes(b'truncated')
            return cbr.download_file_verified(url, dest_part, expected_size + 1, expected_sha)

        rec = self._recorder(ssh, download_fn=bad_download)
        rec.start(self.state_path, out_dir=self.out_dir, session_id='sess_corrupt')
        with self.assertRaisesRegex(cbr.CarBagError, '字节数不匹配'):
            rec.stop(self.state_path, out_dir=self.out_dir)

        self.assertFalse((self.out_dir / 'car_m65.bag').exists())
        self.assertFalse((self.out_dir / '.car_m65.bag.part.bag').exists())
        # Remote bag must be preserved for manual recovery.
        remote_bag = self.remote_base / 'sess_corrupt' / 'car_m65.bag'
        self.assertTrue(remote_bag.is_file())
        self.assertEqual(remote_bag.read_bytes(), payload)
        saved_meta = json.loads((self.out_dir / cbr.DEFAULT_META_NAME).read_text(encoding='utf-8'))
        self.assertFalse(saved_meta['pulled'])
        self.assertFalse(saved_meta['remote_cleaned'])
        self.assertEqual(saved_meta['remote_bag_preserved'], str(remote_bag))
        retry = self._recorder(ssh)
        with patch.object(retry, '_stop_remote_recorder', side_effect=AssertionError('already stopped')):
            recovered = retry.stop(self.state_path, out_dir=self.out_dir)
        self.assertTrue(recovered['pulled'])
        self.assertEqual(recovered['end_board_wall_s'], saved_meta['end_board_wall_s'])
        self.assertEqual(recovered['end_clock_probe'], saved_meta['end_clock_probe'])

    def test_cleanup_stale_stops_leftover_recorder(self):
        make_fake_rosbag(self.fake_bin)
        ssh = LocalShellSsh(self.fake_bin)
        rec = self._recorder(ssh)
        rec.start(self.state_path, out_dir=self.out_dir, session_id='sess_old')
        self.assertTrue((self.remote_base / 'sess_old' / 'car_m65.bag.active').is_file())
        # Second start cleans up stale recorder cleanly before starting a new session.
        state2 = rec.start(self.state_path, out_dir=self.out_dir, session_id='sess_new')
        self.assertGreaterEqual(state2['stale_stopped'], 1)
        self.assertTrue((self.remote_base / 'sess_old' / 'car_m65.bag').is_file())
        rec.stop(self.state_path, out_dir=self.out_dir)

    def test_ch6_watcher_pairs_segments_and_handles_missed_events(self):
        payload = make_fake_rosbag(self.fake_bin)
        ssh = LocalShellSsh(self.fake_bin)
        self.out_dir.mkdir(parents=True, exist_ok=True)
        state_dir = self.tmp / 'watch_state'
        state_dir.mkdir()
        logs = []
        watcher = cbr.CarBagWatcher(
            '127.0.0.1:9090',
            self.out_dir,
            'tether_test2',
            state_dir=state_dir,
            recorder_factory=lambda name: self._recorder(ssh, bag_name=name),
            log_fn=logs.append,
        )

        # Unrelated bag path must be ignored.
        watcher.on_path(f'OPEN {self.out_dir}/other_000001.bag')
        self.assertIsNone(watcher.active)

        # Segment 1 via OPEN -> CLOSED
        seg1 = str(self.out_dir / 'tether_test2_000001.bag')
        watcher.on_path('OPEN ' + seg1)
        self.assertIsNotNone(watcher.active)
        self.assertEqual(watcher.active['bag_name'], 'car_m65_000001.bag')
        watcher.on_path('CLOSED ' + seg1)
        self.assertIsNone(watcher.active)
        self.assertEqual((self.out_dir / 'car_m65_000001.bag').read_bytes(), payload)
        self.assertTrue((self.out_dir / 'car_m65_000001_meta.json').is_file())

        # Duplicate/late REC status for seg1 must not reopen seg1.
        watcher.on_status(f'state=REC bags=1 last={seg1} rc_valid=True healthy=True')
        self.assertIsNone(watcher.active)

        # Segment 2 opened via status recovery (missed OPEN) and closed on finish() (user forgot to flip CH6 off).
        seg2 = str(self.out_dir / 'tether_test2_000002.bag')
        watcher.on_status(f'state=REC bags=2 last={seg2} rc_valid=True healthy=True')
        self.assertIsNotNone(watcher.active)
        self.assertEqual(watcher.active['bag_name'], 'car_m65_000002.bag')
        watcher.finish()
        self.assertIsNone(watcher.active)
        self.assertEqual((self.out_dir / 'car_m65_000002.bag').read_bytes(), payload)
        self.assertTrue((self.out_dir / 'car_m65_000002_meta.json').is_file())
        self.assertEqual(len(watcher.completed), 2)
        self.assertEqual(watcher.errors, [])

    def test_nav_tether_test2_cli_dry_run_and_cleanup_nonblocking(self):
        script = SCRIPTS_DIR / 'nav_tether_test2.sh'
        r1 = subprocess.run([str(script), '--dry-run'], capture_output=True, text=True, timeout=5)
        self.assertEqual(r1.returncode, 0, r1.stderr)
        self.assertIn('小车本机录包 开启（随通道 6 同步启停）', r1.stdout)

        r2 = subprocess.run([str(script), '--dry-run', '--no-car-bag'], capture_output=True, text=True, timeout=5)
        self.assertEqual(r2.returncode, 0, r2.stderr)
        self.assertIn('小车本机录包 关闭', r2.stdout)

        r3 = subprocess.run([str(script), '--dry-run', '--car-only', '--car-bag'], capture_output=True, text=True, timeout=5)
        self.assertEqual(r3.returncode, 0, r3.stderr)
        self.assertIn('小车录包：开启', r3.stdout)

        # Verify test_cleanup does not return non-zero when car bag stop fails.
        common = NAV_DIR / 'common.sh'
        snippet = f"""
set -u
source {str(common)!r}
car_bag=1
RUN_DIR={str(self.tmp / 'run')!r}
OUT={str(self.out_dir)!r}
LOG={str(self.tmp / 'test.log')!r}
mkdir -p "$RUN_DIR" "$OUT"
echo '{{"endpoint":"127.0.0.1:1","car_host":"127.0.0.1","remote_dir":"/var/tmp/x","remote_bag":"/var/tmp/x/a.bag","pid":999999,"starttime":"1","start_board_wall_s":0,"start_clock_offset_s":0}}' > "$RUN_DIR/car_bag_state.json"
test_cleanup() {{
  local _state="$RUN_DIR/car_bag_state.json" _cb_msg
  if (( car_bag )) && [ -f "$_state" ]; then
    log "收尾小车录包（停录、拉回并校验）……"
    if _cb_msg=$(python3 -uB "$NT_DIR/car_bag_recorder.py" stop --state "$_state" --out "$OUT" 2>&1); then
      ok "$_cb_msg"
    else
      warn "小车录包收尾未完成（不影响主任务收尾）：$_cb_msg"
    fi
  fi
  return 0
}}
test_cleanup
"""
        r4 = subprocess.run(['bash', '-c', snippet], capture_output=True, text=True, timeout=15)
        self.assertEqual(r4.returncode, 0, r4.stderr)
        self.assertIn('不影响主任务收尾', r4.stdout)


if __name__ == '__main__':
    unittest.main()
