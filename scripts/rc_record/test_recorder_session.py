"""Unit tests for dynamic recorder session switching and CH6/M65 two-run pairing."""
import json
from pathlib import Path
import sys
import tempfile
import unittest

SCRIPTS = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(SCRIPTS / 'nav_test'))
sys.path.insert(0, str(SCRIPTS / 'rc_record'))

from car_bag_recorder import CarBagWatcher  # noqa: E402


class _FakeCarRecorder:
    def __init__(self, bag_name):
        self.bag_name = bag_name
        self.started_dirs = []
        self.stopped = []

    def start(self, state_path, out_dir=None):
        self.started_dirs.append(Path(out_dir))
        Path(state_path).write_text(json.dumps(dict(bag_name=self.bag_name)), encoding='utf-8')
        return dict(car_host='127.0.0.1', pid=1234, start_clock_offset_s=0.0)

    def stop(self, state_path, out_dir=None, meta_name=None):
        out_dir = Path(out_dir)
        out_dir.mkdir(parents=True, exist_ok=True)
        bag_file = out_dir / self.bag_name
        bag_file.write_bytes(b'ROSBAG_MOCK')
        meta_file = out_dir / (meta_name or (self.bag_name + '_meta.json'))
        meta = dict(
            local_bag=str(bag_file),
            size_bytes=bag_file.stat().st_size,
            duration_s=1.2,
            remote_cleaned=True,
        )
        meta_file.write_text(json.dumps(meta), encoding='utf-8')
        Path(state_path).unlink(missing_ok=True)
        self.stopped.append(meta)
        return meta


class DynamicRecorderSessionTests(unittest.TestCase):
    def test_active_bag_not_interrupted_and_two_runs_pair_cleanly(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            run1 = root / 'run1'
            run2 = root / 'run2'
            state_dir = root / 'state'
            run1.mkdir()
            run2.mkdir()

            watcher = CarBagWatcher(
                '127.0.0.1:9090',
                bag_dir=run1,
                prefix='tether_test2',
                state_dir=state_dir,
                recorder_factory=lambda name: _FakeCarRecorder(name),
                log_fn=lambda _: None,
                dynamic_session=True,
            )

            # Run 1 starts recording.
            watcher.on_session(json.dumps(dict(bag_dir=str(run1), bag_prefix='tether_test2')))
            bag1 = run1 / 'tether_test2_000001.bag'
            watcher.on_path('OPEN %s' % bag1)
            self.assertIsNotNone(watcher.active)
            self.assertEqual(watcher.active['bag_dir'], run1.resolve())

            # Session switches to run2 while run1 is STILL active -> must NOT interrupt run1!
            watcher.on_session(json.dumps(dict(bag_dir=str(run2), bag_prefix='tether_test2')))
            self.assertIsNotNone(watcher.active)
            self.assertEqual(watcher.active['bag_dir'], run1.resolve())
            self.assertEqual(watcher.pending_session, (str(run2), 'tether_test2'))

            # Closing bag1 writes car_m65_000001.bag into run1, then automatically switches to run2.
            watcher.on_path('CLOSED %s' % bag1)
            self.assertIsNone(watcher.active)
            self.assertTrue((run1 / 'car_m65_000001.bag').is_file())
            self.assertTrue((run1 / 'car_m65_000001_meta.json').is_file())
            self.assertEqual(watcher.bag_dir, run2.resolve())
            self.assertIsNone(watcher.pending_session)

            # Run 2 opens and closes its own 000001 bag in run2.
            bag2 = run2 / 'tether_test2_000001.bag'
            watcher.on_path('OPEN %s' % bag2)
            self.assertIsNotNone(watcher.active)
            self.assertEqual(watcher.active['bag_dir'], run2.resolve())
            watcher.on_path('CLOSED %s' % bag2)
            self.assertTrue((run2 / 'car_m65_000001.bag').is_file())
            self.assertTrue((run2 / 'car_m65_000001_meta.json').is_file())
            self.assertEqual(len(watcher.completed), 2)
            self.assertEqual(watcher.errors, [])


if __name__ == '__main__':
    unittest.main()
