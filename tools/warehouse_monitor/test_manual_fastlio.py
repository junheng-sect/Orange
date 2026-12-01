"""Map-free hand flight uses only the odometry output and the existing ground stop."""
from pathlib import Path
from tempfile import TemporaryDirectory
from threading import Event, Lock
import time
from types import SimpleNamespace as NS
import unittest
from unittest.mock import Mock, patch

import board_tasks as board
from task_dispatch import Dispatch, MANUAL_FASTLIO, catalog, task_for


class ManualFastlioTest(unittest.TestCase):
    def setUp(self):
        temp = TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.cache = Path(temp.name)
        self.data = catalog(board.ROOT, self.cache)
        self.task = task_for(self.data, MANUAL_FASTLIO, "")

    def test_dispatch_without_any_map(self):
        queue = Dispatch(self.data, self.cache, "mock", [], Event())
        body = dict(id="a" * 32, taskId=MANUAL_FASTLIO, mapKey="", confirmAuto=False)
        with patch.object(board, "STATE", self.cache / "board"), patch.object(board, "tmux") as tmux, \
                patch.object(board, "session_exists", side_effect=lambda: tmux.called), patch.object(queue, "remote", board.rpc):
            tmux.return_value.returncode = 0
            queue.submit(body)
            queue.tick()
            self.assertEqual(board.get_record(body["id"])["state"], "waiting_fcu")
            tmux.assert_called_once()
        board.check_map(self.data, self.task)
        self.assertEqual(board.script_command(self.task), [str(board.SCRIPTS / "fusion.sh"), "--ev-mode", "odom",
                                                          "--no-record", "--no-camera", "--no-winch"])
        for task_id, key in [(MANUAL_FASTLIO, "unrelated"), ("test12", "")]:
            with self.subTest(task_id=task_id), self.assertRaises(ValueError):
                task_for(self.data, task_id, key)

    def test_live_output_staleness_recovery_and_ground_stop(self):
        flight = board.FlightStatus.__new__(board.FlightStatus)
        flight.lock, flight.latest = Lock(), {}
        now = Mock()
        now.__sub__ = Mock(side_effect=lambda stamp: NS(to_sec=lambda: stamp.age))
        flight.ros_time = lambda: now
        stamp = NS(is_zero=lambda: False, age=.1)
        fcu = NS(header=NS(stamp=stamp), connected=True, armed=False, mode="POSCTL")
        ext = NS(header=NS(stamp=stamp), landed_state=1)
        flight.set(fcu, "fcu")
        flight.set(ext, "ext")
        progress = board.Progress()

        def stage(has_flown=False):
            return progress.stage(self.task, flight.snapshot(self.task), has_flown)[0]

        odom_stamp = NS(is_zero=lambda: False, age=.1)
        odom = NS(header=NS(frame_id="px4_odom", stamp=odom_stamp), child_frame_id="drone_base")
        flight.set(odom, "fastlio")
        self.assertEqual(stage(), "preparing")
        flight.set(odom, "vision_odom")
        self.assertEqual(stage(), "running")
        odom_stamp.age = 1
        self.assertEqual(stage(), "ev_interrupted")
        odom_stamp.age = .1
        flight.latest["vision_odom"] = (time.monotonic() - 1, odom)
        self.assertEqual(stage(), "ev_interrupted")
        flight.set(odom, "vision_odom")
        self.assertEqual(stage(), "running")
        fcu.armed, ext.landed_state = True, 2
        record = dict(state="running", healthAt=time.monotonic(), safeGround=flight.snapshot(self.task)["ground"])
        with patch.object(board, "get_record", return_value=record), patch.object(board, "save") as save:
            with self.assertRaisesRegex(ValueError, "着地并上锁"):
                board.control("stop", "a" * 32)
            save.assert_not_called()
            fcu.armed, ext.landed_state = False, 1
            self.assertEqual(stage(has_flown=True), "action_done")
            record["safeGround"] = flight.snapshot(self.task)["ground"]
            board.control("stop", "a" * 32)
            self.assertTrue(record["stopRequested"])

    def test_only_confirmed_requested_cleanup_is_success(self):
        progress = board.Progress()
        self.assertFalse(progress.stopped_cleanly(self.task, True, 143))
        progress.collect(["[12:00:00] [ OK ] 链路节点已全部退出"])
        self.assertTrue(progress.stopped_cleanly(self.task, True, 143))
        self.assertFalse(progress.stopped_cleanly(self.task, False, 143))
        self.assertFalse(progress.stopped_cleanly(self.task, True, 1))
