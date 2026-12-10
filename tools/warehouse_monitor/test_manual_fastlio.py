"""Map-free hand flight uses only the odometry output and the existing ground stop."""
from pathlib import Path
from contextlib import ExitStack, redirect_stdout
from io import StringIO
from queue import Queue
import signal
import sys
from tempfile import TemporaryDirectory
from threading import Event, Lock
import time
from types import SimpleNamespace as NS
import unittest
from unittest.mock import Mock, patch

import board_tasks as board
from task_dispatch import Dispatch, MANUAL_FASTLIO, TaskConflict, catalog, task_for


class ManualFastlioTest(unittest.TestCase):
    def setUp(self):
        temp = TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.cache = Path(temp.name)
        for name, path in (("STATE", "stack"), ("TRIP_LOCK", "trip.lock")):
            guard = patch.object(board.board_stack, name, self.cache / path)
            guard.start()
            self.addCleanup(guard.stop)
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
        progress = board.Progress(manual_flight=True)
        self.assertTrue(board.can_start_on_ground(flight.snapshot(self.task)))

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
        fcu.mode = "OFFBOARD"
        fcu.armed, ext.landed_state = True, 2
        record = dict(state="running", healthAt=time.monotonic(), safeGround=flight.snapshot(self.task)["ground"])
        with patch.object(board, "get_record", return_value=record), patch.object(board, "save") as save:
            with self.assertRaisesRegex(ValueError, "着地并上锁"):
                board.control("stop", "a" * 32)
            save.assert_not_called()
            fcu.armed, ext.landed_state = False, 1
            self.assertFalse(board.can_start_on_ground(flight.snapshot(self.task)))
            for field, value in ((fcu, dict(connected=False)), (fcu, dict(armed=True)),
                                 (ext, dict(landed_state=2)), (ext, dict(landed_state=0)),
                                 (stamp, dict(age=3))):
                with patch.dict(vars(field), value):
                    self.assertFalse(flight.snapshot(self.task)["ground"])
            self.assertEqual(stage(has_flown=True), "action_done")
            record["safeGround"] = flight.snapshot(self.task)["ground"]
            board.control("stop", "a" * 32)
            self.assertTrue(record["stopRequested"])

    def test_only_confirmed_requested_cleanup_is_success(self):
        progress = board.Progress(manual_flight=True)
        self.assertFalse(progress.stopped_cleanly(self.task, True, 143))
        progress.collect(["[12:00:00] [ OK ] 链路节点已全部退出"])
        self.assertTrue(progress.stopped_cleanly(self.task, True, 143))
        self.assertFalse(progress.stopped_cleanly(self.task, False, 143))
        self.assertFalse(progress.stopped_cleanly(self.task, True, 1))

    def test_stop_request_rechecked_after_rearm(self):
        queue = Dispatch(self.data, self.cache, "mock", [], Event())
        rid = "a" * 32
        health = dict(ground=True, landed=1, connected=True, ready=True, armed=False, mode="OFFBOARD")
        pipe = Queue()
        child = Mock(stdout=iter(pipe.get, None), returncode=None)
        child.poll.side_effect = lambda: child.returncode

        def stop(sig):
            self.assertEqual(sig, signal.SIGTERM)
            pipe.put("[12:00:00] [ OK ] 链路节点已全部退出")
            pipe.put(None)
            child.returncode = 143

        child.send_signal.side_effect = stop
        ticks = 0

        def tick(seconds):
            nonlocal ticks
            if seconds == .25:
                self.assertEqual(health["mode"], "OFFBOARD")
                popen.assert_not_called()
                health["mode"] = "POSCTL"
                return
            ticks += 1
            self.assertLessEqual(ticks, 6)
            queue.tick()
            active = queue.board["active"]
            if ticks in (1, 3):
                if ticks == 3:
                    self.assertEqual(active["state"], "action_done")
                    queue.control(dict(id=rid), "stop")
                    queue.tick()
                health.update(armed=True, ground=False, mode="OFFBOARD", landed=2)
            elif ticks in (2, 4):
                child.send_signal.assert_not_called()
                self.assertFalse(active["canStop"])
                with self.assertRaises(TaskConflict):
                    queue.control(dict(id=rid), "stop")
                health.update(armed=False, ground=True, landed=1)
            elif ticks == 5:
                self.assertTrue(active["canStop"])
                queue.control(dict(id=rid), "stop")
                queue.tick()

        with ExitStack() as stack:
            stack.enter_context(patch.dict(sys.modules, rospy=Mock()))
            stack.enter_context(patch.object(board, "STATE", self.cache / "board"))
            stack.enter_context(patch.object(board, "catalog", return_value=self.data))
            tmux = stack.enter_context(patch.object(board, "tmux"))
            tmux.return_value.returncode = 0
            stack.enter_context(patch.object(board, "session_exists", side_effect=lambda: tmux.called))
            stack.enter_context(patch.object(board, "verify_idle"))
            flight = stack.enter_context(patch.object(board, "FlightStatus")).return_value
            flight.snapshot.side_effect = lambda task: health.copy()
            popen = stack.enter_context(patch.object(board.subprocess, "Popen", return_value=child))
            stack.enter_context(patch.object(queue, "remote", board.rpc))
            stack.enter_context(patch.object(board.time, "sleep", side_effect=tick))
            queue.submit(dict(id=rid, taskId=MANUAL_FASTLIO, mapKey="", confirmAuto=False))
            queue.tick()
            output = stack.enter_context(redirect_stdout(StringIO()))
            board.supervise(rid)
            queue.tick()
            self.assertEqual(queue.request["state"], "done")
            child.send_signal.assert_called_once()
            for message in ("等待 FAST-LIO 初始化", "发送位姿和速度", "着地上锁", "状态已变化", "已收尾"):
                self.assertIn(message, output.getvalue())

    def test_operator_log_matches_tmux_and_keeps_recurring_faults(self):
        progress = board.Progress(manual_flight=True)
        terminal = StringIO()
        with redirect_stdout(terminal):
            progress.collect([
                "[console] [info] Receive Command: Id 258 Seq 4078",
                "[core_watch 12:01:10]   /mavros/state 1 Hz 最大间隔 1 s",
                "[12:01:10] [WARN] 已指定 --no-record：不启动录包节点",
                "[WARN] [12345.01]: No point, skip this scan!",
                "[WARN] [12345.11]: No point, skip this scan!",
                "[core_watch 12:01:11] STALE /livox/lidar：没有新消息",
                "[core_watch 12:01:12] RESUMED /livox/lidar（断流 1 s）",
                "[core_watch 12:01:13] STALE /livox/lidar：没有新消息",
                "[12:01:14] [WARN] 收到 SIGTERM：只收拢本次启动的 roslaunch",
                "[core_watch 12:01:15] STALE /livox/imu：没有新消息",
                "[12:01:20] [FAIL] 收尾失败",
            ])
        entries = progress.logs
        self.assertEqual([i["level"] for i in entries], ["warn", "warn", "ok", "warn", "error"])
        self.assertEqual(entries[1]["text"], entries[3]["text"])
        self.assertEqual(len(terminal.getvalue().splitlines()), len(entries))
        for line, entry in zip(terminal.getvalue().splitlines(), entries):
            self.assertTrue(line.endswith(entry["text"]))
