"""HTTP & StackManager/Dispatch integration tests for the Stage-4 dual-pane console."""
from contextlib import ExitStack
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
from pathlib import Path
from tempfile import TemporaryDirectory
from threading import Event, Thread
import unittest
from test_recording_status import write_index_header
from unittest.mock import patch
from urllib.error import HTTPError
from urllib.request import ProxyHandler, Request, build_opener

import board_stack
import board_tasks
from desktop import serve
from stack_dispatch import StackManager
from task_dispatch import CONTINUOUS_FOLLOW, HANDFLY_WINCH, Dispatch, catalog, vertical_profile
from test_board_stack import _fake_running_modules


class _TelemetryStub(BaseHTTPRequestHandler):
    stack_health = {}

    def do_GET(self):
        payload = json.dumps({"offline": False, "stackHealth": self.stack_health}).encode()
        self.send_response(200)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(payload)))
        self.end_headers()
        self.wfile.write(payload)

    def log_message(self, *_):
        pass


class StackConsoleHttpTests(unittest.TestCase):
    def setUp(self):
        self.tmp = TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.cache = Path(self.tmp.name)
        self.data = catalog(board_tasks.ROOT)
        version = self.data["maps"][vertical_profile.MAP]
        self.map_key = version["key"]
        display = self.cache / "display"
        display.mkdir()
        (display / f"{self.map_key}.json").write_text(json.dumps(version))
        (display / f"{self.map_key}.bin").touch()

    def test_offline_stack_endpoints_are_read_only(self):
        with serve(0, self.cache, None, stack=None, dispatch=None) as http:
            Thread(target=http.serve_forever, daemon=True).start()
            self.addCleanup(http.shutdown)
            base = f"http://127.0.0.1:{http.server_port}"
            opener = build_opener(ProxyHandler({}))
            with opener.open(base + "/stack", timeout=3) as resp:
                html = resp.read().decode()
                self.assertIn("底座控制区", html)
                self.assertIn("任务派发区", html)
                self.assertIn('id="track-notice"', html)
            for number in (6, 7):
                with opener.open(base + f"/api/tether-test{number}", timeout=3) as resp:
                    definition = next(t for t in self.data["tasks"] if t["id"] == f"tether_test{number}")
                    self.assertEqual(json.load(resp), definition["carTrack"])
            with opener.open(base + "/api/stack", timeout=3) as resp:
                snap = json.load(resp)
                self.assertFalse(snap["enabled"])
                self.assertEqual(set(snap["profiles"]), {"fixed","car"})
                self.assertFalse(snap["canOperate"])
            req = Request(base + "/api/stack/up",
                          data=json.dumps({"profile": "tether_test2_base"}).encode(),
                          headers={"Origin": base, "Content-Type": "application/json"})
            with self.assertRaises(HTTPError) as ctx:
                opener.open(req, timeout=3)
            self.assertEqual(ctx.exception.code, 403)

    def test_car_cache_counts_down_without_renewing_on_timeout(self):
        stack = StackManager("mock", [], Event())
        with serve(0, self.cache, "http://127.0.0.1", stack=stack), \
                patch("desktop.HTTP.open") as fetch, patch("desktop.time") as clock:
            clock.monotonic.return_value = 100.
            car = dict(pose=[1, 2, 3], pnc=dict(ready=True))
            fetch.return_value.__enter__.return_value.read.return_value = json.dumps(
                dict(stackHealth=dict(car_motion=car))).encode()
            first = stack.health_provider()["car_motion"]
            clock.monotonic.return_value = 100.125
            cached = stack.health_provider()["car_motion"]
            self.assertEqual(fetch.call_count, 1)
            self.assertEqual(first["freshMs"] - cached["freshMs"], 125)
            fetch.side_effect = TimeoutError
            clock.monotonic.return_value = 101.5
            self.assertEqual(stack.health_provider()["car_motion"]["freshMs"], 0)
            clock.monotonic.return_value = 104.
            self.assertIsNone(stack.health_provider())

    def test_track_poll_period_includes_rpc_without_renewing_receipt(self):
        dispatch = Dispatch(self.data, self.cache, "mock", [], Event())
        dispatch.watched_at = 100.
        active = dict(id="6"*32, taskId="tether_test6", state="wait_arm", trackFreshMs=1600)
        waits = []
        with patch("task_dispatch.time") as clock, patch.object(dispatch, "remote") as remote, \
                patch.object(dispatch.wake, "wait") as wait:
            clock.monotonic.return_value = 100.
            def read(verb, payload):
                self.assertEqual(verb, "status")
                clock.monotonic.return_value += (.375 if not waits else .875)
                return dict(active=active)
            def pause(delay):
                waits.append(delay)
                clock.monotonic.return_value += delay
                if len(waits) == 2:
                    dispatch.stopped.set()
            remote.side_effect, wait.side_effect = read, pause
            dispatch.run()
            self.assertEqual(waits, [.125, 0.])
            self.assertEqual(dispatch.snapshot()["board"]["active"]["trackFreshMs"], 725)
            clock.monotonic.return_value += 1.
            self.assertNotEqual(dispatch.snapshot()["board"]["active"]["state"], "wait_arm")

    def test_two_desktops_one_trip_and_cross_desktop_finish(self):
        from concurrent.futures import ThreadPoolExecutor
        from threading import Barrier
        from time import monotonic

        # Independent desktop state, one board-side lock and one mock process.
        desktops = [Dispatch(self.data, self.cache, host, [], Event()) for host in ("ubuntu", "mac")]
        ready = dict(online=True, boot=board_tasks.BOOT, canOperate=True,
                     readyProfiles=["tether_test2_base"])
        modules = _fake_running_modules("tether_test2_base")
        barrier = Barrier(2)
        def submit(index):
            body = dict(id=str(index+1)*32, taskId=vertical_profile.TETHER_FOLLOW, mapKey=self.map_key,
                        confirmAuto=True, attachBase=True,
                        vertical=dict(height=.7, distance=1., land_vel=.1))
            barrier.wait(timeout=4)
            desktops[index].submit(body, stack_snapshot=lambda: ready)
        with ExitStack() as ctx:
            ctx.enter_context(patch.object(board_stack, "STATE", self.cache / "stack"))
            ctx.enter_context(patch.object(board_stack, "TRIP_LOCK", self.cache / "trip.lock"))
            ctx.enter_context(patch.object(board_tasks, "STATE", self.cache / "board"))
            ctx.enter_context(patch.object(board_tasks, "NAV_OUT_ROOT", self.cache / "nav"))
            ctx.enter_context(patch.object(board_tasks, "catalog", return_value=self.data))
            ctx.enter_context(patch.object(board_stack.stack_ctl, "collect_status", return_value=modules))
            ctx.enter_context(patch.object(board_stack, "session_exists", return_value=False))
            launch = ctx.enter_context(patch.object(board_tasks, "tmux"))
            launch.return_value.returncode = 0
            ctx.enter_context(patch.object(board_tasks, "session_exists", side_effect=lambda: launch.called))
            for client in desktops:
                ctx.enter_context(patch.object(client, "remote", side_effect=board_tasks.rpc))
            with ThreadPoolExecutor(2) as pool:
                list(pool.map(submit, (0, 1)))
            self.assertEqual(launch.call_count, 1)
            self.assertCountEqual([c.request["state"] for c in desktops], ["delivered", "failed"])
            active = board_tasks.active_record()
            record_id = active["id"]
            other = next(c for c in desktops if c.request["id"] != record_id)
            other.snapshot()
            other.tick()
            self.assertEqual(other.snapshot()["board"]["active"]["id"], record_id)
            self.assertFalse(other.snapshot()["board"]["active"]["canStop"])
            active.update(state="action_done", safeGround=True, healthAt=monotonic())
            board_tasks.save(active)
            other.tick()
            other.control(dict(id=record_id), "stop")
            other.tick()
            self.assertTrue(board_tasks.get_record(record_id)["stopRequested"])
            self.assertEqual(launch.call_count, 1)
