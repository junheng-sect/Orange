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
                self.assertEqual(len(snap["profiles"]), 6)
                self.assertEqual(len(snap["modules"]), 9)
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

    def test_online_stack_health_merge_mutations_and_multi_trip_dispatch(self):
        raw_modules = _fake_running_modules("tether_test2_base")
        _TelemetryStub.stack_health = {
            "fusion": {"ok": True, "state": "READY", "detail": "里程计新鲜"},
            "reloc": {"ok": True, "state": "LOCALIZED", "detail": "已对齐"},
            "car_bridge": {"ok": True, "online": True, "mapOk": True, "detail": "车机已对齐"},
            "recorder": {"ok": True, "state": "IDLE", "healthy": True, "bags": 1, "detail": "IDLE · 1 包"},
            "winch": {"ok": True, "mode": "LOW", "anchorMode": "car", "enabled": True, "inputValid": True, "detail": "LOW"},
            "car_motion": {"ok": True, "state": "READY", "error_policy_version": 4,
                           "thresholds_sha256": vertical_profile.DIGEST, "stopConfirmed": True, "allowLanding": True, "detail": "停稳已复核 · 允许下降"},
            "drone_gateway": {"ok": True, "state": "PREPARED", "runSeq": 2, "detail": "PREPARED · seq=2"},
            "ego_planner": {"ok": True, "executor": "IDLE", "priorGridReady": True, "detail": "执行器 IDLE · 先验栅格就绪"},
        }
        with ExitStack() as stack_ctx:
            tel_srv = stack_ctx.enter_context(ThreadingHTTPServer(("127.0.0.1", 0), _TelemetryStub))
            Thread(target=tel_srv.serve_forever, daemon=True).start()
            stack_ctx.callback(tel_srv.shutdown)
            upstream = f"http://127.0.0.1:{tel_srv.server_port}"

            stopped = Event()
            dispatch = Dispatch(self.data, self.cache, "mock", [], stopped)
            stack_mgr = StackManager("mock", [], stopped)
            stack_ctx.enter_context(patch.object(board_stack, "STATE", self.cache / "board_stack"))
            stack_ctx.enter_context(patch.object(board_stack, "TRIP_LOCK", self.cache / "trip.lock"))
            stack_ctx.enter_context(patch.object(board_tasks, "STATE", self.cache / "board_tasks"))
            stack_ctx.enter_context(patch.object(board_tasks, "NAV_OUT_ROOT", self.cache / "nav_out"))
            stack_ctx.enter_context(patch.object(board_tasks, "catalog", return_value=self.data))
            stack_ctx.enter_context(patch.object(board_stack.stack_ctl, "collect_status", return_value=raw_modules))
            stack_ctx.enter_context(patch.object(board_stack, "session_exists", return_value=False))
            stack_ctx.enter_context(patch.object(board_tasks, "session_exists", return_value=False))
            tmux_s = stack_ctx.enter_context(patch.object(board_stack, "tmux"))
            tmux_s.return_value.returncode = 0
            tmux_t = stack_ctx.enter_context(patch.object(board_tasks, "tmux"))
            tmux_t.return_value.returncode = 0
            stack_ctx.enter_context(patch.object(dispatch, "remote", side_effect=board_tasks.rpc))
            stack_ctx.enter_context(patch.object(stack_mgr, "remote", side_effect=board_tasks.rpc))

            http = stack_ctx.enter_context(serve(0, self.cache, upstream, dispatch=dispatch, stack=stack_mgr))
            Thread(target=http.serve_forever, daemon=True).start()
            stack_ctx.callback(http.shutdown)

            base = f"http://127.0.0.1:{http.server_port}"
            opener = build_opener(ProxyHandler({}))

            def post(path, body, origin=base):
                headers = {"Content-Type": "application/json"}
                if origin:
                    headers["Origin"] = origin
                req = Request(base + path, data=json.dumps(body).encode(), headers=headers)
                try:
                    resp = opener.open(req, timeout=3)
                except HTTPError as exc:
                    resp = exc
                with resp:
                    raw = resp.read().decode("utf-8", errors="replace")
                    return resp.code, (json.loads(raw) if raw.lstrip().startswith("{") else raw)

            # Prime stack status via tick and check merged 8-module lamps
            stack_mgr.watched_at = 1e18
            stack_mgr.tick()
            with opener.open(base + "/api/stack", timeout=3) as resp:
                snap = json.load(resp)
            self.assertTrue(snap["online"])
            self.assertIn("tether_test2_base", snap["readyProfiles"])
            for mod in ("fusion", "reloc", "car_bridge", "recorder", "winch", "car_motion", "drone_gateway", "ego_planner"):
                self.assertEqual(snap["modules"][mod]["lamp"], "ready")

            # Cross-origin rejected
            code, _ = post("/api/stack/restart", {"module": "ego_planner"}, origin="http://evil.local")
            self.assertEqual(code, 403)

            pnc = dict(expected='off', operation='lower', confirmed=True)
            self.assertEqual(post('/api/stack/pnc', dict(pnc, operation='drive'))[0], 400)
            self.assertEqual(post('/api/stack/pnc', dict(pnc, confirmed=False))[0], 400)
            self.assertEqual(post('/api/stack/pnc', pnc, origin='http://evil.local')[0], 403)
            self.assertEqual(post('/api/stack/pnc', dict(pnc, operation='full'))[0], 400)
            self.assertEqual(post('/api/stack/up', dict(profile='tether_scan_base', options={}))[0], 400)
            for operation in ('vendor', 'car_lower', 'car', 'release', 'lower', 'release', 'laser', 'release'):
                code, result = post('/api/stack/pnc', dict(pnc, operation=operation))
                self.assertEqual(code, 202, result)
                self.assertEqual(result['job']['action'], 'pnc')
                self.assertEqual(result['job']['cmd'][-1], operation)
                self.assertNotIn('key', str(result['job']['cmd']))
                with board_stack.locked():
                    job = board_stack.load_job()
                    job['state'] = 'done'
                    board_stack.save_job(job)
                stack_mgr.tick()

            # Restart ego_planner & reloc accepted (202)
            code, body = post("/api/stack/restart", {"module": "ego_planner"})
            self.assertEqual(code, 202)
            self.assertEqual(body["job"]["action"], "restart")
            self.assertEqual(body["job"]["target"], "ego_planner")

            # Mark job done so we can test consecutive multi-trip dispatch with different parameters
            with board_stack.locked():
                j = board_stack.load_job()
                j["state"] = "done"
                board_stack.save_job(j)
            stack_mgr.tick()

            # Trip #1: tether_test2 (H=0.70, D=1.0, V=0.10)
            trip1 = dict(id="1" * 32, taskId=vertical_profile.TETHER_FOLLOW, mapKey=self.map_key,
                         confirmAuto=True, attachBase=True, vertical=dict(height=0.70, distance=1.0, land_vel=0.10))
            code, _ = post("/task/submit", trip1)
            self.assertEqual(code, 202)
            dispatch.tick()
            # Simulate trip 1 finished with paired bags
            with board_tasks.locked():
                rec1 = board_tasks.get_record(trip1["id"])
                out1 = Path(rec1["outDir"])
                out1.mkdir(parents=True, exist_ok=True)
                write_index_header(out1 / "tether_test2_000001.bag")
                (out1 / "car_m65_000001.bag").write_bytes(b"c1")
                (out1 / "car_m65_000001_meta.json").write_text(json.dumps({"pulled": True, "sha256": "a" * 64, "error": None}))
                rec1["state"] = "done"
                rec1["checks"]["configureRun"].update(state="ok", runSeq=1, height=0.70, landVel=0.10)
                rec1["checks"]["prewind"].update(state="ok", writes=24)
                rec1["checks"]["carStop"].update(state="ok", stopConfirmed=True, allowLanding=True)
                board_tasks.save(rec1)
                board_tasks.update_recent(rec1)
            dispatch.tick()

            # Trip #2: continuous_follow with different parameters
            trip2 = dict(id="2" * 32, taskId=CONTINUOUS_FOLLOW, mapKey=self.map_key,
                         confirmAuto=True, attachBase=True,
                         follow=dict(height=0.85, step_distance=0.55, steps=2, hover=1.5, land_vel=0.15))
            code, _ = post("/task/submit", trip2)
            self.assertEqual(code, 202)
            dispatch.tick()

            with opener.open(base + "/task", timeout=3) as resp:
                task_snap = json.load(resp)
            recent = task_snap["board"]["recent"]
            self.assertEqual(len(recent), 2)
            self.assertEqual(recent[0]["taskId"], CONTINUOUS_FOLLOW)
            self.assertEqual(recent[0]["params"]["steps"], 2)
            self.assertEqual(recent[1]["taskId"], vertical_profile.TETHER_FOLLOW)
            self.assertTrue(recent[1]["checks"]["recording"]["paired"])
            self.assertTrue(recent[1]["checks"]["recording"]["sha256Ok"])

            # handfly_winch rejects attachBase=False
            bad_hf = dict(id="3" * 32, taskId=HANDFLY_WINCH, mapKey="", confirmAuto=False, attachBase=False)
            code, _ = post("/task/submit", bad_hf)
            self.assertEqual(code, 400)

            with board_tasks.locked():
                rec2 = board_tasks.get_record(trip2["id"])
                rec2["state"] = "done"
                board_tasks.save(rec2)
                board_tasks.update_recent(rec2)
            dispatch.tick()
            trip3 = dict(id="4" * 32, taskId=vertical_profile.TETHER_FOUR_POINT, mapKey=self.map_key,
                         confirmAuto=True, attachBase=True,
                         vertical=dict(height=.55, low_z=.90, hold=2.5, land_vel=.12))
            code, _ = post("/task/submit", dict(trip3, attachBase=False))
            self.assertEqual(code, 400)
            code, _ = post("/task/submit", dict(trip3, vertical=dict(trip3["vertical"], low_z=1.21)))
            self.assertEqual(code, 400)
            code, _ = post("/task/submit", trip3)
            self.assertEqual(code, 202)
            dispatch.tick()
            with opener.open(base + "/task", timeout=3) as resp:
                rec3 = json.load(resp)["board"]["recent"][0]
            self.assertEqual(rec3["taskId"], vertical_profile.TETHER_FOUR_POINT)
            self.assertEqual(rec3["params"], trip3["vertical"])
            self.assertEqual(rec3["bagPrefix"], "tether_test3")
            self.assertTrue(rec3["expectCarBag"])
            self.assertEqual(set(rec3["checks"]), {"configureRun", "prewind", "carStop", "recording"})

            with board_tasks.locked():
                stored = board_tasks.get_record(trip3["id"])
                stored["state"] = "done"
                board_tasks.save(stored)
                board_tasks.update_recent(stored)
            dispatch.tick()
            stack_mgr.tick()
            trip4 = dict(id="5" * 32, taskId=vertical_profile.TETHER_SCAN, mapKey=self.map_key,
                         confirmAuto=True, attachBase=True, scanSaveFrames="failed",
                         vertical=dict(height=.50, low_z=.95, hold=3., land_vel=.10))
            self.assertEqual(post("/task/submit", trip4)[0], 409)
            raw_modules.update(_fake_running_modules("tether_scan_base"))
            stack_mgr.tick()
            with opener.open(base + "/api/stack", timeout=3) as resp:
                self.assertNotIn("tether_scan_base", json.load(resp)["readyProfiles"])
            _TelemetryStub.stack_health["camera_scan"] = dict(ok=True, state="READY", detail="相机已就绪")
            with opener.open(base + "/telemetry?epoch=scan-test", timeout=3) as resp:
                self.assertTrue(json.load(resp)["stackHealth"]["camera_scan"]["ok"])
            self.assertEqual(post("/task/submit", dict(trip4, scanSaveFrames="bad"))[0], 400)
            self.assertEqual(post("/task/submit", dict(trip4, vertical=dict(trip4["vertical"], hold=2.99)))[0], 400)
            code, response = post("/task/submit", trip4)
            self.assertEqual(code, 202, response)
            dispatch.tick()
            with opener.open(base + "/task", timeout=3) as resp:
                view = json.load(resp)
            self.assertEqual(view["request"]["scanSaveFrames"], "failed")
            self.assertEqual(view["board"]["recent"][0]["params"]["scanSaveFrames"], "failed")
            self.assertEqual(view["board"]["recent"][0]["bagPrefix"], "tether_test4")
            self.assertEqual(post("/task/submit", dict(trip4, scanSaveFrames="all"))[0], 409)

            with board_tasks.locked():
                stored = board_tasks.get_record(trip4["id"])
                stored["state"] = "done"
                board_tasks.save(stored)
                board_tasks.update_recent(stored)
            dispatch.tick()
            stack_mgr.tick()
            task = next(t for t in self.data["tasks"] if t["id"] == "tether_test6")
            track = dict(id="6"*32, taskId=task["id"], mapKey=self.map_key, attachBase=True,
                         confirmAuto=True, trackId=task["carTrack"]["track_id"])
            for invalid in (dict(trackId="old"), dict(carMode="goal"), dict(attachBase=False),
                            dict(vertical={"height": .8}), dict(confirmAuto=False)):
                with self.subTest(invalid=invalid):
                    self.assertEqual(post("/task/submit", dict(track, **invalid))[0], 400)
            self.assertEqual(post("/task/submit", track)[0], 400)
            _TelemetryStub.stack_health["car_motion"]["pnc"] = dict(
                track_id=track["trackId"], ready=True, mode="laser", laser_only=True, owned=True)
            with opener.open(base + "/telemetry?epoch=pnc", timeout=3) as resp:
                self.assertTrue(json.load(resp)["stackHealth"]["car_motion"]["pnc"]["ready"])
            self.assertEqual(post("/task/submit", track)[0], 400)
            self.assertEqual(post("/task/submit", dict(track, pncMode="car"))[0], 400)
            self.assertEqual(post("/task/submit", dict(track, pncMode="laser"))[0], 202)
            stored = board_tasks.get_record(track["id"])
            self.assertEqual(stored["pncMode"], "laser")
            self.assertEqual(stored["bagPrefix"], "tether_test6")
            self.assertEqual(stored["vertical"], task["fixedParameters"])
            self.assertEqual(stored["trackId"], track["trackId"])
            dispatch.board["active"] = dict(stored, state="wait_arm", trackFreshMs=2000)
            dispatch.board_at -= 3
            expired = dispatch.snapshot()["board"]["active"]
            self.assertEqual(expired["trackFreshMs"], 0)
            self.assertNotEqual(expired["state"], "wait_arm")
            with board_tasks.locked():
                stored.update(state="done")
                board_tasks.save(stored)
                board_tasks.update_recent(stored)
            dispatch.tick()
            stack_mgr.tick()
            task = next(t for t in self.data["tasks"] if t["id"] == "tether_test7")
            scan = dict(id="7"*32, taskId=task["id"], mapKey=self.map_key, attachBase=True, confirmAuto=True,
                        trackId=task["carTrack"]["track_id"], scanSaveFrames="all", pncMode="laser")
            self.assertEqual(post("/task/submit", scan)[0], 409)
            _TelemetryStub.stack_health["car_motion"]["pnc"].update(
                track_id="", supported_track_ids=[track["trackId"], scan["trackId"]])
            with opener.open(base + "/telemetry?epoch=scan", timeout=3) as resp:
                self.assertTrue(json.load(resp)["stackHealth"]["car_motion"]["pnc"]["ready"])
            self.assertEqual(post("/task/submit", dict(scan, pncMode="lower"))[0], 409)
            self.assertEqual(post("/task/submit", {k: v for k, v in scan.items() if k != "pncMode"})[0], 400)
            for invalid in (dict(trackId=track["trackId"]), dict(scanSaveFrames="invalid"), dict(carMode="path"),
                            dict(attachBase=False), dict(vertical=dict(task["fixedParameters"], hold=9))):
                with self.subTest(invalid=invalid):
                    self.assertEqual(post("/task/submit", dict(scan, **invalid))[0], 400)
            _TelemetryStub.stack_health["recorder"].update(ok=False, healthy=False)
            with opener.open(base + "/telemetry?epoch=recorder-down", timeout=3) as resp:
                self.assertFalse(json.load(resp)["stackHealth"]["recorder"]["healthy"])
            with opener.open(base + "/api/stack", timeout=3) as resp:
                view = json.load(resp)
                self.assertNotIn("tether_scan_base", view["readyProfiles"])
                self.assertTrue(view["profileStates"]["tether_scan_base"]["scanTransferReady"])
            code, response = post("/task/submit", scan)
            self.assertEqual(code, 202, response)
            stored = board_tasks.get_record(scan["id"])
            self.assertEqual(stored["pncMode"], "laser")
            self.assertEqual(stored["bagPrefix"], "tether_test7")
            self.assertTrue(stored["expectCarBag"])
            self.assertEqual(stored["vertical"], task["fixedParameters"])
            self.assertEqual(stored["trackId"], scan["trackId"])
            self.assertEqual(stored["scanSaveFrames"], "all")
            dispatch.board["active"] = dict(stored, state="wait_arm", trackFreshMs=2000)
            dispatch.board_at -= 3
            self.assertNotEqual(dispatch.snapshot()["board"]["active"]["state"], "wait_arm")


if __name__ == "__main__":
    unittest.main()
