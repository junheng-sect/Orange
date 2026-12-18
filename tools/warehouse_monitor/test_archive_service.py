"""Loopback tests. No SSH connection, hardware or production library."""
from contextlib import nullcontext
import json
from pathlib import Path
from tempfile import TemporaryDirectory
from threading import Event, Thread
import time
import unittest
from unittest.mock import Mock, patch
from urllib.error import HTTPError
from urllib.request import build_opener, ProxyHandler, Request

from desktop import serve
import archive_service as api


class ServiceTest(unittest.TestCase):
    def setUp(self):
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.cache = Path(tmp.name)
        env = patch.dict(api.os.environ, LOG_ANALYSIS_DIR=str(self.cache / "Log analysis"))
        env.start()
        self.addCleanup(env.stop)
        self.client = build_opener(ProxyHandler({}))

    def server(self, online=True):
        dispatch = Mock(host="test", data={}) if online else None
        if dispatch:
            dispatch.snapshot.return_value = {}
        server = serve(0, self.cache, "mock" if online else None, dispatch=dispatch)
        self.addCleanup(server.server_close)
        self.addCleanup(server.shutdown)
        Thread(target=server.serve_forever, daemon=True).start()
        self.origin = f"http://127.0.0.1:{server.server_port}"
        return dispatch

    def fetch(self, path, data=None, origin=None, **headers):
        if data is not None:
            headers.update({"Content-Type": "application/json", "Origin": origin or self.origin})
            data = json.dumps(data).encode()
        req = Request(self.origin + path, data=data, headers=headers)
        with self.client.open(req, timeout=3) as r:
            return json.load(r) if path.startswith("/api") else r.read().decode()

    def rejected(self, code, *args, **kwargs):
        with self.assertRaises(HTTPError) as err:
            self.fetch(*args, **kwargs)
        self.assertEqual(err.exception.code, code)
        err.exception.close()

    @patch.object(api, "Board")
    def test_manual_only_and_origin(self, board):
        self.server()
        self.assertIn("开始归档", self.fetch("/stack"))
        self.assertIn("飞行归档", self.fetch("/archive"))
        self.assertEqual(self.fetch("/api/archive/status")["state"], "idle")
        self.rejected(403, "/archive", **{"Sec-Fetch-Site": "cross-site"})
        self.rejected(403, "/api/archive/start", {}, "http://external.invalid")
        self.rejected(400, "/api/archive/start", {"host": "x"})
        self.rejected(400, "/api/archive/retry", {"id": "../raw", "raw": True})
        self.rejected(400, "/api/archive/retry", {"id": "a"*32, "raw": False})
        board.assert_not_called()

    @patch.object(api, "Board")
    def test_offline_and_busy(self, board):
        self.server(False)
        self.assertNotIn("开始归档", self.fetch("/stack"))
        self.rejected(403, "/api/archive/start", {})
        dispatch = self.server()
        dispatch.snapshot.return_value = dict(request=dict(state="queued"))
        self.fetch("/api/archive/start", {})
        self.assertEqual(self.finished()["state"], "cancelled")
        board.assert_not_called()

    def finished(self):
        deadline = time.monotonic()+3
        while time.monotonic() < deadline:
            snap = self.fetch("/api/archive/status")
            if snap["state"] != "running":
                return snap
            time.sleep(.02)
        self.fail("job did not finish")

    @patch.object(api, "archive_path")
    @patch.object(api, "Board")
    def test_invalid_volume_prevents_ssh(self, board, root):
        self.server()
        root.return_value = self.cache / "Log analysis"
        self.fetch("/api/archive/start", {})
        self.assertEqual(self.finished()["state"], "failed")
        self.assertFalse(root.return_value.exists())
        board.assert_not_called()

    @patch.object(api, "Library")
    @patch.object(api, "Board")
    @patch.object(api, "archive_path")
    def test_busy_duplicate_and_stop(self, root, board, library):
        self.server()
        root.return_value = self.cache
        library.return_value.lock.return_value = nullcontext()
        library.return_value.space.return_value = 1
        started = Event()

        def wait_for_cancel():
            started.set()
            while True:
                board.call_args.args[1]()
                time.sleep(.01)

        board.return_value.scan.side_effect = wait_for_cancel
        job = self.fetch("/api/archive/start", {})["job"]
        self.assertTrue(started.wait(2))
        self.assertEqual(self.fetch("/api/archive/start", {})["job"], job)
        self.assertEqual(self.fetch("/api/archive/status")["job"], job)
        self.fetch("/api/archive/cancel", {})
        self.assertEqual(self.finished()["state"], "cancelled")
        board.return_value.scan.assert_called_once()

    @patch.object(api, "Library")
    @patch.object(api, "Board")
    @patch.object(api, "archive_path")
    def test_history_does_not_write(self, root, board, library):
        self.server()
        root.return_value = self.cache
        library.return_value.catalog.return_value = {}
        library.return_value.space.return_value = 100000
        board.return_value.scan.return_value = [
            dict(key="bags/manual_000001.bag", start_ns=1797001475875185251, size=100)]
        self.fetch("/api/archive/history", {})
        result = self.finished()
        self.assertEqual(result["rows"][0]["run"], "2026-12-11/230435_manual_000001")
        library.return_value.lock.assert_not_called()
        board.return_value.fetch.assert_not_called()
        board.return_value.ulogs.assert_not_called()
        self.assertNotIn("review", result)

    @patch.object(api, "Library")
    @patch.object(api, "Board")
    @patch.object(api, "Batch")
    def test_archive_result_does_not_start_or_probe_other_services(self, batch, board, library):
        service = api.ArchiveService("mock")
        batch.return_value.rows = [{"archived": True}]
        with patch("socket.socket.connect") as connect, patch("subprocess.Popen") as start:
            for mode, state in (("start", "done"), ("retry", "partial"), ("history", "done")):
                batch.return_value.run.return_value = state, "本机归档结果"
                service.run(mode, {})
                self.assertEqual(service.snapshot()["state"], state)
                self.assertNotIn("review", service.snapshot())
            connect.assert_not_called()
            start.assert_not_called()

    def test_monitor_has_no_replay_routes(self):
        self.server(online=False)
        self.assertNotIn("/replay", self.fetch("/"))
        with self.assertRaises(HTTPError) as err:
            self.fetch("/replay")
        with err.exception as response:
            self.assertEqual(response.code, 410)
            self.assertIn("warehouse-replay", response.read().decode())
            self.assertIsNone(response.headers.get("Location"))
        self.rejected(404, "/api/replay/catalog")
        self.rejected(404, "/api/replay/open", {"run": "test"})
        self.rejected(404, "/replay.js")
        self.rejected(404, "/replay.css")
        with self.client.open(self.origin + "/map-viewer?map=test", timeout=3) as page:
            self.assertEqual(page.url, self.origin + "/?panel=layers&map=test")
            self.assertIn("显示地图", page.read().decode())


if __name__ == "__main__":
    unittest.main()
