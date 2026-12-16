"""Loopback tests. Neither the replay document nor its API should need live telemetry."""
from hashlib import sha256
from http.client import HTTPConnection
import json
from pathlib import Path
from tempfile import TemporaryDirectory
from threading import Thread
import time
import unittest
from unittest.mock import Mock, patch

from rosbags.rosbag1 import Writer
from rosbags.typesys import Stores, get_typestore

import desktop
from replay_service import archive_root


class TestPlayback(unittest.TestCase):
    def setUp(self):
        directory = TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.root = Path(directory.name)
        self.cache = self.root / "cache"
        self.run = "2026-12-11/230435_test"
        self.folder = self.root / "log" / self.run
        self.folder.mkdir(parents=True)
        self.bag = self.folder / "main.bag"
        self.telemetry = Mock()
        self.tether = Mock()
        with patch("desktop.archive_root", return_value=self.root):
            self.http = desktop.serve(0, self.cache, None, telemetry=self.telemetry, tether=self.tether)
        Thread(target=self.http.serve_forever, args=(.02,), daemon=True).start()
        self.addCleanup(self.http.server_close)
        self.addCleanup(self.http.shutdown)
        self.origin = "http://127.0.0.1:" + str(self.http.server_port)

    def create_bag(self):
        store = get_typestore(Stores.ROS1_NOETIC)
        t = store.types
        kind = "geometry_msgs/msg/PoseStamped"
        with Writer(self.bag) as w:
            c = w.add_connection("/drone_reloc/pose", kind, typestore=store)
            for i in range(5):
                msg = t[kind](t["std_msgs/msg/Header"](i, t["builtin_interfaces/msg/Time"](10, i*10**8), "drone_map"),
                              t["geometry_msgs/msg/Pose"](t["geometry_msgs/msg/Point"](0., 1., float(i)),
                                                          t["geometry_msgs/msg/Quaternion"](0., 0., 0., 1.)))
                w.write(c, 10**10 + i*10**8, store.serialize_ros1(msg, kind))
        self.update_flight("TAKEOFF")

    def update_flight(self, phase):
        flight = self.folder / "flight_01.json"
        flight.write_text(json.dumps({"phases": [{"phase": phase, "ros": 10.2}]}))
        files = [dict(name=p.name, sha256=sha256(p.read_bytes()).hexdigest()) for p in (self.bag, flight)]
        (self.folder/"manifest.json").write_text(json.dumps({"run_id":self.run, "files":files}))

    def request(self, path, body=None, status=200, origin=None):
        h = HTTPConnection("127.0.0.1", self.http.server_port, timeout=5)
        try:
            headers = {"Origin": origin or self.origin}
            if isinstance(body, dict):
                body = json.dumps(body).encode()
                headers["Content-Type"] = "application/json"
            else:
                headers["Content-Type"] = "application/octet-stream"
            h.request("GET" if body is None else "POST", path, body, headers)
            r = h.getresponse()
            data = r.read()
            self.assertEqual(r.status, status, data[:100])
            if path == "/replay":
                self.assertIn("connect-src 'self';", r.getheader("Content-Security-Policy"))
            return json.loads(data) if r.getheader("Content-Type", "").startswith("application/json") else data
        finally:
            h.close()

    def load(self, body=None, failed=False):
        if body is None:
            url, body = "/api/replay/open", {"run": self.run}
        else:
            url = "/api/replay/upload?name=main.bag"
        key = "?job=" + self.request(url, body, 202)["job"]
        for _ in range(500):
            state = self.request("/api/replay/status" + key)
            if state["state"] != "working":
                break
            time.sleep(.01)
        self.assertEqual(state["state"], "error" if failed else "ready", state)
        self.assertFalse(list((self.cache / "replay").glob("*.bag")))
        if failed:
            return state["error"]
        self.request("/api/replay/map" + key + "&key=wrong", status=400)
        return self.request("/api/replay/data" + key)

    def test_local_document_and_origin(self):
        with patch.object(desktop.HTTP, "open") as fetch:
            self.request("/drone-status", status=503)
            fetch.assert_not_called()
            self.telemetry.watch.assert_not_called()
        html = self.request("/replay").decode()
        self.assertIn('/replay.js', html)
        for script in ("/winch.js", "/monitor.js", "/app.js", "/rosbridge.js"):
            self.assertNotIn(script, html)
        self.request("/api/replay/open", {"run": "a"}, 403, "http://wrong.test")
        self.request("/api/replay/catalog", status=403, origin="http://wrong.test")
        self.request("/api/replay/status?job=missing", status=404)
        self.request("/api/replay/upload?name=x.bag", b"x"*32, 400)
        self.assertFalse(self.telemetry.mock_calls or self.tether.mock_calls)

    def test_archive_match_cache_and_changed_extras(self):
        self.create_bag()
        self.assertEqual(self.request("/api/replay/catalog")["runs"][0]["run"], self.run)
        source = self.load()
        self.assertFalse(source["cached"])
        self.assertEqual(len(source["drone"]), 5)
        self.assertIn("起飞", source["events"][0]["label"])
        upload = self.load(self.bag.read_bytes())
        self.assertTrue(upload["cached"])
        self.assertEqual(upload["run"], self.run)
        self.update_flight("HOVER")
        changed = self.load()
        self.assertFalse(changed["cached"])
        self.assertIn("悬停", changed["events"][0]["label"])
        self.bag.write_bytes(b"changed")
        self.assertIn("SHA-256", self.load(failed=True))
        self.assertFalse(self.telemetry.mock_calls or self.tether.mock_calls)

    def test_solo_upload_and_unreadable_index(self):
        self.create_bag()
        (self.folder/"manifest.json").unlink()
        data = self.load(self.bag.read_bytes())
        self.assertFalse(data["run"] or data["events"])
        self.assertTrue(self.load(b"#ROSBAG V2.0\n" + bytes(1024), failed=True))
        self.run = "../main.bag"
        self.assertIn("实验不存在", self.load(failed=True))

    def test_private_archive_location(self):
        env = self.root / ".env"
        env.write_text('LOG_ANALYSIS_DIR="~/my logs"\n')
        with patch.dict("os.environ", LOG_ANALYSIS_DIR=""):
            self.assertEqual(archive_root(env), Path.home() / "my logs")
        with patch.dict("os.environ", LOG_ANALYSIS_DIR=str(self.root)):
            self.assertEqual(archive_root(env), self.root)
