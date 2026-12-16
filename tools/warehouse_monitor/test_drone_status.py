"""Exercise the board bridge with synthetic ROS inputs and the desktop proxy on loopback."""
from http.client import HTTPConnection
import importlib.util
import json
from pathlib import Path
import sys
import tempfile
from threading import Thread
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch
from urllib.error import URLError

import desktop


class StatusTests(unittest.TestCase):
    def setUp(self):
        spec = importlib.util.spec_from_file_location("bridge_fixture", Path(__file__).with_name("drone_status.py"))
        self.module = importlib.util.module_from_spec(spec)
        self.ros = Mock()
        with patch.dict(sys.modules, {"rospy": self.ros, "genpy": Mock(), "genpy.dynamic": Mock()}):
            spec.loader.exec_module(self.module)
        self.bridge = self.module.Bridge("http://localhost:11311")

    def test_snapshot_and_stale_recovery(self):
        bridge = self.bridge
        bridge.subscribe()
        self.assertEqual({call.args[0] for call in self.ros.Subscriber.call_args_list}, set(self.module.TOPICS))
        bridge.master_ok = True
        bridge.nodes = set(self.module.CORE_NODES)
        bridge.mavros_pid = 10
        rc = self.module.RC_BIT
        messages = dict(
            state=SimpleNamespace(connected=True, armed=False, mode="POSCTL", system_status=3),
            battery=SimpleNamespace(percentage=.82, voltage=23.2, current=float("nan")),
            sys_status=SimpleNamespace(sensors_enabled=rc, sensors_present=rc, sensors_health=rc),
            estimator_status=SimpleNamespace(pos_horiz_rel_status_flag=True),
            extended_state=SimpleNamespace(landed_state=1),
        )
        with patch.object(self.module.time, "time", return_value=100) as clock:
            for instant in (100, 120):
                clock.return_value = instant
                with patch.object(bridge, "decode", side_effect=lambda raw: raw):
                    for key, msg in messages.items():
                        bridge.on_msg(msg, key)
                bridge.on_msg(None, "vision")
                data = bridge.snapshot()
                self.assertEqual(data["flight"]["mode"], "POSCTL")
                self.assertEqual(data["battery"]["percent"], 82)
                self.assertEqual(data["lamp"]["level"], "ok")
                self.assertTrue(all(c["ok"] for c in data["checks"]))
                json.dumps(data, allow_nan=False)
                clock.return_value += 10
                data = bridge.snapshot()
                self.assertFalse(data["flight"]["connected"])
                self.assertIsNone(data["battery"]["connected"])
                self.assertEqual(data["lamp"]["level"], "unknown")

    def test_master_outage_restart_and_mavros_restart(self):
        bridge = self.bridge
        nodes = set(self.module.CORE_NODES)
        first = ("A", nodes, 10, "fusion1", 20)
        self.ros.is_shutdown.return_value = False
        frames = []
        with patch.object(bridge, "poll_master", side_effect=[
                first, OSError("offline"), first, ("A", nodes, 11, "fusion1", 20),
                ("A", nodes, 11, "fusion2", 30), ("B", nodes, 11, "fusion2", 30)]), \
                patch.object(self.module.time, "sleep", side_effect=lambda _: frames.append(bridge.snapshot())):
            bridge.poll_loop()
        self.assertEqual([f["master"]["ok"] for f in frames], [True, False, True, True, True])
        self.assertEqual(frames[1]["lamp"]["text"], "连不上板端")
        self.assertEqual([next(c["ok"] for c in f["checks"] if c["key"] == "mavros")
                          for f in frames if f["master"]["ok"]], [True, True, False, True])
        self.ros.signal_shutdown.assert_called_once()

    def test_same_origin_status_renews_tunnel_and_recovers(self):
        telemetry = Mock()
        upstream = "http://127.0.0.1:18766"
        with tempfile.TemporaryDirectory() as tmp, desktop.serve(0, Path(tmp), upstream, telemetry) as http:
            worker = Thread(target=http.serve_forever, args=(.02,), daemon=True)
            worker.start()
            try:
                with patch.object(desktop.HTTP, "open") as fetch:
                    fetch.return_value.__enter__.return_value.read.return_value = b'{"master":{"ok":true}}'
                    for origin, status, error in (
                            ("cross-site", 403, None),
                            ("same-origin", 503, URLError("tunnel offline")),
                            ("same-origin", 503, ConnectionResetError()),
                            ("same-origin", 200, None)):
                        fetch.side_effect = error
                        conn = HTTPConnection("127.0.0.1", http.server_port, timeout=3)
                        try:
                            conn.request("GET", "/drone-status", headers={"Sec-Fetch-Site": origin})
                            response = conn.getresponse()
                            self.assertEqual(response.status, status)
                            body = response.read()
                            if status == 200:
                                self.assertTrue(json.loads(body)["master"]["ok"])
                        finally:
                            conn.close()
                    self.assertEqual(telemetry.watch.call_count, 3)
                    self.assertEqual([c.args[0] for c in fetch.call_args_list], [upstream + "/status"] * 3)
            finally:
                http.shutdown()
                worker.join()
