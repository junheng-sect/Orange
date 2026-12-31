"""独立发布包回环验收。只用临时目录、动态端口和合成主包。"""
from hashlib import sha256
from http.client import HTTPConnection
import json
import os
from pathlib import Path
import site
import socket
import subprocess
import sys
import tempfile
import time
import unittest

from rosbags.rosbag1 import Writer
from rosbags.typesys import Stores, get_typestore

from scripts.package_desktop import package


COMMANDS = {
    "monitor": ("warehouse_monitor", "warehouse-monitor", "--offline"),
    "replay": ("warehouse_replay", "warehouse-replay"),
    "review": ("bag_review", "bag-review", "--no-browser"),
}
RUN = "2026-12-18/120000_demo"


def sample(root):
    folder = root / "log" / RUN
    folder.mkdir(parents=True)
    bag = folder / "main.bag"
    store = get_typestore(Stores.ROS1_NOETIC)
    types = store.types
    kind = "geometry_msgs/msg/PoseStamped"
    with Writer(bag) as writer:
        conn = writer.add_connection("/uav_reloc/pose", kind, typestore=store)
        for i in range(5):
            stamp = types["builtin_interfaces/msg/Time"](10, i * 10**8)
            header = types["std_msgs/msg/Header"](i, stamp, "uav_map")
            pose = types["geometry_msgs/msg/Pose"](types["geometry_msgs/msg/Point"](i * .1, 1., .5),
                                                   types["geometry_msgs/msg/Quaternion"](0., 0., 0., 1.))
            writer.write(conn, 10**10 + i * 10**8, store.serialize_ros1(types[kind](header, pose), kind))
    payload = bag.read_bytes()
    (folder / "manifest.json").write_text(json.dumps(dict(run_id=RUN, files=[
        dict(name=bag.name, size=len(payload), sha256=sha256(payload).hexdigest())])))
    return bag


class DesktopPackages(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name).resolve()
        self.library = self.root / "Log analysis"
        self.cache = self.root / "cache"
        self.ports = {}
        self.processes = {}
        self.env = dict(os.environ, HOME=str(self.root), PYTHONUSERBASE=site.getuserbase(),
                        PYTHONPATH="", PYTHONDONTWRITEBYTECODE="1",
                        LOG_ANALYSIS_DIR=str(self.library), ORANGE_SITE="indoor_fly")
        for name in COMMANDS:
            dest = self.root / name
            package(name, dest)
            for other, (directory, *_) in COMMANDS.items():
                self.assertEqual((dest / "tools" / directory).exists(), name == other)
            self.assertFalse((dest / ".env").exists())
            self.assertFalse((dest / "tools/ugv_web/config.local.js").exists())

    def request(self, name, path="/", data=None):
        port = self.ports[name]
        http = HTTPConnection("127.0.0.1", port, timeout=4)
        try:
            headers = {"Origin": f"http://127.0.0.1:{port}", "Content-Type": "application/json"}
            http.request("GET" if data is None else "POST", path,
                         None if data is None else json.dumps(data), headers)
            response = http.getresponse()
            body = response.read()
            self.assertIn(response.status, (200, 202), body[:160])
            return json.loads(body) if response.getheader("Content-Type", "").startswith("application/json") else body
        finally:
            http.close()

    def start(self, name):
        folder, command, *flags = COMMANDS[name]
        with socket.socket() as sock:
            sock.bind(("127.0.0.1", 0))
            self.ports[name] = sock.getsockname()[1]
        cwd = self.root / name
        proc = subprocess.Popen([cwd / "tools" / folder / command, *flags, "--port", str(self.ports[name]),
                                 "--cache", self.cache if name != "review" else self.root / "review-cache"],
                                cwd=cwd, env=self.env, stdout=subprocess.DEVNULL)
        self.processes[name] = proc
        self.addCleanup(self.stop, name)
        deadline = time.monotonic() + 12
        while proc.poll() is None and time.monotonic() < deadline:
            try:
                self.request(name)
                return
            except ConnectionRefusedError:
                time.sleep(.05)
        self.fail(f"{name} 启动失败")

    def stop(self, name):
        proc = self.processes.pop(name, None)
        if proc is not None:
            proc.terminate()
            try:
                proc.wait(timeout=5)
            except subprocess.TimeoutExpired:
                proc.kill()
                proc.wait()
                self.fail(f"{name} 未正常退出")

    def test_monitor_parameter_cli_is_self_contained(self):
        subprocess.run([sys.executable, "-m", "scripts.flight_archive.params", "--help"],
                       cwd=self.root / "monitor", env=self.env, check=True, stdout=subprocess.DEVNULL)

    def test_independent_services(self):
        bag = sample(self.library)
        original = bag.read_bytes()
        display = self.cache / "display"
        display.mkdir(parents=True)
        header = json.dumps(dict(counts=dict(floor=1), bounds=[[0, 0, 0], [1, 1, 1]])).encode()
        point_map = len(header).to_bytes(4, "little") + header + bytes(12)
        (display / "demo-1-12.bin").write_bytes(point_map)
        for name in COMMANDS:
            self.start(name)
        for name in COMMANDS:
            self.stop(name)
            for other in self.processes:
                self.assertTrue(self.request(other))
            self.start(name)
        self.assertEqual(self.request("monitor", "/tasks")["siteId"], "indoor_fly")
        sites = self.request("monitor", "/api/sites")
        self.assertEqual(sites["protocol"], "orange-console-3")
        self.assertEqual(sites["defaultSite"], "indoor_fly")
        by_id = {row["siteId"]:row for row in sites["sites"]}
        self.assertEqual(by_id["indoor_fly"]["trackPoints"], 31)
        self.assertFalse(by_id["outdoor"]["ugvMapId"])
        preview = self.request("monitor", "/tasks?siteId=outdoor")
        self.assertEqual([task["id"] for task in preview["tasks"]], ["uav_manual_fixed"])
        self.assertEqual(self.request("monitor", "/viewer-map?key=demo-1-12"), point_map)
        self.assertEqual(self.request("review", "/api/health")["service"], "orange-bag-review")
        self.stop("monitor")
        self.stop("review")
        self.assertEqual(self.request("replay", "/api/replay/catalog")["runs"][0]["run"], RUN)
        job = self.request("replay", "/api/replay/open", {"run": RUN})["job"]
        deadline = time.monotonic() + 8
        while time.monotonic() < deadline:
            state = self.request("replay", "/api/replay/status?job=" + job)
            if state["state"] != "working":
                break
            time.sleep(.03)
        self.assertEqual(state["state"], "ready", state)
        data = self.request("replay", "/api/replay/data?job=" + job)
        self.assertEqual(len(data["uav"]), 5)
        self.assertEqual(data["maps"][0]["key"], "demo-1-12")
        self.assertEqual(self.request("replay", "/api/replay/map?job=" + job + "&key=demo-1-12"), point_map)
        self.assertEqual(bag.read_bytes(), original)
        self.assertEqual((display / "demo-1-12.bin").read_bytes(), point_map)
