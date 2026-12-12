#!/usr/bin/env python3
"""Verify car_web/serve.sh resolves its own directory across platforms and symlinks."""
from concurrent.futures import ThreadPoolExecutor
from functools import partial
from http.server import ThreadingHTTPServer
import json
from pathlib import Path
from queue import Empty, Queue
import socketserver
import threading
from unittest.mock import patch
import socket
import subprocess
import tempfile
import time
import unittest
from urllib.error import HTTPError
from urllib.request import ProxyHandler, Request, build_opener

from manual_control import ManualControl
from tether_winch_control.ownership import Authority
from server import Handler
from winch import WinchClient, resolve_winch_config

SCRIPT = Path(__file__).resolve().with_name('serve.sh')
HTTP = build_opener(ProxyHandler({}))


def free_port():
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as sock:
        sock.bind(('127.0.0.1', 0))
        return sock.getsockname()[1]


class ServeScriptTests(unittest.TestCase):
    def assert_serves_car_web_only(self, launcher, cwd):
        port = free_port()
        with subprocess.Popen(
            [str(launcher), str(port), "--host", "127.0.0.1"],
            cwd=str(cwd),
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            text=True,
        ) as process:
            try:
                deadline = time.monotonic() + 5.0
                body = None
                while time.monotonic() < deadline:
                    if process.poll() is not None:
                        _, stderr = process.communicate(timeout=2)
                        self.fail(f'serve.sh exited early ({process.returncode}): {stderr}')
                    try:
                        with HTTP.open(f'http://127.0.0.1:{port}/index.html', timeout=0.5) as response:
                            body = response.read()
                            cache_control = response.headers.get('Cache-Control')
                            break
                    except OSError:
                        time.sleep(0.05)
                self.assertIsNotNone(body, 'timed out waiting for serve.sh to answer')
                self.assertEqual(body, (SCRIPT.parent / 'index.html').read_bytes())
                self.assertEqual(cache_control, 'no-cache')
                with HTTP.open(f'http://127.0.0.1:{port}/api/tether-test6', timeout=.5) as response:
                    lap = json.load(response)
                    self.assertEqual(lap, json.loads(
                        (SCRIPT.parents[2] / 'src/navigation/car_motion/config/tether_test6.json').read_text()))
                with HTTP.open(f'http://127.0.0.1:{port}/api/tether-test7', timeout=.5) as response:
                    spec = json.loads((SCRIPT.parents[2] / 'src/navigation/car_motion/config/tether_test7.json').read_text())
                    self.assertEqual(json.load(response), dict(spec, grid=lap['grid']))
                with self.assertRaises(HTTPError) as ctx:
                    HTTP.open(f'http://127.0.0.1:{port}/secret.env', timeout=0.5)
                self.assertEqual(ctx.exception.code, 404)
            finally:
                process.terminate()
                try:
                    process.wait(timeout=3)
                except subprocess.TimeoutExpired:
                    process.kill()
                    process.wait(timeout=3)

    def test_serves_script_directory_from_other_cwd_and_symlink(self):
        with tempfile.TemporaryDirectory() as tmp:
            work = Path(tmp)
            (work / 'secret.env').write_text('TOP_SECRET=1\n')
            symlink = work / 'car-web-serve'
            symlink.symlink_to(SCRIPT)
            for launcher in (SCRIPT, symlink):
                with self.subTest(launcher=launcher.name):
                    self.assert_serves_car_web_only(launcher, work)


class WinchApiTests(unittest.TestCase):
    def setUp(self):
        self.frames = Queue()
        frames = self.frames

        class Receiver(socketserver.StreamRequestHandler):
            def handle(self):
                frames.put(self.rfile.read())

        self.receiver = socketserver.TCPServer(("127.0.0.1", 0), Receiver)
        self.receiver.allow_reuse_address = True
        self.serve(self.receiver)
        self.winch = WinchClient(*self.receiver.server_address)
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        control = ManualControl(self.winch, Authority(Path(tmp.name)/'board').command, Path(tmp.name)/'session')
        self.addCleanup(control.close)
        httpd = ThreadingHTTPServer(("127.0.0.1", 0), partial(Handler, winch=control))
        self.serve(httpd)
        self.base = f"http://127.0.0.1:{httpd.server_port}/api/winch/"

    def serve(self, server):
        thread = threading.Thread(target=server.serve_forever, kwargs={"poll_interval": 0.01})
        thread.start()
        self.addCleanup(thread.join)
        self.addCleanup(server.server_close)
        self.addCleanup(server.shutdown)

    def api(self, path, body=None):
        request = Request(self.base + path, data=None if body is None else json.dumps(body).encode(),
                          headers={"Content-Type": "application/json", "Origin": self.base.split("/api/")[0]})
        try:
            response = HTTP.open(request, timeout=2)
        except HTTPError as error:
            response = error
        with response:
            self.assertEqual(response.headers["Cache-Control"], "no-store")
            return response.code, json.load(response)

    def test_cached_and_forced_empty_probes(self):
        with ThreadPoolExecutor(3) as workers:
            for code, state in workers.map(self.api, ["status"] * 3):
                self.assertEqual(code, 200)
                self.assertTrue(state["online"])
                self.assertGreaterEqual(state["rtt_ms"], 0)
                self.assertIsNone(state["last_sent_duty"])
        self.assertEqual(self.frames.get(timeout=1), b"")
        self.api("status?probe=1")
        self.assertEqual(self.frames.get(timeout=1), b"")
        with self.assertRaises(Empty):
            self.frames.get(timeout=0.08)

    def test_exact_command_and_last_success(self):
        self.assertEqual(self.api('duty', {'duty':220})[0],409)
        code, granted = self.api('take', {'page':'小车控制台'})
        self.assertEqual(code,200)
        session = granted['session']
        self.assertEqual(self.frames.get(timeout=1), b'')
        self.assertEqual(self.frames.get(timeout=1), b'DUTY=0#')
        for index, duty in enumerate((0, 10, 220, 500)):
            seq = 3*index+1
            press = self.api('press',dict(session=session,seq=seq))[1]['press']
            code, state = self.api('duty', dict(duty=duty,session=session,seq=seq+1,press=press))
            self.assertEqual(code, 200)
            self.assertEqual(state['last_sent_duty'], duty)
            self.assertEqual(self.frames.get(timeout=1), f'DUTY={duty}#'.encode())
            self.api('release',dict(session=session,seq=seq+2))
            self.assertEqual(self.frames.get(timeout=1), b'DUTY=0#')
        self.receiver.shutdown()
        self.receiver.server_close()
        code, state = self.api("status?probe=1")
        self.assertEqual(code, 200)
        self.assertFalse(state["online"])
        self.assertTrue(state["error"])
        code, state = self.api("duty", {"duty": 10})
        self.assertEqual(code, 409)
        self.assertEqual(state["last_sent_duty"], 0)

    def test_invalid_input_and_unconfigured(self):
        for value in (-1, 501, 12.5, True, "abc", "10", None):
            with self.subTest(value=value):
                self.assertEqual(self.api("duty", {"duty": value})[0], 400)
        self.assertEqual(self.api("duty", {})[0], 400)
        with self.assertRaises(Empty):
            self.frames.get(timeout=0.08)
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        control = ManualControl(WinchClient(None,None), None,Path(tmp.name)/'session')
        self.addCleanup(control.close)
        httpd = ThreadingHTTPServer(("127.0.0.1", 0), partial(Handler, winch=control))
        self.serve(httpd)
        self.base = f"http://127.0.0.1:{httpd.server_port}/api/winch/"
        code, state = self.api("take", {"page": "小车控制台"})
        self.assertEqual(code, 503)
        self.assertFalse(state["configured"])


class WinchConfigTests(unittest.TestCase):
    def test_independent_host_and_port_overrides(self):
        with tempfile.TemporaryDirectory() as tmp, patch.dict("os.environ", {}, clear=True):
            root = Path(tmp)
            directory = root / "tools/car_web"
            directory.mkdir(parents=True)
            config = root / "src/drivers/tether_winch_control/config/winch.yaml"
            config.parent.mkdir(parents=True)
            config.write_text("tcp:\n  host: yaml.local\n  port: 8888\nother:\n  port: 1000\n")
            self.assertEqual(resolve_winch_config(None, None, directory), ("yaml.local", 8888))
            (root / ".env").write_text("WINCH_HOST='envfile.local' # comment\nWINCH_PORT=9000\n")
            (directory / "winch.local.json").write_text('{"port":9001}')
            self.assertEqual(resolve_winch_config(None, None, directory), ("envfile.local", 9001))
            with patch.dict("os.environ", {"WINCH_HOST": "env.local", "WINCH_PORT": "9002"}):
                self.assertEqual(resolve_winch_config(None, None, directory), ("env.local", 9002))
                self.assertEqual(resolve_winch_config("cli.local", 9003, directory), ("cli.local", 9003))


if __name__ == '__main__':
    unittest.main()
