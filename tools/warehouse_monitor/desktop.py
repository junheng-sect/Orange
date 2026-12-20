#!/usr/bin/env python3
"""Serve local maps, Orange Pi telemetry and preset task preparation."""
import argparse
from contextlib import closing, contextmanager, nullcontext
from http.client import HTTPException
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import os
from pathlib import Path
import re
import select
import shlex
import signal
import subprocess
import sys
import tempfile
from threading import Event, Lock, Thread
import time
from urllib.error import URLError
from urllib.parse import parse_qs, urlencode, urlsplit
from urllib.request import ProxyHandler, build_opener

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from tools.warehouse_common import fingerprint
from tools.warehouse_common.map_cloud import display_map
from tools.warehouse_common.viewer_walls import pack_display, viewer_payload
from board_connection import DEFAULT_ROOT, in_checkout, remote_path, settings
from camera_view import Camera, MODES
from scan_connection import ScanConnection
from inspection import Conflict, Inspection
from tether_config import TetherConfig, csp_connect_sources
from console_dispatch import Dispatch, TaskConflict, TRACK_POLL_S, offline_snapshot
from console_protocol import catalog, site_index
import archive_service


ROOT = Path(__file__).resolve().parent
WINCH_ACTIONS = {"off", "auto", "hold", "zero"}
DEFAULT_CACHE = Path.home() / ".cache/warehouse-monitor"
REMOTE_MONITOR = "./tools/warehouse_monitor/serve.sh"
REMOTE_MAPS = "test_data/mapping"
MAP_ID = re.compile(r"[A-Za-z0-9_-]{1,160}")
MAP_KEY = re.compile(r"([A-Za-z0-9_-]{1,160})-(\d{1,24})-(\d{1,15})")
SSH = ["ssh", "-o", "BatchMode=yes", "-o", "ConnectTimeout=5"]
VIEW_LEASE_S = 15
SSH_ALIVE_S = 3
HEALTH_CACHE_S = 1.2
HEALTH_REQUEST_S = .45
HTTP = build_opener(ProxyHandler({}))
PAGES = {"/", "/stack", "/ugv"}
STATIC = {
    **archive_service.STATIC,
    **{path: ("index.html", "text/html; charset=utf-8") for path in PAGES},
    "/view.css": (ROOT.parent / "warehouse_common/view.css", "text/css; charset=utf-8"),
    "/winch.js": ("winch.js", "text/javascript; charset=utf-8"),
    "/monitor.js": ("monitor.js", "text/javascript; charset=utf-8"),
    **{f"/{name}.css": (f"{name}.css", "text/css; charset=utf-8")
       for name in ("monitor", "stack", "scene", "console", "log_pages")},
}
UGV_ASSETS = {"/ugv.css": "style.css", "/rosbridge.js": "rosbridge.js",
              "/maps.js": "maps.js", "/app.js": "app.js"}


def legacy_link(request):
    query = parse_qs(request.query)
    if request.path == "/" and query.get("task"):
        return "/stack?" + urlencode({"task": query["task"][0]})
    if request.path in {"/tether", "/map-viewer"}:
        params = {"panel": "layers" if request.path == "/map-viewer" else "monitor"}
        if query.get("map"):
            params["map"] = query["map"][0]
        return "/?" + urlencode(params)
    return None


def read_identity(host, map_id):
    path = remote_path(f"{REMOTE_MAPS}/{map_id}/map_world.pcd")
    command = (
        "python3 -c " + shlex.quote(
            "import os,sys; s=os.stat(sys.argv[1]); print(s.st_mtime_ns, s.st_size)"
        ) + " " + path + " && sha256sum -- " + path
    )
    lines = subprocess.check_output([*SSH, host, command], text=True, timeout=30).splitlines()
    if len(lines) != 2:
        raise ValueError("读取板端地图版本失败")
    mtime, size = map(int, lines[0].split())
    digest = lines[1].split()[0]
    if not re.fullmatch(r"[a-f0-9]{64}", digest):
        raise ValueError("板端 PCD 校验值无效")
    return f"{map_id}-{mtime}-{size}", digest


@contextmanager
def temporary_path(directory):
    fd, name = tempfile.mkstemp(dir=directory)
    os.close(fd)
    path = Path(name)
    try:
        yield path
    finally:
        path.unlink(missing_ok=True)


def sync_map(cache, host, map_id):
    if not MAP_ID.fullmatch(map_id):
        raise ValueError("地图 ID 应为地图目录名")
    key, expected = read_identity(host, map_id)
    folder = cache / "maps" / map_id
    folder.mkdir(parents=True, exist_ok=True)
    local = folder / "map_world.pcd"
    if not local.is_file() or fingerprint(local) != expected:
        remote = remote_path(f"{REMOTE_MAPS}/{map_id}/{local.name}")
        with temporary_path(folder) as temp:
            with temp.open("wb") as file:
                subprocess.run([*SSH, host, "cat -- " + remote], stdout=file, check=True, timeout=150)
            if fingerprint(temp) != expected:
                raise ValueError("同步时板端地图发生变化，请重试")
            temp.replace(local)
    metadata, points = display_map(local)
    metadata["sha256"] = expected
    payload = pack_display(metadata, points)
    display = cache / "display"
    display.mkdir(parents=True, exist_ok=True)
    with temporary_path(display) as temp:
        temp.write_bytes(payload)
        temp.replace(display / f"{key}.bin")
    with temporary_path(display) as temp:
        temp.write_text(json.dumps({"sha256": expected}) + "\n")
        temp.replace(display / f"{key}.json")
    count = sum(metadata["counts"].values())
    print(f"{map_id} · {count:,} 显示点 · {local}", flush=True)


class Telemetry:
    def __init__(self, host, local_port, board_port, stopped, remote_root=DEFAULT_ROOT):
        self.remote_root = remote_root
        self.host, self.local_port, self.board_port = host, local_port, board_port
        self.stopped = stopped
        self.control_path = None
        self.lock = Lock()
        self.last_view = -float("inf")
        self.worker = Thread(target=self.run, name="board-telemetry")

    def watch(self):
        with self.lock:
            self.last_view = time.monotonic()

    def wanted(self):
        with self.lock:
            return time.monotonic() - self.last_view < VIEW_LEASE_S

    def run(self):
        while not self.stopped.is_set():
            if not self.wanted():
                self.stopped.wait(.25)
                continue
            try:
                with tunnel(self.host, self.local_port, self.board_port, self.remote_root,
                            self.control_path) as connection:
                    self.watch_connection(connection)
            except (OSError, subprocess.SubprocessError) as error:
                print(f"Orange Pi 遥测隧道：{error}", flush=True)
            self.stopped.wait(2)

    def watch_connection(self, connection):
        if connection.stdout is None:
            while self.wanted() and connection.poll() is None and not self.stopped.wait(.25):
                pass
            return
        # Mac 先等板端确认监听者身份，再通过同一 SSH 主连接建立转发。
        ready = f"只读仓库监看 http://127.0.0.1:{self.board_port}/".encode()
        attached = f"ATTACHED {self.board_port}".encode()
        renew_at = float("inf")
        pending = b""
        forwarded = False
        while self.wanted() and not self.stopped.is_set() and connection.poll() is None:
            if time.monotonic() >= renew_at:
                connection.stdin.write(b"\n")
                connection.stdin.flush()
                renew_at = time.monotonic() + SSH_ALIVE_S
            if not select.select([connection.stdout], [], [], .25)[0]:
                continue
            chunk = os.read(connection.stdout.fileno(), 8192)
            if not chunk:
                return
            if not forwarded:
                *lines, pending = (pending + chunk).split(b"\n")
                if ready in lines or attached in lines:
                    forward = f"127.0.0.1:{self.local_port}:127.0.0.1:{self.board_port}"
                    subprocess.run([*SSH, "-S", self.control_path, "-O", "forward",
                                    "-L", forward, self.host], check=True, timeout=5)
                    print(ready.decode(), flush=True)
                    forwarded = True
                    if attached in lines:
                        renew_at = 0
                pending = pending[-len(ready):]

    @contextmanager
    def running(self, dispatch):
        # Use a short, private path on both macOS and Linux. The tunnel owns
        # the master. With no socket, an OpenSSH client connects normally.
        with tempfile.TemporaryDirectory(prefix="warehouse-", dir="/tmp") as directory:
            self.control_path = str(Path(directory) / "telemetry")
            dispatch.status_ssh = [*dispatch.ssh, "-S", self.control_path, "-o", "ControlMaster=no"]
            self.worker.start()
            try:
                yield
            finally:
                self.stopped.set()
                self.worker.join()
                dispatch.status_ssh = dispatch.ssh
                self.control_path = None


def serve(port, cache, upstream, telemetry=None, dispatch=None, camera=None, scans=None, tether=None, stack=None):
    tether = tether or TetherConfig(cache, temporary_path)
    archive = archive_service.for_console(dispatch) if upstream else None
    inspection = Inspection(cache, MAP_KEY, fingerprint, temporary_path)
    health_lock = Lock()
    cached_health = {"at": 0.0, "data": None}

    def record_stack_health(payload_bytes, sent):
        try:
            doc = json.loads(payload_bytes)
            sh = doc.get("stackHealth") if isinstance(doc, dict) else None
            if isinstance(sh, dict):
                with health_lock:
                    if sent >= cached_health["at"]:
                        cached_health.update(at=sent, data=sh)
        except (ValueError, TypeError):
            pass

    def latest_stack_health():
        now = time.monotonic()
        with health_lock:
            # Refresh before a cached response would expire between two polls.
            refresh = (cached_health["data"] is None or
                       now - cached_health["at"] + TRACK_POLL_S + HEALTH_REQUEST_S >= HEALTH_CACHE_S
                       or now - cached_health["at"] + TRACK_POLL_S >=
                       (cached_health["data"] or {}).get("mapFreshFor", HEALTH_CACHE_S))
        if refresh and upstream is not None:
            if telemetry is not None:
                telemetry.watch()
            try:
                with HTTP.open(upstream + "/telemetry?epoch=stack", timeout=HEALTH_REQUEST_S) as resp:
                    record_stack_health(resp.read(), now)
            except (TimeoutError, URLError, HTTPException, OSError):
                pass
        with health_lock:
            age = time.monotonic() - cached_health["at"]
            health = cached_health["data"]
            if age > 3.0 or health is None:
                return None
        if health.get("actualMap") and health.get("mapFreshFor", 0) <= age:
            return dict(health, actualMap=None)
        return health

    if stack is not None and stack.health_provider is None:
        stack.health_provider = latest_stack_health

    class Handler(BaseHTTPRequestHandler):
        def reply(self, payload, kind, code=200):
            self.send_response(code)
            self.send_header("Content-Type", kind)
            self.send_header("Content-Length", str(len(payload)))
            self.send_header("Cache-Control", "no-store")
            self.send_header("X-Content-Type-Options", "nosniff")
            origins = ""
            if urlsplit(self.path).path in PAGES:
                origins = " " + " ".join(csp_connect_sources(tether.urls))
            self.send_header("Content-Security-Policy", f"default-src 'none'; script-src 'self'; style-src 'self'; connect-src 'self'{origins}; img-src 'self' data:; frame-ancestors 'none'")
            self.end_headers()
            self.wfile.write(payload)

        def json_reply(self, value, code=200):
            self.reply(json.dumps(value, ensure_ascii=False, allow_nan=False).encode(),
                       "application/json; charset=utf-8", code)

        def allowed_host(self):
            return self.headers.get("Host", "").split(":")[0].lower() in {"localhost", "127.0.0.1"}

        def do_GET(self):
            if not self.allowed_host():
                self.send_error(403)
                return
            request = urlsplit(self.path)
            try:
                redirect = legacy_link(request)
                if redirect:
                    self.send_response(302)
                    self.send_header("Cache-Control", "no-store")
                    self.send_header("Location", redirect)
                    self.end_headers()
                    return
                if request.path == "/replay":
                    self.reply(("离线回放已独立。请在仓库根目录运行 tools/warehouse_replay/warehouse-replay，"
                                "再打开 http://127.0.0.1:8768/ 。").encode(), "text/plain; charset=utf-8", 410)
                elif request.path == "/api/archive/status":
                    if self.tether_origin():
                        self.json_reply(archive.snapshot() if archive else archive_service.initial())
                elif request.path in STATIC:
                    if request.path == "/archive" and not self.tether_origin():
                        return
                    name, kind = STATIC[request.path]
                    payload = (ROOT / "web" / name).read_bytes()
                    if archive and request.path in ("/", "/stack", "/ugv"):
                        payload = archive_service.with_links(payload)
                    if request.path in PAGES and upstream is None:
                        payload = payload.replace(b'data-mode="online"', b'data-mode="offline"', 1)
                    self.reply(payload, kind)
                elif request.path == "/api/sites":
                    self.json_reply(site_index(cache=cache))
                elif request.path in ("/tasks", "/api/tether-test7"):
                    ids = parse_qs(request.query, keep_blank_values=True).get("siteId", [None])
                    if len(ids) != 1:
                        raise ValueError("请指定一个场地")
                    fixed = parse_qs(request.query).get("fixedOnly") == ["1"]
                    tasks = catalog(cache=cache, site_id=ids[0], fixed_only=fixed)
                    if request.path == "/tasks":
                        self.json_reply(tasks)
                    else:
                        track = next((t.get("ugvTrack") for t in tasks["tasks"] if t["id"] in ("uav_test7", "uav_mn_four")), None)
                        self.json_reply(track, 200 if track else 404)
                elif request.path in UGV_ASSETS:
                    name = UGV_ASSETS[request.path]
                    kind = "text/css" if name.endswith(".css") else "text/javascript"
                    self.reply((ROOT.parent / "ugv_web" / name).read_bytes(), kind + "; charset=utf-8")
                elif request.path in ("/api/tether/config", "/api/winch/status"):
                    if not self.tether_origin():
                        return
                    if request.path == "/api/tether/config":
                        self.json_reply(tether.snapshot())
                    else:
                        health = latest_stack_health() if dispatch else None
                        self.json_reply(dict(online=bool((health or {}).get("winch", {}).get("mode")),
                                             winch=(health or {}).get("winch")))
                elif request.path == "/camera/stream":
                    client = parse_qs(request.query).get("client", [""])[0]
                    if not camera or self.headers.get("Sec-Fetch-Site") not in (None, "same-origin") or not re.fullmatch(r"[a-f0-9-]{36}", client):
                        self.send_error(403)
                        return
                    self.send_response(200)
                    self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=ovframe")
                    self.send_header("Cache-Control", "no-store")
                    self.send_header("Cross-Origin-Resource-Policy", "same-origin")
                    self.end_headers()
                    self.connection.settimeout(2)
                    stamp = 0
                    while True:
                        item = camera.jpeg(client, stamp)
                        if item is None:
                            break
                        new, jpeg = item
                        if jpeg and new != stamp:
                            self.wfile.write(("--ovframe\r\nContent-Type: image/jpeg\r\nContent-Length: %d\r\nX-Stamp-Ns: %d\r\n\r\n" % (len(jpeg), new)).encode())
                            self.wfile.write(jpeg)
                            self.wfile.write(b"\r\n")
                            stamp = new
                    return
                elif request.path == "/scan-runs" or request.path.startswith("/scan-runs/"):
                    if self.headers.get("Sec-Fetch-Site") not in (None, "none", "same-origin"):
                        self.send_error(403)
                        return
                    if scans is None:
                        self.json_reply(dict(online=False, error="离线模式", data=None, updatedAt=None))
                    elif request.path == "/scan-runs":
                        self.json_reply(scans.read())
                    else:
                        key = request.path[len("/scan-runs/"):]
                        if not key:
                            self.send_error(404)
                            return
                        self.json_reply(scans.read(key))
                elif request.path in ("/map", "/viewer-map"):
                    key = parse_qs(request.query).get("key", [""])[0]
                    match = MAP_KEY.fullmatch(key)
                    if not match:
                        self.send_error(404)
                        return
                    path = cache / "display" / f"{key}.bin"
                    payload = viewer_payload(path, match[1]) if request.path == "/viewer-map" else path.read_bytes()
                    self.reply(payload, "application/octet-stream")
                elif request.path == "/maps":
                    self.json_reply(inspection.catalog())
                elif request.path == "/task":
                    self.json_reply(dispatch.snapshot() if dispatch else {"enabled": False})
                elif request.path == "/api/stack":
                    if self.headers.get("Sec-Fetch-Site") not in (None, "none", "same-origin"):
                        self.send_error(403)
                        return
                    if stack is None:
                        self.json_reply(offline_snapshot())
                    else:
                        self.json_reply(stack.snapshot())
                elif request.path == "/inspection":
                    key = parse_qs(request.query).get("key", [""])[0]
                    self.json_reply(inspection.read(key))
                elif request.path in ("/uav-status", "/telemetry"):
                    if self.headers.get("Sec-Fetch-Site") not in (None, "none", "same-origin"):
                        self.send_error(403)
                        return
                    status = request.path == "/uav-status"
                    if upstream is None:
                        if status:
                            self.send_error(503)
                        else:
                            self.json_reply({"offline": True})
                        return
                    if telemetry is not None:
                        telemetry.watch()
                    sent = time.monotonic()
                    path = "/status" if status else "/telemetry?" + request.query
                    try:
                        with HTTP.open(upstream + path, timeout=.8) as response:
                            payload = response.read()
                    except (ConnectionResetError, BrokenPipeError):
                        # SSH may be listening before the board HTTP server has started.
                        self.send_error(503)
                        return
                    if not status:
                        record_stack_health(payload, sent)
                    self.reply(payload, "application/json; charset=utf-8" if status else "application/json")
                else:
                    self.send_error(404)
            except FileNotFoundError:
                self.send_error(404)
            except (TimeoutError, URLError, HTTPException):
                self.send_error(503)
            except (BrokenPipeError, ConnectionResetError):
                pass
            except ValueError as error:
                self.json_reply({"error": str(error)}, 400)
            except OSError:
                self.send_error(500)

        def tether_origin(self, require=False):
            origin = self.headers.get("Origin")
            if (not self.allowed_host() or self.headers.get("Sec-Fetch-Site") not in (None, "same-origin", "none")
                    or ((require or origin) and origin != "http://" + self.headers.get("Host", ""))):
                self.send_error(403)
                return False
            return True

        def do_DELETE(self):
            url = urlsplit(self.path)
            if url.path != "/api/tether/alignment":
                self.send_error(404)
                return
            if not self.tether_origin(require=True):
                return
            try:
                query = parse_qs(url.query)
                self.json_reply(tether.store.write(query["uavMap"][0], query["ugvMap"][0]))
            except (TypeError, KeyError, ValueError) as error:
                self.json_reply({"error": str(error)}, 400)
            except OSError as error:
                self.json_reply({"error": str(error)}, 500)

        def do_POST(self):
            host = self.headers.get("Host", "")
            origin = self.headers.get("Origin")
            if not self.allowed_host() or (origin and origin != "http://" + host):
                self.send_error(403)
                return
            if self.path.startswith("/api/archive/"):
                archive_service.post(self, archive)
                return
            if (archive and archive.snapshot().get("state") == "running" and
                    self.path in ("/api/stack/up", "/task/prepare", "/task/submit")):
                self.json_reply({"error":"请等待归档结束"}, 409)
                return
            winch_action = self.path.rsplit("/", 1)[-1]
            if self.path == "/api/tether/alignment" or (self.path == "/api/winch/" + winch_action and winch_action in WINCH_ACTIONS):
                if not self.tether_origin(require=True):
                    return
                try:
                    size = int(self.headers.get("Content-Length", 0))
                    if self.headers.get_content_type() != "application/json" or not 0 < size <= 8192:
                        raise ValueError("需要 JSON 请求体")
                    body = json.loads(self.rfile.read(size))
                    if self.path.endswith("/alignment"):
                        self.json_reply(tether.store.write(body["uavMapId"], body["ugvMapId"], body))
                    else:
                        if not dispatch:
                            raise TaskConflict("离线模式不可控线")
                        self.json_reply(dispatch.winch(winch_action, body))
                except TaskConflict as error:
                    self.json_reply({"error": str(error)}, 409)
                except (KeyError, TypeError, ValueError, RecursionError) as error:
                    self.json_reply({"error": str(error)}, 400)
                except OSError as error:
                    self.json_reply({"error": str(error)}, 500)
                return
            if self.path == "/camera/watch":
                if not camera:
                    self.json_reply({"error": "离线模式"}, 503)
                    return
                if origin != "http://" + host:
                    self.send_error(403)
                    return
                try:
                    size = int(self.headers.get("Content-Length", 0))
                    if not 0 < size <= 512 or self.headers.get_content_type() != "application/json":
                        raise ValueError()
                    data = json.loads(self.rfile.read(size))
                    client, mode = data["client"], data["mode"]
                    if not re.fullmatch(r"[a-f0-9-]{36}", client) or mode not in MODES | {"close"}:
                        raise ValueError()
                except (KeyError, TypeError, ValueError):
                    self.send_error(400)
                    return
                self.json_reply(camera.watch(client, mode))
                return
            is_stack = self.path in {"/api/stack/up", "/api/stack/down", "/api/stack/restart", "/api/stack/pnc"}
            if is_stack:
                if origin != "http://" + host or self.headers.get("Sec-Fetch-Site") not in (None, "same-origin", "none"):
                    self.send_error(403)
                    return
                if stack is None:
                    self.json_reply({"error": "离线模式仅供查看底座"}, 403)
                    return
                try:
                    size = int(self.headers.get("Content-Length", 0))
                    if self.headers.get_content_type() != "application/json" or not 0 < size <= 8192:
                        raise ValueError("需要 JSON 请求体")
                    body = json.loads(self.rfile.read(size))
                    action = self.path.rsplit("/", 1)[1]
                    if action == "up":
                        snap = stack.up(body)
                    elif action == "down":
                        snap = stack.down(body)
                    else:
                        raise ValueError("旧控制器和单模块重启入口已停用")
                    self.json_reply(snap, 202)
                except TaskConflict as error:
                    self.json_reply({"error": str(error)}, 409)
                except (ValueError, KeyError, TypeError) as error:
                    self.json_reply({"error": str(error)}, 400)
                except (OSError, subprocess.SubprocessError) as error:
                    self.json_reply({"error": str(error)}, 503)
                return
            is_task = self.path in {"/task/prepare", "/task/submit", "/task/cancel", "/task/stop"}
            if is_task and origin != "http://" + host:
                self.send_error(403)
                return
            if is_task and dispatch is None:
                self.json_reply({"error": "离线模式仅供查看任务"}, 403)
                return
            if self.path not in {"/inspection", "/preview"} and not is_task:
                self.send_error(404)
                return
            try:
                size = int(self.headers.get("Content-Length", 0))
                if self.headers.get_content_type() != "application/json" or not 0 < size <= 65536:
                    self.send_error(400)
                    return
                body = json.loads(self.rfile.read(size))
                if is_task:
                    verb = self.path.rsplit("/", 1)[1]
                    if verb == "submit":
                        dispatch.submit(body, stack_snapshot=stack.snapshot if stack else None)
                    else:
                        dispatch.control(body, verb)
                    self.json_reply(dispatch.snapshot(), 202)
                    return
                key, revision = body["key"], body["revision"]
                if type(revision) is not int or revision < 0:
                    raise ValueError("版本号无效")
                if self.path == "/inspection":
                    data = inspection.save(key, revision, body["points"])
                else:
                    data = inspection.plan(key, revision, body["cruise"])
                self.json_reply(data)
            except FileNotFoundError:
                self.json_reply({"error": "本机没有缓存该地图版本"}, 404)
            except (Conflict, TaskConflict) as error:
                self.json_reply({"error": str(error)}, 409)
            except (ValueError, KeyError, TypeError) as error:
                self.json_reply({"error": str(error)}, 400)
            except (BrokenPipeError, ConnectionResetError):
                pass
            except OSError:
                self.send_error(500)

        def log_message(self, *_):
            pass

    class ConsoleServer(ThreadingHTTPServer):
        def server_close(self):
            if archive:
                archive.close()
            super().server_close()

    return ConsoleServer(("127.0.0.1", port), Handler)


@contextmanager
def tunnel(host, local_port, board_port, remote_root=DEFAULT_ROOT, control_path=None):
    forward = f"127.0.0.1:{local_port}:127.0.0.1:{board_port}"
    flags = f"--port {board_port} --telemetry-only --stop-on-stdin-close --board-status"
    attach = sys.platform == "darwin" and board_port == 8767 and control_path is not None
    if attach:
        reader = (ROOT / "telemetry_session.py").read_text()
        command = f"exec python3 -B -c {shlex.quote(reader)} {VIEW_LEASE_S} {REMOTE_MONITOR} {flags}"
    else:
        command = f"exec env PYTHONDONTWRITEBYTECODE=1 {REMOTE_MONITOR} {flags}"
    command = in_checkout(remote_root, command)
    master = ["-S", control_path, "-o", "ControlMaster=yes", "-o", "ControlPersist=no"] if control_path else []
    forwarding = [] if attach else ["-L", forward]
    with subprocess.Popen([*SSH, *master, "-T", "-o", "ExitOnForwardFailure=yes", "-o", f"ServerAliveInterval={SSH_ALIVE_S}",
                           "-o", "ServerAliveCountMax=2", *forwarding, host, command],
                          stdin=subprocess.PIPE, stdout=subprocess.PIPE if attach else None,
                          start_new_session=True) as connection:
        try:
            yield connection
        finally:
            if connection.stdin:
                connection.stdin.close()
            try:
                connection.wait(timeout=4)
            except subprocess.TimeoutExpired:
                connection.terminate()
                try:
                    connection.wait(timeout=2)
                except subprocess.TimeoutExpired:
                    connection.kill()
                    connection.wait()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    config = settings(ROOT.parents[1] / ".env")
    remote_root = config["ORANGE_REMOTE_ROOT"]
    parser.add_argument("--host", default=config["ORANGE_SSH_HOST"])
    parser.add_argument("--cache", type=Path, default=DEFAULT_CACHE)
    parser.add_argument("--port", type=int, default=8765)
    parser.add_argument("--tunnel-port", type=int, default=8766)
    parser.add_argument("--board-port", type=int, default=8767 if sys.platform == "darwin" else 8765)
    parser.add_argument("--sync", metavar="MAP_ID", nargs="+")
    parser.add_argument("--offline", action="store_true", help="只打开本地地图和路线预览")
    parser.add_argument("--board-status", action="store_true",
                        help="兼容旧命令，在线模式始终从板端遥测隧道读取飞控状态")
    parser.add_argument("--ugv-ws", action="append", help="小车 WebSocket 地址，可重复或以逗号分隔")
    parser.add_argument("--winch-host")
    parser.add_argument("--winch-port", type=int)
    parser.add_argument("--winch-timeout", type=float, default=.5)
    parser.add_argument("--ugv-web-port", type=int, help="通过本机小车控制台的 HTTP 端口访问绕线器")
    args = parser.parse_args()
    if args.ugv_web_port is not None:
        if not 1 <= args.ugv_web_port <= 65535 or args.ugv_web_port == args.port:
            parser.error("小车控制台端口须为 1–65535，且须与监控页面端口不同")
        if args.winch_host is not None or args.winch_port is not None:
            parser.error("使用本机小车控制台时，请在小车控制台设置绕线器地址")
    if args.host.startswith("-"):
        parser.error("无效 SSH 主机")
    if any(not 1 <= p <= 65535 for p in (args.port, args.tunnel_port, args.board_port)):
        parser.error("端口范围为 1–65535")
    if args.sync:
        try:
            for map_id in args.sync:
                sync_map(args.cache, args.host, map_id)
        except (OSError, ValueError, subprocess.SubprocessError) as exc:
            parser.exit(1, f"地图同步失败 · {exc}\n")
        return
    if not args.offline and args.port == args.tunnel_port:
        parser.error("页面端口和转发端口不能相同")
    stopped = Event()

    def stop(*_):
        stopped.set()

    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    upstream = None if args.offline else f"http://127.0.0.1:{args.tunnel_port}"
    telemetry = None if args.offline else Telemetry(args.host, args.tunnel_port, args.board_port, stopped, remote_root)
    dispatch = None if args.offline else Dispatch(args.cache, args.host, SSH, stopped, remote_root)
    stack = dispatch.stack if dispatch else None
    camera = None if args.offline else Camera(SSH, args.host, stopped, remote_root)
    scans = None if args.offline else ScanConnection(SSH, args.host)
    try:
        tether = TetherConfig(args.cache, temporary_path, args.ugv_ws, args.winch_host, args.winch_port,
                              args.winch_timeout, ugv_web_port=args.ugv_web_port, board_host=args.host)
    except (ValueError, OSError, SyntaxError) as exc:
        parser.error(str(exc))
    with (closing(scans) if scans else nullcontext()), serve(
        args.port, args.cache, upstream, telemetry, dispatch, camera, scans, tether, stack=stack
    ) as http:
        with (telemetry.running(dispatch) if telemetry else nullcontext()), (
            dispatch.running() if dispatch else nullcontext()
        ):
            http.timeout = .35
            print(f"仓库无人机监看 http://127.0.0.1:{args.port}/", flush=True)
            while not stopped.is_set():
                http.handle_request()



if __name__ == "__main__":
    main()
