"""Warehouse console import actions. No scan, device access or write on page load."""
from contextlib import nullcontext
import json
import os
from pathlib import Path
import re
import shlex
import subprocess
from threading import Event, Lock, Thread
import time
from urllib.request import build_opener, ProxyHandler
import uuid

import sys
sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "scripts"))
from flight_archive.batch import Batch
from flight_archive.remote import Board, Cancelled
from flight_archive.storage import Library
TERMINAL = {"done", "failed", "cancelled", "expired"}

ROOT = Path(__file__).resolve().parents[2]
STATIC = {
    "/archive": ("archive.html", "text/html; charset=utf-8"),
    "/archive.js": ("archive.js", "text/javascript; charset=utf-8"),
    "/archive.css": ("archive.css", "text/css; charset=utf-8"),
}
LINKS = """<span class="archive-links">
<a class="archive-start" href="/archive#start" target="_blank" rel="noopener">开始归档</a>
<a href="/archive#history" target="_blank" rel="noopener">历史补取</a></span>""".encode()


def with_links(page):
    """Both the legacy and unified desktop console share the mission-panel header."""
    marker = "<h2>任务派发区</h2>".encode()
    return page.replace(marker, marker + LINKS, 1)


def for_console(dispatch):
    if not dispatch:
        return None

    def busy():
        snapshot = dispatch.snapshot(watch=False)
        request = snapshot.get("request")
        return bool((request and request.get("state") not in TERMINAL)
                    or (snapshot.get("board") or {}).get("active")
                    or (snapshot.get("board") or {}).get("state") in ("starting", "ready", "stopping"))

    return ArchiveService(dispatch.host, busy)


def archive_path():
    value = os.environ.get("LOG_ANALYSIS_DIR")
    if not value and (ROOT / ".env").is_file():
        for line in (ROOT / ".env").read_text().splitlines():
            key, _, raw = line.partition("=")
            if key.strip() == "LOG_ANALYSIS_DIR":
                parts = shlex.split(raw, comments=True)
                if len(parts) == 1:
                    value = parts[0]
    if not value:
        raise ValueError("请在本机 .env 中配置 LOG_ANALYSIS_DIR")
    return Path(value).expanduser().resolve()


def review_ready():
    try:
        client = build_opener(ProxyHandler({}))
        with client.open("http://127.0.0.1:8769/api/health", timeout=.6) as response:
            return json.loads(response.read(4096)).get("service") == "orange-bag-review"
    except (OSError, ValueError, AttributeError):
        return False


def ensure_review(root):
    if review_ready():
        return True
    launcher = Path.home() / ".local/bin/bag-review"
    if not launcher.is_file():
        launcher = ROOT / "tools/bag_review/bag-review"
    try:
        proc = subprocess.Popen([str(launcher), "--no-browser", "--archive", str(root)],
                                cwd=launcher.resolve().parent, stdin=subprocess.DEVNULL,
                                stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                                start_new_session=True)
    except OSError:
        return False
    Thread(target=proc.wait, daemon=True).start()
    for _ in range(24):
        if review_ready():
            return True
        if proc.poll() is not None:
            break
        time.sleep(.2)
    return False


def initial():
    return dict(state="idle", job="", mode="", rows=[], message="等待手动开始", root="", free=None,
                board="待连接", px4="待检查", ulog_transport="", usb_note="",
                progress=0, done=0, total=0, review=False)


class ArchiveService:
    def __init__(self, host, busy=lambda: False):
        self.host, self.busy = host, busy
        self.lock = Lock()
        self.stop = Event()
        self.status = initial()
        self.worker = None
        self.next_check = 0

    def snapshot(self):
        with self.lock:
            return self.status.copy()

    def update(self, **fields):
        with self.lock:
            self.status.update(fields)

    def check(self):
        if self.stop.is_set():
            raise Cancelled("已停止归档，已保存的文件会保留")
        if self.status["mode"] != "history" and time.monotonic() >= self.next_check:
            self.next_check = time.monotonic() + .4
            if self.busy():
                raise Cancelled("有任务正在执行，归档已停止。请在任务结束后重试")

    def action(self, mode, data):
        if mode not in {"start", "cancel", "history", "retry"} or not isinstance(data, dict):
            raise ValueError("归档请求无效")
        if mode == "retry":
            if (set(data) != {"id", "raw"} or not isinstance(data["id"], str)
                    or not re.fullmatch("[a-f0-9]{32}", data["id"]) or type(data["raw"]) is not bool):
                raise ValueError("需要历史列表中的实验和原包选项")
        elif data:
            raise ValueError("归档操作不接受自定义路径或参数")
        with self.lock:
            if mode == "cancel":
                if self.status["state"] == "running":
                    self.stop.set()
                    self.status["message"] = "正在停止归档…"
            elif self.status["state"] != "running":
                if mode == "retry" and not any(r["id"] == data["id"] for r in self.status["rows"]):
                    raise ValueError("请重新扫描历史记录后再补取")
                self.stop.clear()
                self.next_check = 0
                self.status = dict(initial(), state="running", job=uuid.uuid4().hex, mode=mode,
                                   message="核对 KIOXIA 挂载卷与归档标记…")
                self.worker = Thread(target=self.run, args=(mode, data), name="flight-archive", daemon=True)
                self.worker.start()
            return self.status.copy()

    def run(self, mode, options):
        review = False
        try:
            root = archive_path()
            self.update(root=str(root / "log"))
            self.check()
            lib = Library(root)
            board = Board(self.host, self.check, self.update)
            batch = Batch(lib, board, self.update, self.check)
            with lib.lock() if mode != "history" else nullcontext():
                state, message = batch.run(mode, options.get("id", ""), options.get("raw", False))
            self.check()
            if mode == "history":
                review = review_ready()
            elif any(row["archived"] for row in batch.rows):
                self.update(message="正在连接本机 Bag Review…")
                review = ensure_review(root)
            self.check()
        except Cancelled as exc:
            state, message = "cancelled", str(exc)
        except Exception as exc:
            state, message = "failed", str(exc)[:280] or "归档失败，请检查连接及实验库"
        with self.lock:
            if state in ("failed", "cancelled"):
                self.status["rows"] = [
                    dict(r, state="partial" if r["archived"] else "skipped",
                         ulog="待补取" if r["ulog"] == "正在获取" else r["ulog"])
                    if r["state"] in ("working", "pending") or r["ulog"] == "正在获取" else r
                    for r in self.status["rows"]]
            else:
                self.status["progress"] = 100
            self.status.update(state=state, message=message, review=review, done=0, total=0)

    def close(self):
        self.stop.set()
        if self.worker:
            self.worker.join(timeout=4)


def post(handler, service):
    if not handler.tether_origin(require=True):
        return
    if not service:
        handler.json_reply({"error": "离线预览不连接板端"}, 403)
        return
    try:
        size = int(handler.headers.get("Content-Length", "0"))
        if handler.headers.get_content_type() != "application/json" or not 0 < size <= 1024:
            raise ValueError("需要 JSON 请求体")
        data = json.loads(handler.rfile.read(size))
        handler.json_reply(service.action(handler.path[len("/api/archive/"):], data))
    except (ValueError, RecursionError) as exc:
        handler.json_reply({"error": str(exc)}, 400)
