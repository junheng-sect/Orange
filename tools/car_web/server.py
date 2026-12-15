#!/usr/bin/env python3
"""小车控制台 HTTP 服务。车端 ROS 仍由浏览器直接连接。"""
import argparse
from functools import partial
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer
import json
from pathlib import Path
import sys
import threading
from urllib.parse import parse_qs, urlsplit

DIRECTORY = Path(__file__).resolve().parent
sys.path.insert(0, str(DIRECTORY))
from winch import WinchClient, resolve_winch_config

sys.path.insert(0, str(DIRECTORY.parent / "warehouse_monitor"))
from tether_tracks import load_track

ASSETS = {"index.html", "app.js", "config.local.js", "maps.js", "rosbridge.js", "winch.js", "style.css"}
STATUS = ("configured", "host", "port", "online", "rtt_ms", "last_sent_duty")


class DirectWinch(WinchClient):
    def __init__(self, *args):
        super().__init__(*args)
        self.guard = threading.Lock()
        self.timer = None

    def command(self, duty):
        with self.guard:
            state = self.send_duty(duty)
            if state["online"]:
                if self.timer:
                    self.timer.cancel()
                self.timer = None
                if duty:
                    self.timer = threading.Timer(0.6, self.stop)
                    self.timer.daemon = True
                    self.timer.start()
            return state

    def stop(self, closing=False):
        with self.guard:
            # 被取消的定时器可能已在等待本次写入完成。
            if self.timer and (closing or self.timer is threading.current_thread()):
                self.timer.cancel()
                self.timer = None
                self.send_duty(0)


class Handler(SimpleHTTPRequestHandler):
    def __init__(self, *args, winch, **kwargs):
        self.winch = winch
        super().__init__(*args, directory=str(DIRECTORY), **kwargs)

    def end_headers(self):
        self.send_header("Cache-Control", "no-store" if self.path.startswith("/api/") else "no-cache")
        super().end_headers()

    def send_head(self):
        # GET 和 HEAD 共用一个静态入口，仅开放页面资源。
        name = urlsplit(self.path).path[1:] or "index.html"
        if name not in ASSETS or (DIRECTORY / name).resolve().parent != DIRECTORY:
            self.send_error(404)
            return None
        return super().send_head()

    def reply(self, status, data):
        payload = json.dumps(data, ensure_ascii=False).encode("utf-8")
        self.send_response(status)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(payload)))
        self.end_headers()
        self.wfile.write(payload)

    def do_GET(self):
        url = urlsplit(self.path)
        if url.path in ("/api/tether-test6", "/api/tether-test7"):
            try:
                task_id = url.path.split("/")[-1].replace("-", "_")
                self.reply(200, load_track(DIRECTORY.parents[1], task_id))
            except (OSError, ValueError, KeyError, TypeError):
                self.reply(404, {"error": "车机路线或关联车图不可用"})
        elif url.path == "/api/winch/status":
            force = "1" in parse_qs(url.query).get("probe", [])
            state = self.winch.probe(force=force)
            self.reply(200, {key: state[key] for key in STATUS})
        else:
            super().do_GET()

    def do_POST(self):
        if self.path != "/api/winch/duty":
            return self.reply(404, {"error": "未知接口"})
        origin = self.headers.get("Origin")
        host = self.headers.get("Host")
        if origin not in (f"http://{host}", f"https://{host}"):
            return self.reply(403, {"error": "请从本控制台下发"})
        try:
            size = int(self.headers.get("Content-Length", 0))
            if self.headers.get_content_type() != "application/json" or not 0 < size <= 1024:
                raise ValueError("请提交包含 duty 的 JSON 对象")
            data = json.loads(self.rfile.read(size))
            if not isinstance(data, dict) or set(data) != {"duty"}:
                raise ValueError("请只提交 duty 字段")
            state = self.winch.command(data["duty"])
        except (ValueError, RecursionError) as exc:
            return self.reply(400, {"error": str(exc)})
        status = 200 if state["online"] else 502 if state["configured"] else 503
        self.reply(status, {key: state[key] for key in STATUS})


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("port", type=int, nargs="?", default=8080)
    parser.add_argument("--host", default="0.0.0.0")
    parser.add_argument("--winch-host")
    parser.add_argument("--winch-port", type=int)
    parser.add_argument("--winch-timeout", type=float, default=0.5)
    args = parser.parse_args()
    try:
        host, port = resolve_winch_config(args.winch_host, args.winch_port, DIRECTORY, legacy_defaults=False)
        winch = DirectWinch(host, port or 8080, args.winch_timeout)
    except (ValueError, OSError) as exc:
        parser.error(str(exc))
    with ThreadingHTTPServer((args.host, args.port), partial(Handler, winch=winch)) as server:
        try:
            server.serve_forever()
        finally:
            winch.stop(closing=True)


if __name__ == "__main__":
    main()
