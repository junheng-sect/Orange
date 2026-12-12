#!/usr/bin/env python3
"""小车控制台 HTTP 服务。车端 ROS 仍由浏览器直接连接。"""
import argparse
from functools import partial
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer
import json
from pathlib import Path
from urllib.parse import parse_qs, urlsplit

from winch import resolve_winch_config
from manual_control import ACTIONS
from winch_broker import BrokerClient

DIRECTORY = Path(__file__).resolve().parent
ASSETS = {"index.html", "app.js", "config.local.js", "maps.js", "rosbridge.js", "winch.js", "style.css"}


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
        if url.path == "/api/tether-test6":
            try:
                path = DIRECTORY.parents[1] / "src/navigation/car_motion/config/tether_test6.json"
                self.reply(200, json.loads(path.read_text()))
            except (OSError, ValueError):
                self.reply(404, {"error": "未找到固定跑道配置"})
        elif url.path == "/api/winch/status":
            force = "1" in parse_qs(url.query).get("probe", [])
            owner = (parse_qs(url.query).get("owner") == ["1"]
                     and self.headers.get("Sec-Fetch-Site") in (None, "same-origin"))
            self.reply(200, self.winch.probe(force=force, owner=owner))
        else:
            super().do_GET()

    def do_POST(self):
        action = urlsplit(self.path).path.rsplit("/", 1)[-1]
        if self.path != "/api/winch/" + action or action not in ACTIONS:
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
            status, state = self.winch.command(action, data)
        except (ValueError, RecursionError) as exc:
            return self.reply(400, {"error": str(exc)})
        self.reply(status, state)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("port", type=int, nargs="?", default=8080)
    parser.add_argument("--host", default="0.0.0.0")
    parser.add_argument("--winch-host")
    parser.add_argument("--winch-port", type=int)
    parser.add_argument("--winch-timeout", type=float, default=0.5)
    args = parser.parse_args()
    try:
        host, port = resolve_winch_config(args.winch_host, args.winch_port, DIRECTORY)
        winch = BrokerClient(host, port, args.winch_timeout)
    except (ValueError, OSError) as exc:
        parser.error(str(exc))
    with ThreadingHTTPServer((args.host, args.port), partial(Handler, winch=winch)) as server:
        server.serve_forever()


if __name__ == "__main__":
    main()
