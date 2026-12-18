"""只在本机提供离线轨迹回放和实验库读取。"""
import argparse
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
from pathlib import Path
from urllib.parse import urlsplit

from replay_service import Replay, archive_root


ROOT = Path(__file__).resolve().parent
WEB = ROOT / "web"
STATIC = {
    "/": (WEB / "index.html", "text/html"),
    "/replay": (WEB / "index.html", "text/html"),
    "/replay.js": (WEB / "replay.js", "text/javascript"),
    "/replay.css": (WEB / "replay.css", "text/css"),
    "/view.css": (ROOT.parent / "warehouse_common/view.css", "text/css"),
}


class Handler(BaseHTTPRequestHandler):
    def reply(self, payload, kind, code=200):
        self.send_response(code)
        self.send_header("Content-Type", kind)
        self.send_header("Content-Length", str(len(payload)))
        self.send_header("Cache-Control", "no-store")
        self.send_header("X-Content-Type-Options", "nosniff")
        self.send_header("Content-Security-Policy", "default-src 'none'; script-src 'self'; "
                         "style-src 'self'; connect-src 'self'; img-src 'self' data:; frame-ancestors 'none'")
        self.end_headers()
        self.wfile.write(payload)

    def json_reply(self, value, code=200):
        self.reply(json.dumps(value, ensure_ascii=False, allow_nan=False).encode(),
                   "application/json; charset=utf-8", code)

    def allowed(self):
        host = self.headers.get("Host", "").lower()
        port = self.server.server_port
        suffix = "" if port == 80 else f":{port}"
        if host not in {"localhost" + suffix, "127.0.0.1" + suffix}:
            return False
        origin = self.headers.get("Origin")
        return (self.headers.get("Sec-Fetch-Site") in (None, "same-origin", "none")
                and ((origin is None and self.command == "GET") or origin == "http://" + host))

    def handle_request(self):
        if not self.allowed():
            self.send_error(403)
            return
        try:
            url = urlsplit(self.path)
            if self.command == "GET" and url.path in STATIC:
                file, kind = STATIC[url.path]
                self.reply(file.read_bytes(), kind + "; charset=utf-8")
            elif not url.path.startswith("/api/replay/"):
                self.send_error(404)
            elif self.command == "GET":
                self.server.replay.get(self, url)
            else:
                self.server.replay.post(self, url)
        except (BrokenPipeError, ConnectionResetError):
            pass
        except (ValueError, RecursionError) as error:
            self.json_reply({"error": str(error)}, 400)
        except OSError:
            self.json_reply({"error": "无法读取回放文件或写入本机缓存"}, 500)

    do_GET = do_POST = handle_request

    def log_message(self, *_):
        pass  # 上传文件名和回放任务 ID 只在本机请求中使用。


def serve(port, cache, root):
    server = ThreadingHTTPServer(("127.0.0.1", port), Handler)
    server.replay = Replay(cache, root)
    return server


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", type=int, default=8768)
    parser.add_argument("--cache", type=Path, default=Path.home() / ".cache/warehouse-monitor",
                        help="本地缓存根目录，沿用已有地图和回放缓存")
    args = parser.parse_args()
    if not 1 <= args.port <= 65535:
        parser.error("端口范围为 1–65535")
    root = archive_root(ROOT.parents[1] / ".env")
    try:
        server = serve(args.port, args.cache.expanduser(), root)
    except OSError as exc:
        parser.exit(1, f"无法启动离线回放，请检查本机端口 {args.port} · {exc}\n")
    with server:
        print(f"离线回放 http://127.0.0.1:{server.server_port}/", flush=True)
        try:
            server.serve_forever()
        except KeyboardInterrupt:
            pass
