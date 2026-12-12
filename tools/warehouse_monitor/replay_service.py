"""本机录包回放。只接受归档 ID 或上传流，不解释浏览器提供的文件路径。"""
from dataclasses import dataclass, field
from hashlib import sha256
import json
import os
from pathlib import Path
import secrets
import shlex
import shutil
import tempfile
from threading import BoundedSemaphore, Lock, Thread
from typing import Optional
from urllib.parse import parse_qs

from board_connection import fingerprint
import replay_archive


def archive_root(env_file):
    value = os.environ.get("LOG_ANALYSIS_DIR")
    if not value and env_file.is_file():
        for line in env_file.read_text().splitlines():
            key, _, raw = line.partition("=")
            if key.strip() == "LOG_ANALYSIS_DIR":
                try:
                    value = " ".join(shlex.split(raw, comments=True))
                except ValueError:
                    # A broken optional path must not stop the live console.
                    return None
    return Path(value).expanduser() if value else None


@dataclass
class Job:
    token: str = field(default_factory=lambda: secrets.token_hex(16))
    status: dict = field(default_factory=lambda: dict(state="working", percent=1, message="读取实验库"))
    result: Optional[Path] = None
    extra: dict = field(default_factory=dict)

    def progress(self, percent, message):
        self.status = dict(state="working", percent=percent, message=message)


class Replay:
    """Keep parsing off the request thread. Only compact, versioned tracks persist."""
    VERSION = 2

    def __init__(self, cache, root):
        self.root = root
        self.cache = cache
        self.directory = cache / "replay"
        self.slots = BoundedSemaphore(2)
        self.lock = Lock()
        self.jobs = {}

    def get(self, handler, url):
        params = parse_qs(url.query)
        if url.path == "/api/replay/catalog":
            items = replay_archive.catalog(self.root)
            handler.json_reply(dict(runs=[e.summary() for e in items.values()]))
            return
        if url.path not in {"/api/replay/status", "/api/replay/data", "/api/replay/map"}:
            handler.send_error(404)
            return
        with self.lock:
            job = self.jobs.get(params.get("job", [""])[0])
        if not job:
            handler.json_reply({"error": "回放已过期，请重新打开录包"}, 404)
        elif url.path == "/api/replay/status":
            handler.json_reply(job.status)
        elif job.status["state"] != "ready":
            handler.json_reply({"error": "录包尚未就绪"}, 409)
        elif url.path == "/api/replay/data":
            handler.json_reply({**json.loads(job.result.read_bytes()), **job.extra})
        else:
            key = params.get("key", [""])[0]
            if not any(m["key"] == key and not m["conflict"] for m in job.extra["maps"]):
                raise ValueError("地图版本冲突或不可用")
            handler.reply(replay_archive.map_payload(self.root, self.cache, key), "application/octet-stream")

    def post(self, handler, url):
        if url.path not in {"/api/replay/open", "/api/replay/upload"}:
            handler.send_error(404)
            return
        if not self.slots.acquire(blocking=False):
            handler.json_reply({"error": "已有录包正在解析，请稍后再试"}, 429)
            return
        upload = None
        job = Job()
        try:
            self.directory.mkdir(parents=True, exist_ok=True, mode=0o700)
            size = int(handler.headers.get("Content-Length", "0"))
            kind = handler.headers.get_content_type()
            run = name = digest = ""
            if url.path.endswith("/open"):
                if kind != "application/json" or not 0 < size <= 2048:
                    raise ValueError("请选择有效实验")
                body = json.loads(handler.rfile.read(size))
                run = body.get("run") if isinstance(body, dict) else None
                if not isinstance(run, str) or not run:
                    raise ValueError("缺少实验 ID")
            else:
                name = Path(parse_qs(url.query).get("name", [""])[0]).name
                if kind != "application/octet-stream" or not name.lower().endswith(".bag") or size < 13:
                    raise ValueError("请选择已完成录制的 ROS1 .bag 文件")
                if size >= shutil.disk_usage(self.directory).free:
                    raise ValueError("本机缓存空间不足，请直接从实验库打开")
                handler.connection.settimeout(60)
                checksum = sha256()
                with tempfile.NamedTemporaryFile(dir=self.directory, suffix=".bag", delete=False) as f:
                    upload = Path(f.name)
                    remaining = size
                    while remaining:
                        chunk = handler.rfile.read(min(remaining, 1024 * 1024))
                        if not chunk:
                            raise ValueError("录包传输中断")
                        if remaining == size and not chunk.startswith(b"#ROSBAG V2.0\n"):
                            raise ValueError("只支持 ROS1 bag v2")
                        checksum.update(chunk)
                        f.write(chunk)
                        remaining -= len(chunk)
                    digest = checksum.hexdigest()
            with self.lock:
                # Limit retained handles, not the on-disk cache. Active jobs stay reachable.
                finished = [k for k, j in self.jobs.items() if j.status["state"] != "working"]
                for key in finished[:-30]:
                    del self.jobs[key]
                self.jobs[job.token] = job
            Thread(target=self._run, args=(job, run, upload, digest, name),
                   name="offline-replay", daemon=True).start()
        except Exception:
            self.slots.release()
            if upload:
                upload.unlink(missing_ok=True)
            with self.lock:
                self.jobs.pop(job.token, None)
            raise
        handler.json_reply({"job": job.token}, 202)

    def _run(self, job, run, upload, digest, name):
        try:
            items = replay_archive.catalog(self.root)
            notes = []
            if upload:
                matches = [key for key, item in items.items() if item.sha == digest]
                if len(matches) == 1:
                    run = matches[0]
                elif matches:
                    notes.append("主包对应多个实验，未自动加载任务文件")
            entry = items.get(run)
            if not upload:
                if not entry:
                    raise ValueError("实验不存在，请刷新列表并检查实验盘")
                job.progress(4, "校验主包")
                digest = fingerprint(entry.path)
                if digest != entry.sha:
                    raise ValueError("主包 SHA-256 与归档不一致")
                name = entry.path.name
            flight = goal = None
            if entry:
                flight, goal, warnings = entry.extras()
                notes.extend(warnings)
            key = sha256(json.dumps([self.VERSION, digest, flight, goal], sort_keys=True).encode()).hexdigest()
            path = self.directory / (key + ".json")
            cached = False
            try:
                data = json.loads(path.read_bytes())
                cached = True
            except (FileNotFoundError, ValueError):
                from replay_bag import parse_bag
                data = parse_bag(upload or entry.path, flight=flight, goal=goal,
                                 progress=lambda p, msg: job.progress(5 + int(p * .86), msg))
                payload = json.dumps(data, allow_nan=False, ensure_ascii=False, separators=(",", ":"))
                with tempfile.NamedTemporaryFile(dir=self.directory, mode="w", encoding="utf-8", delete=False) as f:
                    temp = Path(f.name)
                    try:
                        f.write(payload)
                        f.close()
                        temp.replace(path)
                    finally:
                        temp.unlink(missing_ok=True)
            job.progress(94, "核对点云地图版本")
            try:
                maps = replay_archive.maps(self.root, self.cache, data)
            except (OSError, ValueError):
                maps = dict(maps=[], mapKey="")
                notes.append("读取本机地图失败，仅显示轨迹")
            job.result = path
            job.extra = dict(name=name, run=run, cached=cached, sha=digest,
                             warnings=notes + data.get("warnings", []), **maps)
            status = dict(state="ready", percent=100)
        except ImportError:
            status = dict(state="error", error="缺少回放依赖，请安装桌面版 requirements.txt")
        except ValueError as exc:
            status = dict(state="error", error=str(exc)[:220] or "无效录包")
        except OSError:
            status = dict(state="error", error="读取失败，请检查实验盘和本机缓存空间")
        except Exception:
            status = dict(state="error", error="无法解析该录包，请检查 ROS1 格式、索引和消息定义")
        finally:
            self.slots.release()
            if upload:
                try:
                    upload.unlink(missing_ok=True)
                except OSError:
                    status = dict(state="error", error="清理本机临时录包失败，请检查回放缓存目录")
        job.status = status
