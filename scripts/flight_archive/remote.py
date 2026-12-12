"""Cancellable, read-only SSH and local PX4 access for a user-initiated batch."""
from contextlib import contextmanager
import hashlib
import json
import os
from pathlib import Path, PurePosixPath
import re
import select
import shlex
import subprocess
import sys
import time
import zlib

HERE = Path(__file__).parent
SSH = ("ssh", "-T", "-o", "BatchMode=yes", "-o", "StrictHostKeyChecking=yes",
       "-o", "ConnectTimeout=5", "-o", "ServerAliveInterval=5", "-o", "ServerAliveCountMax=2")

# Recheck containment at the time of the actual read, not only during discovery.
READ_FILE = """
from pathlib import Path
import os, shutil, sys
home = Path.home().resolve()
path = Path(sys.argv[1])
roots = (home/'test_data', home/'.cache/warehouse-monitor/board-tasks')
if path.resolve() != path or not any(r in path.parents for r in roots) or not path.is_file():
    sys.exit(2)
with path.open('rb') as source:
    if os.fstat(source.fileno()).st_size != int(sys.argv[2]):
        sys.exit(3)
    shutil.copyfileobj(source, sys.stdout.buffer, 256 * 1024)
"""


class Cancelled(Exception):
    pass


class Stream:
    """Bounded reads with an idle timeout, including during boot and disconnects."""
    def __init__(self, pipe, check):
        self.fd = pipe.fileno()
        self.check = check
        self.buffer = bytearray()

    def more(self, timeout):
        until = time.monotonic() + timeout
        while time.monotonic() < until:
            self.check()
            if select.select([self.fd], [], [], .25)[0]:
                data = os.read(self.fd, 256 * 1024)
                self.buffer.extend(data)
                return bool(data)
        raise TimeoutError("等待归档数据超时")

    def line(self, timeout=75, limit=1024**2):
        while b"\n" not in self.buffer:
            if len(self.buffer) > limit:
                raise ValueError("归档清单过大")
            if not self.more(timeout):
                if self.buffer:
                    raise ValueError("归档响应中断")
                return None
        line, _, self.buffer = self.buffer.partition(b"\n")
        return json.loads(line)

    def copy(self, dest, size, progress):
        received = 0
        checksum = hashlib.sha256()
        crc = 0xffffffff
        last = 0
        with dest.open("wb") as sink:
            while received < size:
                if not self.buffer and not self.more(60):
                    raise OSError("文件传输中断")
                block = self.buffer[:size-received]
                del self.buffer[:len(block)]
                sink.write(block)
                checksum.update(block)
                crc = zlib.crc32(block, crc)
                received += len(block)
                if received == size or time.monotonic() - last > .3:
                    progress(received, size)
                    last = time.monotonic()
            sink.flush()
            os.fsync(sink.fileno())
        return checksum.hexdigest(), f"{crc ^ 0xffffffff:08x}"


class Board:
    def __init__(self, host, check, update):
        self.host, self.check, self.update = host, check, update

    def command(self, code, *parameters):
        command = shlex.join(["python3", "-B", "-c", code, *parameters])
        return self.process([*SSH, "--", self.host, command], "Orange Pi 连接中断或源文件不可读")

    @contextmanager
    def process(self, args, error):
        self.check()
        with subprocess.Popen(args, stdin=subprocess.DEVNULL,
                              stdout=subprocess.PIPE, stderr=subprocess.DEVNULL) as proc:
            try:
                yield Stream(proc.stdout, self.check)
                if proc.wait(timeout=6):
                    raise OSError(error)
            finally:
                if proc.poll() is None:
                    proc.terminate()
                    try:
                        proc.wait(timeout=2)
                    except subprocess.TimeoutExpired:
                        proc.kill()

    def query(self, **request):
        with self.command((HERE / "board_scan.py").read_text(), json.dumps(request)) as stream:
            value = stream.line(timeout=600, limit=16 * 1024**2)
        if not isinstance(value, dict):
            raise ValueError("板端扫描结果无效")
        if value.get("error"):
            raise ValueError(value["error"])
        return value

    def scan(self):
        for attempt in range(6):
            try:
                return self.query(op="scan")["rows"]
            except (OSError, subprocess.SubprocessError):
                if attempt == 5:
                    raise
                self.update(board="等待重连", message="等待 Orange Pi 启动并连接 SSH…")
                for _ in range(12):
                    self.check()
                    time.sleep(.25)

    def describe(self, key, raw):
        return self.query(op="describe", key=key, raw=raw)

    def fetch(self, item, dest):
        def progress(done, total):
            self.update(message="接收 " + item["name"], done=done, total=total)
        progress(0, item["size"])
        with self.command(READ_FILE, item["source"], str(item["size"])) as stream:
            sha, _ = stream.copy(dest, item["size"], progress)
        if sha != item["sha256"]:
            raise ValueError("板端文件在传输期间发生变化 " + item["name"])

    @contextmanager
    def px4_stream(self, starts):
        """Only an explicit pre-connection refusal can switch the entire batch to MAVROS."""
        reader = HERE / "px4_reader.py"
        payload = json.dumps(starts)
        self.update(ulog_transport="usb", message="正在检查本机 USB 飞控…")
        with self.process([sys.executable, "-B", str(reader), "--usb", payload],
                          "本机 USB 读取器意外退出") as stream:
            first = stream.line(timeout=135)
            if not first or first["type"] != "unavailable":
                yield stream, first, "usb"
                return
            reason = first["message"]

        self.update(ulog_transport="mavros", usb_note=reason, message="正在通过板端读取飞控日志目录…")
        with self.command(reader.read_text(), payload) as stream:
            yield stream, stream.line(timeout=135), "mavros"

    def ulogs(self, starts, folder, space):
        """Yield only verified candidates. A partial list must never break a tie."""
        with self.px4_stream(starts) as (stream, message, transport):
            expected = None
            while message is not None:
                kind = message["type"]
                if kind == "progress":
                    self.update(px4="传输中", message=message["message"],
                                done=message["done"], total=message["total"])
                elif kind == "error":
                    raise ValueError(message["message"])
                elif kind == "list" and expected is None:
                    expected = {i["path"]: i for i in message["candidates"]}
                    if len(expected) != len(message["candidates"]):
                        raise ValueError("重复的飞控候选文件")
                    for path, item in expected.items():
                        if (not re.fullmatch(r"/fs/microsd/log/\d{4}-\d\d-\d\d/\d\d_\d\d_\d\d\.ulg", path)
                                or not 0 <= item["size"] <= 0xffffffff
                                or not set(item["start_ns"]).issubset(starts)):
                            raise ValueError("飞控候选清单无效")
                    self.update(px4="已连接 · 已上锁", message=f"找到 {len(expected)} 份候选飞控日志")
                    yield list(expected.values()), None
                elif kind == "file" and expected is not None:
                    path = message["path"]
                    spec = expected.pop(path, None)
                    if not spec or message["size"] != spec["size"] or not 0 < message["size"] <= 256 * 1024**2:
                        raise ValueError("飞控文件与清单不一致")
                    space(spec["size"])
                    dest = folder / (PurePosixPath(path).parent.name + "_" + PurePosixPath(path).name)
                    sha, crc = stream.copy(dest, spec["size"], lambda *_: None)
                    if crc != message["crc32"]:
                        raise ValueError("飞控文件 CRC32 校验失败")
                    yield dict(name=PurePosixPath(path).name, size=spec["size"], sha256=sha,
                               source="PX4:" + path, crc32=crc, transport=transport), dest
                else:
                    raise ValueError("飞控读取器响应无效")
                message = stream.line(timeout=75)
            if expected is None or expected:
                raise OSError("飞控文件读取不完整")
