"""M65 控制台的单次 TCP 探测和 DUTY 下发，可独立复用。"""
import json
import math
import os
from pathlib import Path
import re
import socket
import threading
import time


PRESETS = [
    {"value": value, "label": str(value), "desc": desc}
    for value, desc in [(0, "零力矩"), (10, "放线"), (100, "默认"), (220, "收线"), (300, "强收")]
]


def validate_duty(value):
    if type(value) is not int or not 0 <= value <= 500:
        raise ValueError("DUTY 必须是 0～500 的整数")
    return value


def resolve_winch_config(cli_host, cli_port, car_web_dir, *, legacy_defaults=True):
    directory = Path(car_web_dir)
    root = directory.parent.parent
    host = cli_host if cli_host is not None else os.environ.get("WINCH_HOST")
    port = cli_port if cli_port is not None else os.environ.get("WINCH_PORT")
    local = directory / "winch.local.json"
    if (host is None or port is None) and local.is_file():
        data = json.loads(local.read_text())
        if not isinstance(data, dict):
            raise ValueError("winch.local.json 应为包含 host 和 port 的对象")
        host = data.get("host") if host is None else host
        port = data.get("port") if port is None else port
    env = root / ".env"
    if (host is None or port is None) and env.is_file():
        for line in env.read_text().splitlines():
            match = re.fullmatch(r"""\s*(?:export\s+)?(WINCH_HOST|WINCH_PORT)\s*=\s*("[^"]*"|'[^']*'|[^\s#]*)\s*(?:#.*)?""", line)
            if match:
                key, value = match.groups()
                if key == "WINCH_HOST" and host is None:
                    host = value.strip("'\"")
                if key == "WINCH_PORT" and port is None:
                    port = value.strip("'\"")
    yaml = root / "src/drivers/tether_winch_control/config/winch.yaml"
    if legacy_defaults and (host is None or port is None) and yaml.is_file():
        in_tcp = False
        for line in yaml.read_text().splitlines():
            line = line.split("#", 1)[0].rstrip()
            if not line:
                continue
            if not line[0].isspace():
                in_tcp = line == "tcp:"
            elif in_tcp:
                key, _, raw = line.strip().partition(":")
                value = raw.strip().strip("'\"")
                if key == "host" and host is None:
                    host = value
                if key == "port" and port is None:
                    port = value
    if port is not None:
        if not re.fullmatch(r"[0-9]+", str(port)) or not 1 <= int(port) <= 65535:
            raise ValueError("绕线器端口必须在 1～65535 之间")
        port = int(port)
    if host is not None and not isinstance(host, str):
        raise ValueError("绕线器主机地址必须是字符串")
    return host, port


class WinchClient:
    def __init__(self, host, port, timeout_sec=0.5):
        if not math.isfinite(timeout_sec) or timeout_sec <= 0:
            raise ValueError("绕线器超时必须为正数")
        self.host, self.port, self.timeout = host, port, timeout_sec
        self.lock = threading.Lock()
        self.checked_at = None
        self.state = dict(available=True, configured=bool(host and port), host=host, port=port,
                          online=None, rtt_ms=None, last_sent_duty=None, last_send_time=None,
                          last_probe_time=None, error="" if host and port else "未配置绕线器地址", presets=PRESETS)

    def _exchange(self, duty=None):
        start = time.monotonic()
        try:
            with socket.create_connection((self.host, self.port), timeout=self.timeout) as conn:
                rtt = round((time.monotonic() - start) * 1000, 1)
                if duty is not None:
                    conn.sendall(f"DUTY={duty}#".encode("ascii"))
                    conn.shutdown(socket.SHUT_WR)
            if duty is not None:
                self.state.update(last_sent_duty=duty, last_send_time=time.time())
            self.state.update(online=True, rtt_ms=rtt, error="")
        except OSError as exc:
            if isinstance(exc, socket.timeout):
                reason = "连接或写入超时"
            elif isinstance(exc, ConnectionRefusedError):
                reason = "目标端口拒绝连接"
            else:
                reason = str(exc)
            self.state.update(online=False, rtt_ms=None, error=f"绕线器 TCP 通信失败：{reason}")
        self.checked_at = time.monotonic()
        self.state["last_probe_time"] = time.time()

    def probe(self, force=False):
        with self.lock:
            if self.state["configured"] and (force or self.checked_at is None or time.monotonic() - self.checked_at >= 2):
                self._exchange()
            return self.state.copy()

    def send_duty(self, duty):
        validate_duty(duty)
        with self.lock:
            if self.state["configured"]:
                self._exchange(duty)
            return self.state.copy()

    def status(self, probe=False):
        if probe:
            return self.probe()
        with self.lock:
            return self.state.copy()
