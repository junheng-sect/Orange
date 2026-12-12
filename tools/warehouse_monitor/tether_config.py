"""Desktop-only endpoint discovery and per-map-pair tether calibration."""
from contextlib import contextmanager
from http.client import HTTPConnection, HTTPException
import ast
import fcntl
import ipaddress
import json
import math
import os
from pathlib import Path
import re
import shlex
import sys
from threading import Lock
import time
from urllib.parse import urlsplit

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "tools/car_web"))
from winch import resolve_winch_config
from winch_broker import BrokerClient
sys.path.insert(0, str(ROOT / "src/localization/car_bridge/src"))
from car_bridge import calib

DEFAULTS = dict(carBaseHeight=.20, carAnchorOffset=[0, 0, .08], droneAttachOffset=[0, 0, 0],
                droneInCarOffset=[0, 0, .35], relativeYawDeg=0)
FIELDS = ("x", "y", "z", "yawDeg")


def ws_origin(url):
    if not isinstance(url, str) or re.search(r"""[\s\\'"<>;*]""", url):
        raise ValueError("小车 WebSocket 地址无效")
    u = urlsplit(url)
    if u.scheme not in ("ws", "wss") or u.username is not None or u.password is not None or not u.hostname or u.fragment:
        raise ValueError("请输入 ws:// 或 wss:// 小车地址")
    host = u.hostname
    if ":" in host:
        host = f"[{ipaddress.IPv6Address(host)}]"
    elif not re.fullmatch(r"[A-Za-z0-9.-]+", host):
        raise ValueError("小车主机名无效")
    return f"{u.scheme}://{host}" + (f":{u.port}" if u.port is not None else "")


def csp_connect_sources(urls):
    return list(dict.fromkeys(ws_origin(url) for url in urls))


def resolve_car_ws_urls(cli_urls, repo_root):
    raw = cli_urls or os.environ.get("CAR_ROSBRIDGE_URLS") or os.environ.get("CAR_ROSBRIDGE_URL")
    if isinstance(raw, str):
        raw = json.loads(raw) if raw.strip().startswith("[") else [raw]
    if not raw:
        path = Path(repo_root) / "tools/car_web/config.local.js"
        if path.is_file():
            match = re.search(r"window\.CAR_ROSBRIDGE_URLS\s*=\s*(\[[^;]*?\])\s*;?\s*$", path.read_text(), re.M)
            if match:
                raw = ast.literal_eval(match[1])
    # Preserve the multi-address local JS list before falling back to .env.
    env = Path(repo_root) / ".env"
    if not raw and env.is_file() and not os.environ.get("CAR_HOST"):
        for line in env.read_text().splitlines():
            key, _, value = line.partition("=")
            if key.strip() in {"CAR_ROSBRIDGE_URL", "CAR_ROSBRIDGE_URLS"}:
                raw = shlex.split(value, comments=True)
                if raw:
                    break
    if not raw:
        host = os.environ.get("CAR_HOST", "spirit.local")
        raw = [host if "://" in host else "ws://" + host + ("" if urlsplit("//" + host).port else ":9090")]
    if not isinstance(raw, (list, tuple)) or not all(isinstance(item, str) for item in raw):
        raise ValueError("小车端点必须是地址列表")
    urls = list(dict.fromkeys(url.strip() for item in raw for url in item.split(",") if url.strip()))
    if not urls:
        raise ValueError("小车地址列表为空")
    csp_connect_sources(urls)
    return urls


def pair_key(drone, car):
    if not isinstance(drone, str) or not re.fullmatch(r"[A-Za-z0-9_-]{1,160}", drone):
        raise ValueError("无人机地图 ID 无效")
    if not re.fullmatch(r"[1-9][0-9]{0,18}", str(car)):
        raise ValueError("小车地图 ID 无效")
    return f"{drone}::{car}"


def load_site_calibrations(repo_root):
    sites = {}
    for path in sorted((Path(repo_root) / "src/localization/car_bridge/config").glob("map_frame*.yaml")):
        site = calib.load(path)
        if site["map_car"] is None:
            continue
        m = np.linalg.inv(site["map_drone"]) @ site["map_car"]
        sites[pair_key(site["drone_map"], site["car_map_id"])] = dict(
            droneFromCar=dict(zip(FIELDS, [*m[:3, 3], math.degrees(calib.yaw(m))])),
            carBaseHeight=site["height"], source="site")
    return sites


def number(value):
    if type(value) not in (int, float) or not -sys.float_info.max <= value <= sys.float_info.max:
        raise ValueError("校准参数必须是有限数字")
    return float(value)


def offset(value):
    if not isinstance(value, list) or len(value) != 3:
        raise ValueError("偏移必须包含三个坐标")
    return [number(v) for v in value]


class AlignmentStore:
    def __init__(self, path, temporary_path):
        self.path = path
        self.temporary_path = temporary_path
        self.lock = Lock()

    def _read(self):
        return json.loads(self.path.read_text()) if self.path.exists() else {}

    def read(self):
        with self.lock:
            return self._read()

    @contextmanager
    def _writer(self):
        self.path.parent.mkdir(parents=True, exist_ok=True)
        # Multiple desktop instances may use different HTTP ports with the same cache.
        with self.lock:
            directory = os.open(self.path.parent, os.O_RDONLY)
            try:
                fcntl.flock(directory, fcntl.LOCK_EX)
                yield
            finally:
                os.close(directory)

    def write(self, drone, car, data=None):
        key = pair_key(drone, car)
        with self._writer():
            entries = self._read()
            if data is None:
                entries.pop(key, None)
            else:
                source = data.get("source", "manual")
                if source not in ("manual", "colocated"):
                    raise ValueError("校准来源无效")
                entries[key] = dict(droneFromCar={k: number(data["droneFromCar"][k]) for k in FIELDS},
                                    carBaseHeight=number(data["carBaseHeight"]),
                                    carAnchorOffset=offset(data["carAnchorOffset"]),
                                    droneAttachOffset=offset(data["droneAttachOffset"]),
                                    updatedAt=time.time(), source=source)
            with self.temporary_path(self.path.parent) as tmp:
                tmp.write_text(json.dumps(entries, allow_nan=False) + "\n")
                tmp.replace(self.path)
            return entries


class CarWebWinch:
    """Use the winch already managed by car_web on this computer."""

    def __init__(self, port):
        self.port = port

    def probe(self, force=False, *, owner=False):
        query = "?probe=1" if force else "?owner=1" if owner else ""
        return self._request("GET", "/api/winch/status" + query)[1]

    def command(self, action, body):
        from manual_control import ACTIONS
        if action not in ACTIONS:
            raise ValueError("未知绞盘操作")
        return self._request("POST", "/api/winch/" + action, json.dumps(body))

    def _request(self, method, path, payload=None):
        connection = HTTPConnection("127.0.0.1", self.port, timeout=23)
        try:
            connection.request(method, path, payload, {"Content-Type": "application/json",
                                                      "Origin": f"http://127.0.0.1:{self.port}"})
            with connection.getresponse() as response:
                if response.status not in (200, 400, 409, 502, 503):
                    raise ValueError(f"HTTP {response.status}")
                state = json.loads(response.read(65536))
                if not isinstance(state, dict) or type(state.get("configured")) is not bool or "online" not in state:
                    raise ValueError("状态格式无效")
                return response.status, state
        except (OSError, HTTPException, ValueError) as exc:
            message = "下发结果待核对" if method == "POST" else "无法读取绕线器状态"
            return 503, dict(available=False, configured=False, online=None,
                        error=f"{message}，请检查本机 {self.port} 小车控制台：{exc}")
        finally:
            connection.close()


class TetherConfig:
    def __init__(self, cache, temporary_path, urls=None, host=None, port=None, timeout=.5, car_web_port=None, board_host=None):
        self.urls = resolve_car_ws_urls(urls, ROOT)
        self.sites = load_site_calibrations(ROOT)
        self.store = AlignmentStore(cache / "tether_alignment.json", temporary_path)
        if car_web_port is None:
            self.winch = BrokerClient(*resolve_winch_config(host, port, ROOT / "tools/car_web"), timeout, board_host)
        else:
            self.winch = CarWebWinch(car_web_port)

    def snapshot(self):
        return dict(carWsUrls=self.urls, siteCalibrations=self.sites, localAlignments=self.store.read(), defaults=DEFAULTS)
