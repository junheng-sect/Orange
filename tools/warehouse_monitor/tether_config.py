"""Desktop-only endpoint discovery and per-map-pair tether calibration."""
from contextlib import contextmanager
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
sys.path.append(str(ROOT / "src/localization/map_manager/src"))
from map_manager import calib
from map_manager.site import load_site
from console_protocol import SITE_ERRORS, map_version

DEFAULTS = dict(ugvBaseHeight=.20, ugvAnchorOffset=[0, 0, .08], uavAttachOffset=[0, 0, 0],
                uavInUgvOffset=[0, 0, .35], relativeYawDeg=0)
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


def resolve_ugv_ws_urls(cli_urls, repo_root):
    raw = cli_urls or os.environ.get("UGV_ROSBRIDGE_URLS") or os.environ.get("UGV_ROSBRIDGE_URL")
    if isinstance(raw, str):
        raw = json.loads(raw) if raw.strip().startswith("[") else [raw]
    if not raw:
        path = Path(repo_root) / "tools/ugv_web/config.local.js"
        if path.is_file():
            match = re.search(r"window\.UGV_ROSBRIDGE_URLS\s*=\s*(\[[^;]*?\])\s*;?\s*$", path.read_text(), re.M)
            if match:
                raw = ast.literal_eval(match[1])
    # Preserve the multi-address local JS list before falling back to .env.
    env = Path(repo_root) / ".env"
    if not raw and env.is_file() and not os.environ.get("UGV_HOST"):
        for line in env.read_text().splitlines():
            key, _, value = line.partition("=")
            if key.strip() in {"UGV_ROSBRIDGE_URL", "UGV_ROSBRIDGE_URLS"}:
                raw = shlex.split(value, comments=True)
                if raw:
                    break
    if not raw:
        host = os.environ.get("UGV_HOST", "spirit.local")
        raw = [host if "://" in host else "ws://" + host + ("" if urlsplit("//" + host).port else ":9090")]
    if not isinstance(raw, (list, tuple)) or not all(isinstance(item, str) for item in raw):
        raise ValueError("小车端点必须是地址列表")
    urls = list(dict.fromkeys(url.strip() for item in raw for url in item.split(",") if url.strip()))
    if not urls:
        raise ValueError("小车地址列表为空")
    csp_connect_sources(urls)
    return urls


def pair_key(uav, ugv):
    if not isinstance(uav, str) or not re.fullmatch(r"[A-Za-z0-9_-]{1,160}", uav):
        raise ValueError("无人机地图 ID 无效")
    if not re.fullmatch(r"[1-9][0-9]{0,18}", str(ugv)):
        raise ValueError("小车地图 ID 无效")
    return f"{uav}::{ugv}"


def load_site_calibrations(repo_root):
    sites = {}
    for path in sorted((Path(repo_root) / "config/sites").glob("*.yaml")):
        try:
            site = load_site(path.stem, Path(repo_root))
            version = map_version(Path(repo_root), site)
        except SITE_ERRORS:
            continue
        if not site.ugv:
            continue
        m = np.linalg.inv(calib.se2(**site.uav['map_from_uav_map'])) @ calib.se2(**site.ugv['map_from_ugv_map'])
        sites[site.site_id] = dict(
            signature=site.signature, mapKey=version["key"], floorId=site.ugv["floor_id"], ugvMapId=site.ugv["map_id"],
            uavFromUgv=dict(zip(FIELDS, [*m[:3, 3], math.degrees(calib.yaw(m))])),
            ugvBaseHeight=site.ugv["ugv_base_height"], source="site")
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

    def write(self, uav, ugv, data=None):
        key = pair_key(uav, ugv)
        with self._writer():
            entries = self._read()
            if data is None:
                entries.pop(key, None)
            else:
                source = data.get("source", "manual")
                if source not in ("manual", "colocated", "registered"):
                    raise ValueError("校准来源无效")
                entries[key] = dict(uavFromUgv={k: number(data["uavFromUgv"][k]) for k in FIELDS},
                                    ugvBaseHeight=number(data["ugvBaseHeight"]),
                                    ugvAnchorOffset=offset(data["ugvAnchorOffset"]),
                                    uavAttachOffset=offset(data["uavAttachOffset"]),
                                    updatedAt=time.time(), source=source)
                if source == "registered":
                    if (not re.fullmatch(r"[a-f0-9]{64}", data["uavSha256"]) or
                            not re.fullmatch(r"[1-9][0-9]{0,18}", data["floorId"])):
                        raise ValueError("配准地图指纹或楼层无效")
                    entries[key].update(uavSha256=data["uavSha256"], floorId=data["floorId"])
            with self.temporary_path(self.path.parent) as tmp:
                tmp.write_text(json.dumps(entries, allow_nan=False) + "\n")
                tmp.replace(self.path)
            return entries


class TetherConfig:
    def __init__(self, cache, temporary_path, urls=None, host=None, port=None, timeout=.5, ugv_web_port=None, board_host=None):
        self.urls = resolve_ugv_ws_urls(urls, ROOT)
        self.sites = load_site_calibrations(ROOT)
        self.store = AlignmentStore(cache / "tether_alignment.json", temporary_path)

    def snapshot(self):
        return dict(ugvWsUrls=self.urls, siteCalibrations=self.sites, localAlignments=self.store.read(), defaults=DEFAULTS)
