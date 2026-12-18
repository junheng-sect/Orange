"""只读实验库索引和历史点云匹配。回放降采样结果与在线 display 缓存隔离。"""
from dataclasses import dataclass
from functools import lru_cache
import hashlib
import json
from pathlib import Path
import re
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "src/navigation/orange_gates/src"))
sys.path.insert(0, str(ROOT / "src/localization/uav_relocalization/src"))
from tools.warehouse_common import fingerprint
from tools.warehouse_common.map_cloud import display_map
from tools.warehouse_common.viewer_walls import pack_display, viewer_payload
from uav_relocalization.cache import cache_key
from uav_relocalization.settings import load

MAP_ID = r"[A-Za-z0-9_-]{1,160}"
DISPLAY = re.compile(rf"({MAP_ID})-[0-9]{{1,24}}-[0-9]{{1,15}}")
ARCHIVE = re.compile(rf"archive:({MAP_ID}):([0-9a-f]{{64}})")
SHA = re.compile("[0-9a-fA-F]{64}")
READ_ERRORS = (OSError, ValueError, TypeError, KeyError, RuntimeError, OverflowError)


def _child(base, name):
    # 允许实验盘入口为符号链接。其下不跟随清单、目录、点云或缓存的链接。
    if not isinstance(name, str) or not name or "\\" in name or ".." in name.split("/") or name.startswith("/"):
        raise ValueError("归档路径无效")
    path = base / name
    if path.resolve() != path:
        raise ValueError("归档路径越界")
    return path


def _read(path):
    if not path.is_file() or path.stat().st_size > 16 * 1024 * 1024:
        raise ValueError("记录缺失或尺寸异常")
    return path.read_bytes()


def _object(payload):
    record = json.loads(payload)
    if not isinstance(record, dict):
        raise ValueError("记录格式无效")
    return record


@dataclass(frozen=True)
class Entry:
    run: str
    path: Path
    sha: str
    folder: Path
    doc: dict
    size: int

    def summary(self):
        mission, window = self.doc.get("mission"), self.doc.get("window")
        task = (mission.get("test") or mission.get("task_id")) if isinstance(mission, dict) else None
        duration = None
        if isinstance(window, dict):
            start, end = window.get("start_ns"), window.get("end_ns")
            if type(start) is int and type(end) is int and 0 <= start <= end < 2**64:
                duration = (end - start) / 1e9
        files = [s.get("name") for s in self.doc.get("files", []) if isinstance(s, dict)]
        available = [title for prefix, title in (("flight_", "任务"), ("goal_", "航点"))
                     if sum(isinstance(name, str) and name.startswith(prefix) and name.endswith(".json")
                            for name in files) == 1]
        return dict(run=self.run, name=self.path.name, size=self.size, duration=duration, available=available,
                    task=task if isinstance(task, str) and task else self.path.stem)

    def extras(self):
        warnings = []

        def read_one(prefix, title):
            records = [s for s in self.doc.get("files", []) if isinstance(s, dict)
                       and isinstance(s.get("name"), str) and s["name"].startswith(prefix)
                       and s["name"].endswith(".json")]
            if not records:
                return None
            if len(records) != 1:
                warnings.append(f"{title}不唯一，未加载")
                return None
            spec = records[0]
            try:
                if "/" in spec["name"]:
                    raise ValueError
                raw = _read(_child(self.folder, spec["name"]))
                if hashlib.sha256(raw).hexdigest() != str(spec.get("sha256")).lower():
                    raise ValueError
                return _object(raw)
            except READ_ERRORS:
                warnings.append(f"{title}缺失、格式错误或 SHA-256 校验失败，未加载")
                return None

        return read_one("flight_", "飞行记录"), read_one("goal_", "航点记录"), warnings


def catalog(root):
    """仅扫描日期目录下的实验清单。主包在打开时由回放服务计算哈希。"""
    result = {}
    if not root:
        return result
    try:
        logs = _child(Path(root).resolve(), "log")
        manifests = sorted(logs.glob("20??-??-??/*/manifest.json"), reverse=True)
    except READ_ERRORS:
        return result
    for manifest in manifests:
        try:
            run = manifest.parent.relative_to(logs).as_posix()
            if not re.fullmatch(r"20[0-9]{2}-[0-9]{2}-[0-9]{2}/[^/\\\x00-\x1f]+", run):
                continue
            doc = _object(_read(_child(logs, run + "/manifest.json")))
            if doc.get("run_id", run) != run or not isinstance(doc.get("files", []), list):
                continue
            if "bag_reference" in doc:
                spec = doc["bag_reference"]
                bag = _child(logs, spec["path"])
            else:
                candidates = [s for s in doc["files"] if isinstance(s, dict)
                              and isinstance(s.get("name"), str) and "/" not in s["name"]
                              and s["name"].endswith(".bag") and not s["name"].startswith(("ugv_","car_"))]
                if doc.get("bag"):
                    candidates = [s for s in candidates if s["name"] == doc["bag"]]
                if len(candidates) != 1:
                    continue
                spec = candidates[0]
                bag = _child(manifest.parent, spec["name"])
            if (bag.suffix != ".bag" or bag.name.startswith(("ugv_","car_")) or not bag.is_file()
                    or not SHA.fullmatch(spec["sha256"])):
                continue
            result[run] = Entry(run, bag, spec["sha256"].lower(), manifest.parent, doc, bag.stat().st_size)
        except READ_ERRORS:
            continue
    return result


def _display_sha(path):
    # 早期 display 只有同名 JSON 中记录原始 PCD 哈希。两份标记冲突时拒绝该缓存。
    if not path.is_file():
        raise ValueError("点云缓存缺失")
    with path.open("rb") as stream:
        size = int.from_bytes(stream.read(4), "little")
        if not 0 < size <= 1024 * 1024:
            raise ValueError("点云缓存头无效")
        header = _object(stream.read(size))
    counts = header["counts"]
    if (not isinstance(counts, dict) or any(type(n) is not int or n < 0 for n in counts.values())
            or 4 + size + sum(counts.values()) * 12 != path.stat().st_size):
        raise ValueError("点云缓存长度无效")
    digest = header.get("sha256")
    sidecar = _child(path.parent, path.stem + ".json")
    if sidecar.is_file():
        other = _object(_read(sidecar))["sha256"]
        if digest and other != digest:
            raise ValueError("点云缓存版本不一致")
        digest = other
    if digest is not None and not SHA.fullmatch(digest):
        raise ValueError("点云校验值无效")
    return digest.lower() if digest else ""


@lru_cache(maxsize=64)
def _digest(path, identity):
    # 索引重复打开时，不必每次重读所有原图。实际生成缓存时再核对来源。
    return fingerprint(path)


def _sources(root, cache, wanted):
    try:
        displays = sorted(_child(cache.resolve(), "display").glob("*.bin"), reverse=True)
    except READ_ERRORS:
        displays = []
    for path in displays:
        match = DISPLAY.fullmatch(path.stem)
        if not match or path.is_symlink() or not path.is_file():
            continue
        try:
            sha = _display_sha(path)
        except READ_ERRORS:
            continue
        yield path.stem, match[1], sha, None
    if not root:
        return
    # 实验盘不可读时，保留本机已有的显示缓存。
    try:
        directory = _child(Path(root).resolve(), "log/orange/test_data/mapping")
        folders = sorted(directory.glob("*"), reverse=True)
    except READ_ERRORS:
        return
    # 已有地图 ID 时只读该归档目录。缺失 ID 的旧录包可手选任一可用地图。
    for folder in folders:
        name = folder.name
        if (wanted and name != wanted) or not re.fullmatch(MAP_ID, name):
            continue
        try:
            pcd = _child(directory, name + "/map_world.pcd")
            if not pcd.is_file():
                continue
            info = pcd.stat()
            sha = _digest(pcd, (info.st_dev, info.st_ino, info.st_size, info.st_mtime_ns, info.st_ctime_ns))
            yield f"archive:{name}:{sha}", name, sha, pcd
        except READ_ERRORS:
            continue


def maps(root, cache, data):
    if data.get("frame") != "uav_map":
        return dict(maps=[], mapKey="")
    wanted = data.get("mapId") or ""
    expected, reloc = data.get("pcdSha") or "", data.get("relocKey") or ""
    sources = list(_sources(root, cache, wanted))
    # 重定位指纹绑定原始 meta 字节、PCD 和求解配置，不能和 PCD 的 SHA 直接比较。
    confirmed = rejected = ""
    if reloc and wanted:
        for _, name, sha, pcd in sources:
            if name != wanted or not pcd:
                continue
            try:
                meta = _read(_child(pcd.parent, "meta.json"))
                _object(meta)
                if cache_key(meta, pcd, load()) == reloc:
                    confirmed = sha
                else:
                    rejected = sha
            except READ_ERRORS:
                pass
    options, seen = [], set()
    selected = ""
    for key, name, sha, pcd in sources:
        if sha and (name, sha) in seen:
            continue
        seen.add((name, sha))
        conflict = bool((wanted and name != wanted) or
                        (sha and ((expected and sha != expected) or (confirmed and sha != confirmed)
                                  or sha == rejected)))
        verified = bool(not conflict and wanted and sha and (sha == expected or sha == confirmed))
        if verified:
            selected = key
        source = "归档" if pcd else "本机"
        version = sha[:8] if sha else key.rsplit("-", 2)[-2]
        options.append(dict(key=key, id=name, verified=verified, conflict=conflict,
                            title=f"{name} · {source} {version}"))
    options.sort(key=lambda item: (item["conflict"], not item["verified"]))
    return dict(maps=options, mapKey=selected)


def map_payload(root, cache, key):
    """按服务已批准的地图版本读取。外部 key 绝不解释为任意文件路径。"""
    cache = cache.resolve()
    if not isinstance(key, str):
        raise ValueError("无效的回放地图版本")
    match = DISPLAY.fullmatch(key)
    if match:
        path = _child(cache, f"display/{key}.bin")
        _display_sha(path)
        return viewer_payload(path, match[1])
    match = ARCHIVE.fullmatch(key)
    if not match or not root:
        raise ValueError("无效的回放地图版本")
    name, sha = match.groups()
    logs = _child(Path(root).resolve(), "log")
    pcd = _child(logs, f"orange/test_data/mapping/{name}/map_world.pcd")
    directory = _child(cache, "replay-maps")
    if directory.is_relative_to(logs):
        raise ValueError("回放缓存不能写入原始记录目录")
    path = _child(directory, f"{name}-{sha}.bin")
    if path.is_file():
        try:
            if _display_sha(path) == sha:
                return viewer_payload(path, name)
        except READ_ERRORS:
            pass  # 只允许从校验通过的原始 PCD 重建损坏的回放缓存。
    if not pcd.is_file() or fingerprint(pcd) != sha:
        raise ValueError("归档地图版本已变化，请重新打开录包")
    header, points = display_map(pcd)
    if fingerprint(pcd) != sha:
        raise ValueError("读取时归档地图已更新")
    directory.mkdir(parents=True, exist_ok=True)
    stream = tempfile.NamedTemporaryFile(dir=directory, delete=False)
    tmp = Path(stream.name)
    try:
        with stream:
            stream.write(pack_display(dict(header, sha256=sha), points))
        tmp.replace(path)
    finally:
        tmp.unlink(missing_ok=True)
    return viewer_payload(path, name)
