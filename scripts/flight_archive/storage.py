"""Local KIOXIA writer. Same lock, names and manifest-last protocol as import_experiment.publish.

Never load Python code from the mounted volume. Readers can keep using the last
published manifest throughout a download. Only the staging area is disposable.
"""
from contextlib import contextmanager
from datetime import date
import fcntl
import json
import os
import re
import shutil
import subprocess
import sys

from .pairing import digest, write_json

RUN = re.compile(r"\d{4}-\d{2}-\d{2}/\d{6}_[\w.-]+")
HEX = re.compile("[a-f0-9]{64}")
RESERVE = 64 * 1024**2


def read_doc(path):
    if path.is_symlink() or path.stat().st_size > 16 * 1024**2:
        raise ValueError("清单或附件路径、大小异常")
    value = json.loads(path.read_text(encoding="utf8"))
    if not isinstance(value, dict):
        raise ValueError("记录格式错误")
    return value


def child(folder, name):
    if (not isinstance(name, str) or "\\" in name or not name.isprintable()
            or any(p in ("", ".", "..") for p in name.split("/"))
            or name.split("/")[0].casefold() in {"manifest.json", "manifest.json.tmp", "analysis", ".archive"}):
        raise ValueError("无效归档文件名")
    path = folder / name
    if path.resolve() != path:
        raise ValueError("归档路径含符号链接")
    return path


def require_archive(root):
    """Check the real mounted parent, even when LOG_ANALYSIS_DIR is a symlink."""
    volume = root.parent
    if root.name != "Log analysis" or not os.path.ismount(volume):
        raise ValueError("请挂载 KIOXIA 并检查 LOG_ANALYSIS_DIR")
    for name in ("log", ".archive"):
        if not (root / name).is_dir() or (root / name).is_symlink():
            raise ValueError("KIOXIA 实验库目录不完整")
    marker = read_doc(root / ".archive/volume.json")
    uuid = marker.get("linux_uuid")
    if marker.get("label") != "KIOXIA" or not uuid:
        raise ValueError("KIOXIA 归档标记错误")
    if sys.platform.startswith("linux"):
        actual = subprocess.check_output(
            ["findmnt", "-n", "--mountpoint", str(volume), "-o", "LABEL,UUID"], text=True, timeout=5)
        if actual.split() != ["KIOXIA", uuid]:
            raise ValueError("挂载卷名称或 UUID 与 KIOXIA 归档标记不一致")
    elif volume.name != "KIOXIA":
        raise ValueError("未找到 KIOXIA 卷")
    return root.stat().st_dev


def validate_file(item):
    if (not isinstance(item, dict) or not isinstance(item.get("name"), str)
            or not HEX.fullmatch(item.get("sha256", "")) or type(item.get("size")) is not int
            or item["size"] < 0):
        raise ValueError("无效的文件校验信息")


def verified(path, item):
    return path.is_file() and path.stat().st_size == item["size"] and digest(path) == item["sha256"]


class Library:
    def __init__(self, root):
        self.root = root.resolve()
        self.logs = self.root / "log"
        self.meta = self.root / ".archive"
        self.device = require_archive(self.root)

    def space(self, need=0):
        if (self.logs.is_symlink() or self.logs.stat().st_dev != self.device
                or not os.path.ismount(self.root.parent)):
            raise OSError("KIOXIA 已断开，请重新挂载后重试")
        free = shutil.disk_usage(self.logs).free
        if free < need + RESERVE:
            raise OSError("KIOXIA 剩余空间不足")
        return free

    @contextmanager
    def lock(self):
        self.space()
        with child(self.meta, "warehouse-import.lock").open("a") as f:
            try:
                fcntl.flock(f, fcntl.LOCK_EX | fcntl.LOCK_NB)
            except BlockingIOError as exc:
                raise ValueError("另一控制台正在归档") from exc
            yield

    def catalog(self):
        result = {}
        for path in self.logs.glob("20??-??-??/*/manifest.json"):
            run = path.parent.relative_to(self.logs).as_posix()
            if not RUN.fullmatch(run) or path.resolve() != path:
                continue
            try:
                from .legacy import manifest
                doc = manifest(read_doc(path))
                if doc.get("run_id", run) != run:
                    continue
                main = doc.get("bag_reference") or next(
                    (f for f in doc.get("files", []) if isinstance(f, dict)
                     and f.get("name") == run.split("/")[1][7:] + ".bag"), None)
                if (not main or not HEX.fullmatch(main["sha256"]) or run[18:].startswith(("ugv_","car_"))
                        or not isinstance(doc.get("window", {}), dict)
                        or not isinstance(doc.get("pairing", {}), dict)
                        or not isinstance(doc.get("ugv_pairing", {}), dict)):
                    continue
                primary = child(self.logs, main["path"]) if "bag_reference" in doc else child(path.parent, main["name"])
                if primary.is_file() and primary.stat().st_size == main.get("size", primary.stat().st_size):
                    result[run] = doc
            except (ValueError, KeyError, TypeError, OSError, RecursionError):
                continue
        return result

    @contextmanager
    def edit(self, run):
        if not RUN.fullmatch(run):
            raise ValueError("实验 ID 格式异常")
        date.fromisoformat(run[:10])
        self.space()
        target = child(self.logs, run)
        target.parent.mkdir(exist_ok=True)
        # The CLI importer and the web worker must never race on a manifest.
        with child(target.parent, ".import.lock").open("a") as handle:
            try:
                fcntl.flock(handle, fcntl.LOCK_EX | fcntl.LOCK_NB)
            except BlockingIOError as exc:
                raise ValueError("当日实验正在导入，请稍后补取") from exc
            yield Experiment(self, run, target)


class Experiment:
    def __init__(self, library, run, target):
        self.library, self.run, self.target = library, run, target
        self.stage = child(target.parent, "." + target.name + ".import")
        self.manifest = target / "manifest.json"
        if self.manifest.is_symlink() or (target / "manifest.json.tmp").is_symlink():
            raise ValueError("清单路径无效")
        self.doc = read_doc(self.manifest) if self.manifest.exists() else dict(run_id=run, files=[])
        if (self.doc.get("run_id") != run or not isinstance(self.doc.get("files"), list)
                or "bag_reference" in self.doc):
            raise ValueError("已有实验不是可增量写入的清单，已保留原件")
        self.files = {}
        self.pending = {}
        self.missing = set()
        for item in self.doc["files"]:
            validate_file(item)
            name = item["name"]
            if name.casefold() in self.files:
                raise ValueError("已有清单文件重名")
            self.files[name.casefold()] = item
            path = child(target, name)
            if not path.exists():
                self.missing.add(name)
            elif not verified(path, item):
                raise ValueError("归档校验冲突，保留原件 " + name)

    def path(self, name):
        if name in self.pending:
            return child(self.stage, name)
        return child(self.target, name)

    def add(self, item, pull):
        validate_file(item)
        name = item["name"]
        dest = child(self.target, name)
        old = self.files.get(name.casefold())
        if old and any(old[k] != item[k] for k in ("name", "sha256", "size")):
            raise ValueError("原始文件清单冲突 " + name)
        if dest.exists():
            if not old and not verified(dest, item):
                raise ValueError("原始文件冲突，保留原件 " + name)
        else:
            part = child(self.stage, name)
            if not verified(part, item):
                self.library.space(item["size"])
                part.parent.mkdir(parents=True, exist_ok=True)
                pull(item, part)
                if not verified(part, item):
                    raise ValueError("传输 SHA-256 校验失败 " + name)
            self.pending[name] = item
        self.files[name.casefold()] = old or item
        self.missing.discard(name)
        return self.path(name)

    def publish(self):
        if self.missing:
            raise ValueError("原清单仍缺文件 " + "、".join(sorted(self.missing)[:3]))
        self.library.space()
        self.target.mkdir(exist_ok=True)
        for name in self.pending:
            part, final = child(self.stage, name), child(self.target, name)
            final.parent.mkdir(parents=True, exist_ok=True)
            if final.exists():
                raise ValueError("拒绝覆盖已有文件 " + name)
            part.rename(final)
        self.pending.clear()
        self.doc["files"] = list(self.files.values())
        if not self.manifest.exists() or read_doc(self.manifest) != self.doc:
            write_json(self.manifest, self.doc)
        try:
            self.stage.rmdir()
        except OSError:
            pass
        return self.doc
