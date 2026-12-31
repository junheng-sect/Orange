"""Manually initiated, two-pass import. Finish all aircraft bags before touching PX4."""
from collections import Counter, defaultdict
import hashlib
import math
from pathlib import Path, PurePosixPath
import re
import shutil
from tempfile import TemporaryDirectory

from .pairing import bag_window, run_identity, verify_pair, write_json
from .remote import Cancelled
from .storage import child, read_doc, validate_file, verified


def row_for(key, entry, catalog):
    name = PurePosixPath(key).name
    start = entry.get("start_ns", 0)
    run = run_identity(name, entry) if start else ""
    ident = hashlib.sha256(f"{key}\0{start}".encode()).hexdigest()[:32]
    doc = catalog.get(run)
    error = entry.get("error", "")
    row = dict(id=ident, name=name, run=run, size=entry["size"], raw=entry.get("raw", 0),
               state="failed" if error else "pending", bag="待恢复" if error else "已封包",
               note=error, ugv="—", quality="—", ulog="待获取", archived=False)
    if doc:
        summarize(row, doc)
    return row


def summarize(row, doc):
    ugv = doc.get("ugv_pairing") or {}
    paired = doc.get("status") == "paired"
    missing_ugv = ugv.get("expected") and not ugv.get("method")
    notes = doc.get("archive_notes", "")
    row.update(archived=True, bag="已归档", ulog="已配对" if paired else "待补取",
               note=" · ".join(filter(None, (notes, row.get("report_note")))),
               ulog_transport=(doc.get("pairing") or {}).get("transport", "") if paired else "",
               ugv="已配对" if ugv.get("method") else ("待补取" if missing_ugv else "—"),
               quality=doc.get("recording_quality_state", "未提供"),
               state="done" if paired and not missing_ugv and not notes else "partial")


def report_and_summarize(row, exp):
    # 附件已发布且仍持有当日写锁。派生表不进入原始清单，失败也不改变归档或配对状态。
    try:
        from .params import auto_report
        auto_report(exp.target)
    except Exception as exc:
        row["report_note"] = "参数表生成失败，可离线重试 · " + (str(exc)[:140] or type(exc).__name__)
    summarize(row, exp.doc)


def check_ugv(exp, spec, window):
    from rosbags.rosbag1 import Reader
    name = spec["name"]
    meta = read_doc(exp.path(name[:-4] + "_meta.json"))
    offset = meta.get("clock_offset_s")
    if (meta.get("pulled") is not True or meta.get("error") or meta.get("bag_name") != name
            or meta.get("out_dir") != exp.doc["board_task_dir"] or not meta.get("session_id")
            or meta.get("size_bytes") != spec["size"] or meta.get("sha256") != spec["sha256"]
            or type(offset) not in (int, float) or not math.isfinite(offset)):
        raise ValueError("回传信息或原始钟差不完整")
    with Reader(exp.path(name)) as bag:
        start = bag.start_time + round(offset * 1e9)
        end = bag.end_time + round(offset * 1e9)
    ds, de = (start-window["start_ns"])/1e9, (end-window["end_ns"])/1e9
    if max(abs(ds), abs(de)) > 2 or start >= window["end_ns"] or end <= window["start_ns"]:
        raise ValueError("校正时间后与飞机包窗口不符")
    return dict(method="CH6 同目录同序号、回传 SHA-256 和起止钟差", name=name,
                recorder_session=meta["session_id"], board_minus_ugv_offset_s=offset,
                offset_start_s=meta.get("start_clock_offset_s"), offset_end_s=meta.get("end_clock_offset_s"),
                start_delta_vs_aircraft_s=round(ds, 6), end_delta_vs_aircraft_s=round(de, 6),
                source_sha256_matches=True, m65_original_bag=meta.get("remote_bag"))


def enrich(exp, main, details, notes):
    doc, name = exp.doc, main["name"]
    stem = name[:-4]
    prefix = re.sub(r"_\d{6,}$", "", stem)
    for field in ("recording_quality", "experiment_config"):
        filename = f"{stem}.{field}.json"
        if filename.casefold() not in exp.files:
            continue
        data = read_doc(exp.path(filename))
        if (data.get("schema_version") != 1 or data.get("bag_sha256") != main["sha256"]
                or data.get("bag_name") != name or data.get("bag_size") != main["size"]):
            notes.append("快照与主包不符 " + filename)
            continue
        if field == "recording_quality":
            doc["recording_quality_state"] = {"ok": "通过", "bad": "异常", "warn": "有告警"}.get(
                data.get("state"), "未知")
        else:
            for k in ("board_git_commit", "board_git_dirty", "map_id"):
                if data.get(k) is not None:
                    doc.setdefault(k, data[k])
    flight = [f for f in exp.files.values() if re.fullmatch(r"flight_[^/]+\.json", f["name"])]
    mission = doc.setdefault("mission", {})
    mission.setdefault("test", prefix)
    if len(flight) == 1:
        record = read_doc(exp.path(flight[0]["name"]))
        for key in ("test", "parameters", "map_id", "end", "ugv_mode", "follow_profile"):
            if key in record:
                mission.setdefault(key, record[key])
    if details.get("video") and not (doc.get("video") or {}).get("complete"):
        doc["video"] = dict(details["video"])
        if notes:
            doc["video"]["complete"] = False
    if (doc.get("ugv_pairing") or {}).get("method"):
        return
    expected = details.get("expect_ugv")
    if expected is None:
        expected = bool(re.match(r"tether_test[2-7]$|continuous_follow$|inspection_shuttle$", prefix))
    ugv = "ugv_m65_" + stem.rsplit("_", 1)[-1] + ".bag"
    old = ugv.replace('ugv_m65_', 'car_m65_')
    if ugv not in exp.files and old in exp.files:
        ugv = old
    doc["ugv_pairing"] = dict(expected=expected, name=None, present=ugv in exp.files)
    if ugv in exp.files:
        try:
            doc["ugv_pairing"] = check_ugv(exp, exp.files[ugv], doc["window"])
        except Exception as exc:
            notes.append("车包未配对 " + str(exc)[:140])


def checked_match(window, path):
    result = verify_pair(window, path)
    duration = (window["end_ns"] - window["start_ns"]) / 1e9
    if result["matches"] and result["start_delta_s"] < duration and result["end_delta_s"] > -duration:
        return result
    return None


class Batch:
    def __init__(self, library, board, update, check):
        self.lib, self.board, self.update, self.check = library, board, update, check
        self.rows, self.inputs, self.windows = [], {}, {}

    def discover(self, mode, selected):
        self.update(board="连接中", message="正在扫描板端已封包的实验…", free=self.lib.space())
        catalog = self.lib.catalog()
        entries = self.board.scan()
        self.update(board="已连接", progress=5)
        for entry in entries:
            row = row_for(entry["key"], entry, catalog)
            self.inputs[row["id"]] = entry
            self.rows.append(row)
        # A pending ULog can be recovered even if the board copy was already removed.
        seen = {r["run"] for r in self.rows}
        for run, doc in catalog.items():
            if run in seen or "bag_reference" in doc or not (doc.get("window") or {}).get("start_ns"):
                continue
            name = run.split("/")[1][7:] + ".bag"
            main = next(i for i in doc["files"] if isinstance(i, dict) and i.get("name") == name)
            entry = dict(local=True, size=main["size"], start_ns=doc["window"]["start_ns"])
            row = row_for("local/" + name, entry, catalog)
            if row["run"] == run:
                self.inputs[row["id"]] = entry
                self.rows.append(row)
        self.rows.sort(key=lambda r: r["run"], reverse=True)
        if mode == "history":
            return
        if mode == "retry":
            self.rows = [r for r in self.rows if r["id"] == selected]
            if not self.rows:
                raise ValueError("原录包已变更或不可用，请重新扫描历史实验")
            return
        # Snapshot the pre-existing backlog once. Later batches use identities, not a
        # moving date watermark, so a failed, late or out-of-order trip cannot be lost.
        path = child(self.lib.meta, "warehouse-batches.json")
        if path.exists():
            state = read_doc(path)
        else:
            last = max((d.get("window", {}).get("start_ns", 0) for d in catalog.values()
                        if d.get("status") == "paired" and isinstance(d.get("window"), dict)), default=0)
            ignored = [r["id"] for r in self.rows if 0 < self.inputs[r["id"]]["start_ns"] < last]
            state = dict(backlog=ignored, pending=[])
        ignored = set(state["backlog"])
        pending = set(state["pending"])
        self.rows = [r for r in self.rows if r["id"] in pending or (
            r["id"] not in ignored and not r["archived"] and not self.inputs[r["id"]].get("local"))]
        self.state_path, self.state = path, state
        self.state["pending"] = sorted(pending | {r["id"] for r in self.rows})
        self.save()

    def save(self):
        if hasattr(self, "state"):
            self.lib.space()
            child(self.lib.meta, self.state_path.name + ".tmp")
            write_json(self.state_path, self.state)

    def changed(self, **values):
        self.update(rows=[r.copy() for r in self.rows], **values)

    def aircraft(self, row, raw):
        entry = self.inputs[row["id"]]
        if entry.get("error"):
            raise ValueError(entry["error"])
        if entry.get("local"):
            with self.lib.edit(row["run"]) as exp:
                if exp.missing:
                    raise ValueError("原归档缺少文件，板端已无主包")
                report_and_summarize(row, exp)
                if exp.doc.get("status") != "paired":
                    self.windows[row["id"]] = bag_window(exp.path(row["name"]))
                return
        details = self.board.describe(entry["key"], raw)
        main, *attachments = details["files"]
        validate_file(main)
        source = PurePosixPath(details["home"]) / "test_data" / entry["key"]
        if (main["name"] != row["name"] or main["size"] != row["size"]
                or main["source"] != str(source) or details["board_task_dir"] != str(source.parent)):
            raise ValueError("板端录包已变化，请重新扫描")
        notes = list(details["notes"])
        with self.lib.edit(row["run"]) as exp:
            doc = exp.doc
            if doc.get("board_task_dir", str(source.parent)) != str(source.parent):
                raise ValueError("本地实验 ID 对应另一个任务目录")
            bag = exp.add(main, self.board.fetch)
            window = bag_window(bag)
            if run_identity(bag, window) != row["run"] or window["start_ns"] != entry["start_ns"]:
                raise ValueError("主包时间与索引不符")
            doc.setdefault("window", window)
            doc.setdefault("naming_basis", "bag_start_Asia/Shanghai")
            doc.setdefault("board_task_dir", str(source.parent))
            doc.setdefault("status", "pending_ulog")
            doc.setdefault("pairing", dict(matches=False, ulog=None))
            # Publish the verified aircraft file first. A missing optional attachment
            # or a power cut during a large raw transfer cannot hide the bag.
            if not exp.missing:
                exp.publish()
                row.update(archived=True, bag="已归档")
                self.changed()
            logs = [i for i in attachments if i["name"].endswith(".ulg")]
            for item in attachments:
                self.check()
                if item in logs:
                    continue
                try:
                    exp.add(item, self.board.fetch)
                except (OSError, ValueError) as exc:
                    notes.append(f"{item['name']} 待补 {str(exc)[:100]}")
            enrich(exp, main, details, notes)
            if doc["status"] != "paired":
                if len(logs) == 1:
                    try:
                        item = logs[0]
                        validate_file(item)
                        self.lib.space(item["size"])
                        with TemporaryDirectory(dir=self.lib.meta, prefix="index-") as tmp:
                            candidate = Path(tmp) / "candidate.ulg"
                            self.board.fetch(item, candidate)
                            if not verified(candidate, item):
                                raise ValueError("板端 ULog 文件校验失败")
                            match = checked_match(window, candidate)
                            if match:
                                exp.add(item, lambda _, dest: shutil.copyfile(candidate, dest))
                                doc.update(status="paired", pairing=dict(
                                    match, ulog=item["name"], transport="board_copy"))
                            else:
                                notes.append("板端已有 ULog 时间不符")
                    except Exception as exc:
                        if isinstance(exc, Cancelled):
                            raise
                        notes.append("板端 ULog 校验失败 " + str(exc)[:100])
                elif len(logs) > 1:
                    notes.append("板端 ULog 候选不唯一")
                if doc["status"] != "paired" and len(logs) <= 1:
                    self.windows[row["id"]] = window
            if notes:
                doc["archive_notes"] = " · ".join(dict.fromkeys(notes))[:460]
            else:
                doc.pop("archive_notes", None)
            exp.publish()
            report_and_summarize(row, exp)

    def match(self, path, rows):
        found = []
        for row in rows:
            try:
                pair = checked_match(self.windows[row["id"]], path)
            except Exception as exc:
                raise ValueError("ULog 不可解析 " + str(exc)[:100]) from exc
            if pair:
                found.append((row, pair))
        return found

    def publish_ulog(self, row, item, file, pair):
        with self.lib.edit(row["run"]) as exp:
            if exp.doc["status"] != "paired":
                crc = item["crc32"]
                exp.add({k: v for k, v in item.items() if k not in ("crc32", "transport")},
                        lambda _, dest: shutil.copyfile(file, dest))
                exp.doc.update(status="paired", pairing=dict(
                    pair, ulog=item["name"], transport=item["transport"], device_crc32=crc, local_crc32=crc,
                    device_size_bytes=item["size"], crc32_method="PX4 MAVFTP"))
                exp.publish()
            summarize(row, exp.doc)

    def px4(self):
        waiting = []
        for row in self.rows:
            window = self.windows.get(row["id"])
            if not window:
                continue
            if window.get("offset_ns") is None:
                row["ulog"] = "缺少可信 TIMESYNC"
            else:
                waiting.append(row)
        if not waiting:
            self.changed(px4="无需传输")
            return
        self.changed(px4="连接中", message="正在读取飞控历史日志目录…", done=0, total=0)
        starts = {r["id"]: self.windows[r["id"]]["start_ns"] for r in waiting}
        # Do not publish a candidate until *all* alternatives for that trip have
        # arrived. A broken connection should only affect the remaining trips.
        todo, matches, identified = {}, defaultdict(list), set()
        with TemporaryDirectory(dir=self.lib.meta, prefix="ulog-") as temporary:
            for spec, path in self.board.ulogs(sorted(set(starts.values())), Path(temporary), self.lib.space):
                self.check()
                if path is None:
                    todo = {r["id"]: {f["path"] for f in spec if starts[r["id"]] in f["start_ns"]}
                            for r in waiting}
                    for r in waiting:
                        r["ulog"] = "正在获取" if todo[r["id"]] else "无候选"
                    self.changed()
                    continue
                remote = spec["source"][4:]
                related = [r for r in waiting if remote in todo[r["id"]]]
                try:
                    found = self.match(path, related)
                except ValueError as exc:
                    for r in related:
                        r["ulog"] = "需核验"
                        r["note"] = (r["note"] + " · " + str(exc)[:250]).strip(" ·")
                    continue
                for row, pair in found:
                    matches[row["id"]].append((spec, path, pair, len(found)))
                for row in related:
                    rid = row["id"]
                    todo[rid].remove(remote)
                    if todo[rid]:
                        continue
                    options = matches[rid]
                    if not options:
                        row["ulog"] = "时间窗不符"
                    elif len(options) != 1 or options[0][3] != 1 or options[0][0]["sha256"] in identified:
                        row["ulog"] = "候选不唯一"
                    else:
                        item, file, pair, _ = options[0]
                        try:
                            self.publish_ulog(row, item, file, pair)
                            identified.add(item["sha256"])
                        except ValueError as exc:
                            row.update(state="partial", ulog="需核验",
                                       note=(row["note"] + " · " + str(exc)[:250]).strip(" ·"))
                    self.changed(progress=55 + 43 * sum(not v for v in todo.values()) / len(todo))
        self.changed(px4="已检查")

    def run(self, mode, selected="", raw=False):
        self.discover(mode, selected)
        self.changed()
        if mode == "history":
            return "done", f"找到 {len(self.rows)} 趟实验，可按日期和任务补取"
        if not self.rows:
            return "done", "没有新增实验，旧实验可从历史列表补取"
        for i, row in enumerate(self.rows):
            self.check()
            row["state"] = "working"
            self.changed(message=f"核对第 {i+1}/{len(self.rows)} 趟 · {row['name']}",
                         progress=5 + 50 * i / len(self.rows), done=0, total=0)
            try:
                self.aircraft(row, raw)
                if row["state"] == "working":
                    row["state"] = "partial" if row["id"] in self.windows else "done"
            except Cancelled:
                raise
            except Exception as exc:
                self.windows.pop(row["id"], None)
                row.update(state="failed", note=str(exc)[:250])
            self.changed()
        self.check()
        try:
            self.px4()
        except Cancelled:
            raise
        except Exception as exc:
            self.update(px4="待补取")
            for row in self.rows:
                if row["id"] in self.windows and row["state"] != "done":
                    row["note"] = (row["note"] + " · " + str(exc)[:200]).strip(" ·")
        self.check()
        for row in self.rows:
            if row["ulog"] == "正在获取":
                row["ulog"] = "待补取"
            if hasattr(self, "state") and row["state"] != "failed":
                self.state["pending"].remove(row["id"])
        self.save()
        self.changed(free=self.lib.space(), done=0, total=0)
        counts = Counter(r["state"] for r in self.rows)
        state = "done" if counts["done"] == len(self.rows) else "partial" if any(
            r["archived"] for r in self.rows) else "failed"
        return state, f"完整 {counts['done']} 趟 · 待补取 {counts['partial']} 趟 · 失败 {counts['failed']} 趟"
