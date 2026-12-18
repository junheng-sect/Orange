"""Read indoor scan records on the board. Also runs over SSH without a board install."""
import csv
from decimal import Decimal, InvalidOperation
from functools import lru_cache
import json
import os
from pathlib import Path
import re
import select
import sys

RUN_ID = re.compile(
    r"[0-9]{8}_[0-9]{6}_(?P<task>test_indoor[456]|mission_[a-z][a-z0-9_]{0,47}|(?P<tether>tether_test[47]))"
    r"(?(tether)_[A-Za-z0-9_]{6,8}|(?:-[A-Za-z0-9_-]+)?)"
)
UAV_ID = re.compile(r"([0-9]{8}_[0-9]{6})_uav_scan")
TERMINAL = {"SUCCEEDED", "ABORTED", "INTERRUPTED"}


def load_file(path):
    stat = path.stat()
    return parse_file(path, stat.st_ino, stat.st_size, stat.st_mtime_ns)


@lru_cache(maxsize=96)
def parse_file(path, inode, size, mtime):
    with path.open(encoding="utf-8", newline="") as stream:
        if path.suffix == ".csv":
            return list(csv.DictReader(stream))
        if path.suffix == ".yaml":
            try:
                import yaml
            except ImportError as error:
                raise ValueError("无法读取相机帧元数据") from error
            try:
                return yaml.safe_load(stream)
            except yaml.YAMLError as error:
                raise ValueError("相机帧元数据尚不完整") from error
        if path.suffix == ".log":
            # A run can finish its preflight before it creates a goal file.
            return any("全部记录：" in line or re.search(r"tether_test[47] 地面终止：", line) for line in stream)
        return json.load(stream)


def run_ids(root):
    legacy = [p.name for p in root.glob('*') if RUN_ID.fullmatch(p.name)
              and not p.is_symlink() and p.is_dir()]
    scans = root.parent/'uav_scan'
    current = [p.name+'_uav_scan' for p in scans.glob('*') if UAV_ID.fullmatch(p.name+'_uav_scan')
               and not p.is_symlink() and p.is_dir()] if not scans.is_symlink() else []
    return sorted(legacy + current, reverse=True)


def frame_number(folder, scan):
    """Both QR text and the producing frame's timestamp must match uniquely."""
    if not scan.get("frame_ns") or not scan.get("session_dir"):
        return None
    # Resolve the run prefix once (e.g. /var -> /private/var on macOS).
    # Keep the expected paths below it literal when checking linked files.
    barcode = folder.resolve() / "barcode"
    session = barcode / Path(scan["session_dir"]).name
    attempts = session / "attempts.csv"
    if not attempts.is_file() or attempts.resolve().parent.parent != barcode:
        return None
    matches = []
    for row in load_file(attempts):
        if row.get("result") != "ok" or row.get("codes") != "QRCode:" + scan["qr"]:
            continue
        try:
            index = int(row["result_frame"])
            if not 0 <= index < int(row["frames"]):
                continue
            stamp = row["stamp"]
            if index:
                attempt = row["dir"]
                if not attempt or Path(attempt).name != attempt:
                    continue
                meta = session / attempt / "meta.yaml"
                if meta.resolve().parent.parent != session:
                    continue
                retry = next(r for r in load_file(meta)["retries"] if r["index"] == index)
                stamp = retry["stamp"]
            # Camera diagnostics round seconds to six decimal places.
            delta_ns = Decimal(str(stamp)) * 10**9 - scan["frame_ns"]
            if abs(delta_ns) <= 1000:
                matches.append(index + 1)
        except (OSError, KeyError, StopIteration, TypeError, ValueError, InvalidOperation):
            continue
    return matches[0] if len(matches) == 1 else None


def scan_rows(folder, goal, end):
    batches = goal.get("batches", [])
    rows = {}
    scans = {(s["observation"], s.get("family", "tag36h11"), s["id"]): s
             for s in goal.get("scans", [])}

    def add(name, item, scan=None):
        key = (item.get("family", "tag36h11"), item["id"])
        state = item.get("status")
        if not scan and (state == "already_attempted" or
                         (key in rows and rows[key]["status"] not in ("skipped", "unattempted"))):
            return
        frame = None
        if scan:
            state = scan["status"]
            if state == "success":
                frame = frame_number(folder, scan)
            elif state == "running" and end in TERMINAL:
                state = "aborted"
        elif state != "skipped":
            state = "unattempted"
        source = scan or item
        # A skipped tag can be planned again at a subsequent observation point.
        rows.pop(key, None)
        rows[key] = dict(observation=name, tag=key[1], status=state, qr=source.get("qr"),
                         reason=source.get("reason"), frame=frame)
        if scan and scan.get("attempts"):
            rows[key]["attempts"] = len(scan["attempts"])

    for batch in batches:
        obs, name = batch["observation"], batch["name"]
        candidates = {c["id"]: c for c in batch.get("candidates", [])}
        for item in batch.get("observations", []):
            candidates.setdefault(item["id"], item)
        for tag in dict.fromkeys([*batch.get("order", []), *candidates]):
            item = candidates.get(tag, {"id": tag})
            scan = scans.pop((obs, item.get("family", "tag36h11"), tag), None)
            add(name, item, scan)
    for (obs, _, _), scan in scans.items():
        name = next((b["name"] for b in batches if b["observation"] == obs), str(obs))
        add(name, scan, scan)
    return list(rows.values())


def mission_detail(folder):
    source = folder
    if not (source / "mission_state.json").is_file():
        marker = folder / ".inspection_live"
        if marker.is_file() and not marker.is_symlink():
            live = Path(marker.read_text().strip()).resolve()
            if (live.name == "task" and live.parent.parent == Path("/dev/shm")
                    and live.parent.name.startswith("nav_test_logs.") and live.is_dir()
                    and live.stat().st_uid == os.getuid()):
                source = live
    state, scans = (load_file(source / name) for name in ("mission_state.json", "scan_results.json"))
    if any(r.get("version") != 1 or r.get("run_id") != folder.name for r in (state, scans)):
        raise ValueError("任务记录版本或运行 ID 不匹配")
    rows = scan_rows(folder, scans, state["end"])
    return dict(id=folder.name, state=state["end"], reason=state.get("reason"), rows=rows,
                discovered=scans["tag_counts"].get("discovered", len(rows)),
                success=sum(row["status"] == "success" for row in rows),
                failed=sum(row["status"] == "failed" for row in rows))


def uav_detail(folder, run_id):
    if folder.is_symlink() or folder.parent.is_symlink() or not folder.is_dir():
        raise FileNotFoundError(run_id)
    path = folder/'scan_result.json'
    if path.is_symlink():
        raise ValueError('无效的读码记录')
    scans = load_file(path) if path.exists() else []
    diagnostics = []
    for csv_path in folder.glob('*/attempts.csv'):
        if not csv_path.is_symlink() and not csv_path.parent.is_symlink():
            diagnostics.extend(load_file(csv_path))
    rows, missing = [], []
    for scan in scans:
        if 'tag' not in scan:
            missing.append(dict(name=scan.get('point'), reason=scan.get('error')))
            continue
        code, frame = scan.get('code'), None
        matched = [r for r in diagnostics if r.get('result') == 'ok' and r.get('codes') == 'QRCode:'+str(code)]
        if code and len(matched) == 1:
            try:
                i = int(matched[0]['result_frame'])
                if 0 <= i < int(matched[0]['frames']):
                    frame = i+1
            except (KeyError, ValueError, TypeError):
                pass
        rows.append(dict(observation=scan['point'], tag=scan['tag'], qr=code, frame=frame,
                         status='success' if code else 'failed', reason=scan.get('error')))
    ok = sum(r['status']=='success' for r in rows)
    return dict(id=run_id, state='扫码记录' if scans else 'WAITING', rows=rows, discovered=len(rows),
                success=ok, failed=len(rows)-ok, missingObservations=missing)


def run_detail(root, run_id):
    uav = UAV_ID.fullmatch(run_id)
    if uav:
        return uav_detail(root.parent/'uav_scan'/uav[1], run_id)
    match = RUN_ID.fullmatch(run_id)
    if match is None:
        raise ValueError("无效实验")
    folder = root / run_id
    if folder.is_symlink() or not folder.is_dir():
        raise FileNotFoundError(run_id)
    task = match["task"]
    if task.startswith("mission_"):
        return mission_detail(folder)
    goals = sorted(folder.glob("goal_" + task + "_*.json"))
    flights = sorted(folder.glob("flight_" + task + "_*.json"))
    flight = load_file(flights[-1]) if flights else {}
    if flight.get("goal_record"):
        goal_path = folder / Path(flight["goal_record"]).name
    else:
        goal_path = goals[-1] if goals else None
    goal = load_file(goal_path) if goal_path and goal_path.is_file() else {}
    end = flight.get("end") or goal.get("end") or "WAITING"
    log = folder / "nav_test.log"
    if end not in TERMINAL and log.is_file() and load_file(log):
        end = "INTERRUPTED" if goal or flight else "NO_RECORD"
    rows = scan_rows(folder, goal, end)
    counts = goal.get("tag_counts", {})
    quality = {}
    if task == "tether_test7":
        quality['missingObservations'] = [dict(name=b['name'], reason=b.get('reason'))
                                          for b in goal.get('batches', []) if b.get('status') == 'failed']
    return dict(id=run_id, state=end, reason=flight.get("reason") or goal.get("reason"), **quality,
                discovered=counts.get("discovered", len(rows)),
                success=counts.get("read_ok", sum(r["status"] == "success" for r in rows)),
                failed=sum(r["status"] == "failed" for r in rows), rows=rows)


def main():
    root = Path.home() / "test_data/nav_test"
    # Release the remote interpreter when all visible viewers stop polling.
    while select.select([sys.stdin], [], [], 20)[0]:
        line = sys.stdin.readline()
        if not line:
            break
        key = line.rstrip("\n")
        try:
            value = run_detail(root, key) if key else run_ids(root)
            reply = dict(data=value)
        except FileNotFoundError:
            reply = dict(error="实验记录不存在")
        except (OSError, ValueError, TypeError, KeyError, csv.Error):
            reply = dict(error="实验记录暂时无法读取")
        print(json.dumps(reply, ensure_ascii=True, separators=(",", ":")), flush=True)


if __name__ == "__main__":
    main()
