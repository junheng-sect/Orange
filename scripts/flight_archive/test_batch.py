"""端到端离线回归。只用临时卷、模拟板端及合成的 ROS1 bag 和 PX4 ULog。"""
from datetime import datetime, timezone
import json
from pathlib import Path
import shutil
import struct
import sys
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest
from unittest.mock import patch
import zlib

from rosbags.rosbag1 import Writer

if not __package__:
    sys.path.insert(0, str(Path(__file__).resolve().parents[2]))

from scripts.flight_archive import board_scan, storage
from scripts.flight_archive.batch import Batch
from scripts.flight_archive.pairing import TIMESYNC, describe, run_identity
from scripts.flight_archive.remote import Cancelled


NS = 1_000_000_000
# 北京时间 12 月 12 日零点。两趟文件可同名，PX4 日志仍是同一 UTC 日。
MIDNIGHT = int(datetime(2026, 12, 11, 16, tzinfo=timezone.utc).timestamp()) * NS
OFFSET = MIDNIGHT - 500 * NS


def write_bag(path, start, sync=True):
    path.parent.mkdir(parents=True, exist_ok=True)
    with Writer(path) as writer:
        conn = writer.add_connection(
            TIMESYNC if sync else "/other", "mavros_msgs/msg/TimesyncStatus",
            msgdef="int64 remote_timestamp_ns\nint64 estimated_offset_ns\n", md5sum="1" * 32)
        for t in range(start, start + 4 * NS, NS):
            writer.write(conn, t, struct.pack("<qq", t - OFFSET, OFFSET))
    return path


def ulog(start):
    """最小 ULog 文件，用真实的 pyulog 和 verify_pair 判定起止窗口。"""
    def record(kind, payload):
        return struct.pack("<HB", len(payload), ord(kind)) + payload

    boot = (start - OFFSET) // 1000
    return (b"ULog\x01\x12\x35\x01" + struct.pack("<Q", boot)
            + record("F", b"fixture:uint64_t timestamp;uint8_t value;")
            + record("A", struct.pack("<BH", 0, 0) + b"fixture")
            + record("D", struct.pack("<HQB", 0, boot, 1))
            + record("D", struct.pack("<HQB", 0, boot + 3_000_000, 2)))


class Board:
    """沿用板端索引扫描。用本地复制代替 SSH，用候选清单和传输事件代替 MAVFTP。"""
    def __init__(self, root):
        self.root = root
        root.mkdir(parents=True)
        self.logs, self.calls = {}, []
        self.before_fetch = self.before_px4 = lambda *args: None

    def scan(self):
        return board_scan.handle(dict(op="scan"), self.root)["rows"]

    def describe(self, key, raw):
        return board_scan.handle(dict(op="describe", key=key, raw=raw), self.root)

    def fetch(self, item, part):
        self.calls.append(item["name"])
        self.before_fetch(item, part)
        shutil.copyfile(item["source"], part)

    def ulogs(self, starts, folder, space):
        self.calls.append("PX4")
        self.before_px4()
        candidates, contents = [], {}
        for stamp, data in self.logs.items():
            matched = [t for t in starts if abs(t - stamp) <= 5 * NS]
            if matched:
                path = datetime.fromtimestamp(stamp // NS, timezone.utc).strftime(
                    "/fs/microsd/log/%Y-%m-%d/%H_%M_%S.ulg")
                size = len(data) if isinstance(data, bytes) else 123
                candidates.append(dict(path=path, size=size, start_ns=matched))
                contents[path] = data
        yield candidates, None
        for row in candidates:
            path = row["path"]
            data = contents[path]
            if isinstance(data, Exception):
                raise data
            space(len(data))
            temp = folder / Path(path).name
            temp.write_bytes(data)
            spec = describe(temp)
            spec.update(source="PX4:" + path, transport="usb",
                        crc32="%08x" % (zlib.crc32(data, 0xffffffff) ^ 0xffffffff))
            yield spec, temp


class BatchTest(unittest.TestCase):
    def setUp(self):
        temp = TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        base = Path(temp.name).resolve()
        self.board = Board(base / "board/test_data")
        self.root = base / "KIOXIA/Log analysis"
        (self.root / "log").mkdir(parents=True)
        (self.root / ".archive").mkdir()
        (self.root / ".archive/volume.json").write_text('{"label":"KIOXIA","linux_uuid":"test"}')
        mounted = patch.object(storage.os.path, "ismount", return_value=True)
        findmnt = patch.object(storage.subprocess, "check_output", return_value="KIOXIA test\n")
        self.mounted = mounted.start()
        self.addCleanup(mounted.stop)
        self.findmnt = findmnt.start()
        self.addCleanup(findmnt.stop)
        self.lib = storage.Library(self.root)

    def trip(self, stamp=MIDNIGHT, name="task_000001.bag", sync=True):
        bag = write_bag(self.board.root / "nav_test" / str(stamp) / name, stamp, sync)
        return bag, self.lib.logs / run_identity(name, {"start_ns": stamp})

    def batch(self, mode="start", selected="", raw=False):
        worker = Batch(self.lib, self.board, lambda **kw: None, lambda: None)
        with self.lib.lock():
            state, _ = worker.run(mode, selected, raw)
        return state, worker.rows

    @staticmethod
    def doc(folder):
        return storage.read_doc(folder / "manifest.json")

    def test_multiday_same_name_all_aircraft_before_px4_and_idempotent(self):
        early = MIDNIGHT - 30 * NS
        flights = [self.trip(early), self.trip()]
        self.board.logs = {t: ulog(t) for t in (early, MIDNIGHT)}
        before = []
        self.board.before_px4 = lambda: before.extend(self.doc(folder)["status"] for _, folder in flights)
        state, rows = self.batch()
        self.assertEqual((state, len(rows)), ("done", 2))
        self.assertEqual(before, ["pending_ulog", "pending_ulog"])
        self.assertEqual([r["run"][:10] for r in rows], ["2026-12-12", "2026-12-11"])
        for bag, folder in flights:
            doc = self.doc(folder)
            self.assertEqual(doc["status"], "paired")
            self.assertTrue(doc["pairing"]["matches"])
            self.assertEqual(doc["pairing"]["transport"], "usb")
            self.assertEqual(doc["pairing"]["device_crc32"], doc["pairing"]["local_crc32"])
            self.assertEqual(doc["window"]["offset_ns"], OFFSET)
            self.assertEqual((folder / bag.name).read_bytes(), bag.read_bytes())
            self.assertTrue(all(storage.verified(folder / i["name"], i) for i in doc["files"]))
        self.board.calls.clear()
        self.assertEqual(self.batch(), ("done", []))
        self.assertEqual(self.board.calls, [])
        self.assertEqual([r["ulog_transport"] for r in self.batch("history")[1]], ["usb", "usb"])

    def test_history_then_retry_does_not_persist_a_moving_date_cutoff(self):
        self.trip()
        self.board.logs[MIDNIGHT] = ulog(MIDNIGHT)
        _, rows = self.batch("history")
        self.assertFalse(self.board.calls)
        self.assertFalse(self.lib.catalog())
        self.assertEqual(self.batch("retry", rows[0]["id"])[0], "done")
        _, old = self.trip(MIDNIGHT - 100 * NS)
        self.assertEqual(self.batch(), ("done", []))
        late = MIDNIGHT - 150 * NS
        self.trip(late)
        self.board.logs[late] = ulog(late)
        state, rows = self.batch()
        self.assertEqual((state, len(rows)), ("done", 1))
        self.assertFalse(old.exists())
        self.assertEqual(len(self.batch("history")[1]), 3)

    @patch("scripts.flight_archive.params.auto_report")
    def test_parameter_report_after_attachments_and_on_explicit_retries(self, report):
        bag, folder = self.trip(name="uav_mn_four_000001.bag")
        attachment = bag.parent / "nav_test.log"
        attachment.write_bytes(b"mission")
        seen = []

        def inspect(target):
            seen.append((target, [item["name"] for item in self.doc(target)["files"]],
                         (target / attachment.name).read_bytes()))

        report.side_effect = inspect
        _, rows = self.batch()
        self.assertEqual(seen, [(folder, [bag.name, attachment.name], b"mission")])
        manifest = (folder / "manifest.json").read_bytes()
        self.batch("history")
        self.batch()
        self.assertEqual(report.call_count, 1)
        self.batch("retry", rows[0]["id"])
        bag.unlink()
        _, history = self.batch("history")
        self.batch("retry", history[0]["id"])
        self.assertEqual(seen, [seen[0]] * 3)
        self.assertEqual((folder / "manifest.json").read_bytes(), manifest)

    @patch("scripts.flight_archive.params.auto_report", side_effect=OSError("测试写盘异常"))
    def test_report_failure_does_not_change_archive_or_ulog_status(self, report):
        _, folder = self.trip(name="uav_mn_four_000001.bag")
        self.board.logs[MIDNIGHT] = ulog(MIDNIGHT)
        state, rows = self.batch()
        report.assert_called_once_with(folder)
        self.assertEqual((state, rows[0]["state"], rows[0]["ulog"]), ("done", "done", "已配对"))
        self.assertIn("参数表生成失败", rows[0]["note"])
        self.assertIn("测试写盘异常", rows[0]["note"])
        self.assertNotIn("archive_notes", self.doc(folder))

    def test_partial_inspection_generates_report_outside_manifest(self):
        bag, folder = self.trip(name="uav_mn_four_000001.bag", sync=False)
        _, other = self.trip(MIDNIGHT - 100 * NS, sync=False)
        self.assertEqual(self.batch()[0], "partial")
        self.assertTrue((folder / "参数表.md").is_file())
        self.assertEqual([item["name"] for item in self.doc(folder)["files"]], [bag.name])
        self.assertFalse((other / "参数表.md").exists())

    def test_ambiguous_or_interrupted_alternatives_never_guess(self):
        _, folder = self.trip()
        self.board.logs[MIDNIGHT] = ulog(MIDNIGHT)
        for other in (ulog(MIDNIGHT + NS), OSError("连接中断"), b"bad"):
            with self.subTest(other=type(other).__name__):
                self.board.logs[MIDNIGHT + NS] = other
                _, history = self.batch("history")
                state, rows = self.batch("retry", history[0]["id"])
                self.assertEqual(state, "partial")
                self.assertEqual(self.doc(folder)["status"], "pending_ulog")
                self.assertFalse(list(folder.glob("*.ulg")))
                self.assertNotEqual(rows[0]["ulog"], "已配对")
        self.board.logs[MIDNIGHT + NS] = ulog(MIDNIGHT + 12 * NS)
        self.assertEqual(self.batch("retry", history[0]["id"])[0], "done")
        self.assertEqual(self.doc(folder)["pairing"]["ulog"], "16_00_00.ulg")

    def test_one_log_matching_two_bags_is_not_reused(self):
        self.trip()
        self.trip(MIDNIGHT + NS)
        self.board.logs[MIDNIGHT] = ulog(MIDNIGHT)
        state, rows = self.batch()
        self.assertEqual((state, len(rows)), ("partial", 2))
        self.assertTrue(all(r["ulog"] == "候选不唯一" for r in rows))
        self.assertFalse(list(self.lib.logs.rglob("*.ulg")))

    def test_mapping_raw_bag_only_added_on_explicit_retry(self):
        mapping = self.board.root / "mapping"
        rc = write_bag(mapping / "indoor_fly_rc_000001.bag", MIDNIGHT)
        raw = write_bag(mapping / "indoor_fly_raw_000001.bag", MIDNIGHT)
        self.board.logs[MIDNIGHT] = ulog(MIDNIGHT)
        state, rows = self.batch()
        self.assertEqual((state, len(rows)), ("done", 1))
        folder = self.lib.logs / rows[0]["run"]
        self.assertEqual(self.board.calls, [rc.name, "PX4"])
        self.assertFalse((folder / "raw").exists())
        self.board.calls.clear()
        self.assertEqual(self.batch("retry", rows[0]["id"], raw=True)[0], "done")
        self.assertEqual(self.board.calls, ["raw/" + raw.name])
        self.assertEqual((folder / "raw" / raw.name).read_bytes(), raw.read_bytes())

    def test_truncated_bag_and_no_timesync_do_not_block_main_archive(self):
        bag, folder = self.trip(sync=False)
        (bag.parent / "broken_000002.bag").write_bytes(b"not sealed")
        state, rows = self.batch()
        self.assertEqual(state, "partial")
        self.assertCountEqual([r["state"] for r in rows], ["partial", "failed"])
        self.assertIn("TIMESYNC", next(r for r in rows if r["name"] == bag.name)["ulog"])
        self.assertEqual(self.board.calls, [bag.name])
        self.assertEqual(self.doc(folder)["status"], "pending_ulog")

    def test_recover_missing_ulog_from_local_bag_after_board_removal(self):
        bag, folder = self.trip()
        self.assertEqual(self.batch()[0], "partial")
        bag.unlink()
        self.board.calls.clear()
        _, history = self.batch("history")
        self.board.logs[MIDNIGHT] = ulog(MIDNIGHT)
        self.assertEqual(self.batch("retry", history[0]["id"])[0], "done")
        self.assertEqual(self.board.calls, ["PX4"])
        self.assertEqual(self.doc(folder)["status"], "paired")

    def test_existing_board_export_and_recording_sidecars_do_not_need_live_px4(self):
        bag, folder = self.trip()
        item = describe(bag)
        record = dict(schema_version=1, bag_name=bag.name, bag_size=item["size"], bag_sha256=item["sha256"])
        bag.with_suffix(".recording_quality.json").write_text(json.dumps(dict(record, state="warn", topics=[])))
        bag.with_suffix(".experiment_config.json").write_text(json.dumps(dict(
            record, parameters={}, board_git_commit="archived", board_git_dirty=True)))
        run = folder.relative_to(self.lib.logs).as_posix()
        export = self.board.root / "ulog_exports/runs" / run
        export.mkdir(parents=True)
        log = export / "saved.ulg"
        log.write_bytes(ulog(MIDNIGHT))
        (export / "manifest.json").write_text(json.dumps(dict(run_id=run, files=[item, describe(log)])))
        state, rows = self.batch()
        self.assertEqual((state, rows[0]["quality"]), ("done", "有告警"))
        self.assertNotIn("PX4", self.board.calls)
        self.assertEqual(self.doc(folder)["board_git_commit"], "archived")
        self.assertEqual(self.doc(folder)["pairing"]["ulog"], log.name)
        self.assertEqual(rows[0]["ulog_transport"], "board_copy")

    def test_missing_required_ugv_stays_partial_until_recovered(self):
        bag, folder = self.trip(name="tether_test5_000001.bag")
        self.board.logs[MIDNIGHT] = ulog(MIDNIGHT)
        state, rows = self.batch()
        self.assertEqual(state, "partial")
        with patch.object(self.board, "scan", return_value=[]):
            _, local = self.batch("history")
            self.assertEqual(self.batch("retry", local[0]["id"])[0], "partial")
        ugv = write_bag(bag.parent / "ugv_m65_000001.bag", MIDNIGHT - 2 * NS)
        meta = dict(session_id="trip", clock_offset_s=2, bag_name=ugv.name, size_bytes=ugv.stat().st_size,
                    sha256=describe(ugv)["sha256"], pulled=True, out_dir=str(ugv.parent))
        ugv.with_name(ugv.stem + "_meta.json").write_text(json.dumps(meta))
        self.board.calls.clear()
        self.assertEqual(self.batch("retry", rows[0]["id"])[0], "done")
        self.assertNotIn("PX4", self.board.calls)
        self.assertEqual(self.doc(folder)["ugv_pairing"]["start_delta_vs_aircraft_s"], 0)

    def test_cancel_after_main_commit_and_retry_without_recopying(self):
        bag, folder = self.trip()
        attachment = bag.parent / "nav_test.log"
        attachment.write_bytes(b"mission")
        self.board.logs[MIDNIGHT] = ulog(MIDNIGHT)

        def cancel(item, part):
            if item["name"] == attachment.name:
                self.assertEqual(self.doc(folder)["status"], "pending_ulog")
                part.write_bytes(b"partial")
                raise Cancelled()

        self.board.before_fetch = cancel
        with self.assertRaises(Cancelled):
            self.batch()
        self.assertFalse((folder / attachment.name).exists())
        self.assertEqual([i["name"] for i in self.doc(folder)["files"]], [bag.name])
        self.board.before_fetch = lambda *args: None
        self.assertEqual(self.batch()[0], "done")
        self.assertEqual(self.board.calls.count(bag.name), 1)
        self.assertEqual((folder / attachment.name).read_bytes(), b"mission")

    def test_px4_cancel_preserves_completed_flight_and_retry(self):
        later = MIDNIGHT + 60 * NS
        _, first = self.trip()
        _, second = self.trip(later)
        self.board.logs = {MIDNIGHT: ulog(MIDNIGHT), later: Cancelled()}
        with self.assertRaises(Cancelled):
            self.batch()
        self.assertEqual(self.doc(first)["status"], "paired")
        self.assertEqual(self.doc(second)["status"], "pending_ulog")
        self.assertFalse(list(self.lib.meta.glob("ulog-*")))
        self.board.logs = {later: ulog(later)}
        self.assertEqual(self.batch()[0], "done")
        self.assertEqual(self.doc(second)["status"], "paired")
        self.assertEqual(self.board.calls.count("task_000001.bag"), 2)

    def test_existing_ulog_conflict_isolated_from_other_flights(self):
        later = MIDNIGHT + 60 * NS
        _, first = self.trip()
        _, second = self.trip(later)
        first.mkdir(parents=True)
        previous = first / "16_00_00.ulg"
        previous.write_bytes(b"preserve me")
        self.board.logs = {MIDNIGHT: ulog(MIDNIGHT), later: ulog(later)}
        self.assertEqual(self.batch()[0], "partial")
        self.assertEqual(previous.read_bytes(), b"preserve me")
        self.assertEqual(self.doc(first)["status"], "pending_ulog")
        self.assertEqual(self.doc(second)["status"], "paired")

    def test_existing_hash_conflict_preserves_original_and_manifest(self):
        bag, folder = self.trip()
        _, rows = self.batch()
        original = (folder / bag.name).read_bytes()
        manifest = (folder / "manifest.json").read_bytes()
        bag.unlink()
        write_bag(bag, MIDNIGHT, sync=False)
        _, retried = self.batch("retry", rows[0]["id"])
        self.assertEqual(retried[0]["state"], "failed")
        self.assertIn("冲突", retried[0]["note"])
        self.assertEqual((folder / bag.name).read_bytes(), original)
        self.assertEqual((folder / "manifest.json").read_bytes(), manifest)

    def test_corrupt_transfer_never_publishes_and_next_batch_repairs_stage(self):
        bag, folder = self.trip()
        self.board.logs[MIDNIGHT] = ulog(MIDNIGHT)
        with patch.object(self.board, "fetch", lambda item, part: part.write_bytes(b"x" * item["size"])):
            state, rows = self.batch()
        self.assertEqual(state, "failed")
        self.assertIn("SHA-256", rows[0]["note"])
        self.assertFalse(folder.exists())
        self.assertEqual(self.batch()[0], "done")
        self.assertEqual((folder / bag.name).read_bytes(), bag.read_bytes())

    def test_paths_volume_free_space_and_parallel_writer(self):
        folder = self.lib.logs
        (folder / "link").symlink_to(self.lib.meta, target_is_directory=True)
        for name in ("../bad", "/bad", "analysis/x", "manifest.json", "link/file"):
            with self.subTest(name=name), self.assertRaises(ValueError):
                storage.child(folder, name)
        with self.lib.lock(), self.assertRaises(ValueError):
            with self.lib.lock():
                self.fail("duplicate lock")
        with patch.object(storage.shutil, "disk_usage", return_value=SimpleNamespace(free=storage.RESERVE)):
            with self.assertRaises(OSError):
                self.lib.space(1)
        if sys.platform.startswith("linux"):
            self.findmnt.return_value = "KIOXIA different\n"
            with self.assertRaises(ValueError):
                storage.Library(self.root)
        self.mounted.return_value = False
        with self.assertRaises(OSError):
            self.lib.space()
        with self.assertRaises(ValueError):
            storage.Library(self.root)


if __name__ == "__main__":
    unittest.main()
