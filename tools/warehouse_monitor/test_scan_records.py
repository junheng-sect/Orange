"""Regression cases for matching retry frames and older indoor scan records."""
import csv
import json
from pathlib import Path
import tempfile
import unittest

from scan_records import frame_number, run_detail, run_ids


class ScanRecordsTest(unittest.TestCase):
    def setUp(self):
        self.work = tempfile.TemporaryDirectory()
        self.addCleanup(self.work.cleanup)
        self.root = Path(self.work.name)
        self.run = "20261126_214843_test_indoor6-3b6d527c"
        self.folder = self.root / self.run
        self.folder.mkdir()
        self.session = self.folder / "barcode" / "session"
        self.session.mkdir(parents=True)

    def test_retry_uses_actual_frame_time_and_requires_unique_match(self):
        scan = dict(frame_ns=1795747628083532948, qr="BOX-01", session_dir="/board/barcode/session")
        csv_path = self.session / "attempts.csv"
        with csv_path.open("w") as f:
            writer = csv.writer(f)
            writer.writerow(["stamp", "result", "codes", "frames", "result_frame", "dir"])
            writer.writerow(["1795747628.016746", "ok", "QRCode:BOX-01", 2, 1, "attempt"])
        attempt = self.session / "attempt"
        attempt.mkdir()
        meta = attempt / "meta.yaml"
        self.assertIsNone(frame_number(self.folder, scan))
        meta.write_text("retries: [{index: 1, stamp: 1795747628.083533}]")
        self.assertEqual(frame_number(self.folder, scan), 2)
        self.assertIsNone(frame_number(self.folder, dict(scan, frame_ns=1795747628016746000)))
        with csv_path.open("a") as f:
            csv.writer(f).writerow(["1795747628.083533", "ok", "QRCode:BOX-01", 1, 0, "another"])
        self.assertIsNone(frame_number(self.folder, scan))

    def test_retry_accepts_linked_run_root_but_rejects_external_metadata(self):
        scan = dict(frame_ns=1000000000, qr="BOX", session_dir="/board/barcode/session")
        (self.session / "attempts.csv").write_text(
            "stamp,result,codes,frames,result_frame,dir\n0,ok,QRCode:BOX,2,1,attempt\n"
        )
        attempt = self.session / "attempt"
        attempt.mkdir()
        meta = attempt / "meta.yaml"
        meta.write_text("retries: [{index: 1, stamp: 1}]")
        with tempfile.TemporaryDirectory() as tmp:
            alias = Path(tmp) / "runs"
            alias.symlink_to(self.root.resolve(), target_is_directory=True)
            self.assertEqual(frame_number(alias / self.run, scan), 2)
            external = self.root / "other.yaml"
            meta.rename(external)
            meta.symlink_to(external)
            self.assertIsNone(frame_number(alias / self.run, scan))

    def test_legacy_counts_and_running_task_updates(self):
        name = "20261120_164738_test_indoor4"
        folder = self.root / name
        folder.mkdir()
        goal = folder / "goal_test_indoor4_fixture.json"
        # The task publishes each update by atomic replacement. In-place writes of
        # equal size may share an mtime tick on the board.
        def publish_goal(data):
            temp = goal.with_suffix(".tmp")
            temp.write_text(json.dumps(data))
            temp.replace(goal)

        data = dict(end="RUNNING", batches=[
            dict(observation=1, name="左下", candidates=[
                dict(id=5, status="planned"), dict(id=2, status="skipped", reason="height"),
                dict(id=3, status="planned")], order=[5, 3]),
            dict(observation=2, name="左上", candidates=[
                dict(id=5, status="already_attempted"), dict(id=2, status="planned"),
                dict(id=4, status="skipped", reason="angle")], order=[2])],
            scans=[dict(id=5, observation=1, status="success", qr="BOX-05"),
                   dict(id=2, observation=2, status="running")])
        publish_goal(data)
        first = run_detail(self.root, name)
        self.assertEqual((first["discovered"], first["success"], first["failed"]), (4, 1, 0))
        self.assertEqual([r["status"] for r in first["rows"]], ["success", "unattempted", "running", "skipped"])
        data["end"] = "ABORTED"
        publish_goal(data)
        self.assertEqual(run_detail(self.root, name)["rows"][2]["status"], "aborted")
        data["scans"][1].update(status="failed", reason="decode_fail")
        publish_goal(data)
        final = run_detail(self.root, name)
        self.assertEqual((final["state"], final["failed"]), ("ABORTED", 1))
        self.assertEqual(final["rows"][2]["reason"], "decode_fail")
        self.assertEqual(run_ids(self.root), [self.run, name])

    def test_flight_outcome_and_runs_without_goal(self):
        self.assertEqual(run_detail(self.root, self.run)["state"], "WAITING")
        (self.folder / "nav_test.log").write_text("[12:00:00] 全部记录：test")
        self.assertEqual(run_detail(self.root, self.run)["state"], "NO_RECORD")
        goal = self.folder / "goal_test_indoor6_fixture.json"
        goal.write_text('{"end":"SUCCEEDED"}')
        flight = dict(end="ABORTED", goal_record=goal.name, reason="landing check")
        (self.folder / "flight_test_indoor6_fixture.json").write_text(json.dumps(flight))
        self.assertEqual(run_detail(self.root, self.run)["state"], "ABORTED")

    def test_two_station_attempts_are_not_counted_as_separate_tags(self):
        run = "20261212_135031_tether_test7_a1b2c3d4"
        folder = self.root / run
        folder.mkdir()
        self.assertIn(run, run_ids(self.root))
        (folder / "nav_test.log").write_text("tether_test7 地面终止：相机未就绪")
        self.assertEqual(run_detail(self.root, run)["state"], "NO_RECORD")
        (folder / "nav_test.log").write_text("")
        (folder / "goal_tether_test7_fixture.json").write_text(json.dumps(dict(
            end="RUNNING", scans=[dict(observation=1, id=9, status="running",
                                      attempts=[dict(attempt=1, status="failed")])])))
        in_progress = run_detail(self.root, run)
        self.assertEqual((in_progress["failed"], in_progress["rows"][0]["status"]), (0, "running"))
        (folder / "goal_tether_test7_fixture.json").write_text(json.dumps(dict(
            end="SUCCEEDED", batches=[
                dict(observation=1, name="左下", candidates=[dict(id=9, status="planned")]),
                dict(observation=2, name="左上", status="failed", reason="断流"),
                dict(observation=3, name="右上", candidates=[dict(id=9, status="already_attempted"),
                                                               dict(id=1, status="planned")])],
            scans=[dict(observation=1, id=9, status="success", qr="BOX-09", attempts=[
                       dict(attempt=1, status="failed"), dict(attempt=2, status="success")]),
                   dict(observation=3, id=1, status="failed", attempts=[
                       dict(attempt=1, status="failed"), dict(attempt=2, status="failed")])])))
        detail = run_detail(self.root, run)
        self.assertEqual(detail['missingObservations'], [dict(name='左上', reason='断流')])
        self.assertEqual((detail["discovered"], detail["success"], detail["failed"]), (2, 1, 1))
        self.assertEqual([(r["observation"], r["attempts"]) for r in detail["rows"]], [("左下", 2), ("右上", 2)])

    def test_tether_scan_run_and_csv_frame_number(self):
        web = "20261211_163000_tether_test4_a1b2c3d4"
        cli = "20261211_163000_tether_test4_QWEr34"
        (self.root / cli).mkdir()
        folder = self.root / web
        session = folder / "barcode" / "session"
        session.mkdir(parents=True)
        goal = folder / "goal_tether_test4_fixture.json"
        goal.write_text(json.dumps(dict(
            end="SUCCEEDED",
            batches=[dict(observation=1, name="左下", candidates=[dict(id=9, status="planned")], order=[9])],
            scans=[dict(observation=1, id=9, status="success", qr="BOX-09",
                        frame_ns=1796977800011000000, session_dir=str(session))],
        )))
        (folder / "flight_tether_test4_fixture.json").write_text(json.dumps(dict(
            goal_record=goal.name, end="SUCCEEDED", scan_save_frames="off",
        )))
        (session / "attempts.csv").write_text(
            "stamp,result,codes,frames,result_frame,dir\n1796977800.011000,ok,QRCode:BOX-09,1,0,\n"
        )
        self.assertEqual(run_ids(self.root)[:2], [web, cli])
        detail = run_detail(self.root, web)
        self.assertEqual(detail["state"], "SUCCEEDED")
        self.assertEqual(detail["rows"][0]["frame"], 1)
        self.assertEqual(detail["rows"][0]["qr"], "BOX-09")


if __name__ == "__main__":
    unittest.main()
