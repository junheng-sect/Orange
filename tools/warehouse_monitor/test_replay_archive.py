"""所有输入都是临时目录中的合成清单、二进制 PCD 和显示缓存。"""
import hashlib
import json
from pathlib import Path
import struct
import tempfile
import unittest
from unittest.mock import patch

import replay_archive as archive


def record(folder, name, payload=b"bag"):
    (folder / name).write_bytes(payload)
    return dict(name=name, size=len(payload), sha256=hashlib.sha256(payload).hexdigest())


class ArchiveTest(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name).resolve() / "library"
        self.cache = self.root.parent / "local"
        self.run = "2026-12-11/151258_test"
        self.folder = self.root / "log" / self.run
        self.folder.mkdir(parents=True)
        self.bag = record(self.folder, "test.bag")
        self.manifest(files=[self.bag])

    def manifest(self, **data):
        (self.folder / "manifest.json").write_text(json.dumps(data))

    def test_manifest_index_skips_large_files_and_car_bag(self):
        car = record(self.folder, "car_m65_000001.bag")
        self.manifest(window=dict(start_ns=100, end_ns=2500000100), mission=dict(task_id="flight"),
                      files=[car, self.bag])
        original = Path.read_bytes

        def read_manifest(path):
            self.assertEqual(path.name, "manifest.json")
            return original(path)

        with patch.object(Path, "read_bytes", read_manifest):
            entry = archive.catalog(self.root)[self.run]
        self.assertEqual(entry.path, self.folder / self.bag["name"])
        self.assertEqual(entry.sha, self.bag["sha256"])
        self.assertEqual(entry.summary(), dict(run=self.run, name="test.bag", task="flight", size=3, duration=2.5, available=[]))
        self.assertEqual(archive.catalog(None), {})

    def test_ambiguous_primary_and_legacy_reference(self):
        other = record(self.folder, "raw.bag")
        self.manifest(files=[self.bag, other])
        self.assertEqual(archive.catalog(self.root), {})
        self.manifest(files=[self.bag, other], bag="raw.bag")
        self.assertEqual(archive.catalog(self.root)[self.run].path.name, "raw.bag")
        old = self.root / "log/orange/test_data"
        old.mkdir(parents=True)
        legacy = record(old, "old.bag")
        self.manifest(bag_reference=dict(path="orange/test_data/old.bag", sha256=legacy["sha256"]))
        item = archive.catalog(self.root)[self.run]
        self.assertEqual(item.path, old / "old.bag")
        self.assertIsNone(item.summary()["duration"])

    def test_no_escape_or_board_paths(self):
        outside = self.root / "outside.bag"
        outside.write_bytes(b"bag")
        (self.folder / "link.bag").symlink_to(outside)
        for name in ("../outside.bag", str(outside), self.run + "/link.bag", "a\\outside.bag"):
            self.manifest(bag_reference=dict(path=name, sha256=self.bag["sha256"]))
            self.assertEqual(archive.catalog(self.root), {})
        self.manifest(files=[dict(self.bag, name="link.bag")])
        self.assertEqual(archive.catalog(self.root), {})
        self.manifest(files=[dict(self.bag, sha256="missing")])
        self.assertEqual(archive.catalog(self.root), {})

    def test_independent_sidecar_verification(self):
        f = record(self.folder, "flight_1.json", b'{"test":"a"}')
        g = record(self.folder, "goal_1.json", b'{"test":"b"}')
        self.manifest(files=[self.bag, f, g])
        entry = archive.catalog(self.root)[self.run]
        self.assertEqual(entry.extras(), ({"test": "a"}, {"test": "b"}, []))
        (self.folder / f["name"]).write_text("{}")
        flight, goal, notes = entry.extras()
        self.assertIsNone(flight)
        self.assertEqual(goal, {"test": "b"})
        self.assertEqual(len(notes), 1)
        self.manifest(files=[self.bag, g, record(self.folder, "goal_2.json", b"{}")])
        _, goal, notes = archive.catalog(self.root)[self.run].extras()
        self.assertIsNone(goal)
        self.assertIn("不唯一", notes[0])

    def pcd(self):
        folder = self.root / "log/orange/test_data/mapping/demo"
        folder.mkdir(parents=True)
        self.meta = folder / "meta.json"
        self.meta.write_bytes(b'{"run":"demo"}\n')
        self.pcd_file = folder / "map_world.pcd"
        self.pcd_file.write_bytes(
            b"FIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\nPOINTS 2\nDATA binary\n"
            + struct.pack("<6f", 0, 0, 0, 1, 2, 3))
        self.reloc = archive.cache_key(self.meta.read_bytes(), self.pcd_file, archive.load())
        self.sha = archive.fingerprint(self.pcd_file)

    def display(self, key="demo-1-24", sha=None):
        folder = self.cache / "display"
        folder.mkdir(parents=True, exist_ok=True)
        path = folder / (key + ".bin")
        path.write_bytes(archive.pack_display(dict(counts={"floor": 1}, bounds=[[0]*3, [1]*3]), b"\0" * 12))
        if sha:
            path.with_suffix(".json").write_text(json.dumps(dict(sha256=sha)))
        return path

    def options(self, **details):
        data = {"mapId": "demo", "frame": "drone_map", **details}
        return archive.maps(self.root, self.cache, data)

    def test_match_only_same_version_and_id(self):
        self.pcd()
        cached = self.display(sha=self.sha)
        self.display("demo-2-24", "f"*64)
        self.display("other-1-24", self.sha)
        result = self.options(relocKey=self.reloc)
        self.assertEqual(result["mapKey"], cached.stem)
        self.assertEqual(len(result["maps"]), 3)
        self.assertTrue(result["maps"][0]["verified"])
        self.assertTrue(all(item["conflict"] for item in result["maps"][1:]))
        self.assertEqual(archive.map_payload(self.root, self.cache, cached.stem), cached.read_bytes())
        self.assertEqual(self.options(pcdSha=self.sha)["mapKey"], cached.stem)
        conflict = self.options(relocKey=self.reloc, pcdSha="f"*64)
        self.assertFalse(conflict["mapKey"])
        self.assertTrue(all(item["conflict"] for item in conflict["maps"]))
        self.meta.write_bytes(b'{"run":"updated"}')
        stale = self.options(relocKey=self.reloc)
        self.assertFalse(stale["mapKey"])
        self.assertTrue(next(m for m in stale["maps"] if m["key"] == cached.stem)["conflict"])

    def test_pcd_digest_suffices_without_a_mounted_archive(self):
        path = self.display(sha="b" * 64)
        data = dict(mapId="demo", frame="drone_map", pcdSha="b" * 64)
        self.assertEqual(archive.maps(None, self.cache, data)["mapKey"], path.stem)
        data["pcdSha"] = "a" * 64
        self.assertTrue(archive.maps(None, self.cache, data)["maps"][0]["conflict"])
        path.write_bytes(archive.pack_display(dict(counts={"floor": 1}, sha256=data["pcdSha"]), b"\0" * 12))
        self.assertEqual(archive.maps(None, self.cache, data)["maps"], [])

    def test_unknown_map_only_manual_and_wrong_frame_disabled(self):
        self.display()
        self.display("other-2-24", "e"*64)
        manual = self.options()
        self.assertEqual(manual["mapKey"], "")
        self.assertFalse(manual["maps"][0]["conflict"])
        self.assertTrue(manual["maps"][1]["conflict"])
        unknown = self.options(mapId="")
        self.assertEqual(unknown["mapKey"], "")
        self.assertTrue(all(not m["conflict"] and not m["verified"] for m in unknown["maps"]))
        for frame in ("map", "drone_odom"):
            self.assertEqual(self.options(frame=frame), dict(maps=[], mapKey=""))

    def test_archive_generation_isolated_and_reused(self):
        self.pcd()
        key = self.options(relocKey=self.reloc)["mapKey"]
        self.assertTrue(key.startswith("archive:demo:"))
        data = archive.map_payload(self.root, self.cache, key)
        end = 4 + int.from_bytes(data[:4], "little")
        self.assertEqual(json.loads(data[4:end])["sha256"], self.sha)
        self.assertEqual(len(data[end:]), 24)
        self.assertEqual(archive.fingerprint(self.pcd_file), self.sha)
        self.assertFalse((self.cache / "display").exists())
        with patch.object(archive, "display_map", side_effect=AssertionError):
            self.assertEqual(archive.map_payload(self.root, self.cache, key), data)
        next((self.cache / "replay-maps").glob("*.bin")).write_bytes(b"truncated")
        self.assertEqual(archive.map_payload(self.root, self.cache, key), data)

    def test_reject_changed_source_and_cache_redirect(self):
        self.pcd()
        key = self.options(relocKey=self.reloc)["mapKey"]
        self.cache.mkdir()
        redirected = self.cache / "replay-maps"
        redirected.symlink_to(self.folder, target_is_directory=True)
        with self.assertRaises(ValueError):
            archive.map_payload(self.root, self.cache, key)
        redirected.unlink()
        self.pcd_file.write_bytes(b"changed")
        for invalid in (key, "../test-1-2", "archive:../demo:" + self.sha, ""):
            with self.assertRaises(ValueError):
                archive.map_payload(self.root, self.cache, invalid)


if __name__ == "__main__":
    unittest.main()
