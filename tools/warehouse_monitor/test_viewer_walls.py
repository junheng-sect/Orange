import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

import numpy as np

from viewer_walls import pack_display, viewer_payload


class ViewerWallsTest(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.path = Path(temp.name) / "room-111-500.bin"
        self.digest = "a" * 64
        wall = dict(id="wall-1", name="斜墙", start=[0, 0], end=[2, 2],
                    half_width=.08, z=[0, 2], keep_boxes=[[[.9, .9, 0], [1.1, 1.1, 1.2]]])
        other = dict(wall, id="wall-2", name="端墙", start=[2, 2], end=[2, 4], keep_boxes=[])
        profiles = patch.dict("viewer_walls.PROFILES", {"room": {self.digest: [wall, other]}})
        profiles.start()
        self.addCleanup(profiles.stop)
        self.sidecar = self.path.with_suffix(".json")
        self.sidecar.write_text(json.dumps({"sha256": self.digest}))
        self.points = np.array([
            [.5, .5, -1], [.5, .5, 1], [1, 1, 1], [2, 2, 1],
            [2, 3, 1], [-1, -1, 1], [1.5, 1.8, 1], [1.5, 1.5, 2.5],
        ], dtype="<f4")
        self.meta = dict(counts=dict(floor=1, structure=7), bounds=[[-1, -1, -1], [2, 3, 2.5]])
        self.original = pack_display(self.meta, self.points.tobytes())
        self.path.write_bytes(self.original)

    def test_legacy_cache_partitions_each_point_once_and_preserves_fixture(self):
        payload = viewer_payload(self.path, "room")
        offset = 4 + int.from_bytes(payload[:4], "little")
        meta = json.loads(payload[4:offset])
        self.assertEqual(meta["counts"], {"floor": 1, "structure": 4, "wall-1": 2, "wall-2": 1})
        self.assertEqual(meta["wallNames"], {"wall-1": "斜墙", "wall-2": "端墙"})
        points = np.frombuffer(payload, dtype="<f4", offset=offset).reshape(-1, 3)
        np.testing.assert_array_equal(points, self.points[[0, 2, 5, 6, 7, 1, 3, 4]])
        self.assertEqual(self.path.read_bytes(), self.original)

    def test_map_identity_and_digest_both_required(self):
        self.assertEqual(viewer_payload(self.path, "other"), self.original)
        for contents in (None, "{", json.dumps({"sha256": "b" * 64})):
            with self.subTest(contents=contents):
                if contents is None:
                    self.sidecar.unlink()
                else:
                    self.sidecar.write_text(contents)
                self.assertEqual(viewer_payload(self.path, "room"), self.original)

    def test_rebuilt_map_uses_digest_in_payload(self):
        rebuilt = pack_display(dict(self.meta, sha256="b" * 64), self.points.tobytes())
        self.path.write_bytes(rebuilt)
        self.assertEqual(viewer_payload(self.path, "room"), rebuilt)
        self.sidecar.unlink()
        prepared = pack_display(dict(self.meta, sha256=self.digest), self.points.tobytes())
        self.path.write_bytes(prepared)
        self.assertNotEqual(viewer_payload(self.path, "room"), prepared)
