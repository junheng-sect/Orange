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

    def test_wall_annotations_preserve_native_layers_and_point_order(self):
        payload = viewer_payload(self.path, "room")
        offset = 4 + int.from_bytes(payload[:4], "little")
        meta = json.loads(payload[4:offset])
        self.assertEqual(meta["counts"], self.meta["counts"])
        self.assertEqual(meta["wallNames"], {"wall-1": "斜墙", "wall-2": "端墙"})
        self.assertEqual(meta["wallRuns"], {"structure": [
            [1, "wall-1"], [2, None], [3, "wall-1"], [4, "wall-2"], [7, None],
        ]})
        self.assertEqual(payload[offset:], self.points.tobytes())
        self.assertEqual(self.path.read_bytes(), self.original)

    def test_indoor_source_layers_include_wall_edges(self):
        map_id = "20261114_101654_indoor_fly_raw_000001"
        source_hash = "6935f02bebc51734a2ffd9c47a9b114932528bfd911df162160b6baf8b914c52"
        meta = dict(counts=dict(floor=1, structure=2, walls=3, near=2, roof=1), sha256=source_hash)
        points = np.array([
            [0, 1.5, -.2], [1.84, -.9, 1.2], [2.35, 1.15, 1.2],
            [-4, -1.85, 1.5], [0, -1.79, 1], [-4.18, 1.4, .5],
            [0, 1.42, 1], [0, 1.65, 2.4], [0, 1.5, 2.41],
        ], dtype="<f4")
        self.path.write_bytes(pack_display(meta, points.tobytes()))
        payload = viewer_payload(self.path, map_id)
        offset = 4 + int.from_bytes(payload[:4], "little")
        annotated = json.loads(payload[4:offset])
        self.assertEqual(annotated["counts"], meta["counts"])
        self.assertEqual(payload[offset:], points.tobytes())
        self.assertEqual(annotated["wallRuns"], {
            "structure": [[1, None], [2, "wall-start"]],
            "walls": [[1, "wall-far"], [2, "wall-shelf"], [3, "wall-far"]],
            "near": [[2, "wall-opposite"]],
        })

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
