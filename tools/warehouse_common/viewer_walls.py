"""Annotate wall membership without changing the synchronized display layers."""
import json
from pathlib import Path

import numpy as np


PROFILES = json.loads(Path(__file__).with_name("wall_profiles.json").read_text())


def pack_display(metadata, point_bytes):
    header = json.dumps(metadata, ensure_ascii=False, separators=(",", ":")).encode()
    return len(header).to_bytes(4, "little") + header + point_bytes


def wall_mask(points, wall):
    if "bounds" in wall:
        lower, upper = wall["bounds"]
        return np.all((points >= lower) & (points <= upper), axis=1)
    if "start" not in wall:
        return np.ones(len(points), dtype=bool)
    start = np.asarray(wall["start"])
    delta = np.asarray(wall["end"]) - start
    length = np.linalg.norm(delta)
    dx, dy = delta / length
    x = points[:, 0] - start[0]
    y = points[:, 1] - start[1]
    along = x * dx + y * dy
    mask = ((along >= 0) & (along <= length) & (np.abs(y * dx - x * dy) <= wall["half_width"])
            & (points[:, 2] >= wall["z"][0]) & (points[:, 2] <= wall["z"][1]))
    for lower, upper in wall.get("keep_boxes", []):
        mask &= ~np.all((points >= lower) & (points <= upper), axis=1)
    return mask


def viewer_payload(path, map_id):
    payload = path.read_bytes()
    if map_id not in PROFILES:
        return payload
    offset = 4 + int.from_bytes(payload[:4], "little")
    meta = json.loads(payload[4:offset])
    digest = meta.get("sha256")
    if digest is None:
        # Older synchronized display files keep the source digest in a sidecar.
        try:
            digest = json.loads(path.with_suffix(".json").read_text())["sha256"]
        except (OSError, ValueError, KeyError, TypeError):
            return payload
    walls = PROFILES[map_id].get(digest) if isinstance(digest, str) else None
    if not walls:
        return payload
    points = np.frombuffer(payload, dtype="<f4", offset=offset).reshape(-1, 3)
    if sum(meta["counts"].values()) != len(points):
        raise ValueError("地图点数不符")

    # Runs address the original buffer in layer-local order. All controls can
    # therefore use the same points, draw order and materials as the live view.
    meta["wallNames"] = {}
    meta["wallRuns"] = {}
    pos = 0
    for layer, count in meta["counts"].items():
        source = points[pos:pos + count]
        pos += count
        owner = np.full(count, -1, dtype=np.int32)
        for index, wall in enumerate(walls):
            if wall.get("layer", layer) != layer:
                continue
            selected = (owner == -1) & wall_mask(source, wall)
            if selected.any():
                owner[selected] = index
                meta["wallNames"][wall["id"]] = wall["name"]
        if (owner >= 0).any():
            ends = np.append(np.flatnonzero(owner[:-1] != owner[1:]) + 1, count)
            meta["wallRuns"][layer] = [
                [int(end), walls[i]["id"] if i >= 0 else None] for end, i in zip(ends, owner[ends - 1])
            ]
    return pack_display(meta, payload[offset:])
