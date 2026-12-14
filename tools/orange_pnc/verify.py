"""Validate A/B endpoints, source stamps, echo, velocities, actual rest and route identity."""

import argparse
import csv
import hashlib
import json
import math
from pathlib import Path

import numpy as np
from field import GOAL, NVEL, ODOM, PATH, POSE, STATUS, VEL, VENDOR, pose_xyyaw, same_path, track, wrap


def reference_track(base):
    """Only the offline A/B tools may read the surveyed v1 route from the experiment."""
    snapshot = base / "source/src/navigation/car_motion/config/tether_test6.json"
    if not snapshot.exists():
        return track.TRACK_ID, track.POINTS
    raw = snapshot.read_bytes()
    config = json.loads(raw)
    if config == track.TRACK:
        return track.TRACK_ID, track.POINTS
    # The pre-v2 configuration at 93377fe shares the map and segment boundaries.
    if hashlib.sha256(raw).hexdigest() != "5418b400017dbebffbe2b4ed10b1d18affe4e2f981418b33e382f49e3ea61b83":
        raise ValueError(f"未识别的 test6 路线快照 {snapshot}")
    if config["grid"] != track.GRID or tuple(config["breaks"]) != track.BREAKS:
        raise ValueError("历史跑道栅格或分段不匹配")
    return config["track_id"], np.asarray(config["points"], dtype=float)


def verify(directory):
    meta = json.loads((directory / "result.json").read_text())
    route_id, reference = reference_track(directory.parent)
    if meta["site"] != route_id or meta["route"] not in ("PBCQ", "QDAP"):
        raise ValueError(f"实验与路线版本不匹配，请核对原始路线快照 {directory}")
    records = [json.loads(row) for row in (directory / "telemetry.jsonl").open()]
    self_run = meta["mode"] == "orange"
    topic = PATH if self_run else VENDOR
    outgoing = [(t, m) for t, k, m in records if k == "tx:" + topic]
    assert len(outgoing) == 1
    sent, route = outgoing[0]
    echoes = [m for t, k, m in records if k == topic and t >= sent]
    assert len(echoes) == 1 and same_path(route, echoes[0])
    ref = reference[:70] if meta["route"] == "PBCQ" else reference[69:]
    points = route["poseEntrys"]
    assert len(points) == 70
    for point, goal in zip(points, ref):
        p = pose_xyyaw(dict(pose=point))
        assert np.linalg.norm(p[:2] - goal[:2]) < 1e-6 and abs(wrap(p[2] - goal[2])) < 1e-6
        assert (
            abs(point["point_line_speed"] - 0.15) < 1e-6 and abs(point["point_angular_speed"] - 0.40) < 1e-6
        )
    frames = {}
    quiet = []
    commands = []
    scans = []
    pnc = []
    for t, k, m in records:
        if k == "/map":
            track.check_grid(m)
        if t < sent:
            continue
        if k == POSE:
            stamp = m["header"]["stamp"]
            frames[stamp["secs"] + stamp["nsecs"] * 1e-9] = pose_xyyaw(m)
        if k == ODOM:
            tw = m["twist"]["twist"]
            if abs(tw["linear"]["x"]) <= 0.01 and abs(tw["angular"]["z"]) <= 0.05:
                quiet.append(t)
            else:
                quiet = []
        if k == (VEL if self_run else NVEL):
            commands.append([m["linear"]["x"], m["angular"]["z"]])
        if k == STATUS and self_run:
            status = json.loads(m["data"])
            if status["id"] == points[0]["session_id"]:
                pnc.append(status)
        if k == "/scan":
            r = np.array(m["ranges"], float)
            ok = np.isfinite(r) & (r > m["range_min"]) & (r < m["range_max"])
            scans.append(r[ok].min() - 0.43589)
    assert len(quiet) > 1 and quiet[-1] - quiet[0] >= 2.0
    trace = np.loadtxt(directory / "trace.csv", skiprows=1, delimiter=",")
    np.testing.assert_allclose(np.array([frames[v] for v in trace[:, 0]]), trace[:, 1:4], rtol=0, atol=1e-8)
    cap_v, cap_w = np.max(np.abs(commands), axis=0)
    if self_run:
        assert pnc[-1]["state"] == "ARRIVED" and pnc[-1]["stopped"]
        assert not any(k in (VENDOR, GOAL) for t, k, m in records if t >= sent)
        assert cap_v <= 0.150001 and cap_w <= 0.400001
    else:
        assert not any(k == PATH for t, k, m in records if t >= sent)
    return dict(
        name=directory.name,
        verified_samples=len(trace),
        terminal_quiet_s=quiet[-1] - quiet[0],
        center_range_minus_radius_m=min(scans),
        peak_cmd_v=cap_v,
        peak_cmd_w=cap_w,
        peak_measured_v=meta["peak_v"],
        peak_measured_w=meta["peak_w"],
        final_xy_error_cm=np.linalg.norm(np.array(meta["final"][:2]) - ref[-1, :2]) * 100,
        final_yaw_deg=math.degrees(wrap(meta["final"][2] - ref[-1, 2])),
        arrival_success=meta["success"] and meta["stopped"],
    )


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("directory", type=Path)
    base = p.parse_args().directory
    rows = []
    for folder in sorted(base.glob("*main-*")):
        if not folder.is_dir():
            continue
        rows.append(verify(folder))
    assert len(rows) == 12
    with (base / "verification.csv").open("w") as f:
        w = csv.DictWriter(f, fieldnames=rows[0])
        w.writeheader()
        w.writerows(rows)
    print(len(rows), "legs verified with", sum(r["verified_samples"] for r in rows), "pose frames")
