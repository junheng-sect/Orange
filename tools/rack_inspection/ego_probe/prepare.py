"""导出两图控制点和六次实测地图变换。"""

import csv
import hashlib
import json
from pathlib import Path
import re
import sys

import numpy as np
from scipy.spatial.transform import Rotation
from tools.rack_inspection.precheck import plan, MN_LEVEL, BCLEAR, calib


def prepare(folder, history, registration, output):
    with (history / "runs.csv").open(encoding="utf-8-sig") as stream:
        ids = [r["id"] for r in csv.DictReader(stream)]
    if len(ids) != 6 or len(set(ids)) != 6 or not all(re.fullmatch("[a-f0-9]{8}", name) for name in ids):
        raise ValueError("需要六次独立历史变换")
    reg = json.loads(registration.read_bytes())
    to_double = calib.se2(*reg["transform"][:3], reg["yaw_deg"])
    single = plan.load_site(MN_LEVEL, validate_routes=False)
    poses = {}
    for name in ids:
        track = history / "tracks" / name
        record = json.loads((track / "check.json").read_bytes())
        if record["id"] != name or record["map_sha"] != single.uav["map_sha256"]:
            raise ValueError("历史资料与单走廊地图不匹配")
        with np.load(track / "data.npz") as data:
            poses[name] = data["M"]
    output.mkdir(parents=True, exist_ok=True)
    (output / "history.txt").write_text(" ".join(ids) + "\n")
    for aisle, code, site_id in [("single_aisle", "S", MN_LEVEL), ("double_aisle", "D", BCLEAR)]:
        source = (folder / aisle / "data.json").read_bytes()
        data = json.loads(source)
        site = plan.load_site(site_id, validate_routes=False, allow_unbound=True)
        air = np.linalg.inv(calib.se2(**site.uav["map_from_uav_map"]))
        transforms = {}
        for name, pose in poses.items():
            tf = air @ (to_double @ pose if site_id == BCLEAR else pose)
            transforms[name] = dict(
                translation=tf[:3, 3].tolist(), q_xyzw=Rotation.from_matrix(tf[:3, :3]).as_quat().tolist()
            )
        points = [
            dict(id=p["id"], xyz=[p[k] for k in ("x", "y", "z")], yaw_deg=p["yaw_deg"], station=p["station"])
            for face in data["faces"]
            for p in face["points"] + face.get("audit", {}).get("alternates", [])
        ]
        if not points or len(set(p["id"] for p in points)) != len(points):
            raise ValueError("航点列表为空或存在重复编号")
        result = dict(
            map_id=data["map_id"],
            sha=data["sha256"],
            transforms=transforms,
            points=points,
            source_sha256=hashlib.sha256(source).hexdigest(),
        )
        (output / (code + ".json")).write_text(json.dumps(result, ensure_ascii=False, allow_nan=False))
        print(code, len(points), result["source_sha256"])


if __name__ == "__main__":
    prepare(*map(Path, sys.argv[1:]))
