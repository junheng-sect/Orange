"""检查每次变换中地图、先验、栅格和原始点集一致性后，按图汇总 EGO 返回值。"""

import csv
import hashlib
import json
from pathlib import Path
import sys


def merge(folder, code):
    data = json.loads((folder / (code + ".json")).read_bytes())
    base = folder / code
    rows, summaries = [], []
    for name in data["transforms"]:
        sub = base / name
        info = json.loads((sub / "summary.json").read_bytes())
        if (
            info["history"] != name
            or info["source_sha256"] != data["source_sha256"]
            or info["map_id"] != data["map_id"]
        ):
            raise ValueError("实测结果与输入不一致")
        summaries.append(info)
        with (sub / "centers.csv").open() as stream:
            current = list(csv.DictReader(stream))
        if len(current) != len(data["points"]):
            raise ValueError("航点数不符")
        for row, p in zip(current, data["points"]):
            if row["id"] != p["id"] or row["valid"] not in ("True", "False"):
                raise ValueError("航点编号或状态不符")
            rows.append(
                [
                    name,
                    row["id"],
                    *p["xyz"],
                    row["odom_x"],
                    row["odom_y"],
                    row["odom_z"],
                    row["valid"],
                    row["reason"],
                ]
            )
    meta = dict(
        map_id=data["map_id"],
        map_sha256=data["sha"],
        history=list(data["transforms"]),
        source_sha256=data["source_sha256"],
        point_count=len(data["points"]),
    )
    for key in ["prior_sha256", "grid"]:
        meta[key] = summaries[0][key]
        if any(item[key] != meta[key] for item in summaries):
            raise ValueError("预检期间切换了地图配置")
    dest = base / "validation.csv"
    with dest.open("w", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow("history id map_x map_y map_z odom_x odom_y odom_z valid reason".split())
        writer.writerows(rows)
    meta["csv_sha256"] = hashlib.sha256(dest.read_bytes()).hexdigest()
    (base / "meta.json").write_text(json.dumps(meta, indent=2, ensure_ascii=False))
    print(code, "validated", len(rows), "rows", meta["csv_sha256"])


if __name__ == "__main__":
    merge(Path(sys.argv[1]), sys.argv[2])
