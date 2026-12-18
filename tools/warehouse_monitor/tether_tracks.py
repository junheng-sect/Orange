"""任务与地图共用相同的车轨及独立栅格。"""
import hashlib
import json


def load_track(workspace, task_id):
    if task_id != "tether_test7":
        raise ValueError("未知车机路线")
    root = workspace / "config/routes/indoor_fly"
    track = json.loads((root / "test7.json").read_text())
    source = json.loads((root / "ugv_grid.json").read_text())
    grid = source["grid"]
    if (track["grid_source"] != "ugv_grid.json"
            or any(track[key] != source[key] for key in ("map_id", "floor_id"))
            or track["grid"] != {k: v for k, v in grid.items() if k != "data"}
            or len(grid["data"]) != grid["width"] * grid["height"]
            or any(type(v) is not int or not -1 <= v <= 100 for v in grid["data"])
            or hashlib.sha256(bytes(v & 255 for v in grid["data"])).hexdigest() != grid["sha256"]):
        raise ValueError("扫码路线与车图指纹不匹配")
    track["grid"] = grid
    return track
