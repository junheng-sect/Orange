"""Load the same versioned M65 routes for dispatch and both read-only map views."""
import hashlib
import json


def load_track(workspace, task_id):
    if task_id not in ("tether_test6", "tether_test7"):
        raise ValueError("未知车机路线")
    config = workspace / "src/navigation/car_motion/config"
    track = json.loads((config / (task_id + ".json")).read_text())
    if task_id == "tether_test6" and track.get("track_id") != "tether_test6-grid-PQ-v2":
        raise ValueError("test6 跑道版本不符，请同步 v2")
    if task_id == "tether_test7":
        # P1 and P2 refer to the exact grid already stored with the test6 lap.
        lap = json.loads((config / "tether_test6.json").read_text())
        grid = lap["grid"]
        if (track["grid_source"] != "tether_test6.json"
                or any(track[key] != lap[key] for key in ("map_id", "floor_id"))
                or track["grid"] != {k: v for k, v in grid.items() if k != "data"}
                or len(grid["data"]) != grid["width"] * grid["height"]
                or any(type(v) is not int or not -1 <= v <= 100 for v in grid["data"])
                or hashlib.sha256(bytes(v & 255 for v in grid["data"])).hexdigest() != grid["sha256"]):
            raise ValueError("扫码路线与车图指纹不匹配")
        track["grid"] = grid
    return track
