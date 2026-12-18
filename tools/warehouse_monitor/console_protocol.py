"""Shared desktop / board contract. No ROS import or device access."""
import hashlib
import json
from pathlib import Path
import re

import yaml
from tether_tracks import load_track

ROOT = Path(__file__).resolve().parents[2]
REMOTE = "tools/warehouse_monitor/console_rpc.py"
PROTOCOL = "orange-console-1"
ID = re.compile(r"[0-9a-f]{32}")
PROFILES = {"car": "车载系留", "fixed": "固定系留"}
TASKS = {
    "uav_test4": ("test4", "静车四点扫码", "左下 → 左上 → 右上 → 右下，返顶慢降", "mission_shelf_scan"),
    "uav_test5": ("test5", "直行同步随动", "沿当前车头直行 1 m，停稳对准后慢降", "mission_test5"),
    "uav_test6": ("test6", "往返随动", "预紧一次，载机归位 P，起飞后 P → Q → P", "mission_test6"),
    "uav_test7": ("test7", "双站扫码", "预紧一次 → CH6 开包确认 → 载机归位 P1，左站扫码 → 随动至 P2 → 右站扫码，精准返顶", "mission_test7"),
    "uav_manual_fixed": ("手飞", "固定系留手飞", "固定锚点自动收线，飞手控制起降", None),
    "uav_manual_car": ("手飞", "车载系留手飞", "移动锚点自动收线，小车驻车，飞手控制起降", None),
}
SCAN = {"uav_test4", "uav_test7"}
HOME = {"uav_test6", "uav_test7"}


def catalog(root=None, cache=None):
    route = yaml.safe_load((ROOT / "config/indoor3_route.yaml").read_text())
    name = route["map_id"]
    version = json.loads((ROOT / "tools/warehouse_monitor/tasks.json").read_text())["maps"][name]
    if route["map_sha256"] != version["sha256"]:
        raise ValueError("任务与地图指纹不一致")
    tasks = []
    for key, (label, title, text, script) in TASKS.items():
        fixed = key == "uav_manual_fixed"
        task = dict(id=key, title=title, label=label, route=text, automatic=bool(script),
                    manual=not script, attachProfile="fixed" if fixed else "car",
                    mapId=None if fixed else name, mapKey=None if fixed else version["key"],
                    fixed=key in SCAN, points=[], stops=[])
        task["dllObserver"] = key in {"uav_test4", "uav_test5", "uav_test6", "uav_test7"}
        if script:
            task.update(height=.5 if key == "uav_test4" else .7, hover=3, landVel=.1,
                        delay=3, prewind=key in HOME, returnBeforeArm=key in HOME)
        if key == "uav_test7":
            task["recordBeforeHome"] = True
        if key in SCAN:
            for i, (p, h) in enumerate(zip(route["points"], (.95, 1.35, 1.35, .95))):
                task["points"].append([*p["xyz"][:2], h])
                task["stops"].append(dict(index=i, name=p["name"], seconds=3))
        if key in HOME:
            task["carTrack"] = load_track(ROOT, key.replace("uav_", "tether_"))
        task["revision"] = hashlib.sha256(json.dumps(task, sort_keys=True).encode()).hexdigest()
        tasks.append(task)
    return dict(protocol=PROTOCOL, tasks=tasks, maps={name: version})


def validate(data, verb, body):
    if not isinstance(body, dict) or body.get("protocol") != PROTOCOL:
        raise ValueError("控制台版本已变更，请刷新")
    common = {"protocol", "id", "session"}
    if not all(isinstance(body.get(k), str) and ID.fullmatch(body[k]) for k in ("id", "session")):
        raise ValueError("无效请求或底座会话")
    if verb in ("up", "down"):
        if set(body) != common | {"profile", "confirmed"} or body["confirmed"] is not True or not isinstance(body["profile"], str) or body["profile"] not in PROFILES:
            raise ValueError("请确认底座与收线方式")
    elif verb in ("prepare", "submit"):
        task = next((t for t in data["tasks"] if body.get("taskId") == t["id"]), None)
        if not task or set(body) != common | {"taskId", "revision", "mapKey", "confirmed"}:
            raise ValueError("请选择新版任务")
        if (body["revision"] != task["revision"] or body["mapKey"] != task["mapKey"]
                or body["confirmed"] is not True):
            raise ValueError("任务配置或确认已失效")
        return task
    elif verb not in ("stop", "cancel") or set(body) != common:
        raise ValueError("不支持的控制请求")
