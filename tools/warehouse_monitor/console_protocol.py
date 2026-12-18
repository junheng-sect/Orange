"""Shared desktop / board contract. No ROS import or device access."""
import hashlib
import json
from pathlib import Path
import re

import yaml
from tether_tracks import load_site
from map_manager.validator import digest

ROOT = Path(__file__).resolve().parents[2]
REMOTE = "tools/warehouse_monitor/console_rpc.py"
PROTOCOL = "orange-console-2"
ID = re.compile(r"[0-9a-f]{32}")
PROFILES = {"ugv": "车载系留", "fixed": "固定系留"}
TASKS = {
    "uav_test7": ("test7", "双站扫码", "预紧一次 → CH6 开包确认 → 载机归位 P1，左站扫码 → 随动至 P2 → 右站扫码，精准返顶", "mission_test7"),
    "uav_manual_fixed": ("手飞", "固定系留手飞", "固定锚点自动收线，飞手控制起降", None),
    "uav_manual_ugv": ("手飞", "车载系留手飞", "移动锚点自动收线，小车驻车，飞手控制起降", None),
}
SCAN = {"uav_test7"}
HOME = {"uav_test7"}


def catalog(root=None, cache=None, *, site_id=None, fixed_only=False):
    try:
        site = None if fixed_only else load_site(site_id, ROOT)
    except (OSError, ValueError, TypeError, KeyError, yaml.YAMLError) as exc:
        if site_id or fixed_only:
            raise
        data = catalog(fixed_only=True)
        data['siteError'] = str(exc)
        return data
    name = site.uav['map_id'] if site else None
    version = None
    if site:
        version = json.loads((ROOT / "tools/warehouse_monitor/tasks.json").read_text())["maps"][name]
        if site.uav["map_sha256"] != version["sha256"]:
            raise ValueError("任务与地图指纹不一致")
    tasks = []
    for key, (label, title, text, script) in TASKS.items():
        fixed = key == "uav_manual_fixed"
        if not fixed and (not site or not site.ugv or (script and not site.paths)):
            continue
        task = dict(id=key, title=title, label=label, route=text, automatic=bool(script),
                    manual=not script, attachProfile="fixed" if fixed else "ugv",
                    mapId=None if fixed else name, mapKey=None if fixed else version["key"],
                    fixed=key in SCAN, points=[], stops=[])
        if not fixed:
            task.update(siteId=site.site_id, siteSignature=site.signature)
        task["dllObserver"] = key in {"uav_test7"}
        if script:
            task.update(height=.7, hover=3, landVel=.1,
                        delay=3, prewind=key in HOME, returnBeforeArm=key in HOME)
        if key == "uav_test7":
            task["recordBeforeHome"] = True
        if key in SCAN:
            route, track = site.route()
            task["ugvTrack"] = track
            task["routeRevision"] = digest([site.signature, route, track])
            points = ([p for group in route["stations"] for p in group] if "stations" in route
                      else [dict(p, xyz=[*p["xyz"][:2], h]) for p,h in
                            zip(route["points"], (.95,1.35,1.35,.95))])
            for i, p in enumerate(points):
                task["points"].append(p["xyz"])
                task["stops"].append(dict(index=i, name=p["name"], seconds=3))
        task["revision"] = hashlib.sha256(json.dumps(task, sort_keys=True).encode()).hexdigest()
        tasks.append(task)
    return dict(protocol=PROTOCOL, tasks=tasks, maps={name: version} if site else {},
                siteId=site.site_id if site else None, siteSignature=site.signature if site else None)


def validate(data, verb, body):
    if not isinstance(body, dict) or body.get("protocol") != PROTOCOL:
        raise ValueError("控制台版本已变更，请刷新")
    common = {"protocol", "id", "session"}
    if not all(isinstance(body.get(k), str) and ID.fullmatch(body[k]) for k in ("id", "session")):
        raise ValueError("无效请求或底座会话")
    if verb in ("up", "down"):
        if verb == "up" and body.get("profile") == "ugv":
            common |= {"siteId","siteSignature"}
            if not data.get("siteId") or any(body.get(k) != data[k] for k in ("siteId","siteSignature")):
                raise ValueError("场地版本已变化")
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
