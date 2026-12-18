"""Shared desktop / board contract. No ROS import or device access."""
import hashlib
import json
import os
from pathlib import Path
import re

import yaml
from tether_tracks import load_site
from map_manager.validator import digest, read

ROOT = Path(__file__).resolve().parents[2]
REMOTE = "tools/warehouse_monitor/console_rpc.py"
PROTOCOL = "orange-console-3"
ID = re.compile(r"[0-9a-f]{32}")
PROFILES = {"ugv": "车载系留", "fixed": "固定系留"}
TASKS = {
    "uav_test7": ("test7", "双站扫码", "预紧一次 → CH6 开包确认 → 载机归位 P1，左站扫码 → 随动至 P2 → 右站扫码，精准返顶", "mission_test7"),
    "uav_manual_fixed": ("手飞", "固定系留手飞", "固定锚点自动收线，飞手控制起降", None),
    "uav_manual_ugv": ("手飞", "车载系留手飞", "移动锚点自动收线，小车驻车，飞手控制起降", None),
}
SCAN = {"uav_test7"}
HOME = {"uav_test7"}


SITE_ERRORS = (OSError, ValueError, TypeError, KeyError, AttributeError, IndexError, OverflowError, yaml.YAMLError)


def site_error(exc):
    if isinstance(exc, yaml.YAMLError):
        return "场地 YAML 格式错误"
    if isinstance(exc, OSError):
        return "无法读取场地文件 " + Path(exc.filename or "").name
    if isinstance(exc, KeyError):
        return "场地配置或地图索引缺少 " + str(exc)
    return str(exc)


def cache_matches(cache, version):
    if cache is None:
        return False
    path = cache / "display" / (version["key"] + ".bin")
    try:
        return path.is_file() and read(path.with_suffix(".json")).get("sha256") == version["sha256"]
    except SITE_ERRORS:
        return False


def catalog(root=ROOT, cache=None, *, site_id=None, fixed_only=False):
    """显式指定场地时禁止降级。无默认场地也能使用固定系留。"""
    try:
        return _catalog(root, cache, None if fixed_only else load_site(site_id, root, validate_routes=False))
    except SITE_ERRORS as exc:
        if site_id is not None or fixed_only:
            raise ValueError(site_error(exc)) from exc
        return dict(_catalog(root, cache, None), siteError=site_error(exc))


def map_version(root, site):
    name = site.uav['map_id']
    version = read(root / "tools/warehouse_monitor/tasks.json")["maps"][name]
    if (site.uav["map_sha256"] != version["sha256"] or
            not re.fullmatch(re.escape(name) + r"-\d{1,24}-\d{1,15}", version["key"])):
        raise ValueError("任务与地图版本或指纹不一致")
    return version


def _catalog(root, cache, site):
    name = site.uav['map_id'] if site else None
    version = None
    info = None
    if site:
        version = map_version(root, site)
        title = read(root / "config/sites" / (site.site_id + ".yaml")).get("title") or site.site_id
        info = dict(siteId=site.site_id, title=str(title), siteSignature=site.signature,
                    mapId=name, mapKey=version["key"], mapSha256=version["sha256"],
                    ugvMapId=site.ugv["map_id"] if site.ugv else None,
                    floorId=site.ugv["floor_id"] if site.ugv else None,
                    calibration=site.calibration_sha256 if site.ugv else None,
                    cacheOk=None if cache is None else cache_matches(cache, version))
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
    if info:
        info.update(taskIds=[t["id"] for t in tasks if t.get("siteId") == site.site_id],
                    trackPoints=sum(len(t["ugvTrack"]["points"]) for t in tasks if t.get("ugvTrack")),
                    revision=digest([site.signature, version, [t["revision"] for t in tasks]]))
    return dict(protocol=PROTOCOL, tasks=tasks, site=info, maps={name: version} if site else {},
                siteId=site.site_id if site else None, siteSignature=site.signature if site else None)


def site_index(root=ROOT, cache=None):
    default = os.getenv("ORANGE_SITE", "indoor_fly")
    entries = []
    for file in sorted((root / "config/sites").glob("*.yaml")):
        try:
            entries.append(catalog(root, cache, site_id=file.stem)["site"])
        except ValueError as exc:
            entries.append(dict(siteId=file.stem, title=file.stem, error=str(exc)))
    if not any(row["siteId"] == default for row in entries):
        entries.append(dict(siteId=default, title=default, error="默认场地未配置"))
    return dict(protocol=PROTOCOL, defaultSite=default, sites=entries)


def binding(data):
    site = data["site"]
    return dict(site=site, siteId=data["siteId"], siteSignature=data["siteSignature"],
                siteRevision=site["revision"] if site else None)


def validate_map_confirmation(site, body):
    observed = body.get("observedMap")
    if (not site or not site["ugvMapId"] or not isinstance(observed, dict)
            or set(observed) != {"mapId", "floorId", "generation"}
            or type(observed["generation"]) is not int or not 0 <= observed["generation"] < 2**32
            or not all(isinstance(observed[k], str) and re.fullmatch("[1-9][0-9]*", observed[k])
                       for k in ("mapId", "floorId"))):
        raise ValueError("车图、楼层或车桥连接代次未确认")
    mismatch = (observed["mapId"], observed["floorId"]) != (site["ugvMapId"], site["floorId"])
    if body.get("switchMap") is not mismatch:
        raise ValueError("请重新确认车图切换")


def validate(data, verb, body):
    if not isinstance(body, dict) or body.get("protocol") != PROTOCOL:
        raise ValueError("控制台版本已变更，请刷新")
    common = {"protocol", "id", "session"}
    if not all(isinstance(body.get(k), str) and ID.fullmatch(body[k]) for k in ("id", "session")):
        raise ValueError("无效请求或底座会话")
    if verb in ("up", "down"):
        if verb == "up" and body.get("profile") == "ugv":
            common |= {"siteId","siteSignature","observedMap","switchMap","siteRevision"}
            if (not data.get("siteId") or body.get("siteRevision") != data["site"]["revision"]
                    or any(body.get(k) != data[k] for k in ("siteId","siteSignature"))):
                raise ValueError("场地版本已变化")
            validate_map_confirmation(data["site"], body)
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
