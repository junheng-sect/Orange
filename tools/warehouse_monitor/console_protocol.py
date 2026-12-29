"""Shared desktop / board contract. No ROS import or device access."""
import hashlib
import json
import os
from pathlib import Path
import re
import sys

import yaml
from tether_tracks import load_site
from map_manager.site import BCLEAR, MONITOR_SITES, site_file
from map_manager.four_stations import (FOUR, FOUR_15, FOUR_20, FOUR_28, FOUR_40, FOUR_42, FOUR_56, FOUR_70, FOUR_203,
                                       FOUR_TASKS, LEVEL_ONLY_TASKS, ROUTE_TASKS, DEDICATED_GRIDS,
                                       OPTIONAL_ROUTES, load_four, station_columns)
from map_manager.validator import digest, read, validation_reads
from map_manager.roundtrip import ROUNDTRIP, load_roundtrip, preview as trip_preview

ROOT = Path(__file__).resolve().parents[2]
sys.path.append(str(ROOT))
sys.path.append(str(ROOT/'src/navigation/orange_gates/src'))
from orange_gates import SOURCE, load, snapshot
from tools.uav.station_gate import station_policy as make_station_policy
from tools.uav.mn_pace import Pace

REMOTE = "tools/warehouse_monitor/console_rpc.py"
PROTOCOL = "orange-console-3"
ID = re.compile(r"[0-9a-f]{32}")
PROFILES = {"ugv": "车载系留", "fixed": "固定系留"}
TASKS = {
    FOUR: ("四站测试", "右排低空 8 点", "从实测车位载机归位 S29 → 人工解锁 → S29 ↑ S28 ↓ S27 ↑ S26 ↓ → 精准返顶 · 不拍照", "mission_mn_four"),
    FOUR_28: ("四站测试", "右排 28 点", "从实测车位载机归位 S29 → 人工解锁 → 第 2–8 行逐点悬停，S29 ↑ S28 ↓ S27 ↑ S26 ↓ → 精准返顶 · 不拍照、不扫码", "mission_mn_four"),
    FOUR_20: ("十站测试", "右排低空 20 点", "从实测车位载机归位 S29 → 人工解锁 → S29 至 S20 逐列往返第 2、3 行 → S20 精准返顶 · 每点拍一张全分辨率灰度图，缺拍继续，落地上锁后保存到板端", "mission_mn_four"),
    ROUNDTRIP: ("地面测试", "载机长距离往返", "实测车位 → 第 1 列走廊中央 → 原地掉头 → 回到出发车位和朝向 · 全程上锁", "mission_mn_roundtrip"),
    FOUR_40: ("二十站测试", "右排低空 40 点", "从实测车位载机归位 S29 → 人工解锁 → S29 至 S10 逐列往返第 2、3 行 → S10 自动返顶降落 · 仅快速与深度兜底下压，飞手全程监护 · 不拍照、不扫码", "mission_mn_four"),
    FOUR_56: ("28 站测试", "右排低空 56 点", "载机归位 S29 → 人工解锁 → S29 至 S02 逐列往返第 2、3 行 → S02 精准返顶 · 仅快速与深度兜底下压 · 不拍照、不扫码", "mission_mn_four"),
    FOUR_70: ("十站测试", "右排 70 点", "载机归位 S29 → 人工解锁 → S29 至 S20 逐列往返第 2–8 行 → S20 自动精准返顶 · 仅快速与深度兜底下压 · 不拍照、不扫码", "mission_mn_four"),
    FOUR_203: ("29 站巡检", "右排整面 203 点 · 标准档", "S29 至 S01 逐列往返 02–08 行 → R01-08 后沿原列逐行降至 02 行（不计点）→ S01 精准返顶 · 不拍照、不扫码", "mission_mn_four"),
    FOUR_15: ("五站测试", "右排隔行隔列 15 点", "载机归位 S29 → 人工解锁 → 奇数列 03、05、07 行往复 → S21 第 07 行精准返顶 · 不拍照、不扫码", "mission_mn_four"),
    FOUR_42: ("十四站测试", "右排隔行隔列 42 点", "载机归位 S29 → 人工解锁 → 奇数列 03、05、07 行往复 → S03 第 03 行精准返顶 · 不拍照、不扫码", "mission_mn_four"),
    ROUTE_TASKS['left8']: ("四站测试", "左排低空 8 点", "载机归位 L29 → 人工解锁 → L29 至 L26 逐列往返第 2、3 行 → L26 精准返顶 · 不拍照、不扫码", "mission_mn_four"),
    ROUTE_TASKS['left20']: ("十站测试", "左排低空 20 点", "载机归位 L29 → 人工解锁 → L29 至 L20 逐列往返第 2、3 行 → L20 精准返顶 · 不拍照、不扫码", "mission_mn_four"),
    ROUTE_TASKS['left28']: ("四站测试", "左排 28 点", "载机归位 L29 → 人工解锁 → L29 至 L26 逐列往返第 2–8 行 → L26 精准返顶 · 不拍照、不扫码", "mission_mn_four"),
    ROUTE_TASKS['rl16']: ("八站测试", "右排转左排低空 16 点", "载机归位 R29 → 人工解锁 → 右排至 R26 → 同列换面至 L26 → 左排返回 L29 精准返顶 · 第 2、3 行，一次起降，不拍照、不扫码", "mission_mn_four"),
    ROUTE_TASKS['rl56']: ("八站测试", "右排转左排 56 点", "载机归位 R29 → 人工解锁 → 右排至 R26 → 同列换面至 L26 → 左排返回 L29 精准返顶 · 第 2–8 行，一次起降，不拍照、不扫码", "mission_mn_four"),
    "uav_mn_follow": ("点 1 自动", "车顶起降与跟随 2 m", "预紧 → CH6 开包 → 人工解锁 → 车顶起飞 → 直行跟随 → 停稳返顶降落", "mission_mn_follow"),
    "uav_test7": ("test7", "双站扫码", "预紧一次 → CH6 开包确认 → 载机归位 P1，左站扫码 → 随动至 P2 → 右站扫码，精准返顶", "mission_test7"),
    "uav_manual_fixed": ("手飞", "固定系留手飞", "固定锚点自动收线，飞手控制起降", None),
    "uav_manual_ugv": ("手飞", "车载系留手飞", "移动锚点自动收线，小车驻车，飞手控制起降", None),
}
SCAN = {"uav_test7"}
TERMINAL_ONLY = {FOUR_56, FOUR_70} | LEVEL_ONLY_TASKS
HOME = {"uav_test7"} | FOUR_TASKS
ROOF = "uav_mn_follow"
ROOF_TASKS = {ROOF} | FOUR_TASKS
PREWIND = HOME | ROOF_TASKS


SITE_ERRORS = (OSError, ValueError, TypeError, KeyError, AttributeError, IndexError, OverflowError, yaml.YAMLError)


def station_policy(track):
    return make_station_policy(track, read(ROOT/'tools/ugv/pnc.yaml'))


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


@validation_reads()
def catalog(root=ROOT, cache=None, *, site_id=None, fixed_only=False, include_terminal=False,
            level_ev=False, level_task=ROUNDTRIP, pace=Pace(), only_task=None):
    """仅板端会话与终端显式加载终端专用任务。网页展示和派发校验均使用默认目录。"""
    try:
        pace.check_scope(level_task, site_id, level_ev, False)
        site = None if fixed_only else load_site(site_id, root, validate_routes=False)
        flight = level_ev and level_task != ROUNDTRIP
        if flight and (not include_terminal or site_id != 'mn_four_level' or level_task not in FOUR_TASKS):
            raise ValueError('调平巡检仅支持 MN 调平场地的指定终端任务')
        data = _catalog(root, cache, site, include_terminal=include_terminal, level_ev=level_ev and not flight,
                        level_flight=level_task if flight else None, only_task=only_task)
        if flight:
            # 场地和路线指纹与原任务相同。仅为本次选定的巡检生成独立派发版本。
            task = next((t for t in data['tasks'] if t['id'] == level_task), None)
            if not task:
                raise ValueError('场地缺少指定的调平巡检任务')
            if task.get('blocked'):
                raise ValueError(task['blocked'])
            task.update(levelEv=True, capturePhotos=False)
            if task['id'] == FOUR_20:
                task['route'] = '载机归位 S29 → 人工解锁 → 低空 20 点 → S20 精准返顶 · 不拍照、不扫码'
            task['revision'] = digest([task['revision'], 'level_pose', False])
            if pace.mode != 'standard':
                task.update(pace=pace.as_dict(), dwell=pace.dwell(task['dwell']))
                for stop in task['stops']:
                    stop['seconds'] = task['dwell']
                task['revision'] = digest([task['revision'], 'mn-pace-v2', task['pace'], task['dwell']])
            data['levelTask'] = level_task
        return data
    except SITE_ERRORS as exc:
        if site_id is not None or fixed_only:
            raise ValueError(site_error(exc)) from exc
        return dict(_catalog(root, cache, None), siteError=site_error(exc))


def binding_pace(binding, *, simulated=False):
    """标准任务无附加字段。接回、派发与准备都绑定同一档位。"""
    if not binding or 'pace' not in binding:
        return Pace()
    pace = Pace.parse(binding['pace'])
    if pace.mode == 'standard':
        raise ValueError('标准任务不应附带提速配置')
    return pace


def start_catalog(body, *, simulated=False, import_task=None, state=None):
    """旧的 levelEv 启动请求始终绑定地面往返。巡检还须显式绑定趟次和版本。"""
    flight = body.get('levelFlight')
    target = body.get('terminalTask')
    if 'terminalTask' in body and (
            body.get('profile') != 'ugv' or 'levelEv' in body or 'levelFlight' in body
            or not isinstance(target, str) or target not in (FOUR_TASKS - LEVEL_ONLY_TASKS | {ROUNDTRIP})
            or body.get('siteId') not in ('mn_four', 'mn_four_level')):
        raise ValueError('终端任务与底座模式不符')
    if 'levelFlight' in body and (body.get('levelEv') is not True or not isinstance(flight, dict)
            or set(flight) - {'pace', 'importDigest'} != {'taskId', 'id', 'revision'} or not isinstance(flight['taskId'], str)
            or flight['taskId'] not in FOUR_TASKS or not isinstance(flight['id'], str)
            or not ID.fullmatch(flight['id'])):
        raise ValueError('调平巡检启动绑定无效')
    if import_task is not None or (flight and 'importDigest' in flight):
        # 只有验签入口能传进程内任务对象。旧的 JSON RPC 不能直接指定内容或路径。
        if (import_task is None or state is None or not flight or 'importDigest' not in flight
                or body.get('profile') != 'ugv' or body.get('siteId') not in MONITOR_SITES
                or body.get('siteId') != import_task.get('site')):
            raise ValueError('导入任务仅能通过已验签入口启动')
        from import_route import freeze
        return freeze(state, flight, import_task)
    return catalog(site_id=body.get('siteId'), fixed_only=body.get('profile') == 'fixed',
                   include_terminal=bool(flight or target), level_ev=body.get('levelEv') is True,
                   only_task=flight['taskId'] if flight else (ROUNDTRIP if body.get('levelEv') else target),
                   level_task=flight['taskId'] if flight else ROUNDTRIP,
                   pace=binding_pace(flight, simulated=simulated))


def flight_binding(trip):
    result = {k: trip[k] for k in ('taskId', 'id', 'revision')}
    if 'importDigest' in trip:
        result['importDigest'] = trip['importDigest']
    if 'pace' in trip:
        result['pace'] = Pace.parse(trip['pace']).as_dict()
    return result


def expected_flight(task, key):
    trip = dict(taskId=task['id'], id=key, revision=task['revision'])
    if 'importDigest' in task:
        trip['importDigest'] = task['importDigest']
    if 'pace' in task:
        trip['pace'] = task['pace']
    return flight_binding(trip)


def map_version(root, site):
    name = site.uav['map_id']
    version = read(root / "tools/warehouse_monitor/tasks.json")["maps"][name]
    if (site.uav["map_sha256"] != version["sha256"] or
            not re.fullmatch(re.escape(name) + r"-\d{1,24}-\d{1,15}", version["key"])):
        raise ValueError("任务与地图版本或指纹不一致")
    return version


def site_info(root, cache, site, version):
    name = site.uav['map_id']
    title = read(site_file(root, site.site_id)).get("title") or site.site_id
    info = dict(siteId=site.site_id, title=str(title), siteSignature=site.signature,
                revision=digest(['base-v2', site.signature, site.calibration_sha256, version]),
                mapId=name, mapKey=version["key"], mapSha256=version["sha256"],
                ugvMapId=site.ugv["map_id"] if site.ugv else None,
                floorId=site.ugv["floor_id"] if site.ugv else None,
                calibration=site.calibration_sha256 if site.ugv else None,
                cacheOk=None if cache is None else cache_matches(cache, version))
    if site.ugv and site.ugv.get('parked_only'):
        info['parkedOnly'] = True
    if site.ugv and site.ugv.get('roof_only'):
        info.update(roofOnly=True, warehouseBounds=[site.uav['warehouse_min_m'],site.uav['warehouse_max_m']])
    return info


def _catalog(root, cache, site, *, include_terminal=False, level_ev=False, level_flight=None, only_task=None):
    name = site.uav['map_id'] if site else None
    version = map_version(root, site) if site else None
    info = site_info(root, cache, site, version) if site else None
    tasks, public = [], []
    for key, (label, title, text, script) in TASKS.items():
        if key in TERMINAL_ONLY and not include_terminal:
            continue
        # 仅为本次绑定的调平巡检生成任务，普通底座没有可派发版本。
        if key in LEVEL_ONLY_TASKS and key != level_flight:
            continue
        fixed = key == "uav_manual_fixed"
        if not fixed and (not site or not site.ugv or (script and not site.paths)):
            continue
        if not fixed:
            if site.ugv.get("roof_only"):
                allowed = FOUR_TASKS if "four_stations" in site.paths else set()
                if set(site.paths) == {'roof_follow', 'ugv_grid'}:
                    allowed = {ROOF}
                if "roundtrip" in site.paths:
                    allowed = allowed | {ROUNDTRIP}
                if key not in allowed or (key in OPTIONAL_ROUTES and OPTIONAL_ROUTES[key] not in site.paths):
                    continue
            elif key in ROOF_TASKS or key == ROUNDTRIP:
                continue
        if key not in TERMINAL_ONLY and not fixed:
            public.append(key)
        if only_task is not None and key != only_task:
            continue
        task = dict(id=key, title=title, label=label, route=text, automatic=bool(script),
                    manual=not script, attachProfile="fixed" if fixed else "ugv",
                    mapId=None if fixed else name, mapKey=None if fixed else version["key"],
                    fixed=key in SCAN, points=[], stops=[])
        if not fixed:
            task.update(siteId=site.site_id, siteSignature=site.signature)
        task["dllObserver"] = key in {"uav_test7"}
        try:
            _populate(site, task, level_ev, script)
        except SITE_ERRORS as exc:
            task['blocked'] = title + '不可用，禁止启动。' + site_error(exc)
        task["revision"] = hashlib.sha256(json.dumps(task, sort_keys=True).encode()).hexdigest()
        tasks.append(task)
    if info:
        if 'four_stations' in site.paths:
            info['fourStations'] = True
            count = max((len(station_columns(k))+1 for k in public if k in FOUR_TASKS), default=0)
        else:
            count = max((len(t["ugvTrack"]["points"]) for t in tasks if t.get("ugvTrack")), default=0)
        # 单项内容由请求中的 revision 绑定，公用版本不依赖其他任务的可用性。
        info.update(taskIds=public, trackPoints=count)
    return dict(protocol=PROTOCOL, tasks=tasks, site=info, maps={name: version} if site else {},
                siteId=site.site_id if site else None, siteSignature=site.signature if site else None)


def _populate(site, task, level_ev, script):
    key, title = task['id'], task['title']
    if key == ROUNDTRIP:
        task.update(groundOnly=True, fixed=True)
        try:
            track, revision = load_roundtrip(site, level_ev=level_ev)
            turn = '第 1 列掉头'
            if level_ev:
                turn = f"{track['length_m']/2:g} m 折返点掉头"
                task.update(levelEv=True, title='调平定位接入 PX4 · 上锁载机往返',
                            route=f'实测车位 → {turn} → 返回出发车位并恢复朝向 · 全程上锁')
            task.update(ugvTrack=track, routeRevision=revision, dwell=track['sample_s'],
                        points=trip_preview(site, track),
                        stops=[dict(index=i, name=name, seconds=track['sample_s']) for i,name in
                               enumerate(('点 1 出发', turn, '点 1 返回'))])
        except SITE_ERRORS as exc:
            task['blocked'] = '地面往返不可用。' + site_error(exc)
    elif script:
        task.update(height=.7, hover=3, landVel=.1,
                    delay=3, prewind=key in HOME, returnBeforeArm=key in HOME)
    if key in HOME:
        task["recordBeforeHome"] = True
    if key in FOUR_TASKS:
        try:
            route, track, revision = load_four(site, key)
        except SITE_ERRORS as exc:
            if key not in DEDICATED_GRIDS:
                raise
            route, track, revision = load_four(site, key, geometry_only=True)
            task['blocked'] = title + '仅供预览，禁止启动。' + site_error(exc)
        targets = [p for s in track['stations'] for p in s['targets']]
        level = 'row02_uav_map_z_m' in route
        rows = ([p['uav_map'][2] for p in track['stations'][0]['targets']]
                if level else route['rows_agl_m'])
        if key in ROUTE_TASKS.values():
            # rows 仍表示首站。左右架面的机图行高分别取各自第一站。
            task['rowsByFace'] = {}
            for station in track['stations']:
                face = station['name'][0]
                if face not in task['rowsByFace']:
                    task['rowsByFace'][face] = [p['uav_map'][2] for p in station['targets']]
        task.update(ugvTrack=track, routeRevision=revision, stationPolicy=station_policy(track),
                    fixed=True, heightFrame='uav_map' if level else 'agl',
                    height=rows[0], rows=rows,
                    hover=route['initial_hover_s'], dwell=route['point_hover_s'],
                    points=[p['uav_map'] for p in targets],
                    stops=[dict(index=i, name=p['name'], seconds=route['point_hover_s'])
                           for i,p in enumerate(targets)])
    if key == ROOF:
        from map_manager.roof import flight_preview, load_roof
        route, track, revision = load_roof(site)
        task.update(ugvTrack=track, routeRevision=revision, height=route['height_map_m'],
                    fixed=True, points=flight_preview(site, track),
                    heightFrame='map', hover=route['hover_s'], prewind=True)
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


def captures_photos(task):
    return task["id"] == FOUR_20 and task.get("capturePhotos", True) is True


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
            if data.get('levelTask') and body.get('levelEv') is not True:
                raise ValueError('调平巡检缺少定位模式')
            common |= {"siteId","siteSignature","observedMap","switchMap","siteRevision"}
            if (not data.get("siteId") or body.get("siteRevision") != data["site"]["revision"]
                    or any(body.get(k) != data[k] for k in ("siteId","siteSignature"))):
                raise ValueError("场地版本已变化")
            validate_map_confirmation(data["site"], body)
            if 'terminalTask' in body:
                if ('levelEv' in body or len(data['tasks']) != 1 or data['tasks'][0].get('blocked')
                        or data['tasks'][0]['id'] != body['terminalTask']):
                    raise ValueError('终端任务与启动目录不符')
                common.add('terminalTask')
            if "levelEv" in body:
                if (body["levelEv"] is not True or body["siteId"] not in MONITOR_SITES or body["switchMap"]
                        or (body["siteId"] == BCLEAR and not data.get("levelTask"))):
                    raise ValueError("调平外部定位只允许 MN 调平场地，不能切图")
                common.add("levelEv")
                if data.get('levelTask'):
                    task = next(t for t in data['tasks'] if t['id'] == data['levelTask'])
                    flight = body.get('levelFlight')
                    if ((body["siteId"] == BCLEAR and not task.get('importDigest'))
                            or not isinstance(flight, dict) or not isinstance(flight.get('id'), str)
                            or not ID.fullmatch(flight['id']) or task.get('blocked')
                            or flight != expected_flight(task, flight['id'])):
                        raise ValueError('本次调平巡检任务或版本不符')
                    common.add('levelFlight')
                elif not any(t['id'] == ROUNDTRIP and t.get('levelEv') is True and t.get('groundOnly')
                             and not t.get('blocked') for t in data['tasks']):
                    raise ValueError('调平地面往返任务缺失或不可用')
        if set(body) != common | {"profile", "confirmed"} or body["confirmed"] is not True or not isinstance(body["profile"], str) or body["profile"] not in PROFILES:
            raise ValueError("请确认底座与收线方式")
    elif verb in ("prepare", "submit"):
        task = next((t for t in data["tasks"] if body.get("taskId") == t["id"]), None)
        if "levelEv" in body:
            if (body["levelEv"] is not True or data["siteId"] not in MONITOR_SITES
                    or not task or not task.get('levelEv')
                    or (data["siteId"] == BCLEAR and not task.get('importDigest'))):
                raise ValueError("调平外部定位与本次任务不符")
            common.add("levelEv")
        if task and body.get("levelEv", False) is not task.get("levelEv", False):
            raise ValueError("路线与外部定位模式不符")
        if task and 'pace' in task:
            if Pace.parse(body.get('pace')).as_dict() != task['pace']:
                raise ValueError('提速配置与本趟任务不符')
            common.add('pace')
        # 网页仍使用原始目录与版本。仅允许本趟 20 点显式关闭，不能污染后续任务。
        if task and task["id"] == FOUR_20 and task.get('levelEv') and body.get("capturePhotos") is not False:
            raise ValueError('调平巡检须明确关闭拍照')
        if task and task["id"] == FOUR_20 and body.get("capturePhotos") is False:
            common.add("capturePhotos")
            task = dict(task, capturePhotos=False)
        if not task or set(body) != common | {"taskId", "revision", "mapKey", "confirmed"}:
            raise ValueError("请选择新版任务")
        if task.get("blocked"):
            raise ValueError(task["blocked"])
        if task['id'] in FOUR_TASKS and (load(SOURCE) != snapshot()['values']
                or task.get('stationPolicy') != station_policy(task['ugvTrack'])):
            raise ValueError('车位、避障或控线策略已变化，请在地面重启底座')
        if (body["revision"] != task["revision"] or body["mapKey"] != task["mapKey"]
                or body["confirmed"] is not True):
            raise ValueError("任务配置或确认已失效")
        return task
    elif verb not in ("stop", "cancel", "cancel_ground") or set(body) != common:
        raise ValueError("不支持的控制请求")
