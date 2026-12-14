"""Shared stack catalog, process-mode checks and lamp rendering (no board I/O)."""
from pathlib import Path
import re
import sys

SCRIPTS = Path(__file__).resolve().parents[2] / "scripts"
if str(SCRIPTS) not in sys.path:
    sys.path.insert(0, str(SCRIPTS))
import stack_ctl  # noqa: E402

MAP_ID_RE = re.compile(r"^[A-Za-z0-9_-]{1,160}$")
RESTARTABLE_MODULES = set(stack_ctl.FREE_STOP_MODULES)
QUICK_RESTART_MODULES = ("ego_planner", "reloc")
MAP_MODULES = {"reloc", "car_bridge", "drone_gateway", "ego_planner"}

MODULE_META = {
    "fusion": dict(label="定位融合", desc="FAST-LIO2 + 重力对齐"),
    "reloc": dict(label="重定位", desc="先验地图对齐与 TF"),
    "car_bridge": dict(label="小车坐标桥", desc="M65 位姿与车机外参"),
    "recorder": dict(label="同步录包", desc="通道 6 机包 + M65 车包"),
    "winch": dict(label="系留绞盘", desc="三挡收放线与串行预收"),
    "car_motion": dict(label="M65 运动控制", desc="单目标跟进与停车复核"),
    "drone_gateway": dict(label="飞行网关", desc="安全包络、装参与慢降"),
    "ego_planner": dict(label="EGO 规划执行", desc="先验栅格与轨迹执行"),
    "camera_scan": dict(label="相机与扫码", desc="OV13855 双路 + AprilTag + QR 读码"),
}

PROFILE_DEBUG_KEYS = {
    "debug_car_winch": True,
    "debug_lidar": True,
}


def _meta_conflict(mod, actual, expected):
    for key, wanted in expected.items():
        if key in actual and (type(actual[key]) is not type(wanted) or actual[key] != wanted):
            return f"{mod}.{key}={actual[key]!r}（要求 {wanted!r}）"
        if key not in actual:
            return f"{mod} 缺少工况字段 {key}"
    return ""


def _profile_expected_meta(profile_name):
    spec = stack_ctl.PROFILE_SPECS[profile_name]
    defaults = spec.get("defaults", {})
    expected = {}
    if "fusion" in spec["modules"] and "send_to_mavros" in defaults:
        expected["fusion"] = dict(send_to_mavros=bool(defaults["send_to_mavros"]))
    if "winch" in spec["modules"]:
        w = {} if PROFILE_DEBUG_KEYS.get(profile_name) else dict(mock=False)
        if "winch_anchor" in defaults:
            w["anchor_mode"] = defaults["winch_anchor"]
        if "winch_debug" in defaults:
            w["debug_mode"] = bool(defaults["winch_debug"])
        if w:
            expected["winch"] = w
    if "drone_gateway" in spec["modules"]:
        g = dict(enable_output=True)
        if "allow_planner_motion" in defaults:
            g["allow_planner_motion"] = bool(defaults["allow_planner_motion"])
        expected["drone_gateway"] = g
    return expected


def evaluate_profiles(modules):
    states = {}
    ready_profiles = []
    for name, spec in stack_ctl.PROFILE_SPECS.items():
        req_mods = list(spec["modules"])
        expected_meta = _profile_expected_meta(name)
        missing = []
        optional = []
        degraded = []
        conflicts = []
        map_dirs = set()
        running_count = 0
        for mod in req_mods:
            info = modules.get(mod) or {}
            st = info.get("state", "STOPPED")
            if (mod == "recorder" and name in ("tether_test2_base", "tether_scan_base", "tether_fixed_base")
                    and (st != "RUNNING" or type((info.get("meta") or {}).get("car_bag")) is not bool)):
                optional.append(mod)
                continue
            if st == "RUNNING":
                running_count += 1
                if mod in MAP_MODULES:
                    map_dir = (info.get("meta") or {}).get("map_dir")
                    if map_dir:
                        map_dirs.add(map_dir)
                if mod in expected_meta:
                    err = _meta_conflict(mod, info.get("meta") or {}, expected_meta[mod])
                    if err:
                        conflicts.append(err)
            elif st in ("DEGRADED", "DEAD"):
                degraded.append(mod)
            else:
                missing.append(mod)
        if len(map_dirs) > 1:
            conflicts.append("底座模块使用了不同地图")
        if conflicts:
            state = "conflict"
            detail = "工况冲突：" + "；".join(conflicts)
        elif not missing and not degraded:
            state = "ready"
            detail = ("飞行模块就绪，录包未确认" if optional else f"全部 {len(req_mods)} 个模块运行中")
            ready_profiles.append(name)
        elif running_count > 0 or degraded:
            state = "partial"
            parts = []
            if missing:
                parts.append("未启 " + ", ".join(missing))
            if degraded:
                parts.append("异常 " + ", ".join(degraded))
            detail = "；".join(parts)
        else:
            state = "stopped"
            detail = "未启动"
        states[name] = dict(
            state=state,
            runningCount=running_count,
            totalCount=len(req_mods),
            missing=missing, optional=optional,
            degraded=degraded,
            conflicts=conflicts,
            mapId=Path(next(iter(map_dirs))).name if len(map_dirs) == 1 else None,
            detail=detail,
        )
    return states, ready_profiles


def profile_catalog():
    items = []
    for name, spec in stack_ctl.PROFILE_SPECS.items():
        items.append(dict(
            id=name,
            description=spec["description"],
            modules=list(spec["modules"]),
            defaults=dict(spec.get("defaults") or {}),
            debug=bool(PROFILE_DEBUG_KEYS.get(name, False)),
        ))
    return items


def _format_meta_brief(mod, meta):
    if not meta:
        return ""
    parts = []
    if mod == "fusion":
        if meta.get("send_to_mavros") is False:
            parts.append("无飞控调试")
        if meta.get("ev_mode"):
            parts.append(f"ev={meta['ev_mode']}")
        if meta.get("voxel_size"):
            parts.append(f"voxel={meta['voxel_size']}")
    elif mod == "winch":
        if meta.get("anchor_mode"):
            parts.append("移动锚点" if meta["anchor_mode"] == "car" else "固定锚点")
        if meta.get("debug_mode"):
            parts.append("被动调试")
        if meta.get("mock"):
            parts.append("模拟")
    elif mod == "drone_gateway":
        if meta.get("enable_output") is False:
            parts.append("预览不输出")
        elif meta.get("allow_planner_motion") is False:
            parts.append("仅竖直")
        else:
            parts.append("允许规划")
    elif mod == "recorder":
        parts.append("含车包" if meta.get("car_bag") else "仅机包")
    return " · ".join(parts)


def merge_module_lamps(modules, stack_health=None):
    """Merge process-level stack_ctl status with live ROS stackHealth into 5-level lamps."""
    health = stack_health if isinstance(stack_health, dict) else {}
    merged = {}
    for mod in stack_ctl.ALL_MODULES:
        base = dict(modules.get(mod) or dict(
            name=mod, label=MODULE_META.get(mod, {}).get("label", mod),
            desc=MODULE_META.get(mod, {}).get("desc", ""),
            running=False, state="STOPPED", pids=[], meta={},
            restartable=mod in RESTARTABLE_MODULES,
            quickRestart=mod in QUICK_RESTART_MODULES,
            fcuGuarded=mod in stack_ctl.FCU_GUARDED_MODULES,
        ))
        ros = health.get(mod) if isinstance(health.get(mod), dict) else None
        st = base.get("state", "STOPPED")
        brief = _format_meta_brief(mod, base.get("meta") or {})
        if st == "STOPPED":
            lamp, lamp_text = "stopped", "已停止"
            detail = "未启动"
        elif st in ("DEGRADED", "DEAD"):
            lamp, lamp_text = "error", "进程异常" if st == "DEGRADED" else "已退出"
            detail = f"存活 {len(base.get('pids') or [])}/{base.get('expectedProcs') or 1}"
        elif ros is None:
            lamp, lamp_text = "starting", "运行中"
            detail = brief or "进程运行中，等待遥测"
        else:
            ros_state = str(ros.get("state") or "")
            ros_detail = str(ros.get("detail") or "")
            if mod == "fusion":
                if ros.get("ok"):
                    lamp, lamp_text = "ready", "已就绪"
                else:
                    lamp, lamp_text = "starting", "初始化中"
            elif mod == "reloc":
                if ros.get("ok"):
                    lamp, lamp_text = "ready", "已重定位"
                elif ros_state in ("FAILED", "ERROR"):
                    lamp, lamp_text = "error", "定位异常"
                else:
                    lamp, lamp_text = "starting", ros_state or "等待定位"
            elif mod == "car_bridge":
                if ros.get("ok"):
                    lamp, lamp_text = "ready", "已对齐"
                elif ros.get("online"):
                    lamp, lamp_text = "warn", "待地图校验"
                else:
                    lamp, lamp_text = "warn", "等待小车"
            elif mod == "recorder":
                if ros.get("healthy") is False:
                    lamp, lamp_text = "error", "录包异常"
                elif ros_state == "REC":
                    lamp, lamp_text = "ready", "录包中"
                elif ros.get("ok"):
                    lamp, lamp_text = "ready", "待命"
                else:
                    lamp, lamp_text = "starting", "等待就绪"
            elif mod == "winch":
                mode = str(ros.get("mode") or "")
                if mode == "FAULT" or ros.get("communicationError"):
                    lamp, lamp_text = "error", "绞盘故障"
                elif base.get("meta", {}).get("mock"):
                    lamp, lamp_text = "warn", "模拟绞盘"
                elif base.get("meta", {}).get("debug_mode"):
                    lamp, lamp_text = "warn", "调试态"
                elif ros.get("ok"):
                    lamp, lamp_text = "ready", f"就绪 · {mode}" if mode else "已就绪"
                elif mode == "DISABLED":
                    lamp, lamp_text = "warn", "已停用"
                else:
                    lamp, lamp_text = "starting", mode or "等待绞盘"
            elif mod == "car_motion":
                if ros_state in ("STOP_UNCONFIRMED", "FAULT"):
                    lamp, lamp_text = "error", "停车未确认" if ros_state == "STOP_UNCONFIRMED" else "小车故障"
                elif ros_state in ("MOVING", "PLANNING", "SETTLING", "STOPPING"):
                    lamp, lamp_text = "starting", ros_state
                elif ros.get("ok"):
                    lamp, lamp_text = "ready", "停稳就绪"
                elif ros_state == "DISCONNECTED":
                    lamp, lamp_text = "warn", "未连小车"
                else:
                    lamp, lamp_text = "starting", ros_state or "等待状态"
            elif mod == "drone_gateway":
                if ros_state == "FAULT" or ros.get("verticalAborted"):
                    lamp, lamp_text = "error", "网关故障"
                elif ros.get("ok"):
                    lamp, lamp_text = "ready", ros_state or "已就绪"
                else:
                    lamp, lamp_text = "starting", ros_state or "对齐中"
            elif mod == "ego_planner":
                need_prior = (base.get("meta") or {}).get("prior_grid") != ""
                if ros.get("executor") == "FAULT":
                    lamp, lamp_text = "error", "执行器故障"
                elif ros.get("executor") not in (None, "", "WAITING") and (
                    not need_prior or ros.get("priorGridReady") is True
                ):
                    lamp, lamp_text = "ready", "已就绪"
                else:
                    lamp, lamp_text = "starting", "等待栅格"
            elif mod == "camera_scan":
                lamp, lamp_text = ("ready", "相机与读码就绪") if ros.get("ok") else ("starting", "等待相机/角点流")
            else:
                lamp, lamp_text = ("ready", "已就绪") if ros.get("ok") else ("starting", "启动中")
            detail = " · ".join(part for part in (ros_detail, brief) if part) or lamp_text

        base.update(lamp=lamp, lampText=lamp_text, detail=detail, ros=ros)
        merged[mod] = base
    return merged


def _validate_up_options(options, profile):
    if options is None:
        options = {}
    if not isinstance(options, dict):
        raise ValueError("底座启动选项格式无效")
    allowed = {"mapId", "liveGridOnly", "noCarBag", "preview", "allowUnsyncedClock"}
    controls_car = 'car_motion' in stack_ctl.PROFILES[profile]
    if controls_car:
        allowed.update(('pncBackend', 'pncMode', 'pncConfirmed'))
    extra = set(options) - allowed
    if extra:
        raise ValueError("不支持的底座选项：" + ", ".join(sorted(extra)))
    clean = {}
    if controls_car:
        if options.get('pncConfirmed') is not True:
            raise ValueError('请在底座区重新确认控制器')
        backend, mode = options.get('pncBackend'), options.get('pncMode')
        operation = stack_ctl.pnc_operation(backend, mode)
        if profile == 'debug_car_winch' and operation in ('lower', 'laser'):
            raise ValueError('小车调试底座仅允许空车模式')
        clean.update(pncBackend=backend, pncConfirmed=True)
        if mode is not None:
            clean['pncMode'] = mode
    for flag in ("liveGridOnly", "noCarBag", "preview", "allowUnsyncedClock"):
        if flag in options:
            if type(options[flag]) is not bool:
                raise ValueError(f"选项 {flag} 须为布尔值")
            clean[flag] = options[flag]
    if "mapId" in options and options["mapId"] is not None:
        map_id = str(options["mapId"]).strip()
        if map_id:
            if not MAP_ID_RE.fullmatch(map_id):
                raise ValueError("地图目录名无效")
            clean["mapId"] = map_id
    return clean
