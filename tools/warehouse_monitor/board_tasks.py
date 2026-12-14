#!/usr/bin/env python3
"""Board RPC and tmux supervisor for the preset navigation scripts."""
from contextlib import contextmanager
import fcntl
import json
import math
import os
from pathlib import Path
import re
import shlex
import signal
import socket
import subprocess
import sys
from threading import Lock, Thread
import time
from urllib.parse import urlsplit
from xmlrpc.client import Error as XmlRpcError, ServerProxy, Transport

from board_connection import fingerprint
import board_stack
from board_stack import trip_lock_busy as _trip_lock_busy
from manual_flight_log import ManualFlightLog
from recording_status import inspect_trip_bags, recorder_snapshot
from task_dispatch import (
    CONTINUOUS_FOLLOW,
    HANDFLY_WINCH,
    MANUAL_FASTLIO,
    OPTIONAL_SUBMIT_FIELDS,
    REQUEST_ID,
    TERMINAL,
    TRACK_TASKS,
    TTL,
    catalog,
    check_attach,
    check_car_mode,
    check_damper,
    check_follow,
    check_scan_save_frames,
    check_track,
    check_vertical,
    task_for,
    vertical_profile,
)

READY = vertical_profile.LIMITS['readiness']
NAV_LIMITS = vertical_profile.LIMITS['navigation']
ROOT = Path(__file__).resolve().parent
HOME = Path.home()
WORKSPACE = ROOT.parents[1]
SCRIPTS = WORKSPACE / "scripts"
MAPS = HOME / "test_data/mapping"
NAV_OUT_ROOT = HOME / "test_data/nav_test"
BOOT = Path("/proc/sys/kernel/random/boot_id").read_text().strip()
STATE = HOME / ".cache/warehouse-monitor/board-tasks" / BOOT
SESSION = "warehouse-nav"
ENV = ("source /opt/ros/noetic/setup.bash && "
       f"source {shlex.quote(str(WORKSPACE / 'devel/setup.bash'))} && "
       f"source {shlex.quote(str(SCRIPTS / 'ros_net.sh'))}")
CONFLICT_NODE_OWNERS = {
    "/laserMapping": "fusion", "/gravity_bridge": "fusion",
    "/drone_reloc": "reloc", "/car_bridge": "car_bridge",
    "/nav_inputs": "drone_gateway", "/offboard_gateway": "drone_gateway",
    "/drone_0_ego_planner_node": "ego_planner", "/waypoint_manager": "ego_planner",
    "/trajectory_executor": "ego_planner", "/car_motion": "car_motion",
    "/tether_winch_control": "winch", "/rc_bag_recorder": "recorder",
    "/ov13855_cam": "camera_scan", "/ov13855_full_cam": "camera_scan",
    "/ov13855_apriltag_vision_node": "camera_scan", "/barcode_reader_camera": "camera_scan",
}
CONFLICT_NODES = {*CONFLICT_NODE_OWNERS, "/ywl_localization", "/ywl_init_adapter", "/fastlio_dll"}


MAX_LOGS = 200
MAX_RECENT = 12
WAIT_FCU = "板端已收到任务，等待飞控连接"
CONFIGURE_OK_RE = re.compile(
    r"网关地面装参与回读通过（run_seq=(\d+),\s*height=([0-9.]+)m,\s*land_vel=([0-9.]+)m/s）"
)
PREWIND_OK_RE = re.compile(r"绞盘串行预收通过：(.+?)（writes=(\d+)）")
CAR_LANDING_OK = "[ OK ] 本趟小车已复核停车，允许车顶下降"
CAR_FOLLOW_TASKS = {vertical_profile.TETHER_FOLLOW, vertical_profile.TETHER_FOUR_POINT,
                    vertical_profile.TETHER_SCAN, vertical_profile.TETHER_SYNC,
                    *TRACK_TASKS, CONTINUOUS_FOLLOW}
ATTACH_BAG_PREFIX = {
    vertical_profile.TETHER_FOLLOW: "tether_test2",
    vertical_profile.TETHER_FOUR_POINT: "tether_test3",
    vertical_profile.TETHER_SCAN: "tether_test4",
    vertical_profile.TETHER_SYNC: "tether_test5",
    vertical_profile.TETHER_TRACK: "tether_test6",
    vertical_profile.TETHER_SCAN_SYNC: "tether_test7",
    vertical_profile.TETHER_TASK: "test_indoor_takeoff_land",
    CONTINUOUS_FOLLOW: "continuous_follow",
    HANDFLY_WINCH: "tether_fixed",
}
GROUND_MODE_NOTES = {
    'requested': '着地上锁，已请求切回 POSCTL，等待飞控回报',
    'confirmed': '飞控已确认切回 POSCTL，可在收尾后准备下一趟',
    'unconfirmed': '自动切回 POSCTL 未确认，请保持上锁并用遥控器核对模式',
}


def log_time():
    return time.strftime("%H:%M:%S", time.localtime())


def infer_level(text):
    if "[WARN][" in text and "[ERROR][" not in text:
        return "warn"
    if any(token in text for token in ("失败", "故障", "异常", "错误", "终止", "被拒", "超时", "退出", "中断", "ERROR", "[ERR]")):
        return "error"
    if any(token in text for token in ("取消", "等待", "接管", "WARN", "[WARN]")):
        return "warn"
    if any(token in text for token in ("[ OK ]", "就绪", "成功", "已封包", "已收尾", "完成", "通过", "已确认")):
        return "ok"
    return "info"


def append_log(entries, text, level=None, allow_repeat=False):
    clean = str(text or "").strip()
    if not clean:
        return
    clean = clean[:430]
    if not allow_repeat and entries and entries[-1].get("text") == clean:
        return
    entries.append(dict(time=log_time(), text=clean, level=level or infer_level(clean)))
    if len(entries) > MAX_LOGS:
        del entries[:-MAX_LOGS]


def tmux(*args, **kwargs):
    return subprocess.run(["tmux", *args], timeout=3, **kwargs)


def session_exists():
    return tmux("has-session", "-t", "=" + SESSION, capture_output=True).returncode == 0


@contextmanager
def locked():
    STATE.mkdir(parents=True, exist_ok=True, mode=0o700)
    with (STATE / "lock").open("a") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        yield


def read(path):
    try:
        value = json.loads(path.read_text())
    except FileNotFoundError:
        return None
    return value if value.get("boot") == BOOT else None


def write(path, value):
    temp = path.with_suffix(".tmp")
    temp.write_text(json.dumps(value, ensure_ascii=False, allow_nan=False) + "\n")
    temp.replace(path)


def record_path(request_id):
    return STATE / f"{request_id}.json"


def get_record(request_id):
    return read(record_path(request_id)) if REQUEST_ID.fullmatch(request_id) else None


def save(value):
    write(record_path(value["id"]), value)


def load_recent():
    data = read(STATE / "recent.json")
    items = data.get("items") if isinstance(data, dict) else None
    return list(items) if isinstance(items, list) else []


def save_recent(items):
    write(STATE / "recent.json", dict(boot=BOOT, items=items[-MAX_RECENT:]))


def _trip_params(value):
    if value.get("vertical"):
        params = dict(value["vertical"])
        if "scanSaveFrames" in value:
            params["scanSaveFrames"] = value["scanSaveFrames"]
        if "carMode" in value:
            params["carMode"] = value["carMode"]
        if "trackId" in value:
            params["trackId"] = value["trackId"]
        if "pncMode" in value:
            params["pncMode"] = value["pncMode"]
        return params
    if value.get("follow"):
        return dict(value["follow"])
    if "skipPrewind" in value:
        return dict(skipPrewind=bool(value["skipPrewind"]))
    if "damperDeg" in value:
        return dict(damperDeg=value["damperDeg"])
    return {}


def update_recent(value):
    if not isinstance(value, dict) or not value.get("id"):
        return
    items = load_recent()
    entry = dict(
        id=value["id"],
        seq=value.get("seq"),
        taskId=value.get("taskId", ""),
        attachBase=bool(value.get("attachBase", False)),
        params=_trip_params(value),
        state=value.get("state", ""),
        message=value.get("message", ""),
        outDir=value.get("outDir", ""),
        bagPrefix=value.get("bagPrefix", ""),
        expectCarBag=bool(value.get("expectCarBag", False)),
        startedAt=value.get("startedAt"),
        endedAt=value.get("endedAt"),
        checks=value.get("checks"),
    )
    replaced = False
    for idx, item in enumerate(items):
        if item.get("id") == entry["id"]:
            items[idx] = entry
            replaced = True
            break
    if not replaced:
        items.append(entry)
    save_recent(items)


def _refresh_recent_recordings(items):
    refreshed = []
    dirty = False
    for item in items:
        cur = dict(item)
        if cur.get("outDir") and cur.get("bagPrefix"):
            checks = dict(cur.get("checks") or {})
            prev_rec = checks.get("recording") if isinstance(checks.get("recording"), dict) else {}
            new_rec = inspect_trip_bags(
                cur["outDir"],
                cur.get("bagPrefix", ""),
                expect_car_bag=bool(cur.get("expectCarBag", False)),
                session_info=prev_rec,
            )
            if new_rec != prev_rec:
                checks["recording"] = new_rec
                cur["checks"] = checks
                dirty = True
        refreshed.append(cur)
    if dirty:
        save_recent(refreshed)
    return refreshed


def active_record():
    pointer = read(STATE / "current.json")
    value = get_record(pointer["id"]) if pointer else None
    if value and value["state"] not in TERMINAL:
        if session_exists():
            return value
        value.update(state="failed", message="板端任务会话已退出，请检查运行日志", endedAt=time.time())
        append_log(value.setdefault("logs", []), value["message"], "error")
        save(value)
        update_recent(value)
    return None


def snapshot(request_id, error=None):
    active = active_record()
    recent = _refresh_recent_recordings(load_recent())
    req_record = get_record(request_id)
    latest = next((item for item in recent if item["id"] == request_id), None)
    if latest and req_record and latest.get("checks"):
        req_record["checks"] = latest["checks"]
    elif req_record and req_record.get("outDir") and req_record.get("bagPrefix"):
        checks = dict(req_record.get("checks") or {})
        prev_rec = checks.get("recording") if isinstance(checks.get("recording"), dict) else {}
        checks["recording"] = inspect_trip_bags(
            req_record["outDir"], req_record.get("bagPrefix", ""),
            expect_car_bag=bool(req_record.get("expectCarBag", False)), session_info=prev_rec,
        )
        req_record["checks"] = checks
    response = dict(boot=BOOT, active=active, request=req_record, recent=list(reversed(recent)))
    # The history list uses badges only. Keep full topic rows for the selected receipt.
    for item in response["recent"][1:]:
        if item["id"] not in (request_id, (active or {}).get("id")):
            ((item.get("checks") or {}).get("recording") or {}).pop("quality", None)
    if active:
        current = next((item for item in recent if item["id"] == active["id"]), None)
        if current and current.get("checks"):
            active["checks"] = current["checks"]
        age = time.monotonic() - active.get("healthAt", -100)
        is_fresh = age < 2
        if active.get("taskId") in TRACK_TASKS:
            # Keep a monotonic validity budget through SSH and the desktop poll cache.
            active["trackFreshMs"] = max(0, int((2 - age) * 1000))
            if active["state"] == "wait_arm" and (not is_fresh or active.get("stopRequested")):
                active.update(state="preparing", message="请保持上锁，等待本趟起点复核")
        active["canCancel"] = active["state"] == "waiting_fcu"
        active["canStop"] = (is_fresh and active.get("safeGround", False)
                             and active["state"] not in {"waiting_fcu", "stopping"}
                             and not active.get("stopRequested"))
        for field in ("deadline", "healthAt", "safeGround", "confirmAuto", "stopRequested", "boot"):
            active.pop(field, None)
    if error:
        response["error"] = str(error)
    return response


def submit(body):
    expected = {"id", "taskId", "mapKey", "confirmAuto", "remaining", "boot"}
    check_damper(body)
    check_vertical(body)
    check_follow(body)
    check_attach(body)
    check_scan_save_frames(body)
    check_car_mode(body)
    if set(body) - OPTIONAL_SUBMIT_FIELDS != expected or type(body["remaining"]) is not int or not 0 < body["remaining"] <= TTL:
        raise ValueError("下发请求无效或已过期")
    request_id = body["id"]
    task = task_for(catalog(ROOT, board=True), body["taskId"], body["mapKey"])
    check_track(body, task)
    if type(body["confirmAuto"]) is not bool or (task["automatic"] and not body["confirmAuto"]):
        raise ValueError("请确认自动起飞任务")
    previous = get_record(request_id)
    if previous:
        if previous.get('taskId') in vertical_profile.VERTICAL_TASKS:
            check_vertical(previous)
            check_scan_save_frames(previous)
        if "taskId" in previous and (
            any(previous.get(key) != body.get(key) for key in ("taskId", "mapKey", "confirmAuto", "damperDeg", "vertical", "follow", "scanSaveFrames", "carMode", "trackId", "pncMode"))
            or bool(previous.get("attachBase", False)) != bool(body.get("attachBase", False))
            or bool(previous.get("skipPrewind", False)) != bool(body.get("skipPrewind", False))
        ):
            raise ValueError("请求 ID 已用于另一任务")
        return
    if active_record():
        raise ValueError("板端已有网页任务，请先收尾")
    if session_exists():
        raise ValueError("板端上一任务会话正在退出，稍后重新下发")
    attach_base = bool(body.get("attachBase", False))
    if board_stack.job_running() or _trip_lock_busy():
        raise ValueError("底座操作或其他导航任务正在运行，请等待完成后再派发任务")
    recent = load_recent()
    next_seq = max((int(item.get("seq") or 0) for item in recent), default=0) + 1
    out_dir = ""
    bag_prefix = ""
    expect_car_bag = False
    if attach_base:
        out_dir = str(NAV_OUT_ROOT / f"{time.strftime('%Y%m%d_%H%M%S')}_{task['id']}_{request_id[:8]}")
        bag_prefix = ATTACH_BAG_PREFIX.get(task["id"], task["id"])
        modules = board_stack.collect_modules()
        map_dir = MAPS / task["mapId"] if task["mapId"] is not None else None
        board_stack.verify_base_for_task(task["id"], modules, map_dir=map_dir)
        recorder = modules.get("recorder") or {}
        expect_car_bag = (recorder.get("state") == "RUNNING" and
                          (recorder.get("meta") or {}).get("car_bag") is True)
    value = dict(id=request_id, seq=next_seq, taskId=body["taskId"], mapKey=body["mapKey"],
                 confirmAuto=body["confirmAuto"], boot=BOOT, state="waiting_fcu",
                 message=WAIT_FCU, deadline=time.monotonic() + body["remaining"],
                 safeGround=False, startedAt=time.time(), endedAt=None,
                 attachBase=attach_base, outDir=out_dir, bagPrefix=bag_prefix,
                 expectCarBag=expect_car_bag, logs=[])
    if attach_base:
        value["checks"] = initial_checks(task["id"], skip_prewind=bool(body.get("skipPrewind", False)))
    append_log(value["logs"], value["message"], "info")
    if attach_base and (recorder.get("state") != "RUNNING"
                        or type((recorder.get("meta") or {}).get("car_bag")) is not bool):
        append_log(value["logs"], "录包模块未就绪，可能缺少本趟 bag", "info")
    for field in OPTIONAL_SUBMIT_FIELDS:
        if field in body:
            value[field] = body[field]
    save(value)
    update_recent(value)
    write(STATE / "current.json", dict(id=request_id, boot=BOOT))
    command = ENV + " && exec " + shlex.join(["python3", "-B", str(Path(__file__).resolve()), "run", request_id])
    try:
        result = tmux("new-session", "-d", "-s", SESSION, "bash", "-c", command, capture_output=True, text=True)
        if result.returncode:
            raise ValueError(result.stderr.strip() or "无法创建板端任务会话")
    except (OSError, subprocess.SubprocessError, ValueError) as error:
        value.update(state="failed", message=str(error), endedAt=time.time())
        append_log(value["logs"], value["message"], "error")
        save(value)
        update_recent(value)


def control(verb, request_id):
    value = get_record(request_id)
    if verb == "cancel":
        if value is None:
            # A tombstone covers an ambiguous submit response followed by cancel.
            tomb = dict(id=request_id, boot=BOOT, state="cancelled", message="任务已取消", logs=[])
            append_log(tomb["logs"], tomb["message"], "warn")
            save(tomb)
            return
        if value["state"] in TERMINAL:
            return
        if value["state"] != "waiting_fcu":
            raise ValueError("导航已开始准备，着地上锁后可收尾")
        value.update(state="cancelled", message="已取消待启动任务", endedAt=time.time())
        append_log(value.setdefault("logs", []), value["message"], "warn")
    else:
        if value and (value["state"] == "stopping" or value["state"] in TERMINAL):
            return
        if not value or time.monotonic() - value.get("healthAt", -100) >= 2 or not value.get("safeGround"):
            raise ValueError("等待飞控确认着地并上锁")
        if value["state"] == "waiting_fcu":
            raise ValueError("该任务尚未启动，可以取消")
        value["stopRequested"] = True
        append_log(value.setdefault("logs", []), "收到收尾请求，正在通知任务脚本退出", "warn")
    save(value)
    update_recent(value)


def rpc(verb, body):
    if verb in {"stack_status", "stack_up", "stack_down", "stack_restart", "stack_pnc"}:
        # Always acquire the task lock before the stack lock. Reserve the job
        # before releasing it so a simultaneous submit cannot pass both gates.
        with locked():
            return board_stack.rpc(verb[len("stack_"):], body, has_active_task=bool(active_record()))
    request_id = body.get("id", "")
    if not isinstance(request_id, str) or (not REQUEST_ID.fullmatch(request_id)
                                            and (request_id or verb != "status")):
        raise ValueError("请求 ID 无效")
    with locked():
        try:
            if verb != "status" and body.get("boot") != BOOT:
                raise ValueError("Orange Pi 已重启，请重新下发")
            if verb == "submit":
                submit(body)
            elif verb == "resolve_attach":
                # Close the race with a delayed submit from an ambiguous SSH
                # call. Return an existing receipt or reserve this ID against delivery.
                if get_record(request_id) is None:
                    value = dict(id=request_id, boot=BOOT, state="failed", logs=[],
                                 message="板端未收到本趟派发，已关闭原请求，请重新确认")
                    append_log(value["logs"], value["message"], "warn")
                    save(value)
            elif verb in {"cancel", "stop"}:
                control(verb, request_id)
            elif verb != "status":
                raise ValueError("未知操作")
        except (OSError, ValueError, KeyError, subprocess.SubprocessError) as error:
            return snapshot(request_id, error)
        return snapshot(request_id)


def initial_checks(task_id, skip_prewind=False):
    needs_car = task_id in CAR_FOLLOW_TASKS
    needs_gw = task_id != HANDFLY_WINCH
    return dict(
        configureRun=dict(
            state="pending" if needs_gw else "na",
            runSeq=None, height=None, landVel=None,
            detail="等待网关地面装参回读" if needs_gw else "手飞底座（无导航网关）",
        ),
        prewind=dict(
            state="warn" if skip_prewind else "pending",
            writes=None,
            detail="已跳过串行预收" if skip_prewind else "等待绞盘串行预收",
        ),
        carStop=dict(
            state="pending" if needs_car else "na",
            carState="", stopConfirmed=None, allowLanding=None,
            detail="等待 M65 停车复核状态" if needs_car else "固定锚点（无小车跟进）",
        ),
        recording=dict(
            state="pending",
            sessionSwitched=False, deferred=False,
            droneBag="", carBag="", paired=False, sha256Ok=False,
            detail="等待录包会话切换",
        ),
    )


def script_command(task, damper_deg=None, vertical=None, attach_base=False, out_dir=None, follow=None,
                   skip_prewind=False, scan_save_frames="off", car_mode="path", pnc_mode=None):
    if task.get("mission"):
        return ["rosrun", "drone_inspection", "run_mission", "--mission", "missions/" + task["mission"]]
    if task["id"] == MANUAL_FASTLIO:
        return [str(SCRIPTS / "fusion.sh"), "--ev-mode", "odom", "--no-record", "--no-camera", "--no-winch"]
    if task["id"] == HANDFLY_WINCH:
        command = [str(SCRIPTS / "tether_fixed_test.sh"), "--attach-base", "--bag-prefix", "tether_fixed"]
        if out_dir:
            command += ["--out", str(out_dir)]
        if skip_prewind:
            command.append("--no-prewind")
        return command
    if task["id"] == CONTINUOUS_FOLLOW:
        body = dict(taskId=CONTINUOUS_FOLLOW, follow=follow)
        check_follow(body)
        vals = body["follow"]
        command = [
            sys.executable, "-uB",
            str(SCRIPTS / "nav_test/mission_sdk/examples/continuous_follow.py"),
            "--attach-base",
            "--map", str(MAPS / task["mapId"]),
            "--frames", str(SCRIPTS.parent / "src/localization/car_bridge/config/map_frame_indoor_fly.yaml"),
            "--reloc-config", str(SCRIPTS.parent / "src/localization/drone_relocalization/config/indoor.yaml"),
            "--height", str(vals["height"]),
            "--step-distance", str(vals["step_distance"]),
            "--steps", str(vals["steps"]),
            "--hover", str(vals["hover"]),
            "--land-vel", str(vals["land_vel"]),
        ]
        if out_dir:
            command += ["--out", str(out_dir)]
        return command
    if task["id"] == "test12_ywl":
        return [str(SCRIPTS / "nav_test12.sh"), "--ywl"]
    if task["id"] in (vertical_profile.TETHER_SYNC, *TRACK_TASKS):
        if not attach_base:
            raise ValueError(task["id"].replace("tether_", "系流") + " 仅支持附着常驻底座运行")
        command = [str(SCRIPTS / ("nav_" + task["id"] + ".sh"))]
        if task["id"] == vertical_profile.TETHER_SYNC:
            command += ["--car-mode", vertical_profile.validate_car_mode(car_mode)]
        if task["id"] == vertical_profile.TETHER_SCAN_SYNC:
            command += ["--scan-save-frames", vertical_profile.validate_scan_save_frames(scan_save_frames)]
            if pnc_mode is not None:
                if pnc_mode not in ("laser", "full"):
                    raise ValueError("test7 载机模式无效")
                command += ["--pnc-mode", pnc_mode]
        if out_dir:
            command += ["--out", str(out_dir)]
        return command
    if task["id"] in vertical_profile.VERTICAL_TASKS:
        command = [str(SCRIPTS / "nav_test_indoor_takeoff_land.sh")]
        if task["id"] == vertical_profile.TETHER_FOLLOW:
            command = [str(SCRIPTS / "nav_tether_test2.sh")]
            if attach_base:
                command.append("--attach-base")
        elif task["id"] in (vertical_profile.TETHER_FOUR_POINT, vertical_profile.TETHER_SCAN):
            if not attach_base:
                raise ValueError(task["id"].replace("tether_", "系流") + " 仅支持附着常驻底座运行")
            command = [str(SCRIPTS / ("nav_" + task["id"] + ".sh")), "--attach-base"]
            if task["id"] == vertical_profile.TETHER_SCAN:
                command += ["--scan-save-frames", vertical_profile.validate_scan_save_frames(scan_save_frames)]
        elif task["id"] == vertical_profile.TETHER_TASK:
            if attach_base:
                command.append("--attach-base")
            command.append("--tether-fixed")
        if attach_base and out_dir:
            command += ["--out", str(out_dir)]
        values = vertical_profile.validate_web(task["id"], vertical)
        for key, value in values.items():
            command += ["--" + key.replace('_', '-'), str(value)]
        return command
    command = [str(SCRIPTS / ("nav_" + task["id"] + ".sh"))]
    if task["id"].startswith("test_indoor"):
        command += ["--map", str(MAPS / task["mapId"]),
                    "--nav-config", str(SCRIPTS / "nav_test/indoor_fly_nav.yaml"),
                    "--map-frame", str(SCRIPTS.parent / "src/localization/car_bridge/config/map_frame_indoor_fly.yaml"),
                    "--ev-mode", "odom"]
    if damper_deg is not None:
        check_damper(dict(taskId=task["id"], damperDeg=damper_deg))
        command += ["--damper-deg", str(damper_deg)]
    return command


def check_map(data, task):
    if task["mapId"] is None:
        return
    if task.get("mission"):
        import yaml
        preset = WORKSPACE / "src/navigation/drone_inspection/missions" / task["mission"]
        if fingerprint(preset) != task["missionSha256"]:
            raise ValueError("任务 YAML 版本已改变")
        folder = (preset.parent / Path(yaml.safe_load(preset.read_text())["map"]["dir"]).expanduser()).resolve()
        info = (folder / "map_world.pcd").stat()
        if (f"{folder.name}-{info.st_mtime_ns}-{info.st_size}" != task["mapKey"]
                or fingerprint(folder / "map_world.pcd") != task["mapSha256"]):
            raise ValueError("巡检任务地图版本已改变")
        return
    expected = data["maps"][task["mapId"]]
    path = MAPS / task["mapId"] / "map_world.pcd"
    info = path.stat()
    key = f"{task['mapId']}-{info.st_mtime_ns}-{info.st_size}"
    if key != expected["key"] or fingerprint(path) != expected["sha256"]:
        raise ValueError("板端 PCD 版本或 SHA-256 已变化，请更新任务目录与电脑缓存")


class FlightStatus:
    def __init__(self, rospy, task):
        from diagnostic_msgs.msg import DiagnosticArray
        from mavros_msgs.msg import EstimatorStatus, ExtendedState, State
        from nav_msgs.msg import Odometry
        from std_msgs.msg import String

        self.lock = Lock()
        self.ros_time = rospy.Time.now
        self.latest = {}
        self.prepared_at = None
        self.subscribers = [
            rospy.Subscriber("/mavros/state", State, self.set, callback_args="fcu", queue_size=3),
            rospy.Subscriber("/mavros/extended_state", ExtendedState, self.set, callback_args="ext", queue_size=3),
        ]
        if task["id"] == MANUAL_FASTLIO:
            self.subscribers.append(rospy.Subscriber("/fastlio/vision_odom", Odometry, self.set,
                                                     callback_args="vision_odom", queue_size=1))
            return
        for topic, name, callback in [
            ("session", "rc_session", self.status), ("health", "rc_health", self.status),
            ("status", "rc_status", self.text_status), ("bag_path", "rc_path", self.text_status),
        ]:
            self.subscribers.append(rospy.Subscriber("/rc_record/" + topic, String, callback,
                                                     callback_args=name, queue_size=3))
        if task["id"] == HANDFLY_WINCH:
            from tether_winch_control.msg import WinchStatus
            self.subscribers.append(rospy.Subscriber("/tether_winch_control/status", WinchStatus, self.set,
                                                     callback_args="winch", queue_size=1))
            self.subscribers.append(rospy.Subscriber("/fastlio/odom_world", Odometry, self.set,
                                                     callback_args="fastlio", queue_size=1))
            return
        self.subscribers.extend([
            rospy.Subscriber("/mavros/estimator_status", EstimatorStatus, self.set,
                             callback_args="estimator", queue_size=3),
            rospy.Subscriber("/fastlio/odom_world", Odometry, self.set, callback_args="fastlio", queue_size=1),
            rospy.Subscriber("/dll_localization/status", DiagnosticArray, self.set, callback_args="dll", queue_size=1),
            rospy.Subscriber("/ywl/status", DiagnosticArray, self.set, callback_args="ywl", queue_size=1),
            rospy.Subscriber("/ywl/odom", Odometry, self.set, callback_args="ywl_pose", queue_size=1),
        ])
        if task["id"] in TRACK_TASKS:
            self.subscribers.append(rospy.Subscriber("/" + task["id"] + "/status", String, self.status,
                                                     callback_args="track", queue_size=1))
        for topic, name in (("/drone_nav/gateway_status", "gateway"), ("/drone_nav/input_status", "input"),
                            ("/drone_reloc/status", "reloc"), ("/drone_reloc/result", "result"),
                            ("/car_motion/status", "car_motion")):
            self.subscribers.append(rospy.Subscriber(topic, String, self.status, callback_args=name, queue_size=3))

    def set(self, message, name):
        with self.lock:
            now = time.monotonic()
            self.latest[name] = (now, message)
            if name == "gateway":
                if message.get("state") == "PREPARED" and message.get("real_output") is True:
                    self.prepared_at = self.prepared_at or now
                else:
                    self.prepared_at = None

    def status(self, message, name):
        try:
            value = json.loads(message.data)
            if isinstance(value, dict):
                self.set(value, name)
        except (ValueError, AttributeError):
            pass

    def text_status(self, message, name):
        try:
            text = str(message.data or "").strip()
            if text:
                self.set(text, name)
        except AttributeError:
            pass

    def snapshot(self, task):
        with self.lock:
            now = time.monotonic()

            def fresh(name, max_age, stamped=False):
                at, value = self.latest.get(name, (0, None))
                if value is None or now - at >= max_age:
                    return None
                if stamped:
                    stamp = value.header.stamp
                    if stamp.is_zero() or not -0.05 <= (self.ros_time() - stamp).to_sec() < max_age:
                        return None
                return value

            manual = task.get("manual", False)
            fcu, ext = fresh("fcu", NAV_LIMITS['fcu_timeout_s'], stamped=True), fresh(
                "ext", vertical_profile.LIMITS['landing']['feedback_age_s'], stamped=True)
            connected = bool(fcu and fcu.connected)
            mode = fcu.mode if connected else ""
            armed = fcu.armed if connected else None
            landed = ext.landed_state if ext else None
            ground = connected and not armed and landed == 1
            if task["id"] == MANUAL_FASTLIO:
                odom = fresh("vision_odom", READY["nav_age_s"], stamped=True)
                ready = (connected and odom is not None and odom.header.frame_id == "px4_odom"
                         and odom.child_frame_id == "drone_base")
                return dict(connected=connected, mode=mode, armed=armed, landed=landed, ground=ground, ready=ready)
            if task["id"] == HANDFLY_WINCH:
                odom = fresh("fastlio", READY["nav_age_s"], stamped=True)
                w = fresh("winch", vertical_profile.LIMITS['winch']['status_s'], stamped=True)
                winch_ok = bool(w and (w._connection_header or {}).get("anchor_mode") == "fixed"
                                and w.transport == "tcp" and w.enabled and w.input_valid and w.command_valid
                                and w.mode in ("LOW", "MID", "HIGH") and not w.communication_error
                                and w.last_send_time.to_sec() > 0 and math.isfinite(w.last_sent_duty))
                ready = bool(connected and odom and odom.header.frame_id == "drone_odom"
                             and odom.child_frame_id == "drone_base" and winch_ok)
                return dict(connected=connected, mode=mode, armed=armed, landed=landed, ground=ground,
                            ready=ready, winchReady=winch_ok,
                            **recorder_snapshot(self.latest, now))
            est = fresh("estimator", NAV_LIMITS['estimator_s'])
            estimate = bool(est and est.attitude_status_flag and est.velocity_horiz_status_flag
                            and est.velocity_vert_status_flag
                            and (est.pos_horiz_rel_status_flag or est.pos_horiz_abs_status_flag)
                            and (est.pos_vert_abs_status_flag or est.pos_vert_agl_status_flag))
            nav, gateway = fresh("input", READY["nav_age_s"]) or {}, fresh("gateway", READY["nav_age_s"]) or {}
            car_motion = fresh("car_motion", READY["track_age_s"] if task["id"] in TRACK_TASKS else READY["reloc_age_s"]) or {}
            loc = fresh("reloc", READY["reloc_age_s"]) or {}
            result = self.latest.get("result", (0, {}))[1]
            localized = (connected and loc.get("state") == "LOCALIZED" and loc.get("valid") is True
                         and result.get("confirmed") is True and result.get("map") == str(MAPS / task["mapId"]))
            if manual:
                odom = fresh("fastlio", READY["nav_age_s"], stamped=True)
                ready = (localized and odom is not None and odom.header.frame_id == "drone_odom"
                         and odom.child_frame_id == "drone_base")
                ywl = task.get("observer") == "ywl"
                name = "YWL" if ywl else "DLL"
                diagnostics = fresh("ywl" if ywl else "dll", 1.5, stamped=not ywl)
                diagnostic_name = "ywl_localization" if ywl else "fastlio_dll"
                diag = next((s for s in diagnostics.status if s.name == diagnostic_name), None) if diagnostics else None
                observer_tracking = bool(diag and diag.message == "TRACKING" and diag.level == 0)
                reason = next((item.value for item in diag.values if item.key == "reason"), "") if diag else ""
                observer_note = f"{name} {diag.message} {reason}".strip() if diag else f"等待 {name} 状态"
                if observer_tracking and ywl:
                    pose = fresh("ywl_pose", .5, stamped=True)
                    observer_tracking = bool(pose and pose.header.frame_id == "drone_map"
                                             and pose.child_frame_id == "ywl_imu"
                                             and abs((pose.header.stamp - diagnostics.header.stamp).to_sec()) < .15)
                    if not observer_tracking:
                        observer_note = "等待新鲜 YWL 地图位姿"
            else:
                ready = (localized and nav.get("state") == "READY" and gateway.get("real_output") is True
                         and not gateway.get('motion_blocked')
                         and all(x.get('thresholds_sha256', vertical_profile.DIGEST) == vertical_profile.DIGEST
                                 for x in (nav, gateway)))
                observer_tracking, observer_note = False, ""
            stream = ready and self.prepared_at is not None and now - self.prepared_at >= 1.0
            return dict(connected=connected, mode=mode, armed=armed, landed=landed, ground=ground,
                        ready=ready, stream=stream, estimate=estimate, observer_tracking=observer_tracking, observer_note=observer_note,
                        postflight_mode=gateway.get('postflight_mode', ''),
                        gateway=gateway, car_motion=car_motion, track=fresh("track", READY["track_age_s"]) or {},
                        **recorder_snapshot(self.latest, now))


def can_start_on_ground(health, require_posctl=False):
    return health["ground"] and (health["mode"] == "POSCTL" if require_posctl else health["mode"] != "OFFBOARD")


def start_wait_reason(health, require_posctl=False):
    if not health["connected"]:
        return WAIT_FCU
    if health["armed"]:
        raise ValueError("飞控已解锁，请着地上锁后重新下发")
    if health["landed"] in {2, 3, 4}:
        raise ValueError("飞控未着地，请着地上锁后重新下发")
    if not health["ground"]:
        return "飞控已连接，等待 PX4 确认着地"
    if not can_start_on_ground(health, require_posctl):
        return f"已着地上锁，当前模式 {health['mode']}。等待定点模式（POSCTL），切回后本次请求会继续"
    return None


class Progress:
    def __init__(self, manual_flight=False, attach_base=False, skip_prewind=False):
        self.lock = Lock()
        self.manual_log = ManualFlightLog() if manual_flight else None
        self.attach_base = bool(attach_base)
        self.skip_prewind = bool(skip_prewind)
        self.note = ""
        self.scan = None
        self.tag_coverage = ""
        self.phase = ""
        self.runner_started = False
        self.mission_state = None
        self.takeoff_ready = False
        self.finished = None
        self.stop_refused = False
        self.clean_exit = False
        self.vertical_error = None
        self.fixed_winch_ready = False
        self.handfly_ready = False
        self.manual_ready = False
        self.fusion_stopped = False
        self.video_state = ""
        self.recording = ""
        self.configure_info = None
        self.configure_error = ""
        self.prewind_info = None
        self.prewind_error = ""
        self.car_stop_note = ""
        self.car_stop_unconfirmed = False
        self.car_landing_confirmed = False
        self.previous_recording = {}
        self.rec_session_switched = False
        self.rec_session_deferred = False
        self.logs = []

    def collect(self, stream):
        for line in stream:
            if self.manual_log is not None:
                with self.lock:
                    if "[ OK ] 链路节点已全部退出" in line:
                        self.fusion_stopped = True
                    event = self.manual_log.event(line)
                    if event:
                        level, self.note = event
                        self.log_message(self.note, level, allow_repeat=True)
                continue
            print(line.rstrip(), flush=True)
            line = line.strip()
            if not line or line.startswith("----"):
                continue
            with self.lock:
                if "TETHER_SCAN_EVENT " in line:
                    try:
                        scan = json.loads(line.split("TETHER_SCAN_EVENT ", 1)[1])
                        self.scan = dict(scan, phase=scan["action"], observation=scan["name"])
                        self.note = f"{scan['name']} · {scan['action']}"
                        if "tagId" in scan:
                            self.note += f" · Tag {scan['tagId']}"
                        if "attempt" in scan:
                            self.note += f" · 第 {scan['attempt']} 次"
                        if scan.get("willRetry") is True:
                            self.note += " · 首次未读出，原位补扫"
                        elif scan.get("status") in ("success", "failed"):
                            self.note += " · " + ("成功" if scan["status"] == "success" else "失败")
                        append_log(self.logs, self.note)
                        continue
                    except (ValueError, KeyError, TypeError):
                        pass
                if line.startswith("INSPECTION_EVENT "):
                    try:
                        event = json.loads(line.partition(" ")[2])
                        if event["version"] != 1:
                            continue
                        self.mission_state = event
                        self.phase = event["phase"]
                        self.scan = (dict(event, phase=event["action"]) if event.get("action")
                                     and "discovered" in event and event["phase"] == "ROUTE" else None)
                        summary = " · ".join(str(v) for v in (event.get("observation"),
                            event.get("action") or event["phase"], event.get("reason")) if v)
                        self.note = summary
                        append_log(self.logs, summary)
                        continue
                    except (ValueError, KeyError, TypeError):
                        pass
                if " INDOOR4 " in line or " INDOOR5 " in line or " INDOOR6 " in line:
                    try:
                        scan = json.loads(line.split(" INDOOR", 1)[1].split(" ", 1)[1])
                        if scan["phase"] != "识别标签" and self.scan and "route" not in scan:
                            scan["route"] = self.scan.get("route")
                        self.scan = scan
                        tag = f" · Tag {scan['tagId']}" if scan.get("tagId") is not None else ""
                        obs = scan.get("observation") or ""
                        summary = " · ".join(part for part in (obs, scan.get("phase") or "") if part) + tag
                        if summary:
                            append_log(self.logs, summary, "info")
                        continue
                    except (ValueError, KeyError, TypeError):
                        pass
                if "系流test2 中止：" in line and not self.vertical_error:
                    self.vertical_error = line.split("系流test2 中止：", 1)[1]
                if "continuous_follow 终止：" in line and not self.vertical_error:
                    self.vertical_error = line.split("continuous_follow 终止：", 1)[1]
                if "continuous_follow 地面终止：" in line and not self.vertical_error:
                    self.vertical_error = line.split("continuous_follow 地面终止：", 1)[1]
                if not self.vertical_error:
                    for mark in ("tether_test3 终止：", "tether_test3 地面终止：", "系流test3 中止：",
                                 "tether_test4 终止：", "tether_test4 地面终止：", "系流test4 中止：",
                                 "tether_test5 终止：", "tether_test5 地面终止：",
                                 "tether_test6 终止：", "tether_test6 地面终止：", "系流test6 中止：",
                                 "tether_test7 终止：", "tether_test7 地面终止：", "系流test7 中止："):
                        if mark in line:
                            self.vertical_error = line.split(mark, 1)[1]
                            break
                if "停车未确认" in line:
                    self.car_stop_unconfirmed = True
                    self.car_landing_confirmed = False
                    self.car_stop_note = line[:250]
                    if self.vertical_error and "停车未确认" not in self.vertical_error:
                        self.vertical_error += "。停车未确认"
                if line.endswith(CAR_LANDING_OK):
                    self.car_landing_confirmed = True
                elif "已复核停车" in line:
                    self.car_stop_unconfirmed = False
                    self.car_stop_note = line[:250]
                if "原地起降中止：" in line and not self.vertical_error:
                    self.vertical_error = line.split("原地起降中止：", 1)[1]
                if "[FAIL] 底座开趟准备失败：" in line:
                    err = line.split("[FAIL] 底座开趟准备失败：", 1)[1]
                    if not self.vertical_error:
                        self.vertical_error = err
                    if "装参" in err or "网关" in err:
                        self.configure_error = err
                    if "预收" in err or "绞盘" in err:
                        self.prewind_error = err
                if not self.vertical_error and ("[FAIL] M65 " in line or
                                                ("[FAIL] 绞盘 " in line and "连接失败" in line)):
                    self.vertical_error = line.split("[FAIL] ", 1)[1]
                if "固定锚点绞盘已就绪。起飞点预检通过" in line:
                    self.fixed_winch_ready = True
                if "已附着到常驻手飞绞盘底座" in line:
                    self.handfly_ready = True
                m_cfg = CONFIGURE_OK_RE.search(line)
                if m_cfg:
                    self.configure_info = dict(
                        runSeq=int(m_cfg.group(1)),
                        height=float(m_cfg.group(2)),
                        landVel=float(m_cfg.group(3)),
                    )
                    self.configure_error = ""
                m_pw = PREWIND_OK_RE.search(line)
                if m_pw:
                    self.prewind_info = dict(message=m_pw.group(1), writes=int(m_pw.group(2)))
                    self.prewind_error = ""
                if "录包会话切换成功" in line:
                    self.rec_session_switched = True
                    self.rec_session_deferred = "延后至下一新包生效" in line
                if "网关地面装参失败：" in line or "降落速度不一致" in line or "网关起飞高度或竖直限制与本趟配置不一致" in line:
                    self.configure_error = line[:250]
                if "绞盘串行预收失败：" in line:
                    self.prewind_error = line[:250]
                if "M65 电机锁已关闭，直达路径及净空通过" in line and not self.car_stop_note:
                    self.car_stop_note = "地面路径与电机锁预检通过"
                append_log(self.logs, line)
                if "AprilTag 观察 " in line:
                    self.tag_coverage = line[line.index("AprilTag 观察 "):][:250]
                self.note = line[:430]
                if "VIDEO34 " in line:
                    self.video_state = line.split("VIDEO34 ", 1)[1]
                if "室外重定位已确认" in line or "室内重定位已确认" in line:
                    self.manual_ready = True
                if "Channel 6 录包已待命" in line:
                    self.recording = "待录包"
                if "Channel 6 录包中：" in line or "Channel 6 恢复录包" in line:
                    self.recording = "录包中"
                if "Channel 6 已离开录制位" in line:
                    self.recording = "正在封包"
                if "已封包：" in line:
                    self.recording = "已封包"
                if "RECORD 进程已退出" in line:
                    self.recording = "录包器已退出，请检查 record.log"
                if "[ OK ] 导航就绪" in line:
                    self.runner_started = True
                if "待命：定点模式在地面解锁" in line:
                    self.takeoff_ready = line.endswith("解锁后自动起飞")
                if " 阶段：" in line:
                    self.phase = line.rsplit(" 阶段：", 1)[1].strip()
                    if any(name + " 阶段：" in line for name in ("test_indoor6", "tether_test4")) and self.phase != "ROUTE":
                        self.scan = None
                if "收尾被拒" in line:
                    self.stop_refused = True
                if "[ OK ] 网页任务已收尾" in line:
                    self.clean_exit = True
                if any(mark in line for mark in ("测试动作结束。", "本圈终止：", "到点，原地保持。",
                                                  "完成，终点已保持", "切出了 OFFBOARD，没有",
                                                  "已落地上锁。通道 6", "飞手接管。再测：",
                                                  "进入 OFFBOARD：", "本次不再自动起飞",
                                                  "终止：", "没有降落：", "没有发：", "没到点（")):
                    self.finished = None if "进入 OFFBOARD：" in line else line[:430]
                if "已解锁、网关在地面预发送" in line or line.endswith("阶段：COUNTDOWN"):
                    self.finished = None

    def log_message(self, message, level=None, allow_repeat=False):
        append_log(self.logs, message, level, allow_repeat)
        if self.manual_log is not None:
            tag = {"warn": "[WARN] ", "error": "[ERROR] "}.get(level, "")
            print(f"[{log_time()}] {tag}{message}", flush=True)

    def build_checks(self, task_id, health=None, out_dir="", bag_prefix="", expect_car_bag=False):
        health = health or {}
        cm = health.get("car_motion") if isinstance(health.get("car_motion"), dict) else {}
        with self.lock:
            checks = initial_checks(task_id, skip_prewind=self.skip_prewind)
            # 1. Gateway configure_run readback
            if task_id != HANDFLY_WINCH:
                if self.configure_error:
                    checks["configureRun"].update(state="bad", detail=self.configure_error)
                elif self.configure_info:
                    ci = self.configure_info
                    checks["configureRun"].update(
                        state="ok",
                        runSeq=ci["runSeq"], height=ci["height"], landVel=ci["landVel"],
                        detail=f"run_seq=#{ci['runSeq']} · 高度 {ci['height']:.2f} m · 降速 {ci['landVel']:.2f} m/s",
                    )
            # 2. Winch serial prewind
            if self.prewind_error:
                checks["prewind"].update(state="bad", detail=self.prewind_error)
            elif self.prewind_info:
                pi = self.prewind_info
                checks["prewind"].update(
                    state="ok", writes=pi["writes"],
                    detail=f"串行预收通过（writes={pi['writes']}）",
                )
            elif self.skip_prewind:
                checks["prewind"].update(state="warn", detail="已跳过串行预收")
            # 3. Car parking verification
            if task_id in CAR_FOLLOW_TASKS:
                cm_state = str(cm.get("state") or "")
                if self.car_stop_unconfirmed or cm_state == "STOP_UNCONFIRMED":
                    checks["carStop"].update(
                        state="bad", carState="STOP_UNCONFIRMED",
                        stopConfirmed=False, allowLanding=False,
                        detail=self.car_stop_note or cm.get("reason") or "停车未确认，禁止自动下降",
                    )
                elif cm_state == "FAULT" or cm.get("error"):
                    checks["carStop"].update(
                        state="bad", carState=cm_state or "FAULT",
                        stopConfirmed=False, allowLanding=False,
                        detail=str(cm.get("error") or cm.get("reason") or "M65 故障"),
                    )
                elif cm_state in ("PLANNING", "MOVING", "SETTLING", "STOPPING"):
                    checks["carStop"].update(
                        state="live", carState=cm_state,
                        stopConfirmed=False, allowLanding=False,
                        detail=str(cm.get("reason") or f"小车状态 {cm_state}"),
                    )
                elif cm_state == "DISCONNECTED":
                    checks["carStop"].update(
                        state="warn", carState="DISCONNECTED",
                        stopConfirmed=bool(cm.get("stop_confirmed")), allowLanding=False,
                        detail=str(cm.get("reason") or "小车未连接"),
                    )
                elif self.car_landing_confirmed:
                    checks["carStop"].update(
                        state="ok", carState=cm_state or "STOPPED",
                        stopConfirmed=True, allowLanding=True,
                        detail="本趟已通过停车复核与车顶下降检查",
                    )
                elif self.car_stop_note:
                    checks["carStop"].update(
                        state="warn" if "已复核停车" in self.car_stop_note else "pending",
                        carState=cm_state,
                        stopConfirmed=True if "已复核停车" in self.car_stop_note else None,
                        allowLanding=False,
                        detail=self.car_stop_note,
                    )
            previous = dict(self.previous_recording, sessionSwitched=self.rec_session_switched,
                            deferred=self.rec_session_deferred)
        # Outside the log reader lock. Only bounded metadata reads, no ROS calls.
        self.previous_recording = inspect_trip_bags(out_dir, bag_prefix, expect_car_bag, previous, health)
        checks["recording"] = self.previous_recording
        return checks

    def _track_stage(self, task, health):
        """Never inherit WAIT_ARM from an old trip, a log line, or the base's idle lamp."""
        status, gw, car = (health.get(key) or {} for key in ("track", "gateway", "car_motion"))
        spec = task["carTrack"]
        scanning = task["id"] == vertical_profile.TETHER_SCAN_SYNC
        next_phase = "scan_transfer" if scanning else "track_lap"
        seq = status.get("run_seq")
        current = (type(seq) is int and seq > 0 and seq == (self.configure_info or {}).get("runSeq")
                   and seq == gw.get("run_seq") and status.get("track_id") == spec["track_id"])
        stage = status.get("stage") if current else None
        if stage == "HOLD":
            return "running", "等待人工处置，未重发指令 · " + str(status.get("hold_reason") or "请核对当前状态")
        if stage == "RECHECK":
            return "running", "整圈净空待复核，尚未发车"
        if stage == "INTERRUPTED":
            return "action_done", "操作员已取消本趟任务，请确认停车和飞控状态"
        if stage == "ABORTED":
            return "action_done", "本趟已中止，请确认停车和飞控状态"
        if self.phase == "WAIT_ARM":
            ready = (stage == "WAIT_ARM" and status.get("ready") is True
                     and health["ready"] and can_start_on_ground(health, require_posctl=True)
                     and gw.get("state") in ("ALIGNING", "PREPARED") and not gw.get("reason")
                     and not gw.get("vertical_aborted") and not self.car_stop_unconfirmed
                     and car.get("state") in ("READY", "IDLE", "STOPPED") and not car.get("error")
                     and car.get("path_backend") == "orange"
                     and vertical_profile.flight_pnc_ready(car.get("pnc"), spec["track_id"], status.get("pnc_mode"))
                     and car["pnc"].get("track_id") == spec["track_id"]
                     and (not scanning or status.get("pnc_mode") in ("laser", "full"))
                     and (not scanning or (gw.get("scan_run") is True and car.get("state") == "READY"
                                           and car.get("lease_active") is True and status.get("lease_id")
                                           and status["lease_id"] == car.get("lease_id")))
                     and str(car.get("map_id")) == spec["map_id"]
                     and car.get("track_id") == spec["track_id"] and car.get("track_phase") == next_phase
                     and all(car.get(k) is True for k in
                             ("online", "map_ok", "localized", "stopped", "stop_confirmed", "drive_mode_ok")))
            if ready:
                return "wait_arm", "小车已就位，请拨通道 6 录包，可在 POSCTL 人工解锁"
            return "verify_start", "等待本趟起点与飞控复核，请保持上锁"
        if stage == "APPROACH":
            if scanning:
                return "approach", "小车正在驶向左站 P1，请保持飞机上锁"
            return "approach", "小车正在驶向固定起点 P，请保持飞机上锁"
        if stage == "VERIFY":
            return "verify_start", "正在复核起点、朝向与停稳状态，请保持上锁"
        if scanning:
            return self._scan_sync_stage(stage, status, car)
        if stage == "LAP":
            details = ["车机随动"]
            if car.get("track_id") == spec["track_id"] and car.get("track_phase") == "track_lap":
                segment, fraction = car.get("segment"), car.get("progress")
                if segment in ("PB", "BC", "CQ", "QD", "DA", "AP"):
                    details.append(segment)
                if car.get("correcting") and car.get("lap_leg") in ("PBCQ", "QDAP"):
                    details.append(car["lap_leg"][-1] + " 点补位或对向")
                if type(fraction) in (float, int) and 0 <= fraction <= 1:
                    details.append(f"{fraction:.0%}")
            error = status.get("xy_error_m")
            if type(error) in (float, int) and math.isfinite(error) and error >= 0:
                details.append(f"车机水平偏差 {error * 1000:.0f} mm")
            return "running", " · ".join(details)
        if stage == "LANDING":
            if status.get("recovering") is True:
                return "running", "车顶慢降偏心，正在复核恢复条件或重新对准"
            if status.get("landing_attempt"):
                return "running", f"小车已回到 P 并停稳，车顶第 {status['landing_attempt']} 次慢降"
            return "running", "小车已回到 P 并停稳，飞机正在车顶慢降"
        return None

    def _scan_sync_stage(self, stage, status, car):
        label = {
            "TAKEOFF": "P1 车顶起飞",
            "SCAN_LEFT": "P1 左站精扫",
            "TRANSFER_PREP": "回 P1 车顶上方，复核转场净空",
            "TRANSFER": "P1 → P2 车机同步转场",
            "SCAN_RIGHT": "P2 右站精扫",
            "RETURN": "返回 P2 车顶，停车复核与对准",
            "LANDING": "P2 车顶慢降",
        }.get(stage)
        if not label:
            return None
        details = [label]
        if stage in ("SCAN_LEFT", "SCAN_RIGHT") and self.scan:
            side = "左" if stage == "SCAN_LEFT" else "右"
            if str(self.scan["name"]).startswith(side):
                details.extend((self.scan["name"], self.scan["action"]))
                if self.scan.get("tagId") is not None:
                    details.append(f"Tag {self.scan['tagId']}")
                if self.scan.get("attempt"):
                    details.append(f"第 {self.scan['attempt']} 次")
                if self.scan.get("willRetry") is True:
                    details.append("原位补扫")
        if (stage == "TRANSFER" and car.get("track_id") == status["track_id"]
                and car.get("track_phase") == "scan_transfer"):
            if (car.get("pnc") or {}).get("held"):
                details.append("OrangePNC 遇障停等，须人工复核恢复")
            fraction = car.get("progress")
            if type(fraction) in (float, int) and 0 <= fraction <= 1:
                details.append(f"{fraction:.0%}")
        if stage == "LANDING" and status.get("landing_attempt"):
            details.append(f"第 {status['landing_attempt']} 次降落")
        if stage in ("TRANSFER", "RETURN", "LANDING"):
            xy, z = status.get("xy_error_m"), status.get("relative_z_m")
            if type(xy) in (int, float) and math.isfinite(xy) and xy >= 0:
                details.append(f"车机水平偏差 {xy * 1000:.0f} mm")
            if type(z) in (int, float) and math.isfinite(z):
                details.append(f"相对车顶 {z:.2f} m")
        if "scan_ok" in status and "scan_failed" in status:
            details.append(f"读码成功 {status['scan_ok']}，失败 {status['scan_failed']}")
        if status.get("scan_missing"):
            details.append(f"缺失观察点 {status['scan_missing']}")
        if status.get("scan_problem"):
            details.append(str(status["scan_problem"]))
        return "running", " · ".join(details)

    def stage(self, task, health, has_flown, vertical=None, follow=None):
        with self.lock:
            phase, note, finished = self.phase, self.note, self.finished
            if task.get("id") == HANDFLY_WINCH:
                if has_flown and health["ground"]:
                    return "action_done", "已着地上锁，关通道 6 后可结束本趟（底座保持运行）"
                if health["armed"]:
                    return "running", ("手飞监视中（固定锚点绞盘运行中）" if health.get("winchReady")
                                       else "手飞监视：绞盘状态异常或中断，请飞手核对")
                if self.handfly_ready and health["ground"] and health["ready"] and health.get("winchReady"):
                    prewind = "已跳过预收" if self.skip_prewind else "预收完成"
                    return "wait_pilot", f"固定锚点绞盘就绪，{prewind}；拨通道 6 录包后可遥控手飞"
                return "preparing", "等待地面上锁、定位与真实固定锚点绞盘就绪"
            if task.get("id") == MANUAL_FASTLIO:
                if health["ready"]:
                    self.manual_ready = True
                    if has_flown and health["ground"]:
                        return "action_done", "已着地上锁，定位仍在发送，可结束任务"
                    return "running", "正在向飞控发送位姿和速度"
                if self.manual_ready:
                    if has_flown and health["ground"]:
                        return "action_done", "已着地上锁，外部里程计输出中断，可结束任务"
                    return "ev_interrupted", "外部里程计输出中断，等待新数据"
                return "preparing", "保持机体静止，等待 FAST-LIO 初始化"
            if task.get("mission") and self.mission_state:
                event = self.mission_state
                if event["end"] != "RUNNING":
                    return "action_done", event.get("reason") or "巡检动作已结束，等待地面收尾"
                if event["phase"] == "WAIT_ARM" and health["ready"] and can_start_on_ground(health):
                    return "wait_arm", f"地面预检通过，遥控解锁后 {task['delay']:g} s 自动起飞"
                if event["phase"] not in ("BRINGUP", "PREFLIGHT", "WAIT_ARM"):
                    return "running", event.get("action") or event["phase"]
            if task["id"] == "test_indoor3_4":
                display = self.video_state or self.note or "等待 OV13855 和室内定位"
                if has_flown and health["ground"]:
                    return "action_done", display + " · 关通道 6，视频封存后收尾"
                if health["armed"]:
                    return "running", "手飞 · " + display
                camera_ready = self.video_state.startswith("ov13855 就绪 ")
                if self.manual_ready and health["ready"] and camera_ready:
                    return "wait_pilot", "定位就绪 · " + display
                return "preparing", display
            if task.get("manual"):
                if self.recording == "录包中":
                    record = "录包中。起飞前静置录够 20 秒"
                elif self.recording == "已封包":
                    record = "已封包"
                else:
                    record = self.recording or "等待录包器就绪"
                if has_flown and health["ground"]:
                    if self.recording == "已封包":
                        return "action_done", "已封包，可结束任务并收尾"
                    return "action_done", record + "。关通道 6 并确认封包后收尾"
                if health["armed"] and health["landed"] == 2:
                    note = "遥控手飞 · " + (self.recording or record)
                    if not health["observer_tracking"]:
                        note += " · " + health["observer_note"] + ("，显示原定位" if task.get("observer") == "ywl" else "，旁路对照不可用")
                    return "running", note
                needs_ywl = task.get("observer") == "ywl"
                recorder_ok = self.recording in {"待录包", "录包中", "正在封包", "已封包"}
                if (self.manual_ready and recorder_ok and health["ready"]
                        and (not needs_ywl or health["observer_tracking"])):
                    if self.recording == "待录包":
                        record = "定位就绪。拨通道 6 开包，确认录包后静置 20 秒"
                    return "wait_pilot", record
                if needs_ywl and self.manual_ready and not health["observer_tracking"]:
                    return "preparing", health["observer_note"]
                return "preparing", note or "等待录包器、FAST-LIO2 和室外重定位"
            if task["automatic"]:
                if task["id"] in vertical_profile.VERTICAL_TASKS or task["id"] == CONTINUOUS_FOLLOW:
                    params = follow if task["id"] == CONTINUOUS_FOLLOW else (vertical or {})
                    if self.vertical_error:
                        if (task["id"] in CAR_FOLLOW_TASKS or task["id"] == vertical_profile.TETHER_TASK) and has_flown and not health["ground"]:
                            return "action_done", self.vertical_error + "。请飞手接管"
                        return "action_done", self.vertical_error
                    if task["id"] in TRACK_TASKS and phase != "DONE":
                        step = self._track_stage(task, health)
                        if step is not None:
                            return step
                    if task["id"] == vertical_profile.TETHER_TASK and phase == "WAIT_ARM" and not self.fixed_winch_ready:
                        return "preparing", "等待固定锚点绞盘就绪"
                    if phase == "DONE":
                        return "action_done", "已确认着地上锁，等待收尾"
                    labels = {"COUNTDOWN": "人工解锁后倒计时", "OFFBOARD_ENTRY": "切入 OFFBOARD",
                              "TAKEOFF": f"原地起飞 {params['height']:g} m",
                              "HOVER": f"原地悬停 {params.get('hover', task.get('hover', 3)):g} s",
                              "LAND_REQUEST": "准备原地慢降", "LANDING": "原地慢降，等待着地上锁"}
                    if task["id"] in CAR_FOLLOW_TASKS:
                        labels.update(ROUTE=note, LAND_REQUEST="车顶对准，准备下降", LANDING="车顶慢降，等待着地上锁")
                    if phase in labels:
                        return "running", labels[phase]
                if phase == "DONE" or finished:
                    return "action_done", finished or note
                if task["id"] == "test_indoor6":
                    stage_label = {"COUNTDOWN": "人工解锁后倒计时", "OFFBOARD_ENTRY": "切入 OFFBOARD",
                                   "TAKEOFF": "原地起飞至离地 0.50 m", "ROUTE": "四点巡检",
                                   "LAND_REQUEST": "返航停稳，准备慢降", "LANDING": "慢降，等待着地上锁"}
                    if phase in stage_label:
                        label = self.scan["phase"] if phase == "ROUTE" and self.scan else stage_label[phase]
                        return "running", label + (" · " + note if note else "")
                if phase in {"COUNTDOWN", "OFFBOARD_ENTRY", "TAKEOFF", "ROUTE", "LAND_REQUEST", "LANDING"} or (
                    health["armed"] and health["mode"] == "OFFBOARD"
                ):
                    return "running", note
                preflight_passed = (phase == "WAIT_ARM" if task["id"] != "test6" else self.takeoff_ready)
                if has_flown and health["ground"]:
                    return "action_done", note
                if preflight_passed and health["ready"] and health["ground"]:
                    if health["mode"] == "POSCTL":
                        delay = (vertical or {}).get("delay", task.get("delay", 3))
                        return "wait_arm", f"预检通过。按通道 6 录包，地面遥控解锁后约 {delay:g} s 自动起飞"
                    return "preparing", "保持地面上锁，用遥控器切到定点模式（POSCTL）"
            elif finished or (has_flown and health["ground"]):
                return "action_done", finished or note
            elif health["armed"] and health["mode"] in {"OFFBOARD", "AUTO.LAND"}:
                return "running", note
            elif health["stream"] and self.runner_started and health["armed"] and health["landed"] == 2:
                if task["id"] == "test_indoor3_3":
                    return "wait_offboard", "将 Tag 1 放入 OV13855 视野，切入 OFFBOARD 开始一轮扫码"
                if task["id"] in {"test_indoor3", "test_indoor3_1", "test_indoor3_2", "test_indoor3_5", "test_indoor4", "test_indoor5"}:
                    return "wait_offboard", "设定值已预发送，切 OFFBOARD 后从当前位置规划到 1 号点"
                return "wait_offboard", "设定值已预发送，可用遥控器切 OFFBOARD"
            elif (health["ready"] and health["estimate"] and self.runner_started
                  and (can_start_on_ground(health) or health["armed"])):
                return "wait_pilot", "定位就绪，可手飞起飞。悬停后等设定值预发送"
            return "preparing", note or "等待定位与导航预检"

    def stopped_cleanly(self, task, stopping, returncode, attach_base=False):
        if attach_base:
            if task["id"] == HANDFLY_WINCH:
                return stopping and returncode in (0, 130, -signal.SIGTERM, 128 + signal.SIGTERM)
            return returncode == 0 and self.phase == "DONE" and not self.vertical_error
        if task["id"] == MANUAL_FASTLIO:
            # fusion.sh handles TERM, checks its child processes and exits with 128 + SIGTERM.
            return stopping and self.fusion_stopped and returncode == 128 + signal.SIGTERM
        return self.clean_exit and returncode in (0, 130)


class NodeTransport(Transport):
    def make_connection(self, host):
        connection = super().make_connection(host)
        connection.timeout = 0.5
        return connection


def node_owned_by(uri, module):
    try:
        host = urlsplit(uri).hostname
        local = {"127.0.0.1", "::1", "localhost", socket.gethostname(),
                 os.getenv("ROS_IP", ""), os.getenv("ROS_HOSTNAME", "")}
        if not host or host not in local:
            return False
        with ServerProxy(uri, transport=NodeTransport()) as node:
            code, _, pid = node.getPid("/warehouse_task")
        if code != 1 or type(pid) is not int or not board_stack.stack_ctl.proc_alive(pid):
            return False
        tag = "ORANGE_STACK_UNIT=" + board_stack.stack_ctl.unit_tag(module)
        return tag.encode() in Path(f"/proc/{pid}/environ").read_bytes().split(b"\0")
    except (OSError, ValueError, XmlRpcError):
        return False


def verify_idle(attach_base=False, task=None):
    for name in ("nav", "nav12"):
        if tmux("has-session", "-t", "=" + name, capture_output=True).returncode == 0:
            raise ValueError(f"已有终端 {name} 会话，请先收尾")
    if attach_base:
        if task is None:
            raise ValueError("附着底座模式缺少目标任务信息")
        if board_stack.job_running():
            raise ValueError("底座操作正在执行，请等待完成后再启动任务")
        map_dir = MAPS / task["mapId"] if task["mapId"] is not None else None
        mods = board_stack.collect_modules()
        board_stack.verify_base_for_task(task["id"], mods, map_dir=map_dir)
        if _trip_lock_busy():
            raise ValueError("已有其他导航或附着任务正在运行，请先结束")
        listing = subprocess.check_output(["rosnode", "list", "-a"], timeout=4, text=True)
        for line in listing.splitlines():
            uri, _, name = line.strip().rpartition("\t")
            name = name.strip()
            if name in CONFLICT_NODES:
                owner = CONFLICT_NODE_OWNERS.get(name)
                if not owner or mods[owner]["state"] != "RUNNING" or not node_owned_by(uri.strip(), owner):
                    raise ValueError(f"发现非受管的定位或导航节点 {name}，请先结束该链路")
        return
    running_managed = board_stack.managed_running_modules()
    if running_managed:
        raise ValueError(
            f"常驻底座正在运行（{', '.join(running_managed)}），请先在底座控制区停止底座，或改用附着底座模式派发"
        )
    listing = subprocess.check_output(["rosnode", "list"], timeout=4, text=True)
    if CONFLICT_NODES.intersection(listing.splitlines()):
        raise ValueError("已有定位或导航节点，请结束旧链路后重新下发")
    if subprocess.run(["flock", "-n", "/tmp/mid360s_fusion.lock", "true"], timeout=2).returncode:
        raise ValueError("定位链路正在运行，请先收尾")


def regular_recording(value, health):
    """Non-attached nav_test_main chooses its own directory with the request suffix."""
    session = health.get("rc_session") or {}
    path = Path(str(session.get("bag_dir") or ""))
    prefix = session.get("bag_prefix")
    marker = "-" + value["id"][:8]
    if (path.parent == NAV_OUT_ROOT and isinstance(prefix, str) and re.fullmatch(r"[\w.-]+", prefix)
            and re.fullmatch(r"\d{8}_\d{6}_" + re.escape(prefix + marker) + r"(?:-[\w.-]+)?", path.name)
            and not path.is_symlink()):
        value.update(outDir=str(path), bagPrefix=prefix)
    if value.get("outDir") and value.get("bagPrefix"):
        old = (value.get("checks") or {}).get("recording") or {}
        return dict(recording=inspect_trip_bags(value["outDir"], value["bagPrefix"], False, old, health))
    return None


def supervise(request_id):
    import rospy

    with locked():
        value = get_record(request_id)
    if not value or value["state"] != "waiting_fcu":
        return
    data = catalog(ROOT, board=True)
    task = task_for(data, value["taskId"], value["mapKey"])
    check_track(value, task)
    attach_base = bool(value.get("attachBase", False))
    require_posctl = task["id"] in vertical_profile.VERTICAL_TASKS or task["id"] == CONTINUOUS_FOLLOW
    rospy.init_node("warehouse_task", anonymous=True, disable_signals=True)
    flight = FlightStatus(rospy, task)
    while True:
        health = flight.snapshot(task)
        with locked():
            value = get_record(request_id)
            if value["state"] in TERMINAL:
                return
            if time.monotonic() >= value["deadline"]:
                value.update(state="expired", message="等待启动超时，请重新确认", endedAt=time.time())
                append_log(value.setdefault("logs", []), value["message"], "error")
                save(value)
                update_recent(value)
                return
            reason = start_wait_reason(health, require_posctl)
            if reason and (reason, health["mode"]) != (value["message"], value.get("mode", "")):
                value.update(message=reason, mode=health["mode"], armed=health["armed"], landed=health["landed"])
                append_log(value.setdefault("logs", []), reason, "warn")
                save(value)
                update_recent(value)
        if reason is None:
            check_map(data, task)
            verify_idle(attach_base=attach_base, task=task)
            if can_start_on_ground(flight.snapshot(task), require_posctl):
                break
        time.sleep(.25)
    with locked():
        value = get_record(request_id)
        if value["state"] != "waiting_fcu":
            return
        if time.monotonic() >= value["deadline"]:
            value.update(state="expired", message="任务已过期，请重新确认", endedAt=time.time())
            append_log(value.setdefault("logs", []), value["message"], "error")
            save(value)
            update_recent(value)
            return
        launch_health = flight.snapshot(task)
        if not can_start_on_ground(launch_health, require_posctl):
            raise ValueError("启动时飞控地面上锁状态已变化")
        if task["id"] in TRACK_TASKS and not vertical_profile.flight_pnc_ready(
                (launch_health.get("car_motion") or {}).get("pnc"), value["trackId"], value.get("pncMode", "full")):
            raise ValueError("启动时 OrangePNC 未就绪或载机模式已变化，请重新确认")
        if attach_base:
            message = "已附着常驻底座，正在执行重定位核验、装参回读与预收"
        else:
            message = "开始定位与录包预检" if task.get("manual") else "开始定位与导航预检"
        if task["id"] == MANUAL_FASTLIO:
            message = "保持机体静止，等待 FAST-LIO 初始化"
        value.update(state="preparing", message=message)
        append_log(value.setdefault("logs", []), value["message"], "info")
        pre_logs = list(value["logs"])
        save(value)
        update_recent(value)
        env = dict(os.environ, WAREHOUSE_TASK_ID=request_id, PYTHONUNBUFFERED="1")
        if task.get("mission"):
            env["WAREHOUSE_MISSION_SHA256"] = task["missionSha256"]
        env.pop("NAV_TEST_IN_TMUX", None)
        cmd = script_command(
            task,
            value.get("damperDeg"),
            value.get("vertical"),
            attach_base=attach_base,
            out_dir=value.get("outDir") or None,
            follow=value.get("follow"),
            skip_prewind=bool(value.get("skipPrewind", False)),
            scan_save_frames=value.get("scanSaveFrames", "off"),
            car_mode=value.get("carMode", "path"), pnc_mode=value.get("pncMode"),
        )
        child = subprocess.Popen(cmd, cwd=SCRIPTS, env=env, stdin=subprocess.DEVNULL,
                                 stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                 text=True, errors="replace", start_new_session=True)
    progress = Progress(
        manual_flight=task["id"] == MANUAL_FASTLIO,
        attach_base=attach_base,
        skip_prewind=bool(value.get("skipPrewind", False)),
    )
    last_state_note = ("preparing", message)
    if progress.manual_log is not None:
        print(f"[{log_time()}] {message}", flush=True)
    reader = Thread(target=progress.collect, args=(child.stdout,), daemon=True)
    reader.start()
    has_flown = False
    stopping = False
    while child.poll() is None:
        health = flight.snapshot(task)
        has_flown = has_flown or bool(health["armed"] and health["landed"] == 2)
        state, message = progress.stage(task, health, has_flown, value.get("vertical"), value.get("follow"))
        mode_note = GROUND_MODE_NOTES.get(health.get('postflight_mode'))
        if mode_note and health["ground"]:
            message += " · " + mode_note
        if not health["connected"]:
            message = "飞控状态中断，等待新的飞控数据"
        with progress.lock:
            scan = progress.scan
            mission_state = progress.mission_state
            if task["id"] in {"test_indoor3_1", "test_indoor3_2"} and progress.tag_coverage and progress.tag_coverage not in message:
                message += " · " + progress.tag_coverage
            if progress.stop_refused:
                stopping = False
                progress.stop_refused = False
            script_logs = list(progress.logs)
        checks = (progress.build_checks(task["id"], health, value.get("outDir", ""),
                                        value.get("bagPrefix", ""), bool(value.get("expectCarBag", False)))
                  if attach_base else regular_recording(value, health))
        trip_dir, trip_prefix = value.get("outDir", ""), value.get("bagPrefix", "")
        with locked():
            value = get_record(request_id)
            if value.pop("stopRequested", False):
                health = flight.snapshot(task)
                if health["ground"]:
                    stopping = True
                    if child.poll() is None:
                        try:
                            child.send_signal(signal.SIGTERM)
                        except ProcessLookupError:
                            pass
                else:
                    message = "收尾前飞控状态已变化，等待着地上锁"
            next_state = "stopping" if stopping else state
            next_message = ("正在退出本趟（底座保持运行）" if attach_base else "正在收尾与写盘") if stopping else message
            # Per-sample telemetry is already recorded. Keep the task log readable.
            note = next_message
            if task["id"] == vertical_profile.TETHER_TRACK and next_message.startswith("车机随动 · "):
                note = "车机随动 · " + str(health["car_motion"].get("segment") or "固定跑道")
            elif task["id"] == vertical_profile.TETHER_SCAN_SYNC and next_state == "running":
                track_status = health.get("track") or {}
                if track_status.get("stage") in ("TRANSFER", "RETURN", "LANDING"):
                    note = (track_status["stage"], track_status.get("landing_attempt"))
            if (next_state, note) != last_state_note:
                last_state_note = (next_state, note)
                with progress.lock:
                    # The transient authorization belongs only in the live, expiring banner.
                    if task["id"] in TRACK_TASKS and next_state == "wait_arm":
                        progress.log_message("起点、停稳和地面预检通过，以当前就位提示为准")
                    else:
                        progress.log_message(next_message)
                    script_logs = list(progress.logs)
            value.update(state=next_state,
                         message=next_message,
                         mode=health["mode"], armed=health["armed"], landed=health["landed"],
                         safeGround=health["ground"], healthAt=time.monotonic(),
                         logs=(pre_logs + script_logs)[-MAX_LOGS:])
            if checks is not None:
                value.update(checks=checks, outDir=trip_dir, bagPrefix=trip_prefix)
            if task.get("mission") and mission_state:
                value["missionState"] = mission_state
            if (task.get("mission") or task["id"] in {"test_indoor4", "test_indoor5", "test_indoor6"}) and scan is not None:
                value["scan"] = scan
            elif task.get("mission") or task["id"] == "test_indoor6":
                value.pop("scan", None)
            save(value)
            update_recent(value)
        time.sleep(.5)
    reader.join(timeout=1)
    final_health = flight.snapshot(task)
    with locked():
        value = get_record(request_id)
        cleaned = progress.stopped_cleanly(task, stopping, child.returncode, attach_base=attach_base)
        user_aborted_attach = (attach_base and stopping and not cleaned
                               and task["id"] != HANDFLY_WINCH
                               and child.returncode in (0, 130, 128 + signal.SIGTERM))
        if attach_base:
            if cleaned:
                final_message = ("手飞本趟已结束，底座保持运行" if task["id"] == HANDFLY_WINCH
                                 else "本趟已完成，底座保持运行，可直接派发下一趟")
            elif user_aborted_attach:
                final_message = "已中止本趟任务，底座保持运行"
            else:
                final_message = (progress.vertical_error
                                 or f"本趟任务退出（{child.returncode}）：" + (progress.note or value["message"]))
                if "底座保持运行" not in final_message:
                    final_message += "（底座保持运行）"
        else:
            final_message = "已收尾，记录已写盘" if cleaned else (
                f"任务脚本退出（{child.returncode}）：" + (progress.note or value["message"]))
            result = progress.mission_state if task.get("mission") else None
            if result and result["end"] in {"ABORTED", "INTERRUPTED"}:
                final_message = (result.get("reason") or result["end"]) + (" · 已收尾" if cleaned else " · 收尾异常")
                cleaned = False
            if task["id"] in vertical_profile.VERTICAL_TASKS and (progress.vertical_error or progress.phase != "DONE"):
                final_message = progress.vertical_error or (
                    "系流test2 未完成" if task["id"] == vertical_profile.TETHER_FOLLOW else "原地起降未完成")
                cleaned = False
        final_state = "done" if cleaned else ("cancelled" if user_aborted_attach else "failed")
        if attach_base:
            value["checks"] = progress.build_checks(
                task["id"], final_health, value.get("outDir", ""),
                value.get("bagPrefix", ""), bool(value.get("expectCarBag", False)),
            )
        elif value.get("outDir"):
            value["checks"] = regular_recording(value, final_health)
        with progress.lock:
            progress.log_message(final_message, "ok" if cleaned else ("warn" if user_aborted_attach else "error"))
            combined = (pre_logs + progress.logs)[-MAX_LOGS:]
        value.update(state=final_state, safeGround=False, endedAt=time.time(),
                     message=final_message, logs=combined)
        save(value)
        update_recent(value)


def main():
    verb, data = sys.argv[1:]
    if verb != "run":
        print(json.dumps(rpc(verb, json.loads(data)), ensure_ascii=False))
        return
    try:
        supervise(data)
    except Exception as error:
        with locked():
            value = get_record(data)
            if value and value["state"] not in TERMINAL:
                append_log(value.setdefault("logs", []), str(error), "error")
                value.update(state="failed", message=str(error), safeGround=False, endedAt=time.time())
                save(value)
                update_recent(value)
        raise


if __name__ == "__main__":
    main()
