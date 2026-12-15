"""Queue one flight preparation request from the loopback web server."""
from contextlib import contextmanager
import json
import math
import re
from pathlib import Path
import sys
import shlex
import subprocess
from threading import Event, Lock, Thread
import time

from board_connection import DEFAULT_ROOT, in_checkout
from tether_tracks import load_track

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'scripts/nav_test'))
import vertical_profile

REQUEST_ID = re.compile(r"[0-9a-f]{32}")
TTL = vertical_profile.LIMITS['readiness']['dispatch_ttl_s']
TERMINAL = {"done", "failed", "cancelled", "expired"}
REMOTE = "tools/warehouse_monitor/board_tasks.py"
MAX_LOGS = 250
MANUAL_FASTLIO = "manual_fastlio"
HANDFLY_WINCH = "handfly_winch"
CONTINUOUS_FOLLOW = "continuous_follow"
TRACK_TASKS = (vertical_profile.TETHER_TRACK, vertical_profile.TETHER_SCAN_SYNC)
TRACK_POLL_S = .5
ATTACH_TASKS = (vertical_profile.TETHER_FOLLOW, vertical_profile.TETHER_FOUR_POINT,
                vertical_profile.TETHER_SCAN, vertical_profile.TETHER_SYNC, *TRACK_TASKS,
                vertical_profile.TETHER_TASK, CONTINUOUS_FOLLOW, HANDFLY_WINCH)
ATTACH_ONLY_TASKS = (vertical_profile.TETHER_FOUR_POINT, vertical_profile.TETHER_SCAN, vertical_profile.TETHER_SYNC,
                     *TRACK_TASKS, CONTINUOUS_FOLLOW, HANDFLY_WINCH)
CONTINUOUS_FOLLOW_PARAMETERS = {
    'height': dict(vertical_profile.FOLLOW_PARAMETERS['height']),
    'step_distance': dict(default=.60, min=.20, label='单段前进距离', unit='m'),
    'steps': dict(default=2, min=1, max=10, step=1, integer=True, label='连续跟随段数', unit='段'),
    'hover': dict(default=2., min=0., max=30., label='起飞悬停', unit='s'),
    'land_vel': dict(vertical_profile.FOLLOW_PARAMETERS['land_vel']),
}
OPTIONAL_SUBMIT_FIELDS = {"damperDeg", "vertical", "attachBase", "follow", "skipPrewind", "scanSaveFrames", "carMode", "trackId", "pncMode"}


def _log_time():
    return time.strftime("%H:%M:%S", time.localtime())


def _level_for(state, text=""):
    if "[WARN][" in text and state not in {"failed", "expired"}:
        return "warn"
    if state in {"failed", "expired"} or any(token in text for token in ("失败", "故障", "异常", "错误", "终止", "超时", "退出", "中断")):
        return "error"
    if state in {"cancelled", "stopping", "waiting_fcu", "queued"} or any(token in text for token in ("取消", "等待", "接管")):
        return "warn"
    if state in {"done", "action_done"} or any(token in text for token in ("[ OK ]", "就绪", "成功", "已封包", "已收尾", "完成", "通过")):
        return "ok"
    return "info"


class TaskConflict(ValueError):
    pass


def catalog(root, cache=None, board=False):
    from mission_presets import extend
    from nav_tether_test3 import load_tether_four_point_route

    data = extend(json.loads((root / "tasks.json").read_text()), root, cache, board)
    data['tasks'].append(dict(id=vertical_profile.TASK, label='起降测试', title='室内原地起降测试',
                              mapId=vertical_profile.MAP, automatic=True, fixed=False, points=[], stops=[],
                              verticalParameters=vertical_profile.PARAMETERS, route='从本次起飞点垂直爬升，停稳后悬停',
                              finish='原地慢降至着地上锁'))
    data['tasks'].append(dict(id=vertical_profile.TETHER_TASK, label='系流test1', title='静止平台原地起降',
                              mapId=vertical_profile.MAP, automatic=True, fixed=False, points=[], stops=[],
                              attachProfile='tether_fixed_base', attachOnly=False,
                              verticalParameters=vertical_profile.TETHER_PARAMETERS,
                              hover=vertical_profile.PARAMETERS['hover']['default'],
                              delay=vertical_profile.PARAMETERS['delay']['default'],
                              route='小车静止，上锁预收后启用固定锚点三挡收放线，从平台垂直起飞并悬停',
                              finish='原地慢降，着地上锁后自动请求 POSCTL'))
    data['tasks'].append(dict(id=vertical_profile.TETHER_FOLLOW, label='系流test2', title='飞机先飞，小车跟进',
                              mapId=vertical_profile.MAP, automatic=True, fixed=False, points=[], stops=[],
                              attachProfile='tether_test2_base', attachOnly=False,
                              verticalParameters=vertical_profile.FOLLOW_PARAMETERS, hover=3., delay=3.,
                              route='车顶起飞并悬停 3 s，飞机沿初始车头方向前飞，到点停稳后 M65 跟进相同距离',
                              finish='小车停车，对准原车顶落点至 5 cm 内连续 1 s 后慢降上锁'))
    specs = vertical_profile.FOUR_POINT_PARAMETERS
    shelf = load_tether_four_point_route(specs['low_z']['default'])
    data['tasks'].append(dict(id=vertical_profile.TETHER_FOUR_POINT, label='系流test3', title='车不动四点系留巡检',
                              mapId=vertical_profile.MAP, automatic=True, fixed=False,
                              points=[list(xyz) for _, xyz in shelf],
                              stops=[dict(index=i, name=name, seconds=specs['hold']['default'])
                                     for i, (name, _) in enumerate(shelf)],
                              attachProfile='tether_test2_base', attachOnly=True,
                              verticalParameters=specs, hover=3., delay=3.,
                              route='小车保持静止，飞机从车顶起飞，依次悬停于左下、左上、右上、右下',
                              finish='以下排高度返回车顶并回正航向，对准至 5 cm 内连续 1 s 后慢降上锁'))
    specs = vertical_profile.SCAN_PARAMETERS
    data['tasks'].append(dict(id=vertical_profile.TETHER_SCAN, label='系流test4', title='车不动四点系留扫码',
                              mapId=vertical_profile.MAP, automatic=True, fixed=False,
                              points=[list(xyz) for _, xyz in shelf],
                              stops=[dict(index=i, name=name, seconds=specs['hold']['default'])
                                     for i, (name, _) in enumerate(shelf)],
                              attachProfile='tether_scan_base', attachOnly=True,
                              verticalParameters=specs, hover=3., delay=3.,
                              scanSaveFramesOptions=list(vertical_profile.SCAN_SAVE_FRAMES_VALUES),
                              scanSaveFramesDefault='off',
                              route='小车保持静止，飞机依次观察左下、左上、右上、右下，逐批抵近读取 QR',
                              finish='末批扫码后回右下观察点，等高返航。慢降偏离超过 8 cm 且净空足够时回降落起点，最多重试 3 次。着地上锁后回 POSCTL'))
    data['tasks'].append(dict(id=vertical_profile.TETHER_SYNC, label='系流test5', title='车机同步前进',
                              mapId=vertical_profile.MAP, automatic=True, fixed=False, points=[], stops=[],
                              attachProfile='tether_test2_base', attachOnly=True, hover=3., delay=3.,
                              carModes=list(vertical_profile.TETHER_SYNC_MODES),
                              fixedParameters=vertical_profile.TETHER_SYNC_VALUES,
                              route='车顶起飞 0.70 m，悬停 3 s，按实测车顶位置同步前进 1 m',
                              finish='车停稳、飞机对准车顶连续 1 s 后以 0.10 m/s 慢降'))
    try:
        track = load_track(root.parents[1], vertical_profile.TETHER_TRACK)
    except (OSError, ValueError) as error:
        print(f'跳过系流test6，固定跑道读取失败：{error}', file=sys.stderr)
    else:
        data['tasks'].append(dict(id=vertical_profile.TETHER_TRACK, label='系流test6', title='固定跑道车机随动',
                                  mapId=vertical_profile.MAP, automatic=True, fixed=False, points=[], stops=[],
                                  attachProfile='tether_test2_base', attachOnly=True,
                                  hover=vertical_profile.TETHER_TRACK_VALUES['hover'],
                                  delay=vertical_profile.TETHER_TRACK_VALUES['delay'],
                                  carTrack=track, fixedParameters=vertical_profile.TETHER_TRACK_VALUES,
                                  route='上锁驶到 P，人工解锁后升至车顶上方 0.70 m，悬停 3 s 后随车经 B、C 到 Q 停稳',
                                  finish='OrangePNC 经 D、A 回 P，两站独立停稳确认，回 P 对准车顶后慢降上锁'))
    try:
        transfer = load_track(root.parents[1], vertical_profile.TETHER_SCAN_SYNC)
    except (OSError, ValueError, KeyError, TypeError) as error:
        print(f'跳过系留 test7，扫码路线读取失败：{error}', file=sys.stderr)
    else:
        values = vertical_profile.TETHER_SCAN_SYNC_VALUES
        data['tasks'].append(dict(id=vertical_profile.TETHER_SCAN_SYNC, label='系留 test7', title='双站精扫与车机同步转场',
                                  mapId=vertical_profile.MAP, automatic=True, fixed=False,
                                  points=[list(xyz) for _, xyz in shelf],
                                  stops=[dict(index=i, name=name, seconds=values['hold'])
                                         for i, (name, _) in enumerate(shelf)],
                                  attachProfile='tether_scan_base', attachOnly=True, hover=values['hover'], delay=values['delay'],
                                  carTrack=transfer, fixedParameters=values,
                                  scanSaveFramesOptions=list(vertical_profile.SCAN_SAVE_FRAMES_VALUES),
                                  scanSaveFramesDefault='off',
                                  route='上锁随原厂导航到 P1，人工解锁起飞 0.70 m。停车精扫左下、左上，回车顶上方以地图高度 1.35 m 跟随 OrangePNC 直移至 P2，停稳后精扫右上、右下。',
                                  finish='全程按标签去重，读码失败原位补扫一次。回 P2 车顶对准后慢降，偏离且满足重试条件时最多再降 3 次。着地上锁后回 POSCTL。'))
    data['tasks'].append(dict(id=CONTINUOUS_FOLLOW, label='连续跟随', title='多段车机连续跟随',
                              mapId=vertical_profile.MAP, automatic=True, fixed=False, points=[], stops=[],
                              attachProfile='tether_test2_base', attachOnly=True,
                              followParameters=CONTINUOUS_FOLLOW_PARAMETERS, delay=3.,
                              route='附着常驻底座，车顶起飞后连续执行多段「飞机前飞 + M65 跟进」',
                              finish='末段车顶对准至 5 cm 内连续 1 s 后慢降上锁（底座保持常驻）'))
    data['tasks'].append(dict(id=HANDFLY_WINCH, label='手飞绞盘', title='固定锚点手飞预收',
                              mapId=None, automatic=False, manual=True, fixed=False, points=[], stops=[],
                              attachProfile='handfly_winch_base', attachOnly=True,
                              route='附着固定锚点手飞底座，可选串行预收后持续监视绞盘与通道 6 录包',
                              finish='遥控降落、着地上锁并关通道 6 后结束本趟（底座保持运行）'))
    data['tasks'].append(dict(id=MANUAL_FASTLIO, label='手飞', title='FAST-LIO 融合',
                              mapId=None, automatic=False, manual=True, fixed=False, points=[], stops=[],
                              route='自由手飞，FAST-LIO2 通过 MAVROS 发送位姿和速度',
                              finish='遥控降落，着地上锁后结束任务'))
    return data


def task_for(data, task_id, map_key):
    if not isinstance(task_id, str) or not isinstance(map_key, str):
        raise ValueError("任务或地图版本无效")
    for task in data["tasks"]:
        if task["id"] != task_id:
            continue
        expected = "" if task["mapId"] is None else task.get("mapKey") or data["maps"][task["mapId"]]["key"]
        if map_key == expected:
            return task
    raise ValueError("任务与地图版本不匹配")


def check_track(body, task):
    if task['id'] in TRACK_TASKS and 'pncMode' not in body:
        raise ValueError('请重新确认本趟载机 OrangePNC 模式')
    if 'pncMode' in body and (task['id'] not in TRACK_TASKS or body['pncMode'] not in ('lower', 'laser')):
        raise ValueError('系留 test6、test7 仅接受载机 OrangePNC 模式')
    if task['id'] in TRACK_TASKS:
        if body.get('trackId') != task['carTrack']['track_id']:
            raise ValueError(task['label'] + ' 路线版本不匹配，请核对车图和任务配置')
    elif 'trackId' in body:
        raise ValueError('仅系留 test6、test7 接受路线编号')


def check_damper(body):
    if 'damperDeg' in body:
        value = body['damperDeg']
        if body.get('taskId') != 'test_indoor3_5' or type(value) is not int or not 0 <= value <= 100:
            raise ValueError('减振球硬度应为 0 至 100 的整数，可留空')


def check_vertical(body):
    if body.get('taskId') in vertical_profile.VERTICAL_TASKS:
        body['vertical'] = vertical_profile.validate_web(body['taskId'], body.get('vertical'))
    elif 'vertical' in body:
        raise ValueError('当前任务不接受原地起降参数')


def check_scan_save_frames(body):
    if body.get('taskId') in (vertical_profile.TETHER_SCAN, vertical_profile.TETHER_SCAN_SYNC):
        body['scanSaveFrames'] = vertical_profile.validate_scan_save_frames(body.get('scanSaveFrames', 'off'))
    elif 'scanSaveFrames' in body:
        raise ValueError('存图模式仅适用于系留 test4、test7')


def check_car_mode(body):
    if body.get('taskId') == vertical_profile.TETHER_SYNC:
        body['carMode'] = vertical_profile.validate_car_mode(body.get('carMode', 'path'))
    elif 'carMode' in body:
        raise ValueError('车端模式仅适用于系流test5')


def check_follow(body):
    if body.get('taskId') == CONTINUOUS_FOLLOW:
        values = body.get('follow')
        if not isinstance(values, dict) or values.keys() != CONTINUOUS_FOLLOW_PARAMETERS.keys():
            raise ValueError('连续跟随参数缺失或含未知字段')
        cleaned = {}
        for key, spec in CONTINUOUS_FOLLOW_PARAMETERS.items():
            val = values[key]
            if spec.get('integer'):
                if type(val) is not int or not spec['min'] <= val <= spec['max']:
                    raise ValueError(f"{spec['label']} 应为 {spec['min']}–{spec['max']} 的整数")
                cleaned[key] = val
            else:
                if type(val) not in (int, float) or not math.isfinite(val):
                    raise ValueError(f"{spec['label']} 须为有限数值")
                cleaned[key] = vertical_profile.validate_value(key, val, CONTINUOUS_FOLLOW_PARAMETERS)
        body['follow'] = cleaned
    elif 'follow' in body:
        raise ValueError('当前任务不接受连续跟随参数')


def check_attach(body):
    task_id = body.get('taskId')
    if 'attachBase' in body and type(body['attachBase']) is not bool:
        raise ValueError('attachBase 须为布尔值')
    attach = bool(body.get('attachBase', False))
    if task_id in ATTACH_ONLY_TASKS:
        if not attach:
            raise ValueError('该任务仅支持附着常驻底座运行，请先启动对应底座')
    elif attach and task_id not in ATTACH_TASKS:
        raise ValueError('当前任务不支持附着常驻底座运行')
    if 'skipPrewind' in body:
        if task_id != HANDFLY_WINCH or type(body['skipPrewind']) is not bool:
            raise ValueError('skipPrewind 仅适用于手飞绞盘任务且须为布尔值')


class Dispatch:
    def __init__(self, data, cache, host, ssh, stopped, remote_root=DEFAULT_ROOT):
        self.remote_root = remote_root
        self.data = data
        self.cache = cache
        self.host = host
        self.ssh = ssh
        self.status_ssh = ssh
        self.stopped = stopped
        self.lock = Lock()
        self.wake = Event()
        self.watched_at = -float("inf")
        self.request = None
        self.board = None
        self.board_at = -float("inf")
        self.online = False
        self.history = {}
        self.worker = Thread(target=self.run, name="task-dispatch")

    def _logs(self, request_id):
        if request_id not in self.history:
            if len(self.history) >= 4:
                oldest = next(iter(self.history))
                del self.history[oldest]
            self.history[request_id] = []
        return self.history[request_id]

    def _record_log(self, request_id, text, level="info"):
        clean = str(text or "").strip()
        if not request_id or not clean:
            return
        entries = self._logs(request_id)
        if entries and entries[-1]["text"] == clean:
            return
        entries.append(dict(time=_log_time(), text=clean[:430], level=level))
        if len(entries) > MAX_LOGS:
            del entries[:-MAX_LOGS]

    def _sync_board_logs(self, response):
        if not isinstance(response, dict):
            return
        for record in (response.get("active"), response.get("request")):
            if not isinstance(record, dict) or not record.get("id"):
                continue
            rid = record["id"]
            board_logs = record.get("logs")
            if isinstance(board_logs, list) and board_logs:
                existing = self._logs(rid)
                prefix = [item for item in existing if item.get("source") == "desktop"]
                normalized = []
                for item in board_logs[-MAX_LOGS:]:
                    if isinstance(item, dict) and item.get("text"):
                        normalized.append(dict(
                            time=str(item.get("time") or _log_time()),
                            text=str(item["text"])[:430],
                            level=str(item.get("level") or "info"),
                        ))
                self.history[rid] = (prefix + normalized)[-MAX_LOGS:]
            else:
                mode = f" · 飞控 {record['mode']}" if record.get("mode") else ""
                scan = record.get("scan")
                if record.get("taskId") in TRACK_TASKS and record.get("state") == "wait_arm":
                    msg = "起点复核以本趟实时提示为准"
                elif scan and record.get("state") == "running":
                    tag = f" · Tag {scan['tagId']}" if scan.get("tagId") is not None else ""
                    ids = (scan.get("route") or {}).get("ids")
                    order = f" · 顺序 {' → '.join(map(str, ids))}" if ids else ""
                    msg = (f"{scan.get('observation', '')} · {scan.get('phase', '')}{tag}"
                           f" · 发现 {scan.get('discovered', 0)} 张 · 成功 {scan.get('success', 0)} · 失败 {scan.get('failed', 0)}{order}{mode}")
                else:
                    msg = (record.get("message") or "") + mode
                self._record_log(rid, msg, _level_for(record.get("state"), msg))
        if response.get("error"):
            target = (response.get("active") or response.get("request") or self.request or {}).get("id")
            self._record_log(target, response["error"], "error")

    def remote(self, verb, body):
        command = shlex.join(["python3", "-B", REMOTE, verb, json.dumps(body, separators=(",", ":"))])
        ssh = self.status_ssh if verb == "status" else self.ssh
        result = subprocess.run([*ssh, "-T", self.host, in_checkout(self.remote_root, command)], stdout=subprocess.PIPE,
                                stderr=subprocess.PIPE, text=True, timeout=8, check=False)
        if result.returncode == 255:
            raise OSError("Orange Pi 尚未连接")
        if result.returncode:
            raise ValueError("板端任务入口不可用，请检查板端部署")
        return json.loads(result.stdout)

    def snapshot(self, watch=True):
        with self.lock:
            if watch:
                self.watched_at = time.monotonic()
                if self.board is None:
                    self.wake.set()
            active = self.board.get("active") if isinstance(self.board, dict) else None
            current_id = (active or self.request or {}).get("id", "")
            logs = [dict(time=item["time"], text=item["text"], level=item["level"])
                    for item in self.history.get(current_id, [])]
            board = self.board
            if active and active.get("taskId") in TRACK_TASKS:
                age_ms = int(1000 * (time.monotonic() - self.board_at)) if math.isfinite(self.board_at) else 2000
                pending_stop = self.request and self.request.get("command") == "stop"
                budget = max(0, active.get("trackFreshMs", 0) - age_ms) if self.online and not pending_stop else 0
                live = dict(active, trackFreshMs=budget)
                if live["state"] == "wait_arm" and not budget:
                    live.update(state="preparing", message="起点复核状态已过期，请保持上锁")
                board = dict(board, active=live)
            return dict(request={key: val for key, val in self.request.items()
                                 if key in {"id", "taskId", "mapKey", "state", "message", "expiresAt",
                                            "vertical", "attachBase", "follow", "skipPrewind", "scanSaveFrames", "carMode", "trackId", "pncMode"}}
                                if self.request else None,
                        board=board, online=self.online, enabled=True, logs=logs)

    def submit(self, body, *, stack_snapshot=None):
        if not isinstance(body, dict) or set(body) - OPTIONAL_SUBMIT_FIELDS != {"id", "taskId", "mapKey", "confirmAuto"}:
            raise ValueError("任务请求字段无效")
        if not isinstance(body["id"], str) or not REQUEST_ID.fullmatch(body["id"]):
            raise ValueError("请求 ID 无效")
        check_damper(body)
        check_vertical(body)
        check_follow(body)
        check_attach(body)
        check_scan_save_frames(body)
        check_car_mode(body)
        task = task_for(self.data, body["taskId"], body["mapKey"])
        check_track(body, task)
        if type(body["confirmAuto"]) is not bool or (task["automatic"] and not body["confirmAuto"]):
            raise ValueError("请确认地面解锁后自动起飞")
        if task["mapId"] is not None:
            key = body["mapKey"]
            map_file = self.cache / "display" / f"{key}.bin"
            manifest = json.loads(map_file.with_suffix(".json").read_text())
            if not map_file.is_file() or manifest.get("sha256") != task.get("mapSha256", self.data["maps"][task["mapId"]]["sha256"]):
                raise ValueError("电脑缓存与任务绑定的 PCD 不匹配，请同步该地图")
        with self.lock:
            if self.request and self.request["id"] == body["id"]:
                if (any(self.request.get(key) != body.get(key) for key in ("taskId", "mapKey", "confirmAuto", "damperDeg", "vertical", "follow", "scanSaveFrames", "carMode", "trackId", "pncMode"))
                        or bool(self.request.get("attachBase", False)) != bool(body.get("attachBase", False))
                        or bool(self.request.get("skipPrewind", False)) != bool(body.get("skipPrewind", False))):
                    raise TaskConflict("请求 ID 已用于另一任务")
                return
            if (self.request and self.request["state"] not in TERMINAL) or (
                self.board and self.board.get("active")
            ):
                raise TaskConflict("已有待下发任务或板端任务")
            if not body.get("attachBase"):
                self.request = dict(body, state="queued", message="等待 Orange Pi 上线",
                                    expiresAt=int(time.time()) + TTL,
                                    deadline=time.monotonic() + TTL, boot=None, sent=False, command=None)
                entries = self._logs(body["id"])
                label = " · ".join(part for part in (task.get("label"), task.get("title")) if part) or task["id"]
                entries.append(dict(time=_log_time(), text=f"已确认任务 {label}，等待 Orange Pi 上线", level="info", source="desktop"))
                self.wake.set()
                return
            stack = stack_snapshot() if stack_snapshot else {}
            profile = (stack.get("profileStates") or {}).get(task["attachProfile"], {})
            scan_ready = task['id'] == vertical_profile.TETHER_SCAN_SYNC and profile.get('scanTransferReady') is True
            if (not stack.get("online") or not stack.get("boot") or not stack.get("canOperate")
                    or (not scan_ready and task['attachProfile'] not in (stack.get("readyProfiles") or []))):
                raise TaskConflict("附着派发需要在线且空闲的就绪底座；未排队，请刷新后重新确认")
            if task['id'] in TRACK_TASKS:
                car = ((stack.get('modules') or {}).get('car_motion') or {}).get('ros') or {}
                if not vertical_profile.policy_matches(car):
                    raise TaskConflict('car_motion 错误码版本与当前派发版本不一致，请在地面重新加载')
                if car.get('thresholds_sha256') != vertical_profile.DIGEST:
                    raise TaskConflict('车端门限与当前派发版本不一致，请在地面重新加载')
                pnc = car.get('pnc') or {}
                if not vertical_profile.flight_pnc_ready(pnc, task['carTrack']['track_id'], body['pncMode']):
                    raise TaskConflict('请在地面准备与本趟确认一致的 OrangePNC 载机模式')
            base_map = (stack.get("profileStates") or {}).get(task["attachProfile"], {}).get("mapId")
            if task["mapId"] is not None and base_map is not None and base_map != task["mapId"]:
                raise TaskConflict(f"底座地图 {base_map} 与任务地图 {task['mapId']} 不匹配")
            request = self.request = dict(body, state="sending", boot=stack["boot"], sent=True, command=None,
                                          message="正在向在线底座派发本趟任务")

        # Never queue or replay an attach. If SSH drops after delivery, poll
        # the receipt by ID rather than submitting again on reconnect.
        try:
            sent = time.monotonic()
            result = self.remote("submit", dict(body, boot=request["boot"], remaining=TTL))
            with self.lock:
                self.board, self.online, self.board_at = result, True, sent
                self._sync_board_logs(result)
                receipt = result.get("request")
                if result.get("error"):
                    request.update(state="failed", message=result["error"])
                elif receipt and receipt.get("id") == request["id"]:
                    state = receipt["state"] if receipt["state"] in TERMINAL else "delivered"
                    request.update(state=state, message=receipt["message"])
                else:
                    raise ValueError("板端未返回本趟回执")
        except (OSError, ValueError, subprocess.SubprocessError) as exc:
            with self.lock:
                self.online = False
                request.update(state="unconfirmed", message=f"派发回执未确认，仅查询、不重发：{exc}")
                self._record_log(request["id"], request["message"], "warn")
        self.wake.set()

    def control(self, body, verb):
        if not isinstance(body, dict) or set(body) != {"id"} or not isinstance(body["id"], str):
            raise ValueError("请求 ID 无效")
        with self.lock:
            request = self.request
            if request and request["id"] == body["id"] and request["state"] == "queued" and not request["sent"] and verb == "cancel":
                request.update(state="cancelled", message="已取消待下发任务")
                self._record_log(body["id"], request["message"], "warn")
                return
            active = self.board and self.board.get("active")
            if not active or active["id"] != body["id"]:
                if verb == "cancel" and request and request["id"] == body["id"] and request["state"] == "queued":
                    request.update(command="cancel", message="等待板端确认取消")
                    self._record_log(body["id"], request["message"], "warn")
                    self.wake.set()
                    return
                raise TaskConflict("板端任务状态已变化，请刷新")
            allowed = active["canCancel"] if verb == "cancel" else self.online and active["canStop"]
            if not allowed:
                raise TaskConflict("板端当前无法执行该操作")
            if request is None or request["id"] != body["id"]:
                request = self.request = dict(id=active["id"], taskId=active["taskId"],
                                               state="delivered", command=None)
            request.update(command=verb, message="等待板端确认")
            self._record_log(body["id"], "已发送取消请求，等待板端确认" if verb == "cancel" else "已发送收尾请求，等待板端确认", "warn")
            self.wake.set()

    def tick(self):
        with self.lock:
            request = self.request
            if request and request["state"] == "sending":
                return
            send = request and request["state"] == "queued"
            command = request and request.get("command")
            if send and time.monotonic() >= request["deadline"] and not request["sent"]:
                request.update(state="expired", message="任务已过期，请重新确认")
                self._record_log(request["id"], request["message"], "error")
                send = False
            if not (send or command or (request and request["state"] in {"delivered", "unconfirmed"})
                    or (self.board and self.board.get("active")) or
                    time.monotonic() - self.watched_at < 15):
                return
            request_id = request["id"] if request else ""
            reconcile = bool(request and request["state"] == "unconfirmed")
            payload = dict(id=request_id, boot=request["boot"]) if reconcile else dict(id=request_id)
        sent = time.monotonic()
        response = self.remote("resolve_attach" if reconcile else "status", payload)
        with self.lock:
            if self.request is not request:
                return  # A newer submission superseded this status query.
            self.board, self.online, self.board_at = response, True, sent
            self._sync_board_logs(response)
            if not request:
                return
            if request.get("boot") and request["boot"] != response["boot"]:
                if request["state"] not in TERMINAL:
                    request.update(state="failed", message="Orange Pi 已重启，请重新下发", command=None)
                    self._record_log(request["id"], request["message"], "error")
                return
            matching = response.get("request")
            if matching and matching.get("id") == request_id:
                state = matching["state"] if matching["state"] in TERMINAL else "delivered"
                request.update(state=state, message=matching["message"], boot=response["boot"])
            elif reconcile:
                return  # Keep waiting for a definitive receipt for the same request ID.
            command = request.get("command")
            if command:
                verb = command
                payload = dict(id=request_id, boot=response["boot"])
            elif request["state"] == "queued":
                if time.monotonic() >= request["deadline"]:
                    request.update(state="expired", message="任务已过期，请重新确认")
                    self._record_log(request["id"], request["message"], "error")
                    return
                if response.get("active"):
                    request.update(state="failed", message="板端已有任务，请先收尾")
                    self._record_log(request["id"], request["message"], "error")
                    return
                verb = "submit"
                request.update(sent=True, boot=response["boot"])
                payload = {key: request[key] for key in ("id", "taskId", "mapKey", "confirmAuto", "boot")}
                for field in OPTIONAL_SUBMIT_FIELDS:
                    if field in request:
                        payload[field] = request[field]
                payload["remaining"] = math.ceil(request["deadline"] - time.monotonic())
            else:
                return
        sent = time.monotonic()
        result = self.remote(verb, payload)
        with self.lock:
            self.board, self.online, self.board_at = result, True, sent
            self._sync_board_logs(result)
            if self.request is not request:
                return
            if verb != "submit" and request.get("command") == verb:
                request["command"] = None
            matching = result.get("request")
            if result.get("error"):
                self.board["error"] = result["error"]
                request.update(message=result["error"])
                if verb == "submit":
                    request.update(state="failed")
            elif matching:
                state = matching["state"] if matching["state"] in TERMINAL else "delivered"
                request.update(state=state, message=matching["message"])

    def tracking(self):
        with self.lock:
            return ((self.board or {}).get("active") or {}).get("taskId") in TRACK_TASKS

    def run(self):
        while not self.stopped.is_set():
            started = time.monotonic()
            try:
                self.tick()
            except (OSError, ValueError, subprocess.SubprocessError) as error:
                with self.lock:
                    self.online = False
                    if self.request and self.request["state"] == "queued" and not self.request["command"]:
                        request = self.request
                        if time.monotonic() >= request["deadline"]:
                            request.update(state="expired", message="下发已过期。板端状态将在重连后更新")
                            self._record_log(request["id"], request["message"], "error")
                        else:
                            request["message"] = str(error) or "等待 Orange Pi 上线"
                            self._record_log(request["id"], request["message"], "warn")
            # One in-flight request. Charge its duration to the polling period
            # as well as to the validity budget, never extend the latter.
            delay = 2.0 if self.online else 3.0
            if self.online and self.tracking():
                delay = max(0., TRACK_POLL_S - (time.monotonic() - started))
            self.wake.wait(delay)
            self.wake.clear()

    @contextmanager
    def running(self):
        self.worker.start()
        try:
            yield
        finally:
            self.stopped.set()
            self.wake.set()
            self.worker.join()
