#!/usr/bin/env python3
"""Linux board-only RPC and tmux job supervisor for stack_ctl.py."""
from contextlib import contextmanager
import fcntl
import json
import os
from pathlib import Path
import re
import shlex
import subprocess
import sys
import time
import uuid

from stack_model import (MAP_MODULES, MODULE_META, QUICK_RESTART_MODULES, RESTARTABLE_MODULES, SCRIPTS,
                         _validate_up_options, evaluate_profiles, merge_module_lamps,
                         profile_catalog, stack_ctl)

WORKSPACE = SCRIPTS.parent
MAPS = Path.home() / "test_data/mapping"
BOOT = Path("/proc/sys/kernel/random/boot_id").read_text().strip()
STATE = Path.home() / ".cache/warehouse-monitor/board-stack" / BOOT
SESSION = "warehouse-stack"
# Same inode as nav_test/common.sh and mission_sdk.entry.trip_lock; never unlink.
TRIP_LOCK = Path(f"/tmp/mid360s-nav-test-{os.getuid()}.lock")
LOCK_CONFLICT = 75
ENV = (
    "source /opt/ros/noetic/setup.bash && "
    f"source {shlex.quote(str(WORKSPACE / 'devel/setup.bash'))} && "
    f"source {shlex.quote(str(SCRIPTS / 'ros_net.sh'))}"
)
ATTACH_PROFILE = {"tether_test2": "tether_test2_base", "tether_test3": "tether_test2_base",
                  "tether_test4": "tether_scan_base",
                  "tether_test5": "tether_test2_base",
                  "tether_test6": "tether_test2_base",
                  "tether_test7": "tether_scan_base",
                  "continuous_follow": "tether_test2_base",
                  "tether_test1": "tether_fixed_base", "handfly_winch": "handfly_winch_base"}


def infer_level(text):
    if "[WARN][" in text and "[ERROR][" not in text:
        return "warn"
    if any(tok in text for tok in ("[FAIL]", "[BLOCK]", "失败", "拒绝", "错误", "异常", "超时", "冲突", "ERROR")):
        return "error"
    if any(tok in text for tok in ("[WARN", "警告", "等待", "跳过")):
        return "warn"
    if any(tok in text for tok in ("[ UP", "[REUSE]", "[READY]", "[DOWN", "[ OK ]", "完成", "已启动", "已停止", "就绪")):
        return "ok"
    return "info"


def append_log(entries, text, level=None):
    clean = str(text or "").strip()[:430]
    if clean:
        entries.append(dict(time=time.strftime("%H:%M:%S"), text=clean, level=level or infer_level(clean)))
        del entries[:-200]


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


def trip_lock_busy():
    with TRIP_LOCK.open("a") as lease:
        try:
            fcntl.flock(lease, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            return True
        return False


def read_job():
    try:
        job = json.loads((STATE / "job.json").read_text(encoding="utf-8"))
    except FileNotFoundError:
        return None
    return job if job.get("boot") == BOOT else None


def save_job(job):
    temp = STATE / "job.tmp"
    temp.write_text(json.dumps(job, ensure_ascii=False, allow_nan=False) + "\n", encoding="utf-8")
    temp.replace(STATE / "job.json")


def load_job():
    job = read_job()
    if job and job["state"] == "running" and not session_exists():
        job.update(state="failed", message="板端底座操作会话已意外退出，请检查日志", endedAt=time.time())
        append_log(job["logs"], job["message"], "error")
        save_job(job)
    return job


def job_running():
    with locked():
        job = load_job()
        return bool(job and job["state"] == "running")


def collect_modules():
    raw = stack_ctl.collect_status()
    modules = {}
    for mod in stack_ctl.ALL_MODULES:
        info = raw.get(mod) or {}
        modules[mod] = dict(
            name=mod, **MODULE_META[mod], running=bool(info.get("running")),
            state=info.get("state", "STOPPED"), pids=list(info.get("pids") or []),
            expectedProcs=int(info.get("expected_procs") or 0), startedAt=info.get("started_at"),
            meta=dict(info.get("meta") or {}), restartable=mod in RESTARTABLE_MODULES,
            quickRestart=mod in QUICK_RESTART_MODULES, fcuGuarded=mod in stack_ctl.FCU_GUARDED_MODULES,
        )
    return modules


def managed_running_modules(modules=None):
    mods = collect_modules() if modules is None else modules
    return [name for name, info in mods.items() if info["state"] in ("RUNNING", "DEGRADED")]


def verify_base_for_task(task_id, modules=None, *, map_dir=None):
    profile = ATTACH_PROFILE.get(task_id)
    if not profile:
        raise ValueError(f"任务 {task_id} 不支持附着常驻底座运行")
    mods = collect_modules() if modules is None else modules
    states, _ = evaluate_profiles(mods)
    state = states[profile]
    if state["missing"] or state["degraded"]:
        raise ValueError(f"底座 {profile} 未就绪：{', '.join(state['missing'] + state['degraded'])}")
    if state["state"] != "ready":
        raise ValueError(f"底座工况与任务 {task_id} 不匹配（禁止调试态误派实飞）：{state['detail']}")
    if profile == 'handfly_winch_base' and type(mods['recorder']['meta'].get('car_bag')) is not bool:
        raise ValueError("无法确认录包器的车包配置，请核对底座")
    if map_dir is not None:
        expected = map_dir.resolve()
        for mod in stack_ctl.PROFILE_SPECS[profile]["modules"]:
            if mod in MAP_MODULES:
                actual = mods[mod]["meta"].get("map_dir")
                if not actual or Path(actual).resolve() != expected:
                    raise ValueError(f"底座模块 {mod} 的地图与任务地图 {map_dir.name} 不匹配")
    return profile


def build_stack_command(action, target, options=None, modules=None):
    cmd = ["python3", "-uB", str(SCRIPTS / "stack_ctl.py")]
    if action == "pnc":
        expected = options.get("expected") if isinstance(options, dict) else None
        if (target not in (*stack_ctl.PNC_MODES, "vendor", "release")
                or expected not in (*stack_ctl.PNC_MODES, "vendor", "unknown", "off")):
            raise ValueError("控制器操作无效")
        mods = collect_modules() if modules is None else modules
        if not mods["car_motion"]["running"]:
            raise ValueError("请先启动 M65 运动控制")
        if target in ("lower", "laser") and mods["winch"]["meta"].get("debug_mode"):
            raise ValueError("小车调试底座仅允许空车模式")
        return ["python3", "-uB", str(SCRIPTS / "nav_test/pnc_control.py"), "--expected", expected, target]
    if action == "up":
        if target not in stack_ctl.PROFILE_SPECS:
            raise ValueError(f"未知底座 Profile：{target}")
        opts = _validate_up_options(options, target)
        cmd += ["up", target]
        if "pncBackend" in opts:
            cmd += ["--pnc-backend", opts["pncBackend"]]
            if "pncMode" in opts:
                cmd += ["--pnc-mode", opts["pncMode"]]
        if opts.get("mapId"):
            cmd += ["--map", str(MAPS / opts["mapId"])]
        for key, flag in (("liveGridOnly", "--live-grid-only"), ("noCarBag", "--no-car-bag"),
                          ("preview", "--preview"), ("allowUnsyncedClock", "--allow-unsynced-clock")):
            if opts.get(key):
                cmd.append(flag)
        return cmd
    if action == "down":
        # Never pass --force: module-specific FCU stop guards still apply.
        if target == "all":
            mods = collect_modules() if modules is None else modules
            targets = [m for m in stack_ctl.ALL_MODULES if mods[m]["state"] != "STOPPED"]
            return cmd + ["down", *targets] if targets else []
        if target not in stack_ctl.PROFILE_SPECS:
            raise ValueError(f"未知底座 Profile：{target}")
        return cmd + ["down", target]
    if action == "restart":
        if target not in RESTARTABLE_MODULES:
            raise ValueError(f"模块 {target} 不支持网页单模块热重启")
        return cmd + ["restart", target]
    raise ValueError(f"未知底座操作：{action}")


def snapshot(error=None, has_active_task=False):
    modules = collect_modules()
    states, ready = evaluate_profiles(modules)
    job = load_job()
    running = bool(job and job["state"] == "running")
    busy = has_active_task or (not running and trip_lock_busy())
    response = dict(boot=BOOT, profiles=profile_catalog(), profileStates=states, readyProfiles=ready,
                    modules=modules, job=job, hasActiveTask=busy, canOperate=not busy and not running)
    if error:
        response["error"] = str(error)
    return response


def _start_job(action, target, options=None, has_active_task=False):
    if has_active_task:
        raise ValueError("当前有飞行任务正在运行，禁止变更底座状态")
    job = load_job()
    if (job and job["state"] == "running") or session_exists():
        raise ValueError("底座操作正在执行，请等待当前操作完成")
    if trip_lock_busy():
        raise ValueError("终端导航任务正在运行，禁止变更底座状态")
    cmd = build_stack_command(action, target, options=options)
    job_id = uuid.uuid4().hex
    label = {"up": f"启动底座 Profile：{target}", "down": f"停止受管底座：{target}",
             "restart": f"单独重启模块：{target}", "pnc": f"小车控制器操作 {target}"}[action]
    job = dict(id=job_id, boot=BOOT, action=action, target=target, startedAt=time.time(),
               endedAt=None, state="running", cmd=cmd, logs=[], message=label)
    if not cmd:
        job.update(state="done", message="当前没有运行中的受管底座模块", endedAt=time.time())
    append_log(job["logs"], job["message"], "info" if cmd else "ok")
    save_job(job)
    if not cmd:
        return
    runner = ENV + " && exec " + shlex.join(["python3", "-B", str(Path(__file__).resolve()), "run-job", job_id])
    try:
        res = tmux("new-session", "-d", "-s", SESSION, "bash", "-c", runner, capture_output=True, text=True)
        if res.returncode:
            raise ValueError(res.stderr.strip() or "无法创建板端底座作业会话")
    except (OSError, subprocess.SubprocessError, ValueError) as exc:
        job.update(state="failed", message=str(exc), endedAt=time.time())
        append_log(job["logs"], str(exc), "error")
        save_job(job)
        raise


def rpc(verb, body, has_active_task=False):
    with locked():
        try:
            if verb != "status":
                if body.get("boot") != BOOT:
                    raise ValueError("Orange Pi 已重启，请刷新后再操作底座")
                key = {"up": "profile", "down": "target", "restart": "module", "pnc": "operation"}.get(verb)
                if not key or not isinstance(body.get(key), str):
                    raise ValueError("底座操作或目标无效")
                _start_job(verb, body[key], options=body.get("options"), has_active_task=has_active_task)
        except (OSError, ValueError, KeyError, subprocess.SubprocessError) as exc:
            return snapshot(error=exc, has_active_task=has_active_task)
        return snapshot(has_active_task=has_active_task)


def run_job(job_id):
    if not re.fullmatch(r"[0-9a-f]{16,32}", str(job_id or "")):
        return 2
    with locked():
        job = read_job()
        if not job or job["id"] != job_id or job["state"] != "running":
            return 0
    # Hold the same lease as CLI trips in the command itself. Even if tmux or
    # this log supervisor exits, stack_ctl cannot run concurrently with a trip.
    cmd = ["flock", "-n", "-E", str(LOCK_CONFLICT), "-F", str(TRIP_LOCK), *job["cmd"]]
    blocked_reason = fail_reason = ""
    with subprocess.Popen(cmd, cwd=str(WORKSPACE), env=dict(os.environ, PYTHONUNBUFFERED="1"),
                          stdin=subprocess.DEVNULL, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                          text=True, errors="replace") as proc:
        for raw_line in proc.stdout:
            line = raw_line.strip()
            if not line:
                continue
            print(line, flush=True)
            if "[BLOCK]" in line:
                blocked_reason = line.split("[BLOCK]", 1)[1].strip()
            elif "[FAIL]" in line:
                fail_reason = line.split("[FAIL]", 1)[1].strip()
            with locked():
                cur = read_job()
                if cur and cur["id"] == job_id:
                    append_log(cur["logs"], line)
                    cur["message"] = line[:430]
                    save_job(cur)
        rc = proc.wait()
    if rc == LOCK_CONFLICT:
        blocked_reason = "终端导航任务正在运行，未变更底座"
    with locked():
        cur = read_job()
        if cur and cur["id"] == job_id:
            if rc == 0:
                state = "done"
                message = {"up": f"底座 {cur['target']} 已就绪", "down": f"受管底座 {cur['target']} 已安全停止",
                           "restart": f"模块 {cur['target']} 重启完成并已就绪",
                           "pnc": {"release": "OrangePNC 已释放", "vendor": "厂商 PNC 已核验，未发车"}.get(
                               cur["target"], "OrangePNC 已准备，未发车")}[cur['action']]
            elif blocked_reason:
                state, message = "blocked", "安全守卫拦截：" + blocked_reason
            else:
                state, message = "failed", fail_reason or f"底座命令退出异常（code={rc}）"
            cur.update(state=state, message=message, endedAt=time.time(), returncode=rc)
            append_log(cur["logs"], message, "ok" if rc == 0 else "error")
            save_job(cur)
    return rc


def main(argv=None):
    args = sys.argv[1:] if argv is None else list(argv)
    if len(args) != 2:
        print("usage: board_stack.py <status|up|down|restart|run-job> <json|job_id>", file=sys.stderr)
        return 2
    verb, data = args
    if verb == "run-job":
        return run_job(data)
    # Direct CLI calls must go through the same task admission lock as SSH RPC.
    from board_tasks import rpc as board_rpc
    print(json.dumps(board_rpc("stack_" + verb, json.loads(data)), ensure_ascii=False))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
