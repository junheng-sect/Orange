"""Desktop-side manager for Orange Pi modular base stack (stack_ctl.py via board_tasks RPC)."""
from contextlib import contextmanager
import json
import shlex
import subprocess
from threading import Event, Lock, Thread
import time

from board_connection import DEFAULT_ROOT, in_checkout
import stack_model
from task_dispatch import REMOTE, TaskConflict


class StackManager:
    """Poll board_tasks stack_status over SSH and merge live ROS stackHealth into module lamps."""

    def __init__(self, host, ssh, stopped, remote_root=DEFAULT_ROOT, health_provider=None):
        self.host = host
        self.ssh = list(ssh)
        self.stopped = stopped
        self.remote_root = remote_root
        self.health_provider = health_provider
        self.lock = Lock()
        self.rpc_lock = Lock()
        self.wake = Event()
        self.watched_at = -float("inf")
        self.board = None
        self.board_at = -float("inf")
        self.online = False
        self.last_error = ""
        self.worker = Thread(target=self.run, name="stack-dispatch", daemon=True)

    def remote(self, verb, body):
        command = shlex.join(["python3", "-B", REMOTE, verb, json.dumps(body, separators=(",", ":"))])
        result = subprocess.run(
            [*self.ssh, "-T", self.host, in_checkout(self.remote_root, command)],
            stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True, timeout=8, check=False,
        )
        if result.returncode == 255:
            raise OSError("Orange Pi 尚未连接")
        if result.returncode:
            raise ValueError("板端底座入口不可用，请检查板端部署")
        return json.loads(result.stdout)

    def _fetch_health(self):
        if self.health_provider is None:
            return None
        try:
            return self.health_provider()
        except Exception:
            return None

    def snapshot(self, watch=True, stack_health=None):
        with self.lock:
            if watch:
                self.watched_at = time.monotonic()
                if self.board is None or time.monotonic() - self.board_at > 5:
                    self.wake.set()
            board = self.board
            online = self.online and time.monotonic() - self.board_at <= 5
            last_error = self.last_error
        health = stack_health if stack_health is not None else self._fetch_health()
        profiles = (board.get("profiles") if isinstance(board, dict) else None) or stack_model.profile_catalog()
        raw_modules = (board.get("modules") if isinstance(board, dict) else None) or {}
        modules = stack_model.merge_module_lamps(raw_modules, health if online else None)
        profile_states = (board.get("profileStates") if isinstance(board, dict) else None)
        ready_profiles = (board.get("readyProfiles") if isinstance(board, dict) else None)
        if profile_states is None or ready_profiles is None:
            profile_states, ready_profiles = stack_model.evaluate_profiles(modules)
        if not online:
            profile_states, ready_profiles = {}, []
        else:
            profile_states = dict(profile_states)
            ready_profiles = list(ready_profiles)
            # A running flight stack is only dispatchable when its ROS inputs
            # are ready. Debug profiles intentionally run with missing sensors.
            for profile in profiles:
                name = profile["id"]
                if profile["debug"] or name not in ready_profiles:
                    continue
                waiting = [stack_model.MODULE_META[m]["label"] for m in profile["modules"]
                           if modules[m]["lamp"] != "ready"]
                if waiting:
                    ready_profiles.remove(name)
                    # test7 alone may dispatch with missing recorder telemetry. Keep
                    # the shared profile strict for test4, and the recorder lamp truthful.
                    optional_recorder = (name == "tether_scan_base"
                                         and waiting == [stack_model.MODULE_META["recorder"]["label"]])
                    profile_states[name] = dict(profile_states.get(name, {}), state="waiting",
                                                scanTransferReady=optional_recorder,
                                                detail="等待遥测就绪：" + "、".join(waiting))
        job = board.get("job") if isinstance(board, dict) else None
        has_active_task = bool(board.get("hasActiveTask", False)) if isinstance(board, dict) else False
        job_running = bool(job and job.get("state") == "running")
        can_operate = bool(online and board and board.get("canOperate", True)
                           and not has_active_task and not job_running)
        return dict(
            enabled=True,
            online=online,
            boot=board.get("boot") if isinstance(board, dict) else None,
            profiles=profiles,
            profileStates=profile_states,
            stackHealth={"winch": health.get("winch")} if health and online else {},
            readyProfiles=ready_profiles,
            modules=modules,
            job=job,
            hasActiveTask=has_active_task,
            canOperate=can_operate,
            error=(board.get("error") if isinstance(board, dict) and board.get("error") else last_error) or "",
        )

    def _call_mutation(self, rpc_verb, payload):
        with self.rpc_lock:
            with self.lock:
                if not self.online or not self.board or time.monotonic() - self.board_at > 5:
                    self.wake.set()
                    raise TaskConflict("底座状态已过期，请刷新后重新确认")
                boot = self.board["boot"]
                if not self.board.get("canOperate", True):
                    raise TaskConflict("当前有任务或底座操作正在运行")
            try:
                result = self.remote(rpc_verb, dict(payload, boot=boot))
            except (OSError, ValueError, subprocess.SubprocessError) as exc:
                with self.lock:
                    self.online = False
                    self.last_error = f"底座操作回执未确认：{exc}"
                    self.wake.set()
                raise OSError(self.last_error) from exc
            with self.lock:
                self._set_board(result)
                self.watched_at = self.board_at
                self.wake.set()
        if result.get("error"):
            err = str(result["error"])
            if any(tok in err for tok in ("正在执行", "正在运行", "禁止变更")):
                raise TaskConflict(err)
            raise ValueError(err)
        return self.snapshot(watch=True)

    def _set_board(self, response):
        self.board = response
        self.board_at = time.monotonic()
        self.online = True
        self.last_error = str(response.get("error") or "")

    def pnc(self, body):
        if (not isinstance(body, dict) or set(body) != {"operation", "expected", "confirmed"}
                or body["confirmed"] is not True
                or body["expected"] not in (*stack_model.stack_ctl.PNC_MODES, "off", "vendor", "unknown")
                or body["operation"] not in (*stack_model.stack_ctl.PNC_MODES, "vendor", "release")):
            raise ValueError("请在底座区重新确认控制器操作")
        return self._call_mutation("stack_pnc", dict(operation=body["operation"],
                                                     options=dict(expected=body["expected"])))

    def up(self, body):
        if not isinstance(body, dict) or set(body) - {"options"} != {"profile"}:
            raise ValueError("启动底座请求字段无效")
        profile = body.get("profile")
        if not isinstance(profile, str) or profile not in stack_model.stack_ctl.PROFILE_SPECS:
            raise ValueError(f"未知底座 Profile：{profile}")
        options = body.get("options")
        clean_opts = stack_model._validate_up_options(options, profile)
        return self._call_mutation("stack_up", dict(profile=profile, options=clean_opts))

    def down(self, body):
        if not isinstance(body, dict) or set(body) != {"target"}:
            raise ValueError("停止底座请求字段无效")
        target = body.get("target")
        if not isinstance(target, str) or (target != "all" and target not in stack_model.stack_ctl.PROFILE_SPECS):
            raise ValueError(f"未知停止目标：{target}")
        return self._call_mutation("stack_down", dict(target=target))

    def restart(self, body):
        if not isinstance(body, dict) or set(body) != {"module"}:
            raise ValueError("重启模块请求字段无效")
        module = body.get("module")
        if not isinstance(module, str) or module not in stack_model.RESTARTABLE_MODULES:
            raise ValueError(f"模块 {module} 不支持网页单模块重启")
        return self._call_mutation("stack_restart", dict(module=module))

    def tick(self):
        with self.lock:
            job_running = bool(self.board and isinstance(self.board.get("job"), dict)
                               and self.board["job"].get("state") == "running")
            active_watch = time.monotonic() - self.watched_at < 15.0
            if not (job_running or active_watch):
                return
        with self.rpc_lock:
            try:
                response = self.remote("stack_status", {})
            except (OSError, ValueError, subprocess.SubprocessError) as exc:
                with self.lock:
                    self.online = False
                    self.last_error = str(exc) or "等待 Orange Pi 上线"
            else:
                with self.lock:
                    self._set_board(response)

    def run(self):
        while not self.stopped.is_set():
            self.tick()
            with self.lock:
                job_running = bool(self.board and isinstance(self.board.get("job"), dict)
                                   and self.board["job"].get("state") == "running")
            self.wake.wait(1.0 if job_running else (2.0 if self.online else 3.0))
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


def offline_snapshot():
    """Read-only preview snapshot when desktop.py runs with --offline."""
    modules = stack_model.merge_module_lamps({}, None)
    profile_states, ready_profiles = stack_model.evaluate_profiles(modules)
    return dict(
        enabled=False,
        online=False,
        boot=None,
        profiles=stack_model.profile_catalog(),
        profileStates=profile_states,
        readyProfiles=ready_profiles,
        modules=modules,
        job=None,
        hasActiveTask=False,
        canOperate=False,
        error="",
    )
