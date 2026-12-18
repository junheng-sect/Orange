"""Desktop polling and synchronous single-delivery controls for the new base."""
from contextlib import contextmanager
import json
import shlex
import subprocess
import threading
import time

from board_connection import in_checkout
from console_protocol import PROFILES, PROTOCOL, REMOTE, validate

TRACK_POLL_S = .5


class TaskConflict(ValueError):
    pass


def offline_snapshot():
    return dict(enabled=False, online=False, modules={}, profiles=PROFILES, readyProfiles=[],
                state="offline", message="离线预览", canOperate=False)


class Dispatch:
    def __init__(self, data, cache, host, ssh, stopped, remote_root):
        self.data, self.cache, self.host = data, cache, host
        self.ssh = self.status_ssh = ssh
        self.stopped, self.remote_root = stopped, remote_root
        self.lock = threading.Lock()
        self.wake = threading.Event()
        self.viewed = self.received = -float("inf")
        self.board, self.error = {}, ""
        self.pending = False
        self.stack = Stack(self)

    def update(self, verb, body):
        with self.lock:
            args = ["python3", "-B", REMOTE, verb, json.dumps(body, separators=(",", ":"))]
            try:
                sent = time.monotonic()
                proc = subprocess.run([*self.status_ssh, "-T", self.host, in_checkout(self.remote_root, shlex.join(args))],
                                      capture_output=True, timeout=8, check=True)
                result = json.loads(proc.stdout)
            except (ValueError, OSError, subprocess.SubprocessError) as exc:
                self.error = "板端回执未确认，仅查询状态，不重发"
                raise TaskConflict(self.error) from exc
            if result.get("error"):
                self.error = result["error"]
                raise TaskConflict(self.error)
            if result.get("protocol") != PROTOCOL:
                self.error = "板端和网页版本不一致"
                raise TaskConflict(self.error)
            self.received, self.board, self.error = sent, result, ""
            return result

    def snapshot(self, watch=True):
        now = time.monotonic()
        if watch:
            if now - self.viewed >= 15:
                self.wake.set()
            self.viewed = now
        online = not self.error and now - self.received <= 5
        board = self.board
        if board.get("armPrompt"):
            budget = max(0, board["armFreshMs"] - int((now - self.received)*1000))
            board = dict(board, armPrompt=online and bool(budget), armFreshMs=budget)
        return dict(enabled=True, online=online, error=self.error, board=board,
                    request={"state":"sending"} if self.pending else None, logs=(board.get("active") or {}).get("logs", []))

    def winch(self, action, body):
        if not isinstance(body, dict) or set(body) != {"id","seq","session","duty"}:
            raise ValueError("无效控线参数")
        if not self.snapshot()["online"] or self.board.get("session") != body["session"]:
            raise TaskConflict("控线会话已过期")
        if self.status_ssh == self.ssh:
            raise TaskConflict("等待 SSH 遥测连接")
        # Reuse the existing SSH master. Never enqueue or repeat a control command.
        args = ["python3", "-B", REMOTE, "winch", json.dumps(dict(body, action=action))]
        try:
            proc = subprocess.run([*self.status_ssh, "-o", "ProxyCommand=false", "-T", self.host,
                                   in_checkout(self.remote_root, shlex.join(args))],
                                  capture_output=True, timeout=.5, check=True)
            reply = json.loads(proc.stdout)
        except (OSError, ValueError, subprocess.SubprocessError) as exc:
            raise TaskConflict("写出未确认，请检查板端反馈") from exc
        if reply.get("error"):
            raise TaskConflict(reply["error"])
        return reply

    def control(self, body, verb):
        task = validate(self.data, verb, body)
        if not self.snapshot()["online"] or body["session"] != self.board["session"]:
            raise TaskConflict("板端状态已变化，请重新确认")
        if task and task["mapId"]:
            version = self.data["maps"][task["mapId"]]
            path = self.cache / "display" / (version["key"] + ".bin")
            if not path.is_file() or json.loads(path.with_suffix(".json").read_text()).get("sha256") != version["sha256"]:
                raise ValueError("电脑缓存与本趟地图不符")
        try:
            self.pending = True
            self.update(verb, body)
        finally:
            self.pending = False
            self.wake.set()

    def submit(self, body, **kwargs):
        self.control(body, "submit")

    def run(self):
        while not self.stopped.is_set():
            if self.board.get("active") or time.monotonic() - self.viewed < 15:
                try:
                    self.update("status", {})
                except TaskConflict:
                    pass
            tracking = self.board.get("active") or self.board.get("state") in ("starting", "stopping")
            self.wake.wait(TRACK_POLL_S if tracking else 1.5)
            self.wake.clear()

    @contextmanager
    def running(self):
        thread = threading.Thread(target=self.run, daemon=True)
        thread.start()
        try:
            yield
        finally:
            self.stopped.set()
            self.wake.set()
            thread.join()


class Stack:
    health_provider = None

    def __init__(self, dispatch):
        self.dispatch = dispatch

    def snapshot(self):
        task = self.dispatch.snapshot()
        board = task["board"]
        health = self.health_provider() if self.health_provider else None
        online = task["online"]
        ready = online and board.get("state") == "ready" and (board.get("available") or board.get("active"))
        profiles = {k:v for k,v in PROFILES.items() if any(
            t['attachProfile'] == k for t in self.dispatch.data.get('tasks', [])) or k == board.get('profile')}
        return dict(board, enabled=True, profiles=profiles, online=online, stackHealth=health,
                    error=task["error"], readyProfiles=[board["profile"]] if ready else [],
                    canOperate=online and not board.get("active") and board.get("state") in ("ready", "stopped"))

    def up(self, body):
        self.dispatch.control(body, "up")
        return self.snapshot()

    def down(self, body):
        self.dispatch.control(body, "down")
        return self.snapshot()
