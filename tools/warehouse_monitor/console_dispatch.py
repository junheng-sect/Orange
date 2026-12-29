"""Desktop polling and synchronous single-delivery controls for the new base."""
from contextlib import contextmanager
import json
import shlex
import subprocess
import threading
import time

from board_connection import in_checkout
from console_protocol import PROFILES, PROTOCOL, REMOTE, catalog, validate

TRACK_POLL_S = .5


class TaskConflict(ValueError):
    pass


def offline_snapshot():
    return dict(enabled=False, online=False, modules={}, profiles=PROFILES, readyProfiles=[],
                state="offline", message="离线预览", canOperate=False)


class Dispatch:
    def __init__(self, cache, host, ssh, stopped, remote_root):
        self.cache, self.host = cache, host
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
                self.error = "板端和网页版本不一致，请刷新并核对发布版本"
                raise TaskConflict(self.error)
            self.received, self.board, self.error = sent, result, ""
            return result

    def snapshot(self, watch=True):
        now = time.monotonic()
        if watch:
            if now - self.viewed >= 15:
                self.wake.set()
            self.viewed = now
        remaining = 5 - (now - self.received)
        online = not self.error and remaining > 0
        board = self.board
        if board.get("armPrompt"):
            budget = max(0, board["armFreshMs"] - int((now - self.received)*1000))
            board = dict(board, armPrompt=online and bool(budget), armFreshMs=budget)
        return dict(enabled=True, online=online, error=self.error, board=board,
                    freshMs=int(remaining*1000) if online else 0,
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
        # 旧标签仅能按原会话收尾，后续仍校验请求形状、趟次和板端状态。
        if isinstance(body, dict) and body.get("protocol") == "orange-console-2" and verb in ("down", "stop", "cancel"):
            body = dict(body, protocol=PROTOCOL)
        if not isinstance(body, dict) or body.get("protocol") != PROTOCOL:
            raise ValueError("控制台版本已变更，请刷新")
        snapshot = self.snapshot()
        board = snapshot["board"]
        if not snapshot["online"] or body.get("session") != board.get("session"):
            raise TaskConflict("板端状态已变化，请重新确认")
        # 每个浏览器独立预览。运行时只认板端冻结的场地，收尾不依赖磁盘。
        data = {}
        if verb == "up":
            data = catalog(cache=self.cache, site_id=body.get("siteId"), fixed_only=body.get("profile") == "fixed")
        elif verb in ("prepare", "submit"):
            if board.get("profile") == "ugv" and not board.get("siteId"):
                raise TaskConflict("运行场地未知，请刷新")
            data = catalog(cache=self.cache, site_id=board.get("siteId"), fixed_only=board.get("profile") == "fixed",
                           only_task=body.get('taskId'))
            if data.get("site") and (data["siteSignature"] != board.get("siteSignature")
                                     or data["site"]["revision"] != board.get("siteRevision")):
                raise TaskConflict("运行场地或任务版本不符")
        task = validate(data, verb, body)
        if task and task["attachProfile"] != board.get("profile"):
            raise TaskConflict("任务与当前底座不匹配")
        if data.get("site") and not data["site"]["cacheOk"]:
            raise ValueError("电脑缓存与场地地图不符，请同步对应版本")
        if verb == "up" and body["profile"] == "ugv":
            if body["observedMap"] != self.stack.snapshot()["actualMap"]:
                raise TaskConflict("小车地图或连接已变化，请重新确认")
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
        # 先取遥测，再取底座，避免慢查询覆盖启动中的占用状态。
        health = self.health_provider() if self.health_provider else None
        task = self.dispatch.snapshot()
        board = task["board"]
        online = task["online"]
        manager = ((health or {}).get("map_manager") or {}).get("status")
        if manager and (not online or manager["session_id"] != board.get("session")
                        or manager["site_signature"] != board.get("siteSignature")):
            manager = None
            health = dict(health, map_manager=dict(ok=False, detail="等待本次场地反馈"))
        ready = online and board.get("state") == "ready" and (board.get("available") or board.get("active"))
        actual = (health or {}).get("actualMap") if online else None
        site = board.get("site")
        matched = bool(actual and site and (actual["mapId"], actual["floorId"]) ==
                       (site["ugvMapId"], site["floorId"]))
        switch = ("unknown" if not actual else "matched" if matched else
                  "switching" if board.get("switchMap") and board.get("state") == "starting"
                  else "mismatch" if site else "idle")
        return dict(board, enabled=True, profiles=PROFILES, online=online, stackHealth=health,
                    expectedMap=dict(mapId=site["ugvMapId"], floorId=site["floorId"]) if site else None,
                    expectedUavMap=site["mapId"] if site else None,
                    actualUavMap=manager.get("actual_uav_map") if manager else None,
                    actualMap=actual, mapSwitch=switch, freshMs=task["freshMs"], pending=self.dispatch.pending,
                    error=task["error"], readyProfiles=[board["profile"]] if ready else [],
                    canOperate=online and not board.get("active") and board.get("state") in ("ready", "stopped"))

    def up(self, body):
        self.dispatch.control(body, "up")
        return self.snapshot()

    def down(self, body):
        self.dispatch.control(body, "down")
        return self.snapshot()
