"""Operator messages for the map-free fusion preset. fusion.sh owns the raw logs."""
import re
import time


ANSI = re.compile(r"\x1b\[[0-9;]*m")
WATCH = re.compile(r"^\[core_watch [\d:]+\]\s+(.*)")
DIAGNOSTIC = re.compile(r"\b(WARN(?:ING)?|ERROR|ERR|FAIL(?:ED)?|FATAL|CRITICAL)\b", re.I)
LOG_PREFIX = re.compile(r"^(?:\[[\d:]+\]\s*)?\[(?:WARN(?:ING)?|ERROR|ERR|FAIL|FATAL)\]"
                        r"\s*(?:\[[\d., ]+\]:\s*)?", re.I)
NATIVE_FAILURE = re.compile(r"REQUIRED process .* has died|process has died|Traceback \(|"
                            r"\w+(?:Error|Exception):|permission denied|not found|no such file|"
                            r"日志归档失败|无法启动|残留进程", re.I)


class ManualFlightLog:
    def __init__(self):
        self.stopping = False
        self.recent = {}

    def event(self, raw):
        line = ANSI.sub("", raw).strip()
        if "收到 SIG" in line and "只收拢本次启动的 roslaunch" in line:
            self.stopping = True
        if self.stopping and ("只收拢本次启动的 roslaunch" in line or "catch sig " in line):
            return
        if "[WARN] 已指定 --no-record" in line:
            return

        watch = WATCH.match(line)
        if watch:
            message = watch.group(1)
            if message.startswith(("STALE ", "RESUMED ", "EV_RESID ")):
                if self.stopping:
                    return
                # core_watch emits these on transitions, including a new failure after recovery.
                recovered = message.startswith(("RESUMED ", "EV_RESID 恢复"))
                return ("ok" if recovered else "warn"), message
            if not message.startswith(("LAG ", "STAMP BACKWARDS ", "CLOCK JUMP ", "详细诊断无法启动")):
                return
            level = "warn"
            key = message.split("：", 1)[0]
        else:
            severity = DIAGNOSTIC.search(line)
            if not severity and not NATIVE_FAILURE.search(line):
                return
            level = "warn" if severity and severity.group().upper().startswith("WARN") else "error"
            message = LOG_PREFIX.sub("", line)
            # Livox SDK prepends a wall timestamp and severity to each message.
            message = re.sub(r"^\[[\d :.\-]+\]\s*\[console\]\s*\[\w+\]\s*", "", message)
            key = message

        # Unpaired ROS/driver warnings can occur on every scan. A quiet interval
        # ends the burst so the same warning can surface on a later occurrence.
        now = time.monotonic()
        self.recent = {k: at for k, at in self.recent.items() if now - at < 10}
        repeated = key in self.recent
        self.recent[key] = now
        if not repeated:
            return level, message
