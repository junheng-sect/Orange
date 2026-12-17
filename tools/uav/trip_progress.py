"""单趟任务的阶段上报和重复告警统计。"""
import json
import math
import os
from pathlib import Path
from threading import Lock
import time


class WarningLog:
    """按阶段和指标统计所有样本，仅限制重复打印。"""

    def __init__(self, emit):
        from orange_gates import LIMITS
        self.interval = LIMITS['warnings']['print_interval_s']
        self.emit = emit
        self.lock = Lock()
        self.rows = {}
        self.printed = {}

    def warn(self, message, phase, *, metric='', actual=None, limit=None, unit=''):
        key = phase, metric or message, limit, unit
        now, wall = time.monotonic(), time.time()
        with self.lock:
            row = self.rows.setdefault(key, dict(phase=phase, message=message, first_wall=wall, count=0))
            row.update(last_wall=wall, count=row['count'] + 1)
            if actual is not None and limit is not None and math.isfinite(actual):
                peak = max(abs(actual), row.get('peak', 0.))
                row.update(metric=metric, actual=actual, limit=limit, unit=unit, peak=peak,
                           excess=max(0., peak-limit))
                message += f'，实测 {actual:.4g} {unit}，门限 {limit:g} {unit}'
            if now - self.printed.get(key, -math.inf) < self.interval:
                return
            self.printed[key] = now
        self.emit(message)

    def summary(self):
        with self.lock:
            return [row.copy() for row in self.rows.values()]


def report(phase, message, **fields):
    folder = os.environ.get('ORANGE_TRIP_FOLDER')
    if folder:
        try:
            with (Path(folder)/'progress.jsonl').open('a') as stream:
                stream.write(json.dumps(dict(phase=phase, message=message, wall=time.time(), **fields),
                                        ensure_ascii=False) + '\n')
        except OSError:
            pass  # Display-only evidence must not interrupt a running mission.


def standalone_lease():
    """与网页底座共用板端占用锁。"""
    import fcntl
    stream = Path('/tmp/mid360s-nav-test-%d.lock' % os.getuid()).open('a')
    try:
        fcntl.flock(stream, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError:
        stream.close()
        raise SystemExit('车机任务或网页底座已占用，请先结束当前会话')
    return stream
