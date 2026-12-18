"""底座操作终端。只旁读原始日志和已有反馈，不接收控制命令。"""
from collections import deque
from queue import Empty, SimpleQueue
import re
import threading
import time

from console_rpc import terminal, write


ANSI = re.compile(r'\x1b\[[0-9;]*[a-zA-Z]')
CLOCK = re.compile(r'\[(?:\d{4}-\d\d-\d\d |core_watch )?(\d\d:\d\d:\d\d)(?:\.\d+)?\]')
ROS_TIME = re.compile(r'^\s*\[(\d{10}(?:\.\d+)?)(?:,\s*[\d.]+)?\]:?\s*')
SEVERITY = re.compile(r'\[\s*(WARN(?:ING)?|ERROR|FAIL|FATAL|CRITICAL)\s*\]', re.I)
MEASURE = re.compile(r'(实测|接收龄|时间戳与接收时刻差)\s*([-+]?\d+(?:\.\d+)?)\s*(ms|s|m/s|m|°|Hz)(?![a-zA-Z/])')


def diagnostic(line):
    """提取融合启动、告警、恢复和录包事件。保留 ROS、fusion、SDK 的原时间。"""
    line = ANSI.sub('', line).strip()
    stamp = CLOCK.match(line)
    at = stamp[1] if stamp else time.strftime('%H:%M:%S')
    match = SEVERITY.search(line)
    if match:
        level = 'warn' if match[1].upper().startswith('WARN') else 'error'
        body = line[match.end():].strip()
        ros = ROS_TIME.match(body)
        if ros:
            at = time.strftime('%H:%M:%S', time.localtime(float(ros[1])))
            body = body[ros.end():]
        if level == 'warn':
            for prefix, action in (('开关已拨到触发位：开始录包 ', '开始录包'),
                                   ('开关已离开触发位：已收尾 ', '已关包')):
                if body.startswith(prefix):
                    return at, 'phase', 'CH6 ' + action + ' · ' + body.rsplit('/', 1)[-1]
        return at, level, body or line
    if stamp and line[stamp.end():].startswith(' [ OK ] 节点已启动'):
        return at, 'ok', '融合节点已注册 · ' + line.split('：', 1)[-1]
    if stamp and line.startswith('[core_watch '):
        body = line[stamp.end():].strip()
        if body.startswith(('RESUMED ', 'EV_RESID 恢复')):
            return at, 'ok', body
        if body.startswith(('STALE ', 'LAG ', 'EV_RESID ', 'CLOCK JUMP ', 'STAMP BACKWARDS ')):
            return at, 'warn', body
    if line.startswith(('ERROR:', 'FATAL:', 'Traceback (most recent call last)')) or 'process has died' in line:
        return at, 'error', line
    if line.startswith(('WARN:', 'WARNING:')):
        return at, 'warn', line
    return None


class BaseEvents:
    """一个底座会话一个写入者。界面只取最近事件，原始 base.log 完整保留。"""

    def __init__(self, folder, session, profile, interval):
        self.folder, self.interval = folder, interval
        prior = terminal(folder, session)
        self.view = dict(session=session, profile=profile, binding=prior.get("binding", {}))
        self.rows = deque(prior.get('logs', []), maxlen=100)
        self.pending = SimpleQueue()
        self.done = threading.Event()
        self.thread = threading.Thread(target=self.follow, daemon=True)
        self.offset = 0
        self.repeated = {}
        self.observe = None
        self.previous = {}
        self.dirty = False

    def report(self, level, text):
        # 启动和收尾不等磁盘、网络或网页读取。
        self.pending.put((time.strftime('%H:%M:%S'), level, text))

    def add(self, at, level, text):
        self.rows.append(dict(time=at, level=level, text=text))
        self.dirty = True

    def ingest(self, item, now):
        at, level, text = item
        if level in ('warn', 'error'):
            metric = MEASURE.search(text)
            key = level, MEASURE.sub(r'\1 * \3', text)
            row = self.repeated.get(key)
            if row is None:
                row = self.repeated[key] = dict(until=now + self.interval, count=0, printed=1)
            row.update(count=row['count'] + 1, at=at, text=text)
            if metric:
                row.update(peak=max(row.get('peak', 0.), abs(float(metric[2]))), unit=metric[3])
            if row['count'] > 1:
                return
        self.add(at, level, text)

    def read_raw(self, now, final):
        # 只读新增的完整行。子进程可能分两次写出同一行甚至同一汉字。
        with (self.folder/'base.log').open('rb') as raw:
            raw.seek(self.offset)
            for data in raw:
                if not final and not data.endswith(b'\n'):
                    break
                self.offset += len(data)
                item = diagnostic(data.decode(errors='replace'))
                if item:
                    self.ingest(item, now)

    def observe_changes(self, observe, now):
        states = observe()
        for name, (level, detail) in states.items():
            if self.previous.get(name) != (level, detail) and (name in self.previous or level != 'ok'):
                self.ingest((time.strftime('%H:%M:%S'), level, name + ' · ' + detail), now)
        self.previous = states

    def collect(self, final=False):
        now = time.monotonic()
        try:
            self.read_raw(now, final)
        except OSError:
            self.ingest((time.strftime('%H:%M:%S'), 'warn', '暂时无法读取底座原始日志'), now)
        while True:
            try:
                item = self.pending.get_nowait()
            except Empty:
                break
            self.ingest(item, now)
        observe = self.observe
        if observe and not final:
            try:
                self.observe_changes(observe, now)
            except Exception as exc:
                self.ingest((time.strftime('%H:%M:%S'), 'warn', '模块状态读取失败 · ' + str(exc)), now)
        for key, row in list(self.repeated.items()):
            if final or now >= row['until']:
                if row['count'] > row['printed']:
                    summary = f"{row['text']}（共 {row['count']} 次"
                    if 'peak' in row:
                        summary += f"，绝对峰值 {row['peak']:g} {row['unit']}"
                    self.add(row['at'], key[0], summary + '）')
                    # 持续异常的下一段只输出汇总，避免在窗口交界处连刷两条。
                    row.update(until=now + self.interval, printed=row['count'])
                else:
                    del self.repeated[key]
        if self.dirty:
            write(self.folder/'base.events', dict(self.view, logs=list(self.rows)))
            self.dirty = False

    def follow(self):
        while True:
            final = self.done.wait(.25)
            try:
                self.collect(final)
            except Exception as exc:
                # 旁路故障不能使底座退出，也不要把异常反复写回被观察的日志。
                if not getattr(self, 'reported', False):
                    self.reported = True
                    print('底座终端更新失败，请查看原始日志', exc, flush=True)
            if final:
                return

    def __enter__(self):
        self.thread.start()
        return self

    def __exit__(self, kind, error, tb):
        if error:
            self.report('error', '底座异常退出 · ' + str(error))
        self.done.set()
        self.thread.join(timeout=1)
