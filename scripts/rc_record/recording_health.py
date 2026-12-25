"""CH6 接收/写入统计。只在录包节点原有锁内修改计数，不读 ROS Master 或磁盘。"""
from collections import Counter, defaultdict, deque
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import threading
import time

if __package__:
    from .recording_quality import rules_for
    from .recording_registry import FINGERPRINT
else:
    from recording_quality import rules_for
    from recording_registry import FINGERPRINT

WINDOW = 4.0
STATE = '/mavros/state'
TARGET = '/mavros/setpoint_raw/local'


class AuditJob:
    """一个录制段对应一个低优先级子进程。开包抓参数，收到结束计数后才读 bag。"""

    def __init__(self, path, prefix, settings):
        self.path = Path(path)
        self._start = dict(path=path, prefix=prefix, recorder=settings, opened_ns=time.time_ns())
        self._closed = threading.Event()
        self.handed_off = threading.Event()
        self.done = threading.Event()
        self.result = None
        threading.Thread(target=self._run, daemon=True, name='recording-audit').start()

    def finish(self, counts, errors, received, latched):
        self._end = dict(counts=dict(counts), errors=list(errors), closed_ns=time.time_ns(),
                         received=dict(received), latched=dict(latched))
        self._closed.set()

    def _run(self):
        # No Popen, pipe IO or waits in the recorder callback. A clean shutdown only
        # waits for hand-off. The independent reader can finish after roslaunch exits.
        try:
            command = [sys.executable, '-B', str(Path(__file__).with_name('recording_audit.py'))]
            # 仅这个独立读盘进程可在底座退出后完成封包验收。新会话仍会继承
            # clock_guard 的环境标记，不能让 reap_tagged 在生成附件前将它中断。
            env = os.environ.copy()
            env.pop('MID360S_RUN', None)
            env.pop('MID360S_CLOCK_FROZEN', None)
            with subprocess.Popen(command, stdin=subprocess.PIPE, stdout=subprocess.DEVNULL,
                                  stderr=subprocess.DEVNULL, start_new_session=True, env=env) as child:
                with child.stdin as pipe:
                    pipe.write((json.dumps(self._start) + '\n').encode())
                    pipe.flush()
                    self._closed.wait()
                    pipe.write((json.dumps(self._end) + '\n').encode())
                self.handed_off.set()
                if child.wait():
                    raise RuntimeError('封包检查进程失败，请检查剩余空间与目录权限')
                report = json.loads(self.path.with_suffix('.recording_quality.json').read_text(encoding='utf-8'))
                self.result = dict(state=report['state'], detail=report['detail'])
        except Exception as exc:
            self.result = dict(state='bad', detail='无法完成封包检查：%s' % str(exc)[:180])
        finally:
            self.handed_off.set()
            self.done.set()


class Health:
    def __init__(self, topics, requested=None, sections=None):
        self.topics = set(topics)
        self.requested = self.topics if requested is None else set(requested)
        self.sections = sections
        self.arrivals = defaultdict(lambda: deque(maxlen=2048))
        self.received = Counter()
        self.written = Counter()
        self.latched = Counter()
        self.errors = []
        self.jobs = []
        self.job = None
        self.active = False
        self.offboard_since = None
        self.started = time.monotonic()
        self.duration = 0.0
        self.path = ''

    def receive(self, topic, msg, now):
        recent = self.arrivals[topic]
        if topic == STATE:
            if not (msg.connected and msg.armed and msg.mode == 'OFFBOARD'):
                self.offboard_since = None
            elif self.offboard_since is None or not recent or now - recent[-1] > 2.5:
                self.offboard_since = now
        recent.append(now)
        if self.active or not self.path:
            self.received[topic] += 1

    def begin(self, path, prefix, settings):
        self.received.clear()
        self.written.clear()
        self.latched.clear()
        self.errors.clear()
        self.started = time.monotonic()
        self.path = path
        self.active = True
        self.job = None
        try:
            settings = dict(settings, registry_sha256=FINGERPRINT, record_sections=self.sections,
                            quality_rules=rules_for(prefix, self.requested, self.sections))
            self.job = AuditJob(path, prefix, settings)
            self.jobs.append(self.job)
        except Exception as exc:
            self.errors.append('无法启动封包检查：%s' % exc)

    def finish(self, error=None):
        if error:
            self.errors.append(error)
        self.duration = time.monotonic() - self.started
        self.active = False
        if self.job:
            self.job.finish(self.written, self.errors, self.received, self.latched)

    def switch(self):
        # Do not let a late result from a previous trip become this trip's status.
        self.path = ''
        self.started = time.monotonic()
        self.received.clear()
        self.written.clear()
        self.latched.clear()
        self.errors.clear()
        self.job = None

    def snapshot(self, directory, prefix, connections, now):
        rows = []
        age = now - self.started
        for topic, rule in rules_for(prefix, self.requested, self.sections).items():
            expected = rule['hz']
            required = rule['required']
            if topic == TARGET:
                required = (bool(self.arrivals[STATE]) and self.offboard_since is not None
                            and now - self.offboard_since >= 2
                            and now - self.arrivals[STATE][-1] < 2.5)
            recent = self.arrivals[topic]
            while recent and recent[0] < now - WINDOW:
                recent.popleft()
            span = recent[-1] - recent[0] if recent else 0
            hz = round((len(recent)-1) / span, 2) if span > 0 else None
            stale = not recent or now - recent[-1] > max(0.5, 2 / max(expected, 0.5))
            state, detail = 'ok', '正在接收'
            if topic not in self.topics:
                state, detail = ('bad' if required else 'pending'), '未订阅或消息类型缺失'
            elif expected == 0 and (self.written[topic] if self.active else self.received[topic]):
                detail = '已写入事件' if self.active else '已收到事件'
            elif not connections.get(topic) or stale:
                state = 'bad' if required and age >= 3 else 'pending'
                detail = '未连接发布者' if not connections.get(topic) else '暂无新消息'
                hz = None
            elif self.active and not self.written[topic]:
                state = 'bad' if required and age >= 3 else 'pending'
                detail = '尚未写入'
            elif span < 1.0:
                state, detail = 'pending', '采样中'
            elif hz < expected and required:
                state, detail = 'warn', '接收频率偏低'
            elif self.active:
                detail = '正在写入'
            rows.append(dict(topic=topic, label=rule['label'], required=required, hz=hz,
                             expected_hz=expected, received=self.received[topic], written=self.written[topic],
                             latched=self.latched[topic], connected=bool(connections.get(topic)),
                             state=state, detail=detail))
        failures = [r for r in rows if r['state'] in ('bad', 'warn')]
        pending = any(r['required'] and r['state'] == 'pending' for r in rows)
        state = 'pending' if pending else 'ok'
        detail = '等待必录话题' if pending else '必录话题接收正常'
        if failures:
            state = 'bad' if any(r['state'] == 'bad' for r in failures) else 'warn'
            detail = '、'.join(r['label'] for r in failures) + ' 接收异常'
        audit = 'idle'
        if self.active:
            audit = 'writing'
        elif self.path:
            if self.job and self.job.result:
                audit = state = self.job.result['state']
                detail = self.job.result['detail']
            else:
                audit, state, detail = 'checking', 'pending', '正在核对封包索引和消息'
                if age - self.duration > 60:
                    state, detail = 'warn', '封包检查已超过 60 秒，大包可能需要更久'
        if self.errors:
            state, detail = 'bad', self.errors[0]
            if not self.active:
                audit = 'bad'
        return dict(schema_version=1, bag_dir=directory, bag_prefix=prefix, bag_path=self.path,
                    registry_sha256=FINGERPRINT, record_sections=self.sections,
                    recording=self.active, state=state, detail=detail, audit=audit, topics=rows,
                    duration_s=round(age if self.active else self.duration if self.path else 0, 2))

    def shutdown(self):
        deadline = time.monotonic() + 2
        return all(job.handed_off.wait(max(0, deadline-time.monotonic())) for job in self.jobs)


def add_storage(payload):
    """在录包锁外取磁盘信息。目录尚不存在时取最近的父目录。"""
    path = Path(payload['bag_dir'])
    payload.update(size_bytes=0, free_bytes=None)
    try:
        while not path.exists() and path.parent != path:
            path = path.parent
        payload['free_bytes'] = shutil.disk_usage(path).free
        if payload['bag_path']:
            payload['size_bytes'] = os.stat(payload['bag_path']).st_size
    except OSError:
        if payload['state'] != 'bad':
            payload.update(state='warn', detail='无法读取录包文件或磁盘信息')
