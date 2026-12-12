"""Read-only RC bag checks shared by the ROS Noetic board and offline Python.

Rates and gaps use bag record timestamps. Standard ROS1 readers keep their own
index. The audit keeps only counters per topic and the current OFFBOARD window,
never a history of messages, timestamps or point clouds. A successful read
checks framing and index consistency, not arbitrary bit flips in raw payloads.
"""
from collections import Counter, defaultdict
from copy import copy
from dataclasses import dataclass
from pathlib import Path

if __package__:
    from .recording_registry import quality_rules
else:
    from recording_registry import quality_rules

STATE = '/mavros/state'
SETPOINT = '/mavros/setpoint_raw/local'
NS = 10**9


def rules_for(prefix, requested=(), sections=None):
    """Resolve the current session without modifying the shared registry."""
    return quality_rules(prefix, requested=requested, sections=sections)


@dataclass
class _Stream:
    count: int = 0
    first: int = 0
    last: int = 0
    gap: int = 0
    duplicates: int = 0

    def add(self, t):
        if self.count:
            if t < self.last:
                raise ValueError('索引时间倒退')
            self.gap = max(self.gap, t-self.last)
            self.duplicates += int(t == self.last)
        else:
            self.first = t
        self.last = t
        self.count += 1

    def summary(self, start, end):
        dt = self.last-self.first
        return dict(count=self.count, hz=round((self.count-1)*NS/dt, 3) if dt > 0 else 0.,
                    gap_s=self.gap/NS, duplicates=self.duplicates,
                    head_s=(self.first-start)/NS if self.count else None,
                    tail_s=(end-self.last)/NS if self.count else None)


class _Offboard:
    """Only rate setpoints between confirmed armed OFFBOARD state samples.

    A brief handover, run-up, or a long pause between two separate sessions
    should never be diagnosed as a sustained command dropout.
    """
    def __init__(self):
        self.start = self.end = None
        self.active = _Stream()
        self.confirmed = None
        self.windows = self.missing = self.count = self.duration = 0
        self.head = self.tail = self.gap = 0

    def observe(self, stamp, state):
        enabled = state.connected and state.armed and state.mode == 'OFFBOARD'
        if self.start is not None and (not enabled or stamp-self.end >= 2.5*NS):
            self.finish()
        if enabled:
            if self.start is None:
                self.start = stamp
            self.end = stamp
            self.confirmed = copy(self.active)

    def finish(self):
        if self.start is None:
            return
        if self.end-self.start >= 2*NS:
            sample = self.confirmed
            self.windows += 1
            self.duration += self.end-self.start
            self.count += sample.count
            if sample.count:
                self.head = max(self.head, sample.first-self.start)
                self.tail = max(self.tail, self.end-sample.last)
                self.gap = max(self.gap, sample.gap)
            else:
                self.missing += 1
        self.start = self.end = None
        self.active = _Stream()

    def summary(self):
        return dict(windows=self.windows, empty_windows=self.missing, count=self.count,
                    duration_s=self.duration/NS, gap_s=self.gap/NS,
                    head_s=self.head/NS, tail_s=self.tail/NS,
                    hz=round(self.count*NS/self.duration, 3) if self.duration else 0.)


class _Audit:
    def __init__(self, rules):
        self.rules = rules
        # Confirm the recorded schema actually decodes for critical low-rate
        # streams. Leave large optional clouds and images as raw records.
        clouds = {'/livox/lidar', '/drone_nav/cloud', '/cloud_registered'}
        self.decode = {t for t, rule in rules.items() if rule['required'] and t not in clouds}
        self.decode.update((STATE, SETPOINT))
        self.streams = defaultdict(_Stream)
        self.offboard = _Offboard()
        self.start = self.end = None
        self.count = 0

    def add(self, topic, stamp, msg):
        if self.start is None:
            self.start = stamp
        if self.end is not None and stamp < self.end:
            raise ValueError('消息时间与索引顺序不一致')
        self.end = stamp
        self.count += 1
        self.streams[topic].add(stamp)
        if topic == STATE:
            self.offboard.observe(stamp, msg)
        elif topic == SETPOINT and self.offboard.start is not None:
            self.offboard.active.add(stamp)


def _read_rosbag(path, audit):
    import rosbag
    with rosbag.Bag(str(path), 'r') as bag:
        expected = bag.get_message_count()
        for topic, raw, stamp in bag.read_messages(raw=True):
            # Noetic raw tuple = (datatype, bytes, md5sum, position, pytype).
            payload = raw[1]
            if topic in audit.rules and not payload and raw[0] != 'std_msgs/Empty':
                raise ValueError(f'{topic} 数据为空')
            msg = raw[4]().deserialize(payload) if topic in audit.decode else None
            audit.add(topic, stamp.to_nsec(), msg)
        return expected


def _read_rosbags(path, audit):
    from rosbags.highlevel import AnyReader
    from rosbags.typesys import Stores, get_typestore
    with AnyReader([path], default_typestore=get_typestore(Stores.ROS1_NOETIC)) as bag:
        # Chunk summaries and connection indexes are independent ROS1 records.
        summary = Counter()
        for chunk in bag.readers[0].chunk_infos:
            summary.update(chunk.connection_counts)
        if any(c.msgcount != summary[c.id] for c in bag.connections):
            raise ValueError('数据块与连接索引计数不一致')
        for conn, stamp, payload in bag.messages():
            if conn.topic in audit.rules and not payload and conn.msgtype != 'std_msgs/msg/Empty':
                raise ValueError(f'{conn.topic} 数据为空')
            msg = bag.deserialize(payload, conn.msgtype) if conn.topic in audit.decode else None
            audit.add(conn.topic, stamp, msg)
        return sum(summary.values())


def _check(topic, audit, counts):
    rule = audit.rules.get(topic, dict(required=False, hz=0., label=topic))
    stats = audit.streams[topic].summary(audit.start, audit.end)
    row = dict(topic=topic, label=rule['label'], required=rule['required'], expected_hz=rule['hz'], **stats)
    bad, warn = [], []
    if counts is not None:
        row['written'] = int(counts.get(topic, 0))
        if row['written'] != stats['count']:
            bad.append(f"写入 {row['written']} 条，读回 {stats['count']} 条")
    if topic == SETPOINT and topic in audit.rules:
        stats = row['offboard'] = audit.offboard.summary()
        row['required'] = bool(stats['windows'])
        if stats['empty_windows']:
            bad.append(f"已解锁 OFFBOARD 中有 {stats['empty_windows']} 段未录到目标")
    if row['required'] and not stats['count'] and not bad:
        bad.append('必录话题无消息')
    if row['required'] and stats['count'] and rule['hz'] > 0:
        minimum = rule['hz']
        duration = stats.get('duration_s', (audit.end-audit.start)/NS)
        if stats['hz'] < minimum and duration >= 2/minimum:
            warn.append(f"采样 {stats['hz']:.2f} Hz，低于 {minimum:g} Hz")
        if stats['gap_s'] > 3/minimum:
            warn.append(f"最大间隔 {stats['gap_s']:.3f} s")
        # Bag timestamps may come from different pipelines or latched messages.
        # Allow startup skew and delayed stamps on low-rate streams.
        tolerance = max(.5, 2/minimum)
        if stats['head_s'] > tolerance:
            warn.append(f"开头缺 {stats['head_s']:.2f} s")
        if stats['tail_s'] > tolerance:
            warn.append(f"末尾缺 {stats['tail_s']:.2f} s")
        if stats.get('duplicates', 0):
            warn.append(f"重复时间戳 {stats['duplicates']} 条")
    row['state'] = 'bad' if bad else 'warn' if warn else 'ok'
    row['detail'] = '，'.join(bad+warn) or ('已录制' if row['count'] else '可选，未录制')
    return row


def inspect_bag(path, prefix, *, counts=None, backend='auto', requested=(), sections=None, rules=None):
    """Inspect a closed ROS1 file without publishing, repairing or writing it.

    counts is the optional full counter of successful recorder writes. A topic
    absent from that counter is expected to have zero messages, including latch
    and custom topics. Pass None when inspecting a historical bag without it.
    """
    path = Path(path)
    result = dict(state='bad', detail='', topics=[], size_bytes=0, duration_s=0.,
                  message_count=0, topic_count=0, bad_count=0, warn_count=0,
                  prefix=str(prefix), backend=backend)
    # A worker may start after the on-disk registry changed. Prefer the rules
    # resolved in the recorder process when this particular file was opened.
    audit = _Audit(rules_for(prefix, requested, sections) if rules is None else rules)
    try:
        before = path.stat()
        result['size_bytes'] = before.st_size
        if not before.st_size:
            raise ValueError('文件为空')
        with path.open('rb') as f:
            if f.read(13) != b'#ROSBAG V2.0\n':
                raise ValueError('文件头无效，需要 ROS1 bag v2')
        if backend == 'auto':
            try:
                import rosbag  # noqa: F401
            except ImportError:
                backend = 'rosbags'
            else:
                backend = 'rosbag'
        result['backend'] = backend
        read = {'rosbag': _read_rosbag, 'rosbags': _read_rosbags}.get(backend)
        if read is None:
            raise ValueError('未知读取后端')
        expected = read(path, audit)
        if expected != audit.count:
            raise ValueError(f'索引 {expected} 条，读回 {audit.count} 条')
        if not audit.count:
            raise ValueError('空包，没有消息')
        after = path.stat()
        if (before.st_ino, before.st_size, before.st_mtime_ns) != (after.st_ino, after.st_size, after.st_mtime_ns):
            raise ValueError('文件仍在变化')
        audit.offboard.finish()
        result.update(message_count=audit.count, topic_count=len(audit.streams),
                      duration_s=(audit.end-audit.start)/NS, start_ns=audit.start, end_ns=audit.end)
        topics = dict.fromkeys([*audit.rules, *audit.streams, *(counts or {})])
        rows = result['topics'] = [_check(topic, audit, counts) for topic in topics]
        bad = [r for r in rows if r['state'] == 'bad']
        warn = [r for r in rows if r['state'] == 'warn']
        result.update(state='bad' if bad else 'warn' if warn else 'ok',
                      bad_count=len(bad), warn_count=len(warn))
        if bad or warn:
            names = '、'.join(r['label'] for r in (bad+warn)[:4])
            result['detail'] = f'{len(bad)} 项异常，{len(warn)} 项提示（{names}）'
        else:
            result['detail'] = f"索引与读回计数一致，共 {result['topic_count']} 个话题、{audit.count} 条消息"
    except Exception as exc:
        # The two ROS readers use different error types for truncated records,
        # absent indexes and corrupt compression blocks. Return a serializable failure.
        result.update(state='bad', detail=f'封包检查失败（{type(exc).__name__}）{str(exc)[:200]}',
                      message_count=audit.count, topic_count=len(audit.streams))
    return result
