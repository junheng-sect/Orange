"""Read selected ROS1 columns, then run independent review sections."""
import math
import traceback
from collections import defaultdict
from datetime import datetime

import numpy as np
from rosbags.highlevel import AnyReader
from rosbags.typesys import Stores, get_typestore

from scripts.flight_archive import legacy
from scripts.flight_archive.pairing import LOCAL_TZ
from scripts.rc_record.recording_registry import FINGERPRINT

from . import VERSION, coverage, extensions
from .archive import align
from .model import Report
from .sections import ALL, EXTENSIONS, SPECS, ULOG_SECTIONS, restrict, topics_for


def read_bag(path, topics, report, progress, role='主包', offset=0):
    rows = defaultdict(list)
    with path.open('rb') as f:
        if f.read(13) != b'#ROSBAG V2.0\n':
            raise ValueError('请选择已完成录制的 ROS1 .bag 文件')
    with AnyReader([path], default_typestore=get_typestore(Stores.ROS1_NOETIC)) as reader:
        if not reader.message_count:
            raise ValueError('bag 没有消息')
        if role == '主包':
            report.start_ns = int(reader.start_time)
            report.duration = (reader.end_time - report.start_ns) / 1e9
        elif (reader.end_time + offset <= report.start_ns or
              reader.start_time + offset > report.start_ns + report.duration * 1e9):
            raise ValueError('与主包时间无交集')
        mapping = legacy.sources(reader.connections)
        conns = [c for c in reader.connections if mapping.get(c.topic) in topics]
        total = sum(c.msgcount for c in conns)
        failed = set()
        if conns:
            for index, (conn, record_ns, raw) in enumerate(reader.messages(connections=conns)):
                if index % 20000 == 0:
                    progress(f'解析{role} · {index:,} / {total:,}', None)
                if conn.topic in failed:
                    continue
                try:
                    msg = legacy.normalize(conn.topic,reader.deserialize(raw, conn.msgtype),report.warn)
                    if msg is None:
                        continue
                    stamp = getattr(getattr(msg, 'header', None), 'stamp', None)
                    ns = (stamp.sec * 10**9 + stamp.nanosec) if stamp else 0
                    t = ((ns or record_ns) + offset - report.start_ns) / 1e9
                    rows[mapping[conn.topic]].append((t, msg))
                except Exception as exc:
                    report.warn(f'{role} {conn.topic} 消息定义不兼容，跳过该话题。{exc}')
                    failed.add(conn.topic)
                    rows.pop(mapping[conn.topic], None)
        for key, info in reader.topics.items():
            seq = rows.get(mapping.get(key), [])
            stats = dict(topic=key, role=role, type=info.msgtype, count=info.msgcount, decoded=bool(seq))
            if len(seq) > 1:
                times = np.fromiter((t for t, _ in seq), dtype=float)
                dt = np.diff(times)
                positive = dt[dt > 0]
                if positive.size:
                    med = np.median(positive)
                    stats.update(hz=1/med, gap_ms=max(positive)*1000, gaps=int((dt>3*med).sum()),
                                 p95_ms=np.percentile(positive, 95)*1000)
                stats.update(back=int((dt<0).sum()), duplicate=int((dt==0).sum()))
                if stats['back']:
                    seq.sort(key=lambda x: x[0])
                if stats.get('gaps', 0) and key in ('/Odometry', '/mavros/local_position/pose',
                                                     '/livox/imu', '/fastlio/degeneracy'):
                    for i in np.flatnonzero(dt > 3*med)[:20]:
                        report.event(times[i], f'{key} 采样间隔 {dt[i]*1000:.0f} ms', 'warn')
            report.topics.append(stats)
    return dict(rows)


def run_section(report, title, func, *args):
    """Retain other panels even for a previously unknown message revision."""
    try:
        func(report, *args)
    except Exception as exc:
        traceback.print_exc()
        report.warn(f'{title} 部分数据无法解析。{str(exc)[:240]}')


def recording_summary(quality):
    rows = []
    for row in quality['topics']:
        if not isinstance(row, dict) or not (row.get('required') or row.get('state') in ('bad', 'warn')):
            continue
        item = {k: row.get(k) for k in ('label', 'topic', 'count', 'written', 'hz', 'expected_hz',
                                        'gap_s', 'state', 'detail')}
        window = row.get('offboard')
        if isinstance(window, dict) and window.get('windows'):
            item.update(hz=window.get('hz'), gap_s=window.get('gap_s'))
        rows.append(item)
    return dict(state=quality['state'], detail=str(quality.get('detail', ''))[:250], topics=rows)


def analyze(data, progress=lambda *a: None):
    from . import degeneracy, flight, tether, faults

    r = Report()
    selected = frozenset(data.sections)
    progress('校验时间同步', 12)
    u_offset, c_offset = align(data)
    r.warnings.extend(data.notes)
    if 'ulog' not in data.extras and selected & ULOG_SECTIONS:
        r.warn('未使用配对 ULog，所选专题只展示可从 bag 和任务记录获得的数据。')
    progress('读取话题索引', 20)
    rows = read_bag(data.bag, topics_for(selected), r, progress)
    sources = set(rows)
    sources.update('@' + key for key in ('flight', 'goal', 'ulog') if key in data.extras)
    if not rows and data.sections == ALL:
        r.warn('未发现预设支持的信号，请在话题清单核对类型。')
    progress('提取时间轴和所选飞行信号', 42)
    run_section(r, '飞行跟踪', flight.analyze, rows, selected)
    if 'lambda' in selected:
        diag = rows
        if data.replay and '/fastlio/degeneracy' not in rows:
            try:
                diag = read_bag(data.extras['replay'], degeneracy.TOPICS, r, progress, '离线回放')
                sources.update(diag)
                r.warn('λ 与对应里程计来自已校验的离线回放，不能作为实飞时的退化判定。')
            except Exception as e:
                r.warn(f'回放无法加载。{e}')
        progress('FAST-LIO 几何约束与方向', 54)
        run_section(r, '退化诊断', degeneracy.analyze, diag)
    if selected & ULOG_SECTIONS:
        from . import control
        progress('分析所选控制与传感器信号', 65)
        run_section(r, '控制与状态估计', control.analyze, data.extras.get('ulog'), u_offset, rows, selected)
    ugv = {}
    if 'ugv' in selected and c_offset is not None:
        progress('对齐车机数据', 82)
        try:
            ugv = read_bag(data.extras['ugv'], tether.UGV_TOPICS, r, progress, 'M65', c_offset)
            if ugv:
                sources.add('@ugv')
                sources.update(ugv)
        except Exception as e:
            r.warn(f'车包无法加载。{e}')
    if 'flight' in data.extras or selected & {'mission', 'winch', 'ugv', 'landing', 'status'}:
        run_section(r, '任务与系留', tether.analyze, rows, ugv,
                    *(data.extras.get(key, {}) for key in ('flight', 'goal', 'ugv_meta')), selected)
    issues = {}
    for key in EXTENSIONS:
        if key in selected:
            try:
                extensions.run(r, rows, key, SPECS[key])
            except Exception as exc:
                traceback.print_exc()
                issues[key] = f"{SPECS[key]['name']} 无法解析。{str(exc)[:180]}"
                r.warn(issues[key])
    run_section(r, '运行期故障与告警', faults.attach, data.extras.get('flight'))
    restrict(r, data.sections)
    r.events.sort(key=lambda event: event['t'])
    r.ranges.sort(key=lambda s: s['start'])
    mission = data.doc.get('mission') or {}
    flight_record = data.extras.get('flight', {})
    config = data.extras.get('experiment_config', {})
    quality = data.extras.get('recording_quality', {})
    recorded = (config.get('recorder') or {}).get('registry_sha256') if isinstance(config.get('recorder'), dict) else None
    if recorded and recorded != FINGERPRINT:
        r.warn('录包时的专题配置与当前版本不同，以下按实际记录的数据核对。')
    if quality.get('state') in ('warn', 'bad'):
        r.warn('录包检查 · ' + str(quality.get('detail', '请检查原始录包'))[:250])
    task_params = {}
    if 'mission' in selected:
        for group in (config.get('task_parameters'), flight_record.get('parameters'), mission.get('parameters')):
            if isinstance(group, dict):
                task_params.update({k: v for k, v in group.items()
                                    if isinstance(v, (float, int)) and math.isfinite(v)})
    if quality:
        r.recording_quality = recording_summary(quality)
    info = dict(version=VERSION, sections=list(data.sections), name=data.name, run=data.run, solo=data.solo, replay=data.replay,
                sha=data.sha, files=data.files, choices=data.choices, sync=data.extras.get('sync'),
                ugv_offset=c_offset/1e9 if c_offset is not None else None,
                start=datetime.fromtimestamp(r.start_ns/1e9, LOCAL_TZ).strftime('%Y-%m-%d %H:%M:%S'),
                mission=mission.get('test') or flight_record.get('test', ''),
                result=flight_record.get('end') or mission.get('end', ''),
                params=task_params,
                dirty=config.get('board_git_dirty'),
                map_sha=str(config.get('prior_map_sha256') or '')[:64],
                commit=str(config.get('board_git_commit') or data.doc.get('board_git_commit') or '')[:12],
                map=str(mission.get('map_id') or flight_record.get('map_id') or config.get('map_id') or '').split('/')[-1])
    info.update(registry=FINGERPRINT, recorded_registry=recorded,
                coverage=coverage.results(r, data.sections, sources, issues))
    r.meta = info
    return r
