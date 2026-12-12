"""Read-only CH6 evidence. Never load a bag index or hash a bag in the task supervisor."""
import json
import math
from pathlib import Path
import re
import struct
import time


FRESH_S = 3.0
SHA = re.compile(r'[0-9a-fA-F]{64}')
STATUS = re.compile(r'state=(REC|IDLE) bags=\d+ last=(.*?) rc_valid=(True|False) healthy=(True|False)')
LEVELS = ('ok', 'warn', 'bad', 'pending')


def recorder_snapshot(latest, now):
    """Session/path are latched. Only fresh heartbeats can keep OPEN live indefinitely."""
    result = {}
    for key in ('rc_status', 'rc_health', 'rc_session', 'rc_path'):
        if key in latest:
            at, value = latest[key]
            if key in ('rc_status', 'rc_health') and now - at >= FRESH_S:
                result[key + '_stale'] = True
                continue
            result[key] = value
            result[key + '_at'] = at
    return result


def _read_doc(path):
    try:
        if path.is_symlink() or not path.is_file() or path.stat().st_size > 256 * 1024:
            return None
        data = json.loads(path.read_text(encoding='utf8'))
        return data if isinstance(data, dict) else None
    except (ValueError, OSError, RecursionError):
        return None


def _indexed(path, size):
    """Only the fixed size ROS1 file header. Index presence is weaker than a completed audit."""
    with path.open('rb') as stream:
        data = stream.read(4096)
    if not data.startswith(b'#ROSBAG V2.0\n') or len(data) < 17:
        return False
    end = 17 + int.from_bytes(data[13:17], 'little')
    if not 17 < end <= len(data):
        return False
    fields, p = {}, 17
    while p + 4 <= end:
        length = struct.unpack_from('<I', data, p)[0]
        p += 4
        if not length or p + length > end:
            return False
        name, _, value = data[p:p+length].partition(b'=')
        fields[name] = value
        p += length
    index = fields.get(b'index_pos', b'')
    return (p == end and fields.get(b'op') == b'\x03' and len(index) == 8
            and end < int.from_bytes(index, 'little') < size
            and all(len(fields.get(k, b'')) == 4 and int.from_bytes(fields[k], 'little') > 0
                    for k in (b'conn_count', b'chunk_count')))


def _number(value):
    return value if type(value) in (int, float) and math.isfinite(value) and value >= 0 else None


def _quality(data, audit):
    """Bound the ROS/sidecar payload before serialising it into a task receipt."""
    def level(row):
        return row.get('state') if row.get('state') in LEVELS else 'pending'

    topics = []
    rows = data.get('topics')
    for row in rows[:128] if isinstance(rows, list) else ():
        if not isinstance(row, dict) or not isinstance(row.get('topic'), str):
            continue
        vals = {k: _number(row.get(k)) for k in ('hz', 'expected_hz', 'received', 'written', 'count', 'gap_s')}
        if vals['expected_hz'] is None:
            vals['expected_hz'] = _number(row.get('min_hz'))
        if isinstance(row.get('connected'), bool):
            vals['connected'] = row['connected']
        if isinstance(row.get('offboard'), dict):
            subset = row['offboard']
            for k in ('hz', 'gap_s'):
                vals[k] = _number(subset.get(k)) if subset.get('windows') else None
        topics.append(dict(topic=row['topic'][:150], label=str(row.get('label') or '')[:75],
                           required=row.get('required') is True, state=level(row),
                           detail=str(row.get('detail') or '')[:150], **vals))
    return dict(state=level(data), detail=str(data.get('detail') or '')[:200], audit=audit,
                duration_s=_number(data.get('duration_s')), free_bytes=_number(data.get('free_bytes')),
                size_bytes=_number(data.get('size_bytes', data.get('bag_size'))), topics=topics)


def module_quality(payload):
    """A rolling window, even when the recorder also reports a previous audit."""
    if not isinstance(payload, dict) or payload.get('schema_version') != 1:
        return None
    audit = payload.get('audit')
    if audit not in ('idle', 'writing', 'checking', 'ok', 'warn', 'bad'):
        return None
    return dict(_quality(payload, audit), live=True, directory=str(payload.get('bag_dir') or ''),
                prefix=str(payload.get('bag_prefix') or ''), path=str(payload.get('bag_path') or ''))


def _car_pair(folder, seq, result):
    name = 'car_m65_' + seq + '.bag'
    meta = _read_doc(folder / ('car_m65_' + seq + '_meta.json'))
    car = folder / name
    if meta and meta.get('error'):
        result.update(state='bad', carBag=name, detail=f'M65 回传失败 · {str(meta["error"])[:160]}')
    elif (meta and meta.get('pulled') is True and SHA.fullmatch(str(meta.get('sha256')))
          and car.is_file() and not car.is_symlink()):
        if (meta.get('bag_name', name) != name or not car.stat().st_size
                or ('size_bytes' in meta and car.stat().st_size != meta['size_bytes'])):
            result.update(state='bad', detail='M65 文件与回传记录不符')
        else:
            text = f'双包已配对 · {name}（回传 SHA-256 ✓）'
            if result['state'] in ('bad', 'warn'):
                text = result['detail'] + ' · ' + text
            result.update(paired=True, carBag=name, sha256Ok=True, detail=text)
    elif result['state'] == 'ok':
        result.update(state='pairing', detail='机包已封，等待 M65 回传校验')


def inspect_trip_bags(out_dir, prefix, expect_car_bag=False, session_info=None, health=None):
    """Scope every latch, heartbeat and audit to this directory, prefix and sequence."""
    previous = session_info or {}
    result = dict(state='pending', detail='等待录包会话切换', droneBag='', carBag='', paired=False,
                  expectCarBag=bool(expect_car_bag), sha256Ok=False, recording=False, sealed=False,
                  sessionSwitched=bool(previous.get('sessionSwitched')), deferred=bool(previous.get('deferred')))
    if not out_dir or not prefix:
        return result
    try:
        return _inspect(Path(out_dir), prefix, previous, health or {}, result)
    except (OSError, ValueError, OverflowError, TypeError, AttributeError):
        # A transient telemetry/disk error must not affect mission progress or control.
        return dict(result, state='warn', detail='录包检查暂不可用，等待刷新', paired=False, sealed=False)


def _inspect(folder, prefix, previous, health, result):
    now = time.monotonic()
    pattern = re.compile(re.escape(prefix) + r'_(\d{6,})\.bag(\.active)?\Z')

    def applies(obj, key=''):
        directory = obj.get(key + 'bag_dir')
        return (obj.get(key + 'bag_prefix') == prefix and isinstance(directory, str)
                and Path(directory) == folder)

    def filename(path):
        if isinstance(path, str) and path:
            p = Path(path)
            if p.parent == folder and pattern.fullmatch(p.name):
                return p.name
        return ''

    session = health.get('rc_session') or {}
    telemetry = health.get('rc_health') or {}
    if telemetry.get('schema_version') != 1 or not applies(telemetry):
        telemetry = {}
    matches = applies(session)
    if matches:
        result.update(sessionSwitched=True, deferred=False)
    elif applies(session, 'pending_'):
        result.update(sessionSwitched=False, deferred=True)
    elif session:
        result.update(sessionSwitched=False, deferred=False)
    action, _, path = str(health.get('rc_path', '')).partition(' ')
    event_name = filename(path)
    status = STATUS.fullmatch(str(health.get('rc_status', '')))
    status_name = filename(status[2]) if status and status[1] == 'REC' else ''
    active = filename(session.get('active_bag_path')) if matches and session.get('recording') is True else ''
    health_name = filename(telemetry.get('bag_path'))
    entries = folder.iterdir() if folder.is_dir() else ()
    names = {e.name for e in entries if pattern.fullmatch(e.name) and not e.is_symlink() and e.is_file()}
    names.update(n for n in (active, status_name, event_name, health_name) if n)
    last = max(names, key=lambda n: (int(pattern.fullmatch(n)[1]), n)) if names else ''
    if not health and (not previous.get('sealed') or previous.get('state') == 'live') and previous.get('droneBag') == last:
        if now - previous.get('seenAt', -FRESH_S) < FRESH_S:
            if not last or not (folder / last).with_suffix('.recording_quality.json').exists():
                return previous
    if health:
        result['seenAt'] = max((health.get(key + '_at', now) for key in ('rc_status', 'rc_health', 'rc_session', 'rc_path')
                                if health.get(key)), default=0)
    if not last:
        if result['deferred']:
            result.update(state='warn', detail='上一包未封口，下一新包才会切入本趟目录')
        elif session and not matches:
            result.update(state='warn', detail='录包器仍在其他会话，本趟尚未开包')
        elif (health.get('rc_status_stale') or (not health and previous.get('seenAt'))) and not telemetry:
            result.update(state='warn', detail='录包器心跳已过期')
        elif result['sessionSwitched'] or telemetry:
            result['detail'] = '录包会话已切换，等待通道 6 触发'
            if telemetry and not telemetry.get('recording'):
                result['quality'] = _quality(telemetry, 'idle')
                if telemetry.get('state') in ('bad', 'warn'):
                    result.update(state=telemetry['state'], detail=result['quality']['detail'])
        if matches and status and status[4] == 'False':
            result.update(state='bad', detail='录包器报告故障，请检查录包日志')
        return result

    bag = folder / last
    result['droneBag'] = last
    same = previous.get('droneBag') == last
    if (same and previous.get('closeFailed')) or (event_name == last and action == 'CLOSE_FAILED'):
        return dict(result, state='bad', closeFailed=True, detail=f'封包失败 · {last}')
    if health_name != last:
        telemetry = {}
    # One-shot OPEN may precede the next status. A latched OPEN cannot outlive
    # both the status and health streams, or override a later CLOSED.
    closed = event_name == last and action == 'CLOSED'
    signals = []
    if matches:
        signals.append((health.get('rc_session_at', now), active == last))
    if event_name == last:
        signals.append((health.get('rc_path_at', now), action == 'OPEN'))
    if status:
        signals.append((health.get('rc_status_at', now), status_name == last))
    if telemetry:
        signals.append((health.get('rc_health_at', now), telemetry.get('recording') is True))
    at, live = max(signals, default=(0, False))
    live = live and (matches or not session)
    if telemetry:
        result['qualityExpected'] = True
    elif same and previous.get('qualityExpected'):
        result['qualityExpected'] = True
    if status and status[4] == 'False' and matches:
        return dict(result, state='bad', detail='录包器报告故障，机包完整性未确认')
    if live and not closed and now - at < FRESH_S:
        result.update(state='recording', recording=True, seenAt=at, detail=f'录包中 · {last}')
        if telemetry and telemetry.get('recording'):
            quality = result['quality'] = _quality(telemetry, 'writing')
            if quality['state'] in ('warn', 'bad'):
                result.update(state=quality['state'], detail='录包中 · ' + quality['detail'])
        elif health.get('rc_health_stale'):
            result.update(state='warn', detail='录包中，话题质量数据已过期')
        return result
    if not bag.is_file() or bag.is_symlink() or last.endswith('.active'):
        return dict(result, state='warn', detail='未确认写入状态或封包，请检查录包器')
    stat = bag.stat()
    result['sizeBytes'] = stat.st_size
    if not _indexed(bag, stat.st_size):
        note = '机包索引头未就绪，可能仍在写入或收尾中'
        if closed:
            return dict(result, state='bad', detail='收到封包通知，但未发现有效索引头')
        if live or health.get('rc_status_stale') or (same and previous.get('recording')):
            note = '录包状态已过期，尚未确认封包'
        return dict(result, state='warn', detail=note)

    result.update(state='ok', sealed=True, detail='已封包 · 旧版仅检查索引头')
    audit_path = bag.with_suffix('.recording_quality.json')
    if audit_path.exists():
        audit = _read_doc(audit_path)
        if not (audit and audit.get('schema_version') == 1 and audit.get('bag_name') == last
                and audit.get('bag_size') == stat.st_size and audit_path.stat().st_mtime_ns >= stat.st_mtime_ns
                and audit.get('state') in ('ok', 'warn', 'bad') and SHA.fullmatch(str(audit.get('bag_sha256')))):
            return dict(result, state='bad', detail='封包检查报告与当前机包不匹配')
        result['quality'] = _quality(audit, audit['state'])
        result.update(state=audit['state'], detail='已封包 · ' + result['quality']['detail'])
    elif result.get('qualityExpected'):
        if telemetry and telemetry.get('audit') == 'bad':
            return dict(result, state='bad', detail='封包检查失败 · ' + str(telemetry.get('detail') or '')[:160])
        if telemetry:
            result['quality'] = _quality(dict(telemetry, topics=[]), 'checking')
        return dict(result, state='live' if telemetry else 'warn', detail='机包已有索引，等待封包检查报告')
    if result['expectCarBag']:
        _car_pair(folder, pattern.fullmatch(last)[1], result)
    else:
        result['paired'] = result['state'] != 'bad'
    return result
