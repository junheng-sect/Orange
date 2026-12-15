"""Trip events and offline summaries. No ROS dependencies or file operations."""
import math
from numbers import Real
from threading import Lock
import time

from . import LIMITS
from .legacy import INFOS, INFO_BY_SOURCE, warning_group
from .policy import (ERROR_POLICY_VERSION, WARNS, LEVELS, error_event,
                     normalize_warn_code, review_error_names)


def _number(value):
    return isinstance(value, Real) and not isinstance(value, bool) and math.isfinite(value)


def _value(value):
    if isinstance(value, Real) and not isinstance(value, bool):
        return float(value) if _number(value) else None
    return value


def measurement(metric, label, actual, limit=None, unit='', *, minimum=False, strict=False):
    """A signed reading at the trigger, never an absolute peak across samples."""
    actual, limit = _value(actual), _value(limit)
    over = None
    if _number(actual) and _number(limit):
        over = _value(max(0., limit - actual if minimum else actual - limit))
    return dict(metric=metric, label=label, actual=actual, limit=limit, unit=unit,
                excess=over, minimum=minimum, at_limit=bool(strict and over == 0 and actual == limit))


def fault_event(code, reason, node, source, ros, metrics=(), *, wall=None):
    event = error_event(code, reason)
    event.update(node=node, source=source, wall=time.time() if wall is None else wall, ros=_value(ros), metrics=list(metrics))
    return event


def format_error(event):
    reason = event.get('reason') or event.get('first_message', '')
    label = '/'.join(filter(None, (event['code'], event.get('source'))))
    parts = ['[ERROR][%s] %s · %s' % (label, event['name'], reason)]
    for item in event.get('metrics', ()):
        def display(value):
            if _number(value):
                return ('%.6g %s' % (value, item.get('unit', ''))).strip()
            return '无有效数值' if value is None else str(value)
        text = '%s %s' % (item.get('label') or item.get('metric'), display(item.get('actual')))
        if item.get('limit') is not None:
            text += ' / %s %s' % ('下限' if item.get('minimum') else '门限', display(item['limit']))
        if (item.get('excess') or 0) > 0:
            text += ' / %s %s' % ('低于下限' if item.get('minimum') else '超出', display(item['excess']))
        elif item.get('at_limit'):
            text += ' / 达到触发边界'
        parts.append(text)
    return ' · '.join(parts)


def format_warning(code, message, *, source='', actual=None, limit=None, unit='', **kwargs):
    group, origin = normalize_warn_code(code)
    if not group:
        raise ValueError('未注册的 WARN 编号 ' + str(code))
    label = '/'.join(filter(None, (group, source or origin)))
    value = '' if actual is None else ' %s%s' % (actual, unit)
    if _number(actual):
        value = ' %.4g %s' % (actual, unit)
    if limit is not None:
        value += '（门限 %s %s）' % (limit, unit)
    return '[WARN][%s] %s%s' % (label, message, value)


class WarnTracker:
    def __init__(self, clock=time):
        self.clock = clock
        self.lock = Lock()
        self._events = {}
        self._printed = {}
        self._episodes = {}

    def record(self, code, message, phase='', detail=None, *, source='', metric='',
               actual=None, limit=None, unit='', minimum=False, duration_s=None, episode=None, occurrences=1, cause=''):
        code, origin = normalize_warn_code(code)
        if not code:
            raise ValueError('告警必须使用已注册的四位 WARN 编号')
        source = source or origin
        now, wall = self.clock.monotonic(), self.clock.time()
        if actual is None and _number(detail):
            actual = detail
        actual, limit = _value(actual), _value(limit)
        # 同类、同阶段也可能有多个来源、单位或不同门限，峰值必须可比较。
        key = (code, phase, source, metric, unit, limit, minimum, cause)
        with self.lock:
            event = self._events.setdefault(key, dict(
                code=code, level='WARN', name=WARNS[code][0], source=source, phase=phase,
                error_policy_version=ERROR_POLICY_VERSION, cause=cause,
                metric=metric, limit=limit, unit=unit, peak=None, excess=None,
                duration_s=0., minimum=minimum,
                first_wall=wall, first_message=str(message), count=0))
            # Each expired receipt is one outage, even when polled at 50 Hz.
            previous, elapsed = self._episodes.get(key, (None, 0.))
            repeated = episode is not None and episode == previous
            duration = max(0., duration_s) if _number(duration_s) else 0.
            event['duration_s'] += max(0., duration - (elapsed if repeated else 0.))
            self._episodes[key] = (episode, duration)
            event.update(last_wall=wall, count=event['count'] + (0 if repeated else occurrences),
                         last_message=str(message), actual=actual)
            if detail is not None:
                event['detail'] = _value(detail)
            if _number(actual):
                event['peak'] = (min(actual, event['peak'] if event['peak'] is not None else actual)
                                 if minimum else max(abs(actual), event['peak'] or 0))
                if _number(limit):
                    event['excess'] = max(0., limit-event['peak'] if minimum else event['peak']-limit)
            if now - self._printed.get(key, -float('inf')) < LIMITS['warnings']['print_interval_s']:
                return False
            self._printed[key] = now
            return True

    def summary(self):
        with self.lock:
            return [dict(event) for event in self._events.values()]


def record_state(flight, source, message, phase, wall, *, kind=None, **extra):
    """Record lifecycle evidence outside the fault registry."""
    if flight is None:
        return
    if kind is None:
        kind = ('manual' if source in ('D14', 'J17') else
                'retry' if source == 'S09' else 'waiting')
    events = flight.setdefault('state_events', [])
    if kind == 'waiting':
        for old in reversed(events):
            if old.get('kind') == 'waiting' and (old['source'], old['phase']) == (source, phase):
                old.update(last_wall=wall, count=old['count'] + 1, last_message=str(message), **extra)
                return
    events.append(dict(kind=kind, source=source, phase=phase, first_wall=wall,
                       last_wall=wall, count=1, first_message=str(message),
                       last_message=str(message), **extra))


def refusal(code, message):
    """Stable tag in the existing ROS service message field, preserving its MD5."""
    if code not in WARNS:
        raise ValueError('拒绝原因需要有效 WARN 编号')
    return '[V%d/%s] %s' % (ERROR_POLICY_VERSION, code, message)


def refusal_code(reply, allowed, fallback):
    label, sep, _ = str(reply).partition(' ')
    code = label[4:8]
    if sep and code in allowed and label == '[V%d/%s]' % (ERROR_POLICY_VERSION, code):
        return code
    return fallback


def _rows(value):
    if isinstance(value, dict):
        return [value]
    return [item for item in value if isinstance(item, dict)] if isinstance(value, list) else []


def _row(item, code, name, source='', node=''):
    msg = item.get('message') or item.get('reason') or ''
    # Never duplicate vehicle trajectories or large snapshots in the summary.
    row = {key: item[key] for key in ('phase', 'metric', 'actual', 'peak', 'limit', 'unit', 'excess',
                                     'first_ros', 'ros', 'retry', 'drift_wall', 'detail', 'duration_s', 'level', 'minimum', 'cause', 'error_policy_version') if key in item}
    row.update(code=code, name=name, source=source, node=node)
    row.update(first_wall=item.get('first_wall', item.get('wall')),
               last_wall=item.get('last_wall', item.get('wall')),
               count=item.get('count') or 1, first_message=item.get('first_message') or msg or item.get('last_message', ''),
               last_message=item.get('last_message') or msg or item.get('first_message', ''))
    if _number(row.get('actual')) and not _number(row.get('peak')):
        row['peak'] = row['actual'] if row.get('minimum') else abs(row['actual'])
    if _number(row.get('peak')) and _number(row.get('limit')):
        row['excess'] = max(0., row['limit'] - row['peak'] if row.get('minimum') else row['peak'] - row['limit'])
    return row


def _collect_error(entries, item, code, name, source, node, snapshot):
    """Coalesce a propagated fault and its text-only stop snapshot, not unrelated trips/times."""
    row = _row(item, code, name, source, node)
    metrics = _rows(item.get('metrics'))
    if not metrics and item.get('metric'):
        metrics = [measurement(item['metric'], item.get('label'), item.get('actual'),
                               item.get('limit'), item.get('unit', ''), minimum=item.get('minimum', False))]
    for i, (old, old_snapshot) in enumerate(entries):
        if old['code'] != code:
            continue
        # Forwarding preserves the trigger identity even for state faults without metrics.
        # A bare stop code or handover is a snapshot, not a second trigger.
        if not snapshot and not old_snapshot:
            if any(row[k] and old[k] and row[k] != old[k] for k in ('source', 'node')):
                continue
            when = row.get('ros') or row.get('first_ros')
            old_when = old.get('ros') or old.get('first_ros')
            if when and old_when and when != old_when:
                continue
            if row['first_wall'] and old['first_wall'] and row['first_wall'] != old['first_wall']:
                continue
        richer = not old.get('metrics') and (metrics or (node and not old['node']))
        if not snapshot and (old_snapshot or richer):
            # A guard may have synthesized a later ROS timestamp when handling the stop.
            # If the actual trigger has only wall time, use that rather than the guard timestamp.
            if row.get('first_wall') and not row.get('ros') and not row.get('first_ros'):
                old.pop('first_ros', None)
                old.pop('ros', None)
            old.update({k: v for k, v in row.items() if v is not None and v != ''})
            entries[i] = (old, False)
        if not snapshot and source and not old['source']:
            old['source'] = source
        row = old
        break
    else:
        entries.append((row, snapshot))
    if metrics:
        saved = row.setdefault('metrics', [])
        for metric in metrics:
            if metric not in saved:
                saved.append(dict(metric))
        # Older readers can still display a single exceeded quantity.
        primary = next((m for m in saved if (m.get('excess') or 0) > 0), saved[0])
        for key in ('metric', 'actual', 'limit', 'unit', 'excess'):
            row[key] = primary.get(key)
        row.pop('peak', None)


def build_fault_summary(flight):
    """Normalize a final or legacy flight record without changing the original."""
    policy_version = flight.get('error_policy_version', 1)
    names = review_error_names(policy_version)
    current = policy_version == ERROR_POLICY_VERSION
    groups = WARNS if current else warning_group(policy_version)
    end, reason = flight.get('end', ''), flight.get('reason', '')
    handover = flight.get('handover') or {}
    first = flight.get('first_fault') or {}
    stop = flight.get('stop_state') or {}
    entries, warnings, infos = [], [], []
    first_reason = first.get('reason') if isinstance(first, dict) else str(first)
    seen = {}
    phases = _rows(flight.get('phases'))
    last_phase = phases[-1].get('phase', '') if phases else ''

    def collect(item, node='', *, snapshot=False, warning=False):
        if current and item.get('error_policy_version', policy_version) != policy_version:
            return
        code = item.get('code') or item.get('error_code') or ''
        if current:
            # A stale warning array must never manufacture a first fault from a reused number.
            if not isinstance(code, str) or code not in LEVELS:
                return
            if (warning and code not in WARNS) or item.get('level', LEVELS[code]) != LEVELS[code]:
                return
        source = item.get('source') or ''
        node = item.get('node') or node
        if not code and policy_version in (1, 2):
            # Only an explicit E-code prefix is authoritative in legacy text.
            snapshot = True
            code = str(item.get('reason', '')).partition(' ')[0]
            if code not in names:
                return
        if code in names:
            item = dict(item, message=item.get('message') or item.get('reason') or reason)
            item.setdefault('phase', last_phase)
            _collect_error(entries, item, code, names[code], source, node, snapshot)
            return
        elif not current and (code in INFOS or code in INFO_BY_SOURCE):
            if code in INFO_BY_SOURCE:
                code, source = INFO_BY_SOURCE[code], code
            target, name = infos, INFOS[code][0]
        else:
            code, origin = normalize_warn_code(code, policy_version)
            if not code:
                return
            source, target, name = source or origin, warnings, groups[code][0]
        row = _row(item, code, name, source, node)
        if item.get('metrics'):
            row['metrics'] = item['metrics']
        key = (code, source, node, row.get('phase'), row.get('metric'),
               row.get('unit'), row.get('limit'), row.get('first_wall'), row.get('minimum'), row.get('cause'))
        if key not in seen:
            seen[key] = row
            target.append(row)
        elif row['count'] > seen[key]['count']:
            seen[key].update(row)

    if isinstance(first, dict):
        for event in _rows(first.get('error_event')):
            collect(dict(event, phase=first.get('phase', last_phase)))
    for group in (first, flight.get('roof_recovery_error'), flight.get('car_clearance_stop'),
                  handover, flight.get('errors'), flight.get('error')):
        for item in _rows(group):
            if group is handover and item.get('code') not in names:
                continue  # A requested handover is an outcome, not another warning.
            collect(item, snapshot=group is handover)
    if reason:
        collect(dict(reason=reason))
    if isinstance(stop, dict):
        requested_exit = False
        for event in _rows(stop.get('error_event')):
            # Only the mode response following an explicit handover is secondary.
            requested_codes = ({'0701', '0702', '0703', '0706', '0707', '0708', '0729', '0845', '0862', '0873'}
                               if current else {'E10', 'E11', '0701', '0702', '0802', '0805', '0703'})
            if (event.get('code') in ('E07', '0401') and event.get('mode_exit') is True
                    and isinstance(handover, dict)
                    and (handover.get('code') in requested_codes or (current and handover.get('requested') is True))
                    and _number(handover.get('wall')) and _number(event.get('wall'))
                    and event['wall'] >= handover['wall']):
                requested_exit = True
            else:
                collect(event)
        if stop.get('error_code') in names and not (requested_exit and stop['error_code'] in ('E07', '0401')):
            collect(dict(code=stop['error_code'], reason=reason, phase=stop.get('phase') or last_phase), snapshot=True)
    if flight.get('error_code') in names:
        collect(dict(code=flight['error_code'], reason=reason), snapshot=True)
    if not current:
        for item in _rows(flight.get('info_events')):
            collect(item)
        for item in _rows(flight.get('manual_events')):
            collect(dict(item, code='I02'))
    attempts = _rows(flight.get('landing_attempts'))
    for item in _rows(flight.get('warnings')):
        if item.get('code') == 'S09' and attempts:
            continue  # the last drift can be a handover, not another attempt
        collect(item, warning=True)
    nodes = flight.get('node_warnings') or {}
    if not isinstance(nodes, dict):
        nodes = {'': nodes}
    for node, items in nodes.items():
        for item in _rows(items):
            collect(item, node, warning=True)
    for report in _rows(flight.get('m65')) + _rows(flight.get('approach')):
        for item in _rows(report.get('warnings')):
            collect(item, 'car_motion', warning=True)
    if not current and not any(row['code'] == 'I03' for row in infos):
        for i, attempt in enumerate(attempts[1:], 1):
            previous = attempts[i - 1]
            error = previous.get('error_m')
            collect(dict(code='I03', source='S09', retry=i, phase='LANDING',
                         message='车顶慢降第 %d 次重试' % i, metric='xy_error',
                         actual=1000 * error if _number(error) else None, unit='mm',
                         wall=previous.get('drift_wall') or attempt.get('start_wall')))
    errors = [row for row, _ in entries]
    for row in errors:
        if not (row['first_wall'] or row.get('ros') or row.get('first_ros')):
            row['first_wall'] = row['last_wall'] = flight.get('end_wall')
    warnings.sort(key=lambda e: e['code'])
    manual = [e for e in infos if e['code'] == 'I02']
    retries = sum(e['count'] for e in infos if e['code'] == 'I03')
    states = []
    if current:
        seen_states = set()
        sources = [_rows(flight.get('state_events'))]
        for group in ('stages', 'm65', 'approach'):
            for report in _rows(flight.get(group)):
                sources.append(_rows(report.get('state_events')))
        for items in sources:
            for item in items:
                key = (item.get('kind'), item.get('source'), item.get('phase'),
                       item.get('first_wall'), item.get('first_message'))
                if key not in seen_states:
                    seen_states.add(key)
                    states.append(item)
        manual = [e for e in states if e.get('kind') == 'manual']
        retries = max(len(attempts) - 1, sum(e.get('count', 1) for e in states if e.get('kind') == 'retry'))
    holds = [e for e in states if e.get('kind') == 'hold']
    complete = isinstance(flight.get('warnings'), list) and end == 'SUCCEEDED'
    clean = complete and not (errors or warnings or first or handover or reason or holds or manual)
    conclusion = ('本趟无运行期故障或告警（精度表现见离线分析）' if clean else
                  '本趟中途曾发生停等或人工恢复，请核对 state_events 详情' if not errors and not warnings and (holds or manual) else
                  '未记录结构化故障或告警，请结合任务终态和原始记录核对' if not errors and not warnings else '')
    # A gateway or executor callback may supply the only phase in legacy runners.
    first_phase = first.get('phase') if isinstance(first, dict) else ''
    return dict(version=1, error_policy_version=policy_version, end=end, reason=reason,
                first_phase=first_phase or (errors[0].get('phase', '') if errors else ''),
                first_reason=first_reason or
                (errors[0]['first_message'] if errors else reason), handover=handover,
                errors=errors, warnings=warnings, info_events=infos, state_events=states, manual_events=manual,
                retry_count=retries, clean=clean, conclusion=conclusion)


class ClearanceStop(RuntimeError):
    """A clearance intervention from either a local carried envelope check or a remote vehicle action."""
    def __init__(self, message, confirmed=False, report=None):
        super().__init__(message)
        self.confirmed = confirmed
        self.report = report or {}


def clearance_event(stop, phase):
    """The hit predates the parking check. Keep the original time and signed clearance."""
    hit = stop.report.get('hit') or {}
    kind = hit.get('source')
    carried = kind in ('prior', 'live', 'carried')
    metrics = []
    if _number(hit.get('min_dist_m')) and _number(hit.get('threshold_m')):
        label = {'boundary': '中心到地图边界的有符号距离', 'grid': '栅格到路径最近距离',
                 'scan': '激光点到路径最近距离'}.get(kind, '载机扫掠段最近水平距离')
        metrics.append(measurement('clearance', label, hit['min_dist_m'], hit['threshold_m'], 'm',
                                   minimum=True, strict=kind != 'boundary'))
    node, source = ('track_carry', 'F03') if carried else ('car_motion', 'M10')
    # A hit on a proposed path, or a missing stop receipt, does not prove a collision.
    # brake_map is the controller's separate check of the actual stopping corridor.
    if kind == 'brake_map' or stop.report.get('braking_failed') is True:
        event = fault_event('0703' if kind == 'brake_map' else '0701', str(stop), node, source, None, metrics, wall=hit.get('wall'))
    else:
        if stop.report.get('stage'):
            code = '0729'
        else:
            code = '0708' if carried else '0706' if kind == 'boundary' else '0707'
        event = dict(code=code, level='WARN', name=WARNS[code][0], reason=str(stop), node=node,
                     cause=kind or '', error_policy_version=ERROR_POLICY_VERSION,
                     source=source, metrics=metrics, wall=hit.get('wall') or time.time())
        if metrics:
            event.update(metrics[0])
    event.update(phase=phase, confirmed=stop.confirmed, report=stop.report, message=str(stop))
    return event


def capture_node_warnings(flight, get_status):
    """Status messages repeat cumulative counters. Keep one snapshot per trip and node."""
    if flight is None:
        return
    for node in ('gateway_status', 'executor_status', 'mission_status', 'input_status'):
        events = get_status(node, 'warnings')
        if not events:
            continue
        for event in _rows(events):
            if flight.get('error_policy_version') == ERROR_POLICY_VERSION and (
                    event.get('error_policy_version') != ERROR_POLICY_VERSION or event.get('code') not in WARNS):
                continue
            start, stamp = flight.get('start_wall'), event.get('first_wall')
            if _number(start) and _number(stamp) and stamp < start:
                continue
            saved = flight.setdefault('node_warnings', {}).setdefault(node, [])
            fields = ('code', 'source', 'phase', 'metric', 'unit', 'limit', 'first_wall', 'minimum', 'cause')
            # A new executor goal can reset the node counter within the same trip.
            for i in range(len(saved) - 1, -1, -1):
                if all(saved[i].get(k) == event.get(k) for k in fields):
                    if saved[i].get('last_wall', 0) <= event.get('last_wall', 0):
                        saved[i] = dict(event, node=node)
                    break
            else:
                saved.append(dict(event, node=node))


def update_journal(flight, tracker):
    flight['error_policy_version'] = ERROR_POLICY_VERSION
    flight['warnings'] = tracker.summary()
    flight['warn_count'] = sum(e['count'] for e in flight['warnings'])
    if flight.get('end') and flight['end'] != 'RUNNING':
        flight['fault_summary'] = build_fault_summary(flight)
