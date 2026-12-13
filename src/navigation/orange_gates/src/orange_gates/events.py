"""Trip events and offline summaries. No ROS dependencies or file operations."""
import math
from numbers import Real
from threading import Lock
import time

from . import LIMITS
from .policy import ERRORS, WARNS, INFOS, INFO_BY_SOURCE, normalize_warn_code


def _number(value):
    return isinstance(value, Real) and not isinstance(value, bool) and math.isfinite(value)


def _value(value):
    if isinstance(value, Real) and not isinstance(value, bool):
        return float(value) if _number(value) else None
    return value


def format_warning(code, message, *, source='', actual=None, limit=None, unit='', **kwargs):
    group, origin = normalize_warn_code(code)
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

    def record(self, code, message, phase='', detail=None, *, source='', metric='',
               actual=None, limit=None, unit=''):
        code, origin = normalize_warn_code(code)
        if not code:
            return False
        source = source or origin
        now, wall = self.clock.monotonic(), self.clock.time()
        if actual is None and _number(detail):
            actual = detail
        actual, limit = _value(actual), _value(limit)
        # 同类、同阶段也可能有多个来源、单位或不同门限，峰值必须可比较。
        key = (code, phase, source, metric, unit, limit)
        with self.lock:
            event = self._events.setdefault(key, dict(
                code=code, name=WARNS[code][0], source=source, phase=phase,
                metric=metric, limit=limit, unit=unit, peak=None, excess=None,
                first_wall=wall, first_message=str(message), count=0))
            event.update(last_wall=wall, count=event['count'] + 1,
                         last_message=str(message), actual=actual)
            if detail is not None:
                event['detail'] = _value(detail)
            if _number(actual):
                event['peak'] = max(abs(actual), event['peak'] or 0)
                if _number(limit):
                    event['excess'] = event['peak'] - limit
            if now - self._printed.get(key, -float('inf')) < LIMITS['warnings']['print_interval_s']:
                return False
            self._printed[key] = now
            return True

    def summary(self):
        with self.lock:
            return [dict(event) for event in self._events.values()]


def record_info(flight, code, message, phase, wall, *, source='', **extra):
    if flight is None:
        return
    if code in INFO_BY_SOURCE:
        source, code = code, INFO_BY_SOURCE[code]
    if code not in INFOS:
        return
    events = flight.setdefault('info_events', [])
    # Periodic guards report one blocking condition repeatedly. Preserve its span.
    if code == 'I01':
        for old in reversed(events):
            if (old['code'], old['source'], old['phase']) == (code, source, phase):
                old.update(last_wall=wall, count=old['count'] + 1, last_message=str(message), **extra)
                return
    events.append(dict(code=code, source=source, name=INFOS[code][0], phase=phase,
                       first_wall=wall, last_wall=wall, count=1,
                       first_message=str(message), last_message=str(message), **extra))


def _rows(value):
    if isinstance(value, dict):
        return [value]
    return [item for item in value if isinstance(item, dict)] if isinstance(value, list) else []


def _row(item, code, name, source='', node=''):
    msg = item.get('message') or item.get('reason') or ''
    # Never duplicate vehicle trajectories or large snapshots in the summary.
    row = {key: item[key] for key in ('phase', 'metric', 'actual', 'peak', 'limit', 'unit', 'excess',
                                     'first_ros', 'ros', 'retry', 'drift_wall', 'detail') if key in item}
    row.update(code=code, name=name, source=source, node=node)
    row.update(first_wall=item.get('first_wall', item.get('wall')),
               last_wall=item.get('last_wall', item.get('wall')),
               count=item.get('count') or 1, first_message=item.get('first_message') or msg or item.get('last_message', ''),
               last_message=item.get('last_message') or msg or item.get('first_message', ''))
    if _number(row.get('actual')) and not _number(row.get('peak')):
        row['peak'] = abs(row['actual'])
    if _number(row.get('peak')) and _number(row.get('limit')):
        row['excess'] = row['peak'] - row['limit']
    return row


def build_fault_summary(flight):
    """Normalize a final or legacy flight record without changing the original."""
    end, reason = flight.get('end', ''), flight.get('reason', '')
    handover = flight.get('handover') or {}
    first = flight.get('first_fault') or {}
    stop = flight.get('stop_state') or {}
    errors, warnings, infos = [], [], []
    first_reason = first.get('reason') if isinstance(first, dict) else str(first)
    seen = {}
    phases = _rows(flight.get('phases'))
    last_phase = phases[-1].get('phase', '') if phases else ''

    def collect(item, node=''):
        code = item.get('code') or item.get('error_code') or ''
        source = item.get('source') or ''
        node = item.get('node') or node
        if not code:
            # Only an explicit E-code prefix is authoritative in legacy text.
            code = str(item.get('reason', '')).partition(' ')[0]
            if code not in ERRORS:
                return
        if code in ERRORS:
            if any(row['code'] == code for row in errors):
                return
            target, name = errors, ERRORS[code][0]
            item = dict(item, message=item.get('message') or item.get('reason') or reason)
            item.setdefault('phase', last_phase)
            if not item.get('wall') and not item.get('first_wall') and not item.get('ros'):
                item['wall'] = flight.get('end_wall')
        elif code in INFOS or code in INFO_BY_SOURCE:
            if code in INFO_BY_SOURCE:
                code, source = INFO_BY_SOURCE[code], code
            target, name = infos, INFOS[code][0]
        else:
            code, origin = normalize_warn_code(code)
            if not code:
                return
            source, target, name = source or origin, warnings, WARNS[code][0]
        row = _row(item, code, name, source, node)
        key = (code, source, node, row.get('phase'), row.get('metric'),
               row.get('unit'), row.get('limit'), row.get('first_wall'))
        if key not in seen:
            seen[key] = row
            target.append(row)
        elif row['count'] > seen[key]['count']:
            seen[key].update(row)

    for group in (first, handover, flight.get('errors'), flight.get('error'),
                  flight.get('roof_recovery_error'), flight.get('car_clearance_stop')):
        for item in _rows(group):
            collect(item)
    if reason:
        collect(dict(reason=reason))
    if isinstance(stop, dict) and stop.get('error_code') in ERRORS:
        collect(dict(code=stop['error_code'], reason=reason, phase=stop.get('phase') or last_phase))
    if flight.get('error_code') in ERRORS:
        collect(dict(code=flight['error_code'], reason=reason))
    for item in _rows(flight.get('info_events')):
        collect(item)
    for item in _rows(flight.get('manual_events')):
        collect(dict(item, code='I02'))
    attempts = _rows(flight.get('landing_attempts'))
    for item in _rows(flight.get('warnings')):
        if item.get('code') == 'S09' and attempts:
            continue  # the last drift can be a handover, not another attempt
        collect(item)
    nodes = flight.get('node_warnings') or {}
    if not isinstance(nodes, dict):
        nodes = {'': nodes}
    for node, items in nodes.items():
        for item in _rows(items):
            collect(item, node)
    for report in _rows(flight.get('m65')) + _rows(flight.get('approach')):
        for item in _rows(report.get('warnings')):
            collect(item, 'car_motion')
    if not any(row['code'] == 'I03' for row in infos):
        for i, attempt in enumerate(attempts[1:], 1):
            previous = attempts[i - 1]
            error = previous.get('error_m')
            collect(dict(code='I03', source='S09', retry=i, phase='LANDING',
                         message='车顶慢降第 %d 次重试' % i, metric='xy_error',
                         actual=1000 * error if _number(error) else None, unit='mm',
                         wall=previous.get('drift_wall') or attempt.get('start_wall')))
    warnings.sort(key=lambda e: e['code'])
    manual = [e for e in infos if e['code'] == 'I02']
    retries = sum(e['count'] for e in infos if e['code'] == 'I03')
    complete = isinstance(flight.get('warnings'), list) and end == 'SUCCEEDED'
    clean = complete and not (errors or warnings or first or handover or reason)
    conclusion = ('本趟无运行期故障或告警（精度表现见离线分析）' if clean else
                  '未记录结构化故障或告警，请结合任务终态和原始记录核对' if not errors and not warnings else '')
    return dict(version=1, end=end, reason=reason, first_phase=first.get('phase') if isinstance(first, dict) else '',
                first_reason=first_reason or
                (errors[0]['first_message'] if errors else reason), handover=handover,
                errors=errors, warnings=warnings, info_events=infos, manual_events=manual,
                retry_count=retries, clean=clean, conclusion=conclusion)


class ClearanceStop(RuntimeError):
    """E10 from either a local carried envelope check or a remote vehicle action."""
    def __init__(self, message, confirmed=False, report=None):
        super().__init__(message)
        self.confirmed = confirmed
        self.report = report or {}


def capture_node_warnings(flight, get_status):
    """Status messages repeat cumulative counters. Keep one snapshot per trip and node."""
    if flight is None:
        return
    for node in ('gateway_status', 'executor_status', 'mission_status'):
        events = get_status(node, 'warnings')
        if not events:
            continue
        for event in _rows(events):
            start, stamp = flight.get('start_wall'), event.get('first_wall')
            if _number(start) and _number(stamp) and stamp < start:
                continue
            saved = flight.setdefault('node_warnings', {}).setdefault(node, [])
            fields = ('code', 'source', 'phase', 'metric', 'unit', 'limit', 'first_wall')
            # A new executor goal can reset the node counter within the same trip.
            for i in range(len(saved) - 1, -1, -1):
                if all(saved[i].get(k) == event.get(k) for k in fields):
                    if saved[i].get('count', 0) != event.get('count', 0):
                        saved[i] = dict(event, node=node)
                    break
            else:
                saved.append(dict(event, node=node))


def update_journal(flight, tracker):
    flight['warnings'] = tracker.summary()
    flight['warn_count'] = sum(e['count'] for e in flight['warnings'])
    if flight.get('end') and flight['end'] != 'RUNNING':
        flight['fault_summary'] = build_fault_summary(flight)
