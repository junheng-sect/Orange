"""历史航次只读解码。运行任务不加载此模块。"""
import math
from numbers import Real

from .legacy import INFOS, INFO_BY_SOURCE, warning_group, normalize_warning
from .policy import ERROR_POLICY_VERSION, WARNING_NAMES, LEVELS, review_error_names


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
            if (warning and code not in WARNING_NAMES) or item.get('level', LEVELS[code]) != LEVELS[code]:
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
        elif current:
            target, name = warnings, WARNING_NAMES[code]
        else:
            code, origin = normalize_warning(code, policy_version)
            if not code:
                return
            source, target, name = source or origin, warnings, warning_group(policy_version)[code][0]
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
                    and isinstance(handover, dict) and handover.get('code') in requested_codes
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
