"""Trip diagnostics are independent of the selected chart sections."""
import math


def _time(report, row):
    for key in ('first_ros', 'ros', 'first_wall', 'wall', 'last_wall'):
        stamp = row.get(key)
        if type(stamp) in (int, float) and math.isfinite(stamp) and stamp > 0:
            t = stamp - report.start_ns / 1e9
            if 0 <= t <= report.duration:
                return t
    return None


def _historical_readings(flight, row):
    """Backfill only explicit E10/E11 rows with measurements from this same trip."""
    if row.get('metrics') or row.get('code') not in ('E10', 'E11'):
        return row
    from src.navigation.orange_gates.src.orange_gates.events import measurement

    def number(value):
        return type(value) in (float, int) and math.isfinite(value)

    if row['code'] == 'E10':
        stop = flight.get('car_clearance_stop')
        report = stop.get('report') if isinstance(stop, dict) else None
        hit = report.get('hit') if isinstance(report, dict) else None
        if not isinstance(hit, dict) or not all(number(hit.get(k)) for k in ('min_dist_m', 'threshold_m')):
            return row
        metric = measurement('clearance', '扫掠净空距离', hit['min_dist_m'], hit['threshold_m'], 'm',
                             minimum=True, strict=hit.get('source') != 'boundary')
        row = dict(row, metrics=[metric])
        if number(hit.get('wall')) and hit['wall'] > 0:
            row.update(first_ros=None, ros=None, first_wall=hit['wall'])
        return row

    old = flight.get('roof_recovery_error')
    if (isinstance(old, dict) and old.get('metric') == 'xy_error' and old.get('unit') == 'mm'
            and number(old.get('actual')) and number(old.get('limit'))):
        return dict(row, metrics=[measurement('xy_error', '车顶水平偏心', old['actual'], old['limit'], 'mm')])
    # Never associate an earlier recovered drift with a later unrelated failure.
    attempts = flight.get('landing_attempts')
    thresholds = flight.get('thresholds')
    if not (isinstance(attempts, list) and attempts and isinstance(attempts[-1], dict)
            and attempts[-1].get('result') == 'drift' and isinstance(thresholds, dict)):
        return row
    values = thresholds.get('values')
    roof = values.get('roof_landing') if isinstance(values, dict) else None
    limit = roof.get('descent_xy_m') if isinstance(roof, dict) else None
    error = attempts[-1].get('error_m')
    if number(limit) and number(error):
        return dict(row, metrics=[measurement('xy_error', '车顶水平偏心', error*1000, limit*1000, 'mm')])
    return row


def attach(report, flight):
    if not isinstance(flight, dict) or not flight:
        return
    from src.navigation.orange_gates.src.orange_gates.policy import review_error_names

    summary = flight.get('fault_summary')
    if not (isinstance(summary, dict) and summary.get('version') == 1
            and all(isinstance(summary.get(key), list) for key in ('errors', 'warnings', 'info_events'))):
        from src.navigation.orange_gates.src.orange_gates.events import build_fault_summary
        summary = build_fault_summary(flight)
    policy_version = summary.get('error_policy_version', flight.get('error_policy_version', 1))
    names = review_error_names(policy_version)
    report.fault_report = dict(summary, error_policy_version=policy_version)
    for key, level in (('errors', 'error'), ('warnings', 'warn'), ('info_events', 'info')):
        rows = []
        for item in summary[key]:
            if not isinstance(item, dict):
                continue
            if level == "error":
                if policy_version in (1, 2):
                    item = _historical_readings(flight, item)
                if not item.get('name') and item.get('code') in names:
                    item = dict(item, name=names[item['code']])
            t = _time(report, item)
            rows.append(dict(item, t=t, level=level.upper()))
            if t is None or item.get('code') == 'I01':
                continue
            label = '/'.join(str(s) for s in (item.get('code'), item.get('source')) if s)
            message = item.get('first_message') or item.get('name') or ''
            report.event(t, f'{label} · {message}', level)
        report.fault_report[key] = rows
