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


def attach(report, flight):
    if not isinstance(flight, dict) or not flight:
        return
    summary = flight.get('fault_summary')
    if not (isinstance(summary, dict) and summary.get('version') == 1
            and all(isinstance(summary.get(key), list) for key in ('errors', 'warnings', 'info_events'))):
        from src.navigation.orange_gates.src.orange_gates.events import build_fault_summary
        summary = build_fault_summary(flight)
    report.fault_report = dict(summary)
    for key, level in (('errors', 'error'), ('warnings', 'warn'), ('info_events', 'info')):
        rows = []
        for item in summary[key]:
            if not isinstance(item, dict):
                continue
            t = _time(report, item)
            rows.append(dict(item, t=t))
            if t is None or item.get('code') == 'I01':
                continue
            label = '/'.join(str(s) for s in (item.get('code'), item.get('source')) if s)
            message = item.get('first_message') or item.get('name') or ''
            report.event(t, f'{label} · {message}', level)
        report.fault_report[key] = rows
