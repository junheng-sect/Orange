"""Local-only numerical fields and Python analysis extensions."""
from importlib import import_module
from operator import attrgetter

import numpy as np

from scripts.rc_record.recording_registry import inputs

from ..model import Report


def _fields(report, rows, spec, key):
    for i, plot in enumerate(spec['plots']):
        topic = plot['topic']
        samples = rows.get(topic)
        if not samples:
            continue
        t = [s for s, _ in samples]
        labels = []
        unit = plot.get('unit', '')
        for field, label in plot['fields'].items():
            get = attrgetter(field)
            values = []
            for _, msg in samples:
                try:
                    value = get(msg)
                    values.append(float(value) if isinstance(value, (int, float, np.number)) else np.nan)
                except (TypeError, ValueError, AttributeError, OverflowError):
                    values.append(np.nan)
            if not np.isfinite(values).any():
                report.warn(f'{spec["name"]} · {topic}.{field} 没有可用数值')
                continue
            labels.append(report.add(f'{key}.{i}.{field}', t, values, label, unit, topic + '.' + field))
        if labels:
            report.plot(spec['groups'][0], plot['title'], labels, unit=unit)


def run(report, rows, key, spec):
    """Publish a section only after the whole extension has completed."""
    section = Report(report.start_ns, report.duration)
    subset = {k: rows[k] for k in inputs(spec) if k in rows}
    if spec['module'] == 'fields':
        _fields(section, subset, spec, key)
    else:
        module = import_module('.' + spec['module'], __name__)
        module.analyze(section, subset, spec)
    if set(section.series) & set(report.series):
        raise ValueError('信号名与已有专题冲突')
    if any(item['group'] not in spec['groups'] for item in section.charts + section.metrics):
        raise ValueError('图表分组未在配置中声明')
    for chart in section.charts:
        names = {t for trace in chart['keys'] for t in (trace if isinstance(trace, list) else [trace])}
        if not names.union(chart.get('colors') or ()) <= section.series.keys():
            raise ValueError('图表引用了不存在的信号')
    report.series.update(section.series)
    report.info.update(section.info)
    for field in ('charts', 'metrics', 'events', 'ranges', 'warnings'):
        getattr(report, field).extend(getattr(section, field))
