"""Resolve only locally registered analysis IDs, inputs and plot groups."""
import hashlib
from pathlib import Path

from scripts.rc_record.recording_registry import (
    BUILTINS,
    FINGERPRINT,
    TIMELINE,
    section_inputs,
)
from scripts.rc_record.recording_registry import (
    SECTIONS as SPECS,
)
from scripts.rc_record.recording_registry import (
    normalize as normalize,
)

SECTIONS = {k: (s['name'], tuple(s['groups'])) for k, s in SPECS.items()}
LABELS = {k: s['name'] for k, s in SPECS.items()}
ALL = tuple(SECTIONS)
ULOG_SECTIONS = frozenset(k for k, s in SPECS.items() if s['ulog'])
EXTENSIONS = tuple(k for k, s in SPECS.items() if s['module'] not in BUILTINS)


def topics_for(selected):
    return set(TIMELINE) | {t for t in section_inputs(selected) if t.startswith('/')}


def extension_hash():
    # The board only needs the YAML fingerprint. A changed local analysis
    # implementation must invalidate cached results as well.
    digest = hashlib.sha256(FINGERPRINT.encode())
    for key in EXTENSIONS:
        spec = SPECS[key]
        if spec['module'] != 'fields':
            path = Path(__file__).parent / 'extensions' / (spec['module'] + '.py')
            digest.update(path.read_bytes() if path.is_file() else b'missing')
    return digest.hexdigest()


ANALYSIS_HASH = extension_hash()


def restrict(report, selected):
    """Discard charts and intermediate signals used only as inputs to selected calculations."""
    if selected == ALL:
        return
    groups = {g for key in selected for g in SECTIONS[key][1]}
    report.charts = [c for c in report.charts if c['group'] in groups]
    report.metrics = [m for m in report.metrics if m['group'] in groups]
    keys = set()
    for chart in report.charts:
        for trace in chart['keys']:
            keys.update(trace if isinstance(trace, list) else [trace])
        keys.update(chart.get('colors') or ())
    if 'velocity' in selected:
        keys.add('px4.speed')
    report.series = {k: v for k, v in report.series.items() if k in keys}
    report.info = {k: v for k, v in report.info.items() if k in keys}
    if not report.charts and not report.metrics:
        report.warn('所选项目没有可用数据。请核对已录制的话题、配套文件或调整分析范围。')
