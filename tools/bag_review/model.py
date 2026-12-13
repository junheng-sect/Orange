"""Shared model. Times are seconds relative to primary bag.start_time (UTC ns)."""
import numpy as np


class Report:
    def __init__(self, start_ns=0, duration=0):
        self.start_ns = start_ns
        self.duration = duration
        self.topics = []
        self.series = {}  # key -> (t ndarray, y ndarray), always numeric
        self.info = {}  # key -> label, unit, source, step, frame
        self.charts = []
        self.events = []
        self.fault_report = None
        self.metrics = []
        self.ranges = []
        self.warnings = []
        self.ulog_params = {}

    def add(self, key, t, y, label, unit='', source='', *, step=False, frame=''):
        """Return key. t and y must be equal length numeric vectors, sorted by time."""
        t, y = np.asarray(t, dtype=float), np.asarray(y, dtype=float)
        if t.ndim != 1 or t.shape != y.shape or not np.isfinite(t).all():
            raise ValueError(f'invalid series {key}')
        if key in self.series:
            raise ValueError(f'duplicate {key}')
        if (np.diff(t) < 0).any():
            raise ValueError(f'non-monotonic series {key}')
        self.series[key] = t, y
        self.info[key] = dict(label=label, unit=unit, source=source, step=step, frame=frame)
        return key

    def plot(self, group, title, keys, *, note='', kind='time', unit='', xlabel='', colors=None):
        """Spatial traces use one group of simultaneous keys per trajectory.
        Other charts use a flat key list. Spectrum and response have their own x axes.
        """
        self.charts.append(dict(group=group, title=title, keys=keys, note=note,
                                kind=kind, unit=unit, xlabel=xlabel, colors=colors))

    def heatmap(self, group, title, t, f, z, unit='', note=''):
        """Spectrogram z shape (len(f), len(t))."""
        self.charts.append(dict(group=group, title=title, kind='heatmap', keys=[],
                                t=t, f=f, z=z, unit=unit, note=note))

    def event(self, t, label, level='info'):
        self.events.append(dict(t=float(t), label=str(label), level=level))  # info/warn/error

    def metric(self, group, label, value, unit=''):
        self.metrics.append(dict(group=group, label=label, value=value, unit=unit))

    def span(self, start, end, label, kind='phase'):
        """kind = phase, mode, armed, airborne, hold, low"""
        if end > start:
            self.ranges.append(dict(start=float(start), end=float(end), label=label, kind=kind))

    def warn(self, text):
        self.warnings.append(str(text))
