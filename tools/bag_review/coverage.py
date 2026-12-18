"""Compare declared inputs with either an unverified index or a decoded report."""
import numpy as np
from rosbags.rosbag1 import Reader

from scripts.flight_archive import legacy
from scripts.rc_record.recording_registry import SOURCES, TOPICS, alternatives

from .archive import child
from .sections import ALL, SPECS


def display(dependency):
    return ' 或 '.join(SOURCES.get(t, t) for t in alternatives(dependency))


def section_specs():
    return {k: dict(name=s['name'], description=s['description'], hint=s['hint'],
                    required=list(map(display, s['required'])), optional=list(map(display, s['optional'])))
            for k, s in SPECS.items()}


def evaluate(available, unverified=(), *, selected=ALL, produced=None, issues=None):
    """Every required clause must pass. One member suffices within an OR clause."""
    found, pending = set(available), set(unverified)
    result = {}
    for key in selected:
        spec = SPECS[key]
        missing, unsure = [], []
        for clause in spec['required']:
            candidates = set(alternatives(clause))
            if not found.intersection(candidates):
                (unsure if pending.intersection(candidates) else missing).append(display(clause))
        optional = [display(t) for t in spec['optional'] if t not in found and t not in pending]
        if missing:
            if found.intersection(spec['partial']):
                state, detail = 'partial', '有可用信号，部分图表或指标缺少输入。'
            elif pending.intersection(spec['partial']):
                state, detail = 'unknown', '部分分析依赖尚未校验的配套文件。'
            else:
                state, detail = 'missing', '缺少必要输入，或消息类型不兼容。'
        elif unsure:
            state, detail = 'unknown', '尚需校验文件、对时或消息内容：' + '、'.join(unsure)
        else:
            state = 'ready'
            detail = '已找到所需输入。' if produced is not None else '索引中有对应话题，样本有效性需分析后确认。'
        if produced is not None:
            if key in (issues or {}):
                state, detail = 'missing', issues[key]
            elif key not in produced and state != 'missing':
                state, detail = 'missing', '未生成有效图表或指标，请检查样本时长、任务阶段和消息字段。'
            elif key in produced and state == 'missing':
                state, detail = 'partial', '已从其他输入生成部分结果。'
        result[key] = dict(state=state, detail=detail, missing=missing, optional_missing=optional)
    return result


def preview(entry, solo=False):
    """Never hash, deserialize, load ULog or run an extension during preview."""
    try:
        with Reader(entry.bag) as bag:
            mapping = legacy.sources(bag.connections)
            available = {mapping[c.topic] for c in bag.connections if mapping.get(c.topic) in TOPICS
                         and c.msgtype.replace('/msg/', '/') ==
                         {'/car/status':'std_msgs/String','/car/odom':'nav_msgs/Odometry'}.get(
                             c.topic,TOPICS[mapping[c.topic]]['type'])}
    except Exception as exc:
        raise ValueError('主包索引不可读，请检查是否已正常封包。') from exc
    pending = set()
    if not solo:
        doc = legacy.manifest(entry.doc)
        files = set()
        for record in doc.get('files', []):
            try:
                name = record['name']
                if record.get('sha256') and child(entry.folder, name).is_file():
                    files.add(name)
            except (OSError, ValueError, TypeError, KeyError):
                continue
        for key in ('flight', 'goal'):
            if sum(name.startswith(key+'_') and name.endswith('.json') for name in files) == 1:
                pending.add('@'+key)
        ugv = doc.get('ugv_pairing') or {}
        if ugv.get('method') and any(f.startswith(('ugv_','car_')) and f.endswith('_meta.json') for f in files):
            if any(f.startswith(('ugv_','car_')) and f.endswith('.bag') for f in files):
                pending.add('@ugv')
        if doc.get('status') == 'paired' and '/mavros/timesync_status' in available:
            name = (doc.get('pairing') or {}).get('ulog') or doc.get('ulog')
            if (name in files if name else sum(f.endswith('.ulg') for f in files) == 1):
                pending.add('@ulog')
    return dict(run=entry.run, sections=evaluate(available, pending))


def results(report, selected, sources, issues):
    plots = {c['group'] for c in report.charts}
    groups = plots | {m['group'] for m in report.metrics}
    produced = {k for k in selected if groups.intersection(SPECS[k]['groups'])}
    coverage = evaluate(sources, selected=selected, produced=produced, issues=issues)

    def usable(name):
        return name in report.series and np.isfinite(report.series[name][1]).any()

    for key in ('response', 'spectrum', 'hold'):
        if key in coverage and not plots.intersection(SPECS[key]['groups']) and not coverage[key]['missing']:
            coverage[key].update(state='missing', detail='没有满足采样时长、激励或状态条件的连续窗口。')
    if 'lambda' in coverage and 'lio.valid' in report.series and not usable('lio.pose1'):
        coverage['lambda'].update(state='missing', detail='录有诊断消息，但没有有效的特征谱。')
    # A nominal setpoint topic or a shared chart group cannot prove that an
    # error could actually be formed for this channel.
    for key, label, stem in (('position', '位置', ''), ('velocity', '速度', 'v')):
        if key not in coverage:
            continue
        axes = [stem + axis for axis in 'xyz']
        if not any(usable('px4.' + a) for a in axes):
            has_target = any(usable('sp.' + a) for a in axes)
            coverage[key].update(state='partial' if has_target else 'missing',
                                 detail='未能解析' + label + '反馈，无法计算跟踪误差。')
        elif not any(usable('err.' + a) for a in axes):
            coverage[key].update(state='partial',
                                 detail='有' + label + '反馈，缺少有效跟踪误差。请检查目标掩码、坐标系和已解锁 OFFBOARD 区间。')
    return coverage
