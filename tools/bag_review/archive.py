"""Read-only access to local experiment manifests. Never follow board paths."""
import hashlib
import json
import math
import os
from dataclasses import dataclass, field
from pathlib import Path

from scripts.flight_archive.legacy import manifest
from scripts.flight_archive.pairing import bag_window, digest, verify_pair

from .sections import ALL, ANALYSIS_HASH, ULOG_SECTIONS, normalize, section_inputs

ROOT = Path(__file__).resolve().parents[2]


def archive_root():
    value = os.environ.get('LOG_ANALYSIS_DIR')
    if not value and (ROOT / '.env').is_file():
        for line in (ROOT / '.env').read_text().splitlines():
            key, _, entry = line.partition('=')
            if key.strip() == 'LOG_ANALYSIS_DIR':
                value = entry.strip().strip('"\'')
    return Path(value).expanduser().resolve() if value else None


def child(root, name):
    path = (root / name).resolve()
    if not path.is_relative_to(root.resolve()) or Path(name).is_absolute():
        raise ValueError('归档路径越界')
    return path


def load(path):
    data = json.loads(path.read_text(encoding='utf8'))
    if not isinstance(data, dict):
        raise ValueError('无效的 JSON 记录')
    return manifest(data)


@dataclass
class Entry:
    run: str
    folder: Path
    doc: dict
    bag: Path
    sha: str
    title: str
    replay: bool = False
    source: str = ''

    def summary(self):
        mission = self.doc.get('mission') or {}
        return dict(run=self.run, name=self.bag.name, title=self.title,
                    status=self.doc.get('status', 'bag'), replay=self.replay,
                    source=self.source, ugv=bool((self.doc.get('ugv_pairing') or {}).get('method')),
                    task=mission.get('test') or self.bag.stem, size=self.bag.stat().st_size,
                    result=mission.get('end', ''))


def catalog(root):
    """Index only small manifests, never hash or open raw files on page load."""
    items = {}
    if not root or not (root / 'log').is_dir():
        return items
    logs = root / 'log'
    for p in sorted(logs.glob('20??-??-??/*/manifest.json'), reverse=True):
        try:
            if not p.resolve().is_relative_to(logs.resolve()):
                continue
            doc = load(p)
            run = str(p.parent.relative_to(logs))
            ref = doc.get('bag_reference')
            if ref:
                bag = child(logs, ref['path'])
            else:
                specs = [s for s in doc.get('files', []) if '/' not in s['name'] and s['name'].endswith('.bag')
                         and not Path(s['name']).name.startswith('ugv_')]
                if len(specs) != 1:
                    specs = [s for s in specs if s['name'] == doc.get('bag')]
                if len(specs) != 1:
                    continue
                ref = specs[0]
                bag = child(p.parent, ref['name'])
            if bag.is_file() and bag.suffix == '.bag':
                items[run] = Entry(run, p.parent, doc, bag, ref['sha256'], run)
        except (OSError, ValueError, TypeError, KeyError):
            continue
    outputs = root / 'outputs'
    for pattern in ('*/manifest.json', '*/*/manifest.json'):
        for p in outputs.glob(pattern):
            if not p.resolve().is_relative_to(outputs.resolve()):
                continue
            try:
                for s in load(p).get('samples', []):
                    bag = child(p.parent, s['diagnostic_bag'])
                    source = s['source_sha256']
                    ref = child(p.parent, s['source_copy']) if 'source_copy' in s else None
                    key = 'replay/' + str(bag.relative_to(outputs.resolve()))
                    if bag.is_file() and bag.suffix == '.bag':
                        items[key] = Entry(key, p.parent, {}, bag, s['diagnostic_sha256'],
                                           s.get('label', bag.name), True, source)
                        if ref and ref.is_file() and ref.suffix == '.bag':
                            rid = 'raw/' + str(ref.relative_to(outputs.resolve()))
                            items[rid] = Entry(rid, p.parent, {}, ref, source, '原始 · ' + items[key].title)
            except (OSError, ValueError, TypeError, KeyError):
                continue
    return items


@dataclass
class Inputs:
    bag: Path
    name: str
    sha: str
    run: str = ''
    solo: bool = False
    doc: dict = field(default_factory=dict)
    files: list = field(default_factory=list)
    notes: list = field(default_factory=list)
    extras: dict = field(default_factory=dict)
    choices: list = field(default_factory=list)
    replay: str = ''
    sections: tuple = ALL

    def check(self, path, sha, role):
        if not path.is_file() or not sha or digest(path) != sha:
            raise ValueError(f'{path.name} 缺失或 SHA-256 不一致')
        self.files.append(dict(role=role, name=path.name, sha=sha, status='校验通过'))
        return path

    def cache_key(self, version):
        # File names often repeat between missions. Include pairing state and analysis version.
        data = [version, ANALYSIS_HASH, self.sha, self.run, self.solo, self.replay, self.files, self.doc,
                self.choices, self.notes, self.sections]
        return hashlib.sha256(json.dumps(data, sort_keys=True).encode()).hexdigest()


def prepare(items, *, run='', path=None, name='', sha='', solo=False, replay='', sections=None):
    """Bind each file by hash before exposing it to any decoder."""
    sections = normalize(sections)
    if replay and 'lambda' not in sections:
        raise ValueError('加载诊断回放需要勾选 λ 退化与方向')
    if path is None:
        entry = items.get(run)
        if not entry:
            raise ValueError('找不到实验，请刷新实验库')
        path, name = entry.bag, entry.bag.name
        sha = digest(path)
        if sha != entry.sha:
            raise ValueError('所选 bag 与清单 SHA-256 不一致，已停止加载')
    else:
        run = ""
        sha = sha or digest(path)
        matches = [e for e in items.values() if e.sha == sha]
        if len(matches) == 1:
            run = matches[0].run
    data = Inputs(path, name, sha, run, solo, sections=sections)
    data.files.append(dict(role='离线回放' if run.startswith('replay/') else '主包',
                           name=name, sha=sha, status='已匹配归档' if run else '已计算哈希'))
    if 'lambda' in sections:
        data.choices = [e.summary() for e in items.values() if e.replay and e.source == sha]
    if solo:
        return data
    if replay:
        other = items.get(replay)
        if not other or other.source != sha or not other.replay:
            raise ValueError('回放结果与原始 bag 的 SHA-256 不匹配')
        data.extras['replay'] = data.check(other.bag, other.sha, 'FAST-LIO 离线回放')
        data.replay = replay
    if not run:
        if len(matches) > 1:
            data.notes.append('多个归档与该包哈希相同。请在实验库选择具体实验。')
        return data
    entry = items[run]
    data.doc = doc = entry.doc
    records = {s['name']: s for s in doc.get('files', [])}
    for key, role in (('recording_quality', '封包检查'), ('experiment_config', '实验配置')):
        filename = entry.bag.stem + '.' + key + '.json'
        if filename not in records:
            continue
        try:
            f = child(entry.folder, filename)
            if f.stat().st_size > 1024 * 1024:
                raise ValueError('文件过大')
            item = load(f)
            if (item.get('schema_version') != 1 or item.get('bag_name') != entry.bag.name
                    or item.get('bag_size') != path.stat().st_size or item.get('bag_sha256') != sha):
                raise ValueError('版本或绑定的主包不匹配')
            if key == 'recording_quality' and (item.get('state') not in ('ok', 'warn', 'bad')
                                                or not isinstance(item.get('topics'), list)):
                raise ValueError('检查报告格式不兼容')
            data.check(f, records[filename].get('sha256'), role)
            data.extras[key] = item
        except (OSError, ValueError, RecursionError) as exc:
            data.notes.append(f'{role}未加载。{exc}')
    pairing = doc.get('pairing') or {}
    ugv = doc.get('ugv_pairing') or {}
    dependencies = section_inputs(sections)
    rules = {
        'ulog': ('ULog', pairing.get('ulog') or doc.get('ulog'), ('', '.ulg')),
        'ugv': ('M65', ugv.get('name'), (('ugv_', 'car_'), '.bag')),
        'ugv_meta': ('车端对时', None, (('ugv_', 'car_'), '_meta.json')),
        'flight': ('任务记录', None, ('flight_', '.json')),
        'goal': ('航点记录', None, ('goal_', '.json')),
    }
    for key, (role, exact, (prefix, suffix)) in rules.items():
        if key == 'ulog' and (doc.get('status') != 'paired' or ULOG_SECTIONS.isdisjoint(sections)):
            continue
        if key in ('ugv', 'ugv_meta') and '@ugv' not in dependencies:
            continue
        if key == 'goal' and '@goal' not in dependencies:
            continue
        if key == 'ugv' and not ugv.get('method'):
            continue
        candidates = [x for x in records if x.startswith(prefix) and x.endswith(suffix)]
        if exact:
            candidates = [x for x in candidates if x == exact]
        if len(candidates) != 1:
            if candidates or (exact and key == 'ulog'):
                data.notes.append(f'{role} 缺失或不唯一，未合并')
            continue
        filename = candidates[0]
        try:
            f = data.check(child(entry.folder, filename), records[filename].get('sha256'), role)
            data.extras[key] = load(f) if suffix.endswith('json') else f
        except (ValueError, OSError) as e:
            data.notes.append(f'{role} 未加载，{e}')
    return data


def align(data):
    """Return PX4 and ugv time offsets in ns. Do not align by filename or wall clock alone."""
    ulg_ns = ugv_ns = None
    if 'ulog' in data.extras:
        try:
            window = bag_window(data.bag)
            match = verify_pair(window, data.extras['ulog'])
            recorded = data.doc.get('pairing') or {}
            # A few historical flights intentionally kept logging after the bag ended.
            audited = (recorded.get('matches') is True and recorded.get('method') in {
                'mavros_timesync_enu_trajectory_and_flight_events',
                'position_trace_kdtree_and_mavros_timesync'
            })
            if window['offset_ns'] is None or not (match['matches'] or audited):
                raise ValueError('TIMESYNC 或录制时间范围不匹配')
            if match['end_delta_s'] <= -(window['end_ns']-window['start_ns'])/1e9 or (
                    match['start_delta_s'] >= (window['end_ns']-window['start_ns'])/1e9):
                raise ValueError('与主包无重叠时间')
            ulg_ns = window['offset_ns']
            data.extras['sync'] = dict(match, offset_ns=str(ulg_ns), samples=window['timesync_samples'],
                                       method='TIMESYNC + 时间窗' if match['matches'] else 'TIMESYNC + 归档轨迹复核')
        except Exception as e:
            data.notes.append(f'ULog 对时失败，已跳过。{e}')
            data.extras.pop('ulog')
    if 'ugv' in data.extras:
        meta = data.extras.get('ugv_meta', {})
        ugv = data.doc.get('ugv_pairing') or {}
        off = ugv.get('board_minus_ugv_offset_s', meta.get('clock_offset_s'))
        file_sha = next(x['sha'] for x in data.files if x['role'] == 'M65')
        if (type(off) in (int, float) and math.isfinite(off) and ugv.get("recorder_session")
                and ugv.get('source_sha256_matches') is not False
                and meta.get('sha256', file_sha) == file_sha
                and meta.get('session_id') == ugv.get('recorder_session')):
            ugv_ns = round(off*1e9)
        else:
            data.notes.append('车包校验或时钟偏移不可用，未对齐')
            data.extras.pop('ugv')
    return ulg_ns, ugv_ns
