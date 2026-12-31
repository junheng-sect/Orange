"""从单趟已归档的小附件生成巡检参数表。无需 ROS、网络或当前任务配置。"""
import argparse
import hashlib
import json
import os
from pathlib import Path
import re
import tempfile

import yaml

from . import parameter_table as table
from .storage import child, read_doc, validate_file


def _digest(data):
    raw = json.dumps(data, sort_keys=True, separators=(',', ':'), allow_nan=False)
    return hashlib.sha256(raw.encode()).hexdigest()


def _attachment(folder, files, name, notes):
    spec = files.get(name)
    if spec is None:
        notes.append(f'缺少 {name}，相应参数未知')
        return {}
    try:
        validate_file(spec)
        path = child(folder, name)
        if not path.is_file() or path.stat().st_size != spec['size'] or spec['size'] > 16 * 1024**2:
            raise ValueError
        raw = path.read_bytes()
        if hashlib.sha256(raw).hexdigest() != spec['sha256']:
            raise ValueError
        data = yaml.safe_load(raw) if name == 'uav.yaml' else json.loads(raw)
        if not isinstance(data, dict) or not all(isinstance(k, str) for k in data):
            raise ValueError
        json.dumps(data, allow_nan=False)
        return data
    except (ValueError, TypeError, OSError, RecursionError, yaml.YAMLError):
        notes.append(f'{name} 校验或解析失败，跳过此附件')
        return {}


def load_run(folder, *, automatic=False):
    """只认清单列出的本趟附件。主包已在归档时核验，这里不重新扫描大文件。"""
    folder = Path(folder).resolve(strict=True)
    doc = read_doc(folder / 'manifest.json')
    files = {item['name']: item for item in doc['files']}
    if len(files) != len(doc['files']):
        raise ValueError('归档清单存在重名文件')
    run = doc.get('run_id') or folder.name
    name = re.sub(r'^\d{6}_', '', Path(run).name) + '.bag'
    main = doc.get('bag_reference') or files.get(name)
    if not main:
        bags = [v for k, v in files.items() if k.endswith('.bag') and not k.startswith(('car_', 'ugv_'))]
        if len(bags) != 1:
            raise ValueError('主包身份不唯一')
        main = bags[0]
    stem = Path(main.get('name') or main.get('path')).stem
    prefix = re.sub(r'_\d{6,}$', '', stem)
    if automatic and not (prefix.startswith('uav_mn_four') or prefix == 'uav_test7'):
        return None
    notes = []
    audit = _attachment(folder, files, stem + '.experiment_config.json', notes)
    if audit and (audit.get('schema_version') != 1 or audit.get('bag_name') != stem + '.bag'
                  or audit.get('bag_sha256') != main.get('sha256') or audit.get('bag_size') != main.get('size')):
        notes.append('开包快照与主包不符，已忽略')
        audit = {}
    binding = table.mapping(audit.get('level_ev'))
    window = table.mapping(doc.get('window'))
    candidates = [n for n in files if re.fullmatch(r'flight_[\w.-]+\.json', n)]
    if len(candidates) > 1 and audit.get('flight_file') not in candidates:
        notes.append('多份任务记录无法唯一关联，跳过任务附件')
        flight = {}
    else:
        flight_name = audit.get('flight_file') if len(candidates) > 1 else next(iter(candidates), f'flight_{prefix}.json')
        flight = _attachment(folder, files, flight_name, notes)
    if flight:
        try:
            match = (flight.get('test') == prefix and audit.get('flight_file', flight_name) == flight_name
                     and all(flight.get(k) == v for k, v in binding.items() if v is not None))
            if 'start_wall' in flight and window:
                match = match and (flight['start_wall'] * 1e9 < window['end_ns'] and
                                   (not flight.get('end_wall') or flight['end_wall'] * 1e9 >= window['start_ns']))
        except (TypeError, KeyError, OverflowError):
            match = False
        if not match:
            notes.append('任务身份或录制时间冲突，跳过任务和关联附件')
            flight = {}
    if candidates and not flight:
        # mission 是归档时从 flight 摘录的，不能用来绕过关联或附件校验。
        doc = dict(doc, mission={}, map_id=None)
    uav, imported = {}, {}
    if flight:
        if len(candidates) == 1 and (prefix.startswith('uav_mn_four') or 'uav.yaml' in files):
            uav = _attachment(folder, files, 'uav.yaml', notes)
        if flight.get('import_digest'):
            imported = _attachment(folder, files, 'import_task.json', notes)
            if imported and _digest(imported) != flight['import_digest']:
                notes.append('导入任务指纹不符，已忽略原任务')
                imported = {}
    gates = table.mapping(flight.get('thresholds'))
    limits = table.mapping(gates.get('values'))
    if not limits:
        notes.append('未记录完整门限，不能从指纹推断原值')
    elif not (_digest(limits) == gates.get('sha256') == flight.get('thresholds_sha256')):
        notes.append('门限快照与任务指纹不符，已忽略门限值')
        limits = {}
    return table.extract(run, doc, flight, audit, uav, imported, limits, notes)


def _write(folder, name, body):
    """只更新本工具生成且未被手工修改的 Markdown，保留清单原件。"""
    folder = Path(folder).resolve(strict=True)
    path = child(folder, name)
    if any(f['name'].casefold() == name.casefold() for f in read_doc(folder / 'manifest.json')['files']):
        raise ValueError('同名文件是归档原件，拒绝覆盖')
    body = body.rstrip().encode('utf-8') + b'\n'
    marker = b'<!-- orange-inspection ' + hashlib.sha256(body).hexdigest().encode() + b' -->\n'
    if path.exists():
        old = path.read_bytes()
        if old == marker + body:
            return path
        head, _, previous = old.partition(b'\n')
        if head != b'<!-- orange-inspection ' + hashlib.sha256(previous).hexdigest().encode() + b' -->':
            raise ValueError(f'{name} 已存在或被手动修改，已保留原文件')
    tmp = None
    try:
        with tempfile.NamedTemporaryFile(dir=folder, prefix='.params-', delete=False) as stream:
            tmp = Path(stream.name)
            stream.write(marker + body)
            stream.flush()
            os.fsync(stream.fileno())
        tmp.replace(path)
    finally:
        if tmp:
            tmp.unlink(missing_ok=True)
    return path


def auto_report(folder):
    run = load_run(folder, automatic=True)
    if run:
        return _write(folder, '参数表.md', table.render(run))


def show(folder):
    return _write(folder, '参数表.md', table.render(load_run(folder)))


def diff(base, target):
    left, right = load_run(base), load_run(target)
    short = left.request[:8] if re.fullmatch('[a-fA-F0-9]{8,64}', left.request) else _digest(left.run)[:8]
    return _write(target, f'参数对比_{short}.md', table.compare(left, right))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest='verb', required=True)
    commands.add_parser('show', help='在实验目录生成参数表').add_argument('target', type=Path)
    compare = commands.add_parser('diff', help='在目标目录生成相对基准的差异表')
    compare.add_argument('base', type=Path)
    compare.add_argument('target', type=Path)
    args = parser.parse_args()
    try:
        print(show(args.target) if args.verb == 'show' else diff(args.base, args.target))
    except (OSError, ValueError, TypeError, KeyError, RecursionError) as exc:
        parser.exit(1, f'无法生成巡检参数表，{exc}\n')


if __name__ == '__main__':
    main()
