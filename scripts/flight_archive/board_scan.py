"""Read-only Orange Pi inventory. Sent as one Python 3.8 script over SSH.

No ROS master, shell tools, recorder state or previous boot ID are required.
Only read the ROS1 v2 index on scan. The desktop validates the downloaded
messages, hashes and time alignment separately before publishing a run.
"""
from datetime import datetime, timedelta, timezone
import hashlib
import json
import math
import os
from pathlib import Path
import re
import stat
import struct
import sys


NAME = re.compile(r'[\w-][\w.-]{0,254}')
SEQUENCE = re.compile(r'(.+)_(\d{6,})\.bag')
SHANGHAI = timezone(timedelta(hours=8))
READ_ERRORS = (ValueError, OSError, RuntimeError)


def _safe(path):
    # Reject links even when they would happen to point back inside test_data.
    if path.resolve(strict=True) != path:
        raise ValueError('拒绝符号链接或越界路径')
    return path


def _children(folder, pattern):
    try:
        return sorted(_safe(folder).glob(pattern))
    except READ_ERRORS:
        return []


def _identity(info):
    return info.st_dev, info.st_ino, info.st_size, info.st_mtime_ns, info.st_ctime_ns


def _read(path, reader):
    before = _safe(path).lstat()
    if not stat.S_ISREG(before.st_mode):
        raise ValueError('不是普通文件')
    fd = os.open(path, os.O_RDONLY | os.O_NOFOLLOW | os.O_NONBLOCK)
    with os.fdopen(fd, 'rb') as stream:
        if _identity(os.fstat(fd)) != _identity(before):
            raise ValueError('文件正在变化')
        value = reader(stream, before.st_size)
        if _identity(_safe(path).lstat()) != _identity(before):
            raise ValueError('文件正在变化')
    return value


def _unique(pairs):
    result = dict(pairs)
    if len(result) != len(pairs):
        raise ValueError('导入任务中有重复字段')
    return result


def _json(path):
    def parse(stream, size):
        if size > 16 * 1024 * 1024:
            raise ValueError('JSON 过大')
        data = stream.read(size)
        value = json.loads(data.decode('utf-8'),
                           object_pairs_hook=_unique if path.name == 'import_task.json' else None)
        if not isinstance(value, dict):
            raise ValueError('JSON 格式错误')
        # Python's decoder accepts NaN and Infinity by default. Do not let
        # a malformed optional attachment break the whole response.
        json.dumps(value, allow_nan=False)
        return value, hashlib.sha256(data).hexdigest()
    return _read(path, parse)


def _control_sha(stream, size):
    # 远端仅用标准库筛查小型文本，参数解析留给桌面端。
    if not 0 < size <= 1024 * 1024:
        raise ValueError('控制配置为空或过大')
    data = stream.read(size)
    if b'\0' in data or ':' not in data.decode('utf-8'):
        raise ValueError('控制配置不是有效的键值文本')
    return hashlib.sha256(data).hexdigest()


def _digest(stream, size):
    sha = hashlib.sha256()
    for block in iter(lambda: stream.read(1024 * 1024), b''):
        sha.update(block)
    if stream.tell() != size:
        raise ValueError('文件长度变化')
    return size, sha.hexdigest()


def _record(stream, op):
    # Read length-prefixed key/value fields, then skip the record payload.
    length, = struct.unpack('<I', stream.read(4))
    if not 0 < length <= 65536:
        raise ValueError('无效索引记录')
    header = stream.read(length)
    fields, pos = {}, 0
    while pos < length:
        count, = struct.unpack_from('<I', header, pos)
        pos += 4
        name, sep, value = header[pos:pos+count].partition(b'=')
        pos += count
        if not sep or pos > length or name in fields:
            raise ValueError('无效索引字段')
        fields[name] = value
    if fields[b'op'] != bytes([op]):
        raise ValueError('索引类型不符')
    payload, = struct.unpack('<I', stream.read(4))
    stream.seek(payload, os.SEEK_CUR)
    return fields, payload


def _ns(data):
    sec, ns = struct.unpack('<II', data)
    if ns >= 1000000000:
        raise ValueError('无效时间戳')
    return sec * 1000000000 + ns


def _window(stream, size):
    """Match rosbags.Reader's [start, end) using every nonempty chunk."""
    if stream.read(13) != b'#ROSBAG V2.0\n':
        raise ValueError('不是 ROS1 v2 bag 或文件头损坏')
    try:
        header, _ = _record(stream, 3)
        index, = struct.unpack('<Q', header[b'index_pos'])
        connections, = struct.unpack('<I', header[b'conn_count'])
        chunks, = struct.unpack('<I', header[b'chunk_count'])
        if not index:
            raise ValueError('正在录制或断电前未封包')
        data_start = stream.tell()
        if not connections or not chunks or not data_start < index < size:
            raise ValueError('空包或索引位置无效')
        stream.seek(index)
        for _ in range(connections):
            _record(stream, 7)
        first, last = None, None
        for _ in range(chunks):
            chunk, payload = _record(stream, 6)
            count, = struct.unpack('<I', chunk[b'count'])
            position, = struct.unpack('<Q', chunk[b'chunk_pos'])
            if (chunk[b'ver'] != b'\x01\x00\x00\x00' or not data_start <= position < index
                    or payload != 8 * count or count > connections or stream.tell() > size):
                raise ValueError('分块索引损坏')
            if count:
                start, end = _ns(chunk[b'start_time']), _ns(chunk[b'end_time'])
                if start > end:
                    raise ValueError('分块时间范围无效')
                first = start if first is None else min(first, start)
                last = end if last is None else max(last, end)
        if first is None:
            raise ValueError('空 bag')
        if not first:
            raise ValueError('无有效录制起始时间')
        return size, first, last + 1
    except (KeyError, struct.error) as exc:
        raise ValueError('索引损坏或封包未完成') from exc


def _primary(key):
    parts = key.split('/')
    if not all(NAME.fullmatch(p) for p in parts):
        return False
    name = parts[-1]
    if (not name.endswith('.bag') or name.startswith(('ugv_','car_'))
            or name.endswith(('.part.bag', '.tmp.bag', '.orig.bag', '.active.bag'))):
        return False
    return ((len(parts) == 3 and parts[0] == 'nav_test')
            or (len(parts) == 2 and parts[0] == 'bags')
            or (len(parts) == 2 and parts[0] == 'mapping'
                and bool(re.fullmatch(r'.+_rc_\d{6,}\.bag', name))))


def _bag(path):
    if path.with_suffix('.bag.active').exists():
        raise ValueError('正在录制或未封包')
    return _read(path, _window)


def _raw(root, bag):
    if bag.parent == root / 'mapping':
        prefix, seq = bag.name.rsplit('_rc_', 1)
        return bag.with_name(prefix + '_raw_' + seq)
    return None


def scan(root):
    rows = []
    folders = [root / 'bags', root / 'mapping']
    folders.extend(p for p in _children(root / 'nav_test', '*') if NAME.fullmatch(p.name))
    for folder in folders:
        for bag in _children(folder, '*.bag'):
            key = bag.relative_to(root).as_posix()
            if not _primary(key) or bag.is_symlink():
                continue
            row = dict(key=key, size=0, start_ns=0, end_ns=0, raw=0, error='')
            try:
                row['size'], row['start_ns'], row['end_ns'] = _bag(bag)
            except READ_ERRORS as exc:
                row['error'] = _reason(exc)
            raw = _raw(root, bag)
            if raw:
                try:
                    row['raw'] = _bag(raw)[0]
                except READ_ERRORS:
                    pass
            rows.append(row)
    return dict(home=str(root.parent), rows=sorted(rows, key=lambda r: r['start_ns'], reverse=True))


def _reason(exc):
    # OS errors may embed long absolute host paths.
    return str(exc)[:120] if isinstance(exc, ValueError) else '文件不可读或路径无效'


class _Trip:
    def __init__(self, root, bag):
        self.root, self.bag, self.folder = root, bag, bag.parent
        self.files, self.notes = {}, []
        self.expect_ugv, self.video = None, None
        seq = SEQUENCE.fullmatch(bag.name)
        self.prefix, self.seq = seq.groups() if seq else (bag.stem, None)
        self.before = _identity(_safe(bag).lstat())
        self.size, self.start, self.end = _bag(bag)
        self.sha = self.add(bag)['sha256']
        stamp = datetime.fromtimestamp(self.start // 1000000000, SHANGHAI)
        self.run = stamp.strftime('%Y-%m-%d/%H%M%S_') + bag.stem

    def add(self, path, name=None, sha=None, size=None):
        name = name or path.name
        if (not all(NAME.fullmatch(p) for p in name.split('/'))
                or name.split('/')[0].casefold() in ('manifest.json', 'manifest.json.tmp', 'analysis')):
            raise ValueError('无效文件名')
        item = self.files.get(name.casefold())
        if item:
            if item['name'] != name or item['source'] != str(path):
                raise ValueError('文件名冲突')
        else:
            actual, checksum = _read(path, _digest)
            item = dict(name=name, source=str(path), size=actual, sha256=checksum)
        if ((sha is not None and sha != item['sha256']) or (size is not None and size != item['size'])):
            raise ValueError('大小或 SHA-256 不符')
        self.files[name.casefold()] = item
        return item

    def optional(self, path, **kwargs):
        try:
            return self.add(path, **kwargs)
        except READ_ERRORS as exc:
            self.notes.append('跳过 %s，%s' % (path.name[:90], _reason(exc)))

    def sidecars(self):
        for suffix, fields in (('.recording_quality.json', ('state', 'topics')),
                               ('.experiment_config.json', ('parameters',))):
            path = self.bag.with_suffix(suffix)
            try:
                doc, sha = _json(path)
                if (doc.get('schema_version') != 1 or doc.get('bag_name') != self.bag.name
                        or doc.get('bag_size') != self.size or doc.get('bag_sha256') != self.sha
                        or not all(f in doc for f in fields)):
                    raise ValueError('快照格式或绑定主包不符')
                if suffix == '.recording_quality.json' and (doc['state'] not in ('ok', 'warn', 'bad')
                                                            or not isinstance(doc['topics'], list)):
                    raise ValueError('质量报告内容无效')
                if suffix == '.experiment_config.json' and not isinstance(doc['parameters'], dict):
                    raise ValueError('实验配置内容无效')
                self.add(path, sha=sha)
            except FileNotFoundError:
                pass
            except READ_ERRORS as exc:
                self.notes.append('跳过 %s，%s' % (suffix, _reason(exc)))

    def inspection(self, flight, sole_flight):
        # 两份文件均在任务目录下共享，不按 CH6 段命名。
        tag = re.search(r'[_-]([a-f0-9]{8})$', self.folder.name)
        request = flight.get('request_id')
        if tag and request is not None and (not isinstance(request, str) or not request.startswith(tag[1])):
            self.notes.append('趟次与目录不符，跳过巡检配置附件')
            return
        config = self.folder / 'uav.yaml'
        try:
            # 旧记录没有控制配置指纹，若目录包含多项任务，即使仅一项和主包
            # 时间相交，也无法确定谁写入了最后的 uav.yaml。
            if sole_flight:
                self.add(config, sha=_read(config, _control_sha))
            elif config.exists():
                self.notes.append('目录有多份飞行记录，跳过未绑定的 uav.yaml')
        except FileNotFoundError:
            pass
        except READ_ERRORS as exc:
            self.notes.append('跳过 uav.yaml，' + _reason(exc))
        if 'import_digest' not in flight:
            return
        path = self.folder / 'import_task.json'
        try:
            task, sha = _json(path)
            # 与 map_manager.validator.digest 一致。传输仍校验文件原始字节。
            canonical = json.dumps(task, sort_keys=True, separators=(',', ':'), allow_nan=False)
            if hashlib.sha256(canonical.encode()).hexdigest() != flight['import_digest']:
                raise ValueError('导入任务指纹与本趟记录不符')
            self.add(path, sha=sha)
        except READ_ERRORS as exc:
            self.notes.append('跳过 import_task.json，' + _reason(exc))

    def mission(self):
        if self.folder.parent != self.root / 'nav_test':
            return
        for pattern in ('nav_test.log', 'dll_observer.json', 'uav_reloc_*.json', 'drone_reloc_*.json'):
            for path in _children(self.folder, pattern):
                if path.name.casefold() not in self.files:
                    self.optional(path)
        # One mission can span multiple CH6 segments and a folder can contain
        # several missions. Never choose the newest JSON as a fallback.
        has_flight = False
        for role in ('flight', 'goal'):
            if role == 'goal' and has_flight:
                # A goal may still say RUNNING after the associated flight
                # ended. Never re-use it for a later, unrelated segment.
                break
            found = []
            paths = _children(self.folder, role + '_*.json')
            for path in paths:
                try:
                    doc, sha = _json(path)
                    if doc.get('test') != self.prefix:
                        continue
                    has_flight = role == 'flight'
                    start = float(doc['start_wall'])
                    end = float(doc.get('end_wall') or self.end / 1e9)
                    if (math.isfinite(start) and math.isfinite(end) and start <= end
                            and start < self.end / 1e9 and end >= self.start / 1e9):
                        found.append((path, doc, sha))
                except (KeyError, TypeError, OverflowError, *READ_ERRORS):
                    continue
            if len(found) > 1:
                self.notes.append(role + ' 记录不唯一，未自动关联')
                break
            if found:
                path, doc, sha = found[0]
                added = self.optional(path, sha=sha)
                if role == 'flight':
                    if added:
                        self.inspection(doc, len(paths) == 1)
                    goal = doc.get('goal_record') or 'goal_' + path.name[len('flight_'):]
                    if isinstance(goal, str) and NAME.fullmatch(goal) and goal.startswith('goal_') and goal.endswith('.json'):
                        try:
                            record, sha = _json(self.folder / goal)
                            if record.get('test') == self.prefix:
                                self.optional(self.folder / goal, sha=sha)
                        except READ_ERRORS:
                            self.notes.append('对应 goal 记录缺失或不可读')
                break

    def diagnostics(self):
        tag = re.search(r'[_-]([a-f0-9]{8})$', self.folder.name)
        if not tag:
            return
        cache = self.root.parent / '.cache/warehouse-monitor/board-tasks'
        for boot in _children(cache, '*'):
            for path in _children(boot, tag[1] + '*.json'):
                if not re.fullmatch(r'[a-f0-9]{32}', path.stem):
                    continue
                try:
                    doc, sha = _json(path)
                    if (doc.get('outDir') != str(self.folder) or doc.get('bagPrefix') != self.prefix
                            or doc.get('id') != path.stem):
                        continue
                    self.add(path, name='diagnostics/' + path.name, sha=sha)
                    if 'expectCarBag' in doc:
                        doc.setdefault('expectUgvBag',doc['expectCarBag'])
                    if isinstance(doc.get('expectUgvBag'), bool):
                        self.expect_ugv = doc['expectUgvBag']
                except READ_ERRORS:
                    continue

    def ugv(self):
        if not self.seq or self.expect_ugv is False:
            return
        ugv = self.folder / ('ugv_m65_' + self.seq + '.bag')
        old = self.folder / ('car_m65_' + self.seq + '.bag')
        if old.exists() and not ugv.exists():
            ugv = old
        meta = ugv.with_name(ugv.stem + '_meta.json')
        if not (ugv.exists() or meta.exists() or ugv.with_suffix('.bag.active').exists()):
            return
        self.expect_ugv = True
        try:
            doc, sha = _json(meta)
            if (doc.get('pulled') is not True or doc.get('error')
                    or doc.get('bag_name', ugv.name) != ugv.name
                    or doc.get('out_dir', str(self.folder)) != str(self.folder)
                    or not re.fullmatch('[0-9a-f]{64}', str(doc.get('sha256', '')))):
                raise ValueError('车包尚未回传或回传记录不符')
            _bag(ugv)
            self.add(ugv, sha=doc['sha256'], size=doc.get('size_bytes'))
            self.add(meta, sha=sha)
        except READ_ERRORS as exc:
            self.files.pop(ugv.name.casefold(), None)
            self.notes.append('M65 待补取，' + _reason(exc))

    def exports(self):
        for kind in ('video_exports', 'ulog_exports'):
            directory = self.root / kind / 'runs' / self.run
            try:
                doc, _ = _json(directory / 'manifest.json')
                files = doc.get('files')
                if (doc.get('run_id') != self.run or not isinstance(files, list)
                        or not all(isinstance(i, dict) for i in files)
                        or not any(i.get('name') == self.bag.name and i.get('size') == self.size
                                   and i.get('sha256') == self.sha for i in files)):
                    raise ValueError('实验 ID 或主包不符')
            except FileNotFoundError:
                continue
            except READ_ERRORS as exc:
                self.notes.append('跳过 %s，%s' % (kind, _reason(exc)))
                continue
            video = doc.get('video')
            if kind == 'video_exports' and isinstance(video, dict):
                self.video = video
            for item in files:
                name = item.get('name')
                # Attachments with independent identity checks above may not
                # be reintroduced by a stale manifest.
                if (not isinstance(name, str) or name == self.bag.name or name.startswith(('ugv_', 'car_', 'flight_'))
                        or name.casefold() in ('uav.yaml', 'import_task.json')
                        or name.endswith(('.bag', '.active', '.recording_quality.json', '.experiment_config.json'))
                        or (name.startswith('goal_') and name.endswith('.json'))):
                    continue
                if not self.indexed_file(directory, name, item) and kind == 'video_exports' and self.video:
                    self.video['complete'] = False

    def indexed_file(self, directory, name, item):
        source = item.get('source')
        if (not isinstance(source, str) or not all(NAME.fullmatch(p) for p in name.split('/'))
                or not re.fullmatch('[a-f0-9]{64}', str(item.get('sha256', '')))
                or type(item.get('size')) is not int):
            self.notes.append('跳过无效索引附件')
            return False
        path = Path(source)
        if name.endswith('.ulg') and not path.is_absolute():
            path = directory / name
            if not path.exists():
                # Older entries have a MAVLink URL, not a board copy.
                # The desktop will fetch the ULog from PX4 in its second pass.
                return True
        allowed = (self.folder / name, self.folder / 'archive_diagnostics' / name, directory / name)
        if path not in allowed and not (name.endswith('.ulg') and path.name == name
                                        and self.root / 'ulog_exports' in path.parents and '..' not in path.parts):
            self.notes.append('跳过索引范围外的 ' + name[:90])
            return False
        return bool(self.optional(path, name=name, sha=item['sha256'], size=item['size']))

    def describe(self, raw):
        self.sidecars()
        # A video index can point at the shell log snapshot frozen before
        # final cleanup. Prefer that immutable copy to the current log.
        self.exports()
        self.mission()
        self.diagnostics()
        self.ugv()
        original = _raw(self.root, self.bag)
        if raw and original:
            try:
                _bag(original)
                self.add(original, name='raw/' + original.name)
            except READ_ERRORS as exc:
                self.notes.append('原始建图包未归档，' + _reason(exc))
        if _identity(_safe(self.bag).lstat()) != self.before:
            raise ValueError('主包发生变化，请重新扫描')
        result = dict(home=str(self.root.parent), files=list(self.files.values()),
                      board_task_dir=str(self.folder), expect_ugv=self.expect_ugv, notes=self.notes)
        if self.video is not None:
            result['video'] = self.video
        return result


def handle(request, root=None):
    root = _safe(root or Path.home() / 'test_data')
    if not isinstance(request, dict) or not root.is_dir():
        raise ValueError('无效请求或实验目录不可用')
    if request.get('op') == 'scan':
        return scan(root)
    key = request.get('key')
    if request.get('op') != 'describe' or not isinstance(key, str) or not _primary(key):
        raise ValueError('无效主包路径或操作')
    return _Trip(root, root / key).describe(request.get('raw') is True)


if __name__ == '__main__':
    try:
        print(json.dumps(handle(json.loads(sys.argv[1])), allow_nan=False))
    except READ_ERRORS as error:
        print(json.dumps(dict(error=_reason(error))))
