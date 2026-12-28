"""Monitor V1 只读事件。独立线程旁读本趟文件，诊断内容不回流到状态机。"""
from contextlib import closing
from hashlib import sha256
import json
import math
from pathlib import Path
from queue import SimpleQueue
import re
import threading
import time

from . import plan
import console_rpc as board
from console_events import ANSI, CLOCK, ROS_TIME, SEVERITY, diagnostic
from orange_gates.policy import ERROR_POLICY_VERSION, LEVELS

PAGE_SIZE = 32
OUTCOMES = ('done', 'failed', 'cancelled', 'unknown')
MODULES = {'绞盘', '飞控', '小车 UGV', '场地管理', '定位融合', '重定位', '车机坐标桥', 'CH6 录包器'}
VALUE = r'([-+]?(?:\d+(?:\.\d*)?|\.\d+)(?:[eE][+-]?\d+)?)'
MEASURE = re.compile(r'(?:实测|接收龄|时间戳与接收时刻差)\s*'+VALUE+r'\s*([^\s，,（）]+)')
LIMIT = re.compile(r'门限\s*'+VALUE+r'\s*([^\s，,（）]+)')
PEAK = re.compile(r'峰值\s*'+VALUE+r'\s*([^\s，,（）]+)')
COUNT = re.compile(r'(?:共|累计) (\d+) 次')
CODE = re.compile(r'^(?:(?:ERROR|WARN(?:ING)?|FATAL|RuntimeError|ValueError):\s*)?\[V(\d+)/(\d{4})\] ')
PROMPT = re.compile(r'解锁|上拨|下拨|拨[高低动]|POSCTL|WAIT_ARM|WAIT_RECORD|CH\s*6\s*(?:低|高|保持|拨)', re.I)


def text(value, size=4096):
    # 历史事件无操作许可。旧版 logs 仍单独兼容。
    if PROMPT.search(value):
        return '遥控器操作阶段，请以当前状态为准'
    return value.encode('utf-16-le', 'replace')[:size*2].decode('utf-16-le', 'ignore')


def path_for(root, trip_id):
    if not isinstance(trip_id, str) or not re.fullmatch('[0-9a-f]{32}', trip_id):
        raise ValueError('事件趟次编号无效')
    path = root/'monitor-events'/(trip_id+'.sqlite')
    if path.parent.is_symlink() or path.is_symlink():
        raise ValueError('事件缓存路径无效')
    return path


def read_events(root, session, tripId, after):
    """按趟次从缓存分页，不发起底座 RPC，也不占用操作员锁。"""
    import sqlite3
    if (not isinstance(session, str) or not session or type(after) is not int
            or not 0 <= after < 2**53):
        raise ValueError('事件会话或位置无效')
    path = path_for(root, tripId)
    try:
        with closing(sqlite3.connect(path.as_uri()+'?mode=ro', uri=True, timeout=0)) as db:
            db.execute('BEGIN')
            row = db.execute('SELECT identity, summary FROM state WHERE id=1').fetchone()
            if not row:
                raise ValueError
            identity, summary = map(json.loads, row)
            if identity['session'] != session or identity['tripId'] != tripId:
                raise ValueError
            events = [json.loads(data) for data, in db.execute(
                'SELECT data FROM events WHERE seq>? ORDER BY seq LIMIT ?', (after, PAGE_SIZE))]
            if (after > summary['latest'] or len(events) != min(PAGE_SIZE, summary['latest']-after)
                    or any(e['seq'] != i for i, e in enumerate(events, after+1))):
                raise ValueError
            page = dict(identity, events=events, latest=summary['latest'],
                        incomplete=bool(summary.get('incomplete')))
            json.dumps(page, allow_nan=False)
            return page
    except (OSError, ValueError, TypeError, KeyError, sqlite3.Error) as exc:
        raise ValueError('本趟事件暂不可读或会话不符') from exc


def details(row, message):
    """只解读生产端已打印的字段和显式版本前缀，不对数值做等级判断。"""
    result = {}
    for key in ('module', 'station', 'point', 'unit', 'code', 'time'):
        if isinstance(row.get(key), str) and row[key]:
            result[key] = text(row[key], 256)
    module, sep, body = message.partition(' · ')
    if sep and module in MODULES:
        result['module'] = module
    code = CODE.match(body if module in MODULES else message)
    version = row.get('policyVersion', row.get('error_policy_version'))
    if type(version) == int and 0 < version < 2**53:
        result['policyVersion'] = version
    if isinstance(row.get('error_code'), str) and row['error_code']:
        result['code'] = text(row['error_code'], 128)
    if ('code' not in result and 'policyVersion' not in result and code
            and code[1] == str(ERROR_POLICY_VERSION) and code[2] in LEVELS):
        result.update(code=code[2], policyVersion=ERROR_POLICY_VERSION)
    count = COUNT.search(message)
    if count and len(count[1]) < 16:
        result['count'] = int(count[1])
    if type(row.get('count')) is int and 0 < row['count'] < 2**53:
        result['count'] = row['count']
    for key, pattern in [('actual', MEASURE), ('limit', LIMIT), ('peak', PEAK)]:
        match = pattern.search(message)
        value = row.get(key)
        if match and value is None and result.get('unit', match[2]) == match[2]:
            value = float(match[1])
            result['unit'] = match[2][:64]
        if type(value) in (int, float) and math.isfinite(value):
            result[key] = value
    if 'time' not in result and type(row.get('wall')) in (int, float):
        result['time'] = time.strftime('%H:%M:%S', time.localtime(row['wall']))
    return result


class Journal:
    """一趟一个写入者。事件与底座滚动窗口、文件游标同一事务提交，接回时续读。"""

    def __init__(self, db, identity, task, trips):
        self.db, self.identity, self.task, self.trips = db, identity, task, trips
        self.digest = plan.digest(task)
        self.points = {p['id']: s['id'] for s in task['stations'] for p in s['targets']}
        self.order = list(self.points)
        self.summary = dict(latest=0, errors=0, warnings=0)
        self.cursor = dict(base=[], offsets={})
        self.folder = None
        self.pending = []
        db.execute('PRAGMA journal_mode=WAL')
        db.execute('CREATE TABLE IF NOT EXISTS events(seq INTEGER PRIMARY KEY, data TEXT NOT NULL)')
        db.execute('CREATE TABLE IF NOT EXISTS state(id INTEGER PRIMARY KEY, identity TEXT, summary TEXT, cursor TEXT)')
        row = db.execute('SELECT identity, summary, cursor FROM state WHERE id=1').fetchone()
        if row:
            stored, self.summary, self.cursor = map(json.loads, row)
            if stored != identity or self.summary['latest'] != db.execute('SELECT count(*) FROM events').fetchone()[0]:
                raise ValueError('事件缓存不属于本次会话或记录不完整')

    def save(self):
        with self.db:
            self.db.executemany('INSERT INTO events VALUES(?, ?)', self.pending)
            self.db.execute('INSERT OR REPLACE INTO state VALUES(1, ?, ?, ?)',
                            tuple(json.dumps(x, allow_nan=False) for x in (self.identity, self.summary, self.cursor)))
        self.pending.clear()

    def emit(self, level, source, message, row=None, raw=None, **fields):
        if level not in ('error', 'warn', 'phase', 'ok') or not isinstance(message, str) or not message:
            raise ValueError('事件等级或内容无效')
        entry = {k: self.cursor[k] for k in ('phase', 'progress', 'station', 'point') if k in self.cursor}
        entry.update(details(row or {}, message))
        entry.update(fields)
        if entry.get('progress') is None:
            entry.pop('progress', None)
        summary = self.summary
        entry.update(seq=summary['latest']+1, level=level, source=source, text=text(raw or message))
        self.pending.append((entry['seq'], json.dumps(entry, allow_nan=False)))
        summary['latest'] += 1
        if level == 'error':
            summary.setdefault('firstError', entry)
            summary['errors'] += 1
        if level == 'warn':
            summary['lastWarning'] = entry
            summary['warnings'] += 1

    def base(self, rows):
        # 生产端是滚动窗口，没有事件 ID。取最大前后缀重叠，保留同秒同文的多条记录。
        old = self.cursor['base']
        if not rows:
            return
        # 游标只留摘要，不把未过滤的历史操作口令写进事件库。
        window = [sha256(json.dumps(row, sort_keys=True).encode()).hexdigest() for row in rows]
        if window == old:
            return
        common = min(len(rows), len(old))
        while common and old[-common:] != window[:common]:
            common -= 1
        if old and not common:
            self.summary['incomplete'] = True
        for row in rows[common:]:
            try:
                self.emit(row['level'], '底座', row['text'], row)
            except (TypeError, KeyError, ValueError, OverflowError, OSError):
                self.summary['incomplete'] = True
        self.cursor['base'] = window

    def bind(self, trip):
        # 目录完全来自已绑定的底座回执，客户端不能指定任意文件或目录。
        folder = Path(trip['outDir'])
        if (folder.parent != self.trips or folder.name == '..' or folder.is_symlink()
                or trip['id'] != self.identity['tripId']
                or trip.get('importDigest') != self.digest):
            raise ValueError('任务目录与导入计划不符')
        if self.folder is None:
            path = folder/('flight_'+plan.executor(self.task)+'.json')
            flight = None if path.is_symlink() or not path.is_file() else board.read(path)
            if (not flight or flight.get('request_id') != self.identity['tripId']
                    or flight.get('session_id') != self.identity['session']
                    or flight.get('import_digest') != trip['importDigest']):
                raise ValueError('任务记录与会话不符')
            self.folder = folder
        elif self.folder != folder:
            raise ValueError('任务目录变化')

    def progress(self, line):
        row = json.loads(line)
        phase = row['phase']
        if not isinstance(phase, str):
            raise ValueError('任务事件阶段无效')
        cursor = self.cursor
        cursor['phase'] = phase[:128]
        cursor.pop('point', None)
        cursor.pop('station', None)
        point = row.get('point')
        # 未拍照的 POINT 没有 point 字段，只接受与签名任务索引和名称一致的原始到位消息。
        if phase == 'POINT' and not point:
            match = re.match(r'^(\d+)/(\d+) · (.+) 到位，悬停 ', row['message'])
            if (match and int(match[2]) == len(self.order) and 0 < int(match[1]) <= len(self.order)
                    and self.order[int(match[1])-1] == match[3]):
                point = match[3]
        if phase == 'POINT_DONE':
            index = row.get('index')
            if type(index) is int and 0 < index <= len(self.points):
                cursor['progress'] = index
                cursor['fileProgress'] = index
        if point in self.points:
            cursor.update(point=point, station=self.points[point])
        level = row.get('level', 'error' if phase in ('STATION_FAULT', 'OBSTACLE') else 'phase')
        # 文件重放时不要把当前进度倒填到更早的历史事件。
        self.emit(level.lower(), '进度', row['message'], row, progress=cursor.get('fileProgress'))
        if phase == 'STATION_FAULT':
            cursor['stationFault'] = row['message']

    def nav(self, line):
        raw = ANSI.sub('', line).rstrip()
        if raw.startswith('Traceback (most recent call last)'):
            self.cursor['trace'] = True
            return
        if self.cursor.get('trace') and re.match(r'^[\w.]+(?:: |$)', raw):
            self.cursor.pop('trace')
            if raw.startswith(('KeyboardInterrupt', 'InterruptedError: 任务已取消')):
                return
            if raw.partition(': ')[2] != self.cursor.get('stationFault'):
                self.emit('error', '任务', raw)
            return
        if raw.startswith('站位告警汇总 '):
            self.emit('warn', '任务', raw)
            return
        parsed = diagnostic(raw)
        if parsed:
            at, level, body = parsed
            marker = SEVERITY.search(raw)
            stamp = CLOCK.match(raw) or (marker and ROS_TIME.match(raw[marker.end():].strip()))
            self.emit(level, '任务', body, {'time': at} if stamp else {}, raw=raw if level != 'phase' else None)

    def files(self, final=False):
        if self.folder is None:
            return
        for name, read in [('progress.jsonl', self.progress), ('nav_test.log', self.nav)]:
            path = self.folder/name
            offsets = self.cursor['offsets']
            try:
                if self.folder.is_symlink() or path.is_symlink() or (path.exists() and not path.is_file()):
                    raise ValueError('只读取本趟普通文件')
                with path.open('rb') as stream:
                    stream.seek(0, 2)
                    if stream.tell() < offsets.get(name, 0):
                        self.summary['incomplete'] = True
                        continue
                    stream.seek(offsets.get(name, 0))
                    for raw in stream:
                        if not raw.endswith(b'\n') and not final:
                            break
                        offsets[name] = offsets.get(name, 0)+len(raw)
                        try:
                            read(raw.decode().rstrip('\n'))
                        except (ValueError, KeyError, TypeError, AttributeError, OverflowError, OSError):
                            self.summary['incomplete'] = True
            except FileNotFoundError:
                if name in offsets or (final and (self.cursor.get('ran') or self.summary.get('outcome') == 'done')):
                    self.summary['incomplete'] = True
            except (OSError, ValueError):
                self.summary['incomplete'] = True

    def collect(self, rows, trip, phase, progress):
        changed = phase and phase != self.cursor.get('lastPhase')
        if changed:
            self.cursor['lastPhase'] = phase
            self.cursor['phase'] = phase
            self.cursor.pop('station', None)
            self.cursor.pop('point', None)
        if progress is not None:
            self.cursor['progress'] = progress
        if not rows and self.cursor['base']:
            self.summary['incomplete'] = True
        self.base(rows)
        if not trip or trip.get('id') != self.identity['tripId']:
            return
        if trip.get('state') == 'running':
            self.cursor['ran'] = True
        if changed and trip.get('message') and phase in ('PREPARE', 'WINCH_OFF', 'PREPARED',
                                                         'STARTING', 'RUNNING', 'TAKEOVER'):
            self.emit('phase', '进度', trip['message'])
        try:
            self.bind(trip)
            self.files()
        except (KeyError, TypeError, ValueError, OSError):
            self.summary['incomplete'] = True
        outcome = trip.get('state')
        if outcome in OUTCOMES and self.summary.get('outcome') in (None, 'unknown'):
            reason = trip['message']
            self.summary.update(outcome=outcome, reason=text(reason))
            self.emit('phase', '结果', reason, {'wall': trip.get('endedAt')}, phase=phase)

    def finish(self, root, state, message, exception):
        # 关闭底座后最后的状态不再经过 display.update，补读同一会话的关停事件。
        path = root/'base.events'
        if path.is_file() and not path.is_symlink():
            rows = board.terminal(root, self.identity['session']).get('logs', [])
            if not rows:
                self.summary['incomplete'] = True
            self.base(rows)
        self.files(final=True)
        if self.cursor.pop('trace', False):
            self.summary['incomplete'] = True
            self.emit('error', '任务', 'Traceback (most recent call last)')
        self.summary.setdefault('outcome', state)
        self.summary.setdefault('reason', text(message))
        self.emit('error' if exception else 'phase', '结果', message, phase=state.upper())


class Recorder:
    """只在工作进程运行。主线程只投递快照，既有控制回执不等待文件或 SSH。"""

    def __init__(self, root, trips, execution, trip_id):
        self.root, self.trips, self.execution, self.trip_id = root, trips, execution, trip_id
        self.queue = SimpleQueue()
        self.summary = None
        self.thread = threading.Thread(target=self.follow, daemon=True)
        self.thread.start()

    def update(self, session, rows, trip, phase, progress):
        if self.thread.is_alive():
            self.queue.put((session, False, (rows, trip, phase, progress)))

    def finish(self, session, state, message, exception):
        self.queue.put((session, True, (self.root, state, message, exception)))
        self.thread.join()

    def follow(self):
        try:
            self.write()
        except Exception:
            self.summary = dict(self.summary or dict(latest=0, errors=0, warnings=0), incomplete=True)

    def write(self):
        import sqlite3
        item = self.queue.get()
        session = item[0]
        if not session:
            return
        identity = dict(session=session, tripId=self.trip_id, planId=self.execution['planId'])
        path = path_for(self.root, self.trip_id)
        path.parent.mkdir(mode=0o700, exist_ok=True)
        with closing(sqlite3.connect(str(path), timeout=0)) as db:
            journal = Journal(db, identity, self.execution['task'], self.trips)
            while True:
                current, final, params = item
                if current != session:
                    raise ValueError('会话变化')
                before = journal.cursor.copy()
                previous = journal.summary.copy()
                try:
                    if final:
                        journal.finish(*params)
                    else:
                        journal.collect(*params)
                except Exception:
                    journal.summary['incomplete'] = True
                if journal.pending or previous != journal.summary or before != journal.cursor or not self.summary:
                    journal.save()
                    self.summary = journal.summary.copy()
                if final:
                    return
                item = self.queue.get()
