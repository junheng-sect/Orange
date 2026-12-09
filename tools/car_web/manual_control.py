"""Operator session and ownership state machine for a single desktop winch broker."""
import json
from pathlib import Path
import secrets
import subprocess
import sys
import threading
import time

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT/'tools/warehouse_monitor'))
sys.path.append(str(ROOT/'src/drivers/tether_winch_control/src'))
from board_connection import in_checkout
from tether_winch_control.ownership import atomic_json
from winch import validate_duty

PAGE_SECONDS = 75.
ACTIONS = {'take', 'presence', 'duty', 'release', 'leave', 'restore'}


class Rejected(ValueError):
    pass


class BoardUnreachable(OSError):
    pass


class Board:
    def __init__(self, host, remote_root, endpoint):
        self.host, self.root, self.endpoint = host, remote_root, endpoint

    def __call__(self, action, token, revision):
        req = dict(action=action, token=token, revision=revision, endpoint=self.endpoint)
        try:
            proc = subprocess.run(['ssh', '-T', '-o', 'BatchMode=yes', '-o', 'ConnectTimeout=3', '--', self.host,
                                   in_checkout(self.root, 'python3 -B scripts/winch_authority.py')],
                                  input=json.dumps(req), capture_output=True, text=True, timeout=8)
        except subprocess.TimeoutExpired as exc:
            raise BoardUnreachable('连接板端超时，板端可能不在线') from exc
        if proc.returncode == 255:
            raise BoardUnreachable(proc.stderr.strip()[-300:] or 'SSH 无法连接板端')
        if proc.returncode:
            raise OSError(proc.stderr.strip()[-300:] or '板端让权接口不可用')
        return json.loads(proc.stdout)


class ManualControl:
    def __init__(self, device, board, journal, clock=time.monotonic):
        self.device, self.board, self.journal, self.clock = device, board, journal, clock
        self.lock = threading.RLock()
        self.phase, self.revision = 'board', 0
        self.token = secrets.token_hex(32)
        if journal.exists():
            saved = json.loads(journal.read_text())
            self.phase, self.revision, self.token = (saved[k] for k in ('phase', 'revision', 'token'))
        self.session = self.page = ''
        self.last_seq = 0
        self.page_until = self.next_zero = 0.
        self.requested = 0
        self.zero_pending = self.phase in ('manual', 'local')
        self.board_offline = False
        self.note = ''
        self.stop = threading.Event()
        self.worker = threading.Thread(target=self._watch, daemon=True)
        self.worker.start()

    def _persist(self, phase, revision):
        atomic_json(self.journal, dict(phase=phase, revision=revision, token=self.token))
        self.phase, self.revision = phase, revision

    def _snapshot(self, error=''):
        return dict(self.device.status(), control=self.phase, owner_page=self.page,
                    requested_duty=self.requested, zero_pending=self.zero_pending,
                    board_offline=self.board_offline, control_error=error or self.note,
                    hardware_feedback_valid=False)

    def _zero(self):
        self.requested = 0
        self.zero_pending = True
        state = self.device.send_duty(0)
        self.zero_pending = not state['online']
        self.next_zero = self.clock()+.5

    def _expire(self, now):
        if self.phase not in ('manual', 'local'):
            return
        if self.zero_pending and now >= self.next_zero:
            self._zero()
        if self.session and now >= self.page_until:
            if self.requested:
                self._zero()
            self.session = self.page = ''
        if self.phase == 'local' and not self.session and not self.zero_pending:
            self._persist('board', self.revision)

    def _watch(self):
        while not self.stop.wait(.025):
            with self.lock:
                self._expire(self.clock())

    def close(self):
        self.stop.set()
        self.worker.join()
        with self.lock:
            if self.phase in ('manual', 'local'):
                self._zero()

    def probe(self, force=False):
        with self.lock:
            self._expire(self.clock())
            if not self.zero_pending:
                self.device.probe(force)
            return self._snapshot()

    def _request_take(self, body):
        if self.session:
            raise Rejected('已有页面持有手动控制权')
        page = body.get('page')
        if page not in ('系留联合页', '小车控制台'):
            raise ValueError('接管页面无效')
        offline = body.get('offline', False)
        if type(offline) is not bool:
            raise ValueError('offline 参数无效')
        if not self.device.probe(True)['online']:
            raise OSError('电脑到绞盘的 TCP 探测失败')
        if offline:
            if self.phase != 'manual':
                self._persist('local', self.revision)
        elif self.phase != 'manual':
            self.board_offline = False
            try:
                state = self.board('sync', self.token, self.revision)
            except (BoardUnreachable, TimeoutError, ConnectionError) as exc:
                self.board_offline = True
                raise BoardUnreachable('板端不在线，无法确认让权。确认板端未运行自动绞盘后可点「离线直连」独立控制') from exc
            if state['mode'] == 'auto':
                self._persist('unknown', state['revision'])
                state = self.board('take', self.token, state['revision'])
            if state['mode'] != 'manual' or not state['mine']:
                if self.phase == 'unknown':
                    self._persist('board', state['revision'])
                raise Rejected('板端未向本机让权')
            self._persist('manual', state['revision'])
        self.board_offline = False
        self._zero()
        if self.zero_pending:
            label = '已进入离线直连，回零未确认' if self.phase == 'local' else '手动归属已确认，回零未确认'
            raise OSError(label)
        self.session, self.page = secrets.token_hex(32), page
        self.last_seq = 0
        self.page_until = self.clock()+PAGE_SECONDS
        self.note = ''
        return dict(self._snapshot(), session=self.session)

    def _restore(self):
        self._zero()
        if self.zero_pending:
            raise OSError('回零未确认，保留手动控制')
        if self.phase == 'local':
            self.page = self.session = ''
            self.board_offline = False
            self._persist('board', self.revision)
            return self._snapshot()
        # If SSH is already down, no restore was sent. The confirmed manual grant still holds.
        current = self.board('status', self.token, self.revision)
        if current['mode'] != 'manual' or not current['mine']:
            self._persist('unknown', self.revision)
            self.page = self.session = ''
            raise Rejected('板端控制权已改变')
        self._persist('unknown', current['revision'])
        try:
            result = self.board('restore', self.token, self.revision)
        except Exception:
            self.page = self.session = ''
            raise
        if result['mode'] == 'manual' and result['mine']:
            self._persist('manual', result['revision'])
            raise Rejected(result['error'] or '自动检查未通过，保留手动')
        self.page = self.session = ''
        if result['mode'] != 'auto':
            raise Rejected('恢复结果待核对')
        self._persist('board', result['revision'])
        return self._snapshot()

    def command(self, action, body):
        with self.lock:
            if self.stop.is_set():
                return 503, self._snapshot('手动发送后端正在退出')
            now = self.clock()
            self._expire(now)
            try:
                if not isinstance(body, dict) or action not in ACTIONS:
                    raise ValueError('无效的手动绞盘请求')
                if action == 'duty':
                    validate_duty(body.get('duty'))
                if action == 'take':
                    return 200, self._request_take(body)
                if self.phase not in ('manual', 'local') or not self.session or body.get('session') != self.session:
                    raise Rejected('当前页面没有手动控制权')
                self.page_until = now+PAGE_SECONDS
                if action == 'presence':
                    return 200, self._snapshot()
                seq = body.get('seq')
                if type(seq) is not int or seq <= self.last_seq:
                    raise Rejected('手动操作已过期')
                self.last_seq = seq
                if action == 'restore':
                    self.note = ''
                    return 200, self._restore()
                if action in ('release', 'leave'):
                    self._zero()
                    if action == 'leave':
                        self.session = self.page = ''
                        if self.phase == 'local' and not self.zero_pending:
                            self._persist('board', self.revision)
                    if self.zero_pending:
                        raise OSError('回零未确认')
                else:
                    duty = body['duty']
                    if duty == 0:
                        self._zero()
                        if self.zero_pending:
                            raise OSError('回零未确认')
                    else:
                        if self.zero_pending:
                            raise Rejected('回零未确认，请等待链路恢复后重试')
                        self.requested = duty
                        if not self.device.send_duty(duty)['online']:
                            self._zero()
                            raise OSError('手动 TCP 写入失败，已尝试回零')
                self.note = ''
                return 200, self._snapshot()
            except (ValueError, OSError, subprocess.SubprocessError) as exc:
                code = 409 if isinstance(exc, Rejected) else 400 if isinstance(exc, ValueError) else 503
                error = str(exc)
                if self.phase == 'unknown' and not isinstance(exc, BoardUnreachable):
                    error = '接管状态未确认：' + error
                    self.note = error
                return code, self._snapshot(error)
