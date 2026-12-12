"""Operator session and dead-man timer for a single desktop winch broker."""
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

HOLD_SECONDS = .6
PAGE_SECONDS = 8.
ACTIONS = {'take', 'presence', 'press', 'duty', 'renew', 'release', 'leave', 'restore'}


class Rejected(ValueError):
    pass


class Board:
    def __init__(self, host, remote_root, endpoint):
        self.host, self.root, self.endpoint = host, remote_root, endpoint

    def __call__(self, action, token, revision):
        req = dict(action=action, token=token, revision=revision, endpoint=self.endpoint)
        proc = subprocess.run(['ssh', '-T', '-o', 'BatchMode=yes', '-o', 'ConnectTimeout=3', '--', self.host,
                               in_checkout(self.root, 'python3 -B scripts/winch_authority.py')],
                              input=json.dumps(req), capture_output=True, text=True, timeout=8)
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
        self.session = self.page = self.press_id = ''
        self.last_seq = 0
        self.page_until = self.hold_until = self.next_zero = 0.
        self.requested = 0
        self.zero_pending = self.phase == 'manual'
        self.note = ''
        self.last_write = 0.
        self.remote_until = self.next_check = 0.
        self.checking = False
        self.stop = threading.Event()
        self.worker = threading.Thread(target=self._watch, daemon=True)
        self.worker.start()

    def _persist(self, phase, revision):
        atomic_json(self.journal, dict(phase=phase, revision=revision, token=self.token))
        self.phase, self.revision = phase, revision

    def _snapshot(self, error=''):
        remote = self.phase != 'manual' and self.clock() < self.remote_until
        return dict(self.device.status(), control=self.phase, owner_page=self.page, remote_manual=remote,
                    requested_duty=self.requested, zero_pending=self.zero_pending,
                    control_error=error or self.note, hardware_feedback_valid=False)

    def _zero(self):
        self.press_id, self.requested = '', 0
        self.zero_pending = True
        state = self.device.send_duty(0)
        self.zero_pending = not state['online']
        self.next_zero = self.clock()+.5

    def _expire(self, now):
        if self.phase != 'manual':
            return
        if self.press_id and now >= self.hold_until:
            self._zero()
        elif self.zero_pending and now >= self.next_zero:
            self._zero()
        if self.session and now >= self.page_until:
            self.session = self.page = ''

    def _watch(self):
        while not self.stop.wait(.025):
            with self.lock:
                self._expire(self.clock())

    def close(self):
        self.stop.set()
        self.worker.join()
        with self.lock:
            if self.phase == 'manual':
                self._zero()

    def _check_owner(self, revision):
        # Only /status. Never suspend the local watchdog for a network round trip.
        try:
            result = self.board('status', self.token, revision)
            with self.lock:
                if self.phase != 'manual' and self.revision == revision:
                    other = result['mode'] in ('manual', 'restoring') and not result['mine']
                    self.remote_until = self.clock() + 7 if other else 0.
        except (OSError, ValueError, KeyError, subprocess.SubprocessError):
            pass  # Unreachable is not evidence of automatic operation.
        finally:
            with self.lock:
                self.checking = False

    def probe(self, force=False, *, owner=False):
        with self.lock:
            self._expire(self.clock())
            if not self.press_id and not self.zero_pending:
                self.device.probe(force)
            if (owner and self.phase != 'manual' and self.board and not self.checking
                    and self.clock() >= self.next_check and self.device.status()['configured']):
                self.checking = True
                self.next_check = self.clock() + 4
                threading.Thread(target=self._check_owner, args=(self.revision,), daemon=True).start()
            return self._snapshot()

    def _request_take(self, body):
        if self.session:
            raise Rejected('已有页面持有手动控制权')
        page = body.get('page')
        if page not in ('系留联合页', '小车控制台', '空地控制台'):
            raise ValueError('接管页面无效')
        if not self.device.probe(True)['online']:
            raise OSError('电脑到绞盘的 TCP 探测失败')
        if self.phase != 'manual':
            self._persist('unknown', self.revision)
            state = self.board('sync', self.token, self.revision)
            if state['mode'] == 'auto':
                state = self.board('take', self.token, state['revision'])
            if state['mode'] != 'manual' or not state['mine']:
                if not state['mine'] and state['mode'] in ('manual', 'restoring'):
                    self.remote_until = self.clock() + 7
                    self._persist('board', state['revision'])
                    raise Rejected('其他电脑已接管，请由原电脑先归还板端')
                raise Rejected('板端未向本机让权')
            self.remote_until = 0.
            self._persist('manual', state['revision'])
        self._zero()
        if self.zero_pending:
            raise OSError('手动归属已确认，回零未确认')
        self.session, self.page = secrets.token_hex(32), page
        self.last_seq = 0
        self.page_until = self.clock()+PAGE_SECONDS
        self.note = ''
        return dict(self._snapshot(), session=self.session)

    def _restore(self):
        self._zero()
        if self.zero_pending:
            raise OSError('回零未确认，保留手动控制')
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
        arrival = self.clock()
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
                if self.phase != 'manual' or not self.session or body.get('session') != self.session:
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
                    if self.zero_pending:
                        raise OSError('回零未确认')
                elif self.zero_pending:
                    raise Rejected('回零未确认，请等待链路恢复后重新按住')
                elif action == 'press':
                    if self.press_id or arrival+HOLD_SECONDS <= now:
                        raise Rejected('按住请求已失效')
                    self.press_id = secrets.token_hex(16)
                    self.hold_until = arrival+HOLD_SECONDS
                    return 200, dict(self._snapshot(), press=self.press_id)
                else:
                    if (not self.press_id or body.get('press') != self.press_id
                            or arrival+HOLD_SECONDS <= now):
                        raise Rejected('按住已结束，请重新按住')
                    if action == 'renew' and not self.requested:
                        raise Rejected('尚未开始输出')
                    duty = self.requested if action == 'renew' else body['duty']
                    self.hold_until = arrival+HOLD_SECONDS
                    if duty == 0:
                        self._zero()
                    elif self.requested != duty or now-self.last_write >= 1.:
                        self.requested = duty
                        if not self.device.send_duty(duty)['online']:
                            self._zero()
                            raise OSError('手动 TCP 写入失败，请重新按住')
                        self.last_write = self.clock()
                    self._expire(self.clock())
                self.note = ''
                return 200, self._snapshot()
            except (ValueError, OSError, subprocess.SubprocessError) as exc:
                code = 409 if isinstance(exc, Rejected) else 400 if isinstance(exc, ValueError) else 503
                error = str(exc)
                if self.phase == 'unknown':
                    error = '接管状态未确认：' + error
                    self.note = error
                return code, self._snapshot(error)
