"""Durable board-side interlock. Every automatic TCP write holds the same flock."""
from contextlib import contextmanager
import fcntl
import json
import os
from pathlib import Path
import tempfile
import time


def atomic_json(path, value):
    fd, tmp = tempfile.mkstemp(dir=str(path.parent))
    try:
        with os.fdopen(fd, 'w') as stream:
            json.dump(value, stream, allow_nan=False)
            stream.flush()
            os.fsync(stream.fileno())
        os.replace(tmp, path)
        directory = os.open(str(path.parent), os.O_RDONLY)
        try:
            os.fsync(directory)
        finally:
            os.close(directory)
    finally:
        if os.path.exists(tmp):
            os.unlink(tmp)


class Authority:
    def __init__(self, directory=None):
        self.directory = Path(directory or os.environ.get('ORANGE_WINCH_STATE_DIR')
                              or Path.home()/'.local/state/orange-winch')
        self.directory.mkdir(mode=0o700, parents=True, exist_ok=True)
        self.path = self.directory/'authority.json'

    def read(self):
        try:
            with self.path.open() as stream:
                state = json.load(stream)
        except FileNotFoundError:
            return dict(mode='auto', revision=0, token='', error='')
        if state['mode'] not in ('auto', 'manual', 'restoring') or type(state['revision']) is not int:
            raise ValueError('板端绞盘控制权记录无效')
        return state

    @contextmanager
    def locked(self, exclusive=False):
        with (self.directory/'output.lock').open('a') as lock:
            fcntl.flock(lock, fcntl.LOCK_EX if exclusive else fcntl.LOCK_SH)
            yield self.read()

    @contextmanager
    def controller_session(self):
        """Held from TCP node startup through its final output. Process exit releases it."""
        with (self.directory/'controller.lock').open('a') as lock:
            fcntl.flock(lock, fcntl.LOCK_SH)
            yield

    def _restore(self, state, token):
        # The caller holds output.lock. Exclude new controllers until the idle
        # handback is committed, or let the running node verify inputs and TCP.
        with (self.directory/'controller.lock').open('a') as lock:
            try:
                fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
            except BlockingIOError:
                return self.change(state, 'restoring', token)
            return self.change(state, 'auto', '')

    def change(self, state, mode, token, error='', endpoint=None):
        endpoint = endpoint or state.get('endpoint')
        state = dict(mode=mode, token=token, revision=state['revision']+1, error=error,
                     handoffs=state.get('handoffs', 0) + int(mode == 'manual' and state['mode'] == 'auto'))
        if endpoint and mode != 'auto':
            state['endpoint'] = endpoint
        if mode == 'restoring':
            state['boot'] = Path('/proc/sys/kernel/random/boot_id').read_text().strip()
            state['until'] = time.monotonic()+3
        atomic_json(self.path, state)
        return state

    def command(self, action, token, revision=None, endpoint=None, before_yield=None):
        with self.locked(exclusive=True) as state:
            mine = state['token'] == token
            if action == 'status':
                return dict(mode=state['mode'], revision=state['revision'], mine=mine, error=state['error'])
            if action == 'sync':
                # Fence even a request still queued on an older SSH connection.
                if mine or state['mode'] == 'auto':
                    mode = 'manual' if state['mode'] == 'restoring' else state['mode']
                    state = self.change(state, mode, state['token'], state['error'])
            elif action == 'take' and state['mode'] == 'auto' and state['revision'] == revision:
                # If the handoff reply is lost, a previously high automatic duty should
                # already have a zero queued on the board path whenever it is reachable.
                if before_yield:
                    before_yield()
                state = self.change(state, 'manual', token, endpoint=endpoint)
            elif action == 'restore' and mine and state['mode'] == 'manual' and state['revision'] == revision:
                if endpoint is not None and state.get('endpoint') and list(endpoint) != state['endpoint']:
                    raise ValueError('归还地址与接管时的绞盘地址不同')
                state = self._restore(state, token)
            else:
                raise ValueError('控制权已变更，请重新核对')
        if action == 'restore' and state['mode'] == 'restoring':
            pending = state['revision']
            deadline = time.monotonic()+3
            while state['revision'] == pending and time.monotonic() < deadline:
                time.sleep(.05)
                state = self.read()
            if state['revision'] == pending:
                with self.locked(exclusive=True) as state:
                    if state['revision'] == pending:
                        state = self.change(state, 'manual', token, '板端自动节点没有完成就绪检查')
        return dict(mode=state['mode'], revision=state['revision'],
                    mine=state['token'] == token, error=state['error'])
