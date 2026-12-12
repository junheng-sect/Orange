"""Both HTTP servers use the same per-user, per-device local sender and watchdog."""
import fcntl
import hashlib
import json
import os
from pathlib import Path
import signal
import socket
import socketserver
import subprocess
import sys
import tempfile
import threading
import time

from manual_control import Board, ManualControl, ROOT
from board_connection import settings
from winch import WinchClient


def private_dir(path):
    path.mkdir(mode=0o700, parents=True, exist_ok=True)
    st = path.lstat()
    if not path.is_dir() or path.is_symlink() or st.st_uid != os.getuid() or st.st_mode & 0o077:
        raise OSError('绞盘控制目录权限不安全')
    return path


class BrokerClient:
    def __init__(self, host, port, timeout, board_host=None):
        config = settings(ROOT/'.env')
        self.args = [host, port, timeout, board_host or config['ORANGE_SSH_HOST'], config['ORANGE_REMOTE_ROOT']]
        key = hashlib.sha256(json.dumps([host, port, *self.args[3:]]).encode()).hexdigest()[:24]
        # Darwin can assign a very long per-session TMPDIR. The broker and all
        # launchers for the same uid must also agree on one short socket name.
        parent = Path('/tmp') if sys.platform == 'darwin' else Path(tempfile.gettempdir())
        self.directory = private_dir(parent / ('orange-winch-%d' % os.getuid()))
        self.socket = self.directory/(key+'.sock')
        self.key = key

    def _connect(self):
        conn = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        try:
            conn.settimeout(22)
            conn.connect(str(self.socket))
            return conn
        except OSError:
            conn.close()
            raise

    def _call(self, verb, body):
        try:
            conn = self._connect()
        except (FileNotFoundError, ConnectionRefusedError):
            with (self.directory/(self.key+'.start')).open('a') as lock:
                fcntl.flock(lock, fcntl.LOCK_EX)
                try:
                    conn = self._connect()
                except (FileNotFoundError, ConnectionRefusedError):
                    proc = subprocess.Popen([sys.executable, '-B', __file__, json.dumps(self.args)],
                                     stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL,
                                     stderr=subprocess.DEVNULL, start_new_session=True, close_fds=True)
                    threading.Thread(target=proc.wait,daemon=True).start()
                    for _ in range(60):
                        time.sleep(.05)
                        try:
                            conn = self._connect()
                            break
                        except (FileNotFoundError, ConnectionRefusedError):
                            continue
                    else:
                        raise OSError('本机绞盘控制服务不可用')
        with conn:
            conn.sendall((json.dumps([verb, body])+'\n').encode())
            with conn.makefile('rb') as stream:
                return json.loads(stream.readline(16384))

    def command(self, verb, body):
        try:
            return self._call(verb, body)
        except (OSError, ValueError) as error:
            return 503, dict(configured=False, online=None, control='unknown', control_error=str(error))

    def probe(self, force=False, *, owner=False):
        return self.command('status', {'force': force, 'owner': owner})[1]


class LocalServer(socketserver.ThreadingUnixStreamServer):
    daemon_threads = True


def serve(args):
    host, port, timeout, board_host, root = args
    client = BrokerClient(host, port, timeout, board_host)
    # The root in the key and in the SSH command must refer to the same checkout.
    if client.args[4] != root:
        raise ValueError('板端工作目录配置已改变')
    with (client.directory/(client.key+'.lock')).open('a') as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        client.socket.unlink(missing_ok=True)
        state = private_dir(Path.home()/'.local/state/orange-winch-desktop'/client.key)
        control = ManualControl(WinchClient(host, port, timeout), Board(board_host,root,[host,port]), state/'session.json')

        last_client = [time.monotonic()]

        class Handler(socketserver.StreamRequestHandler):
            def handle(self):
                last_client[0] = time.monotonic()
                self.connection.settimeout(22)
                verb, body = json.loads(self.rfile.readline(8192))
                result = (200,control.probe(body.get('force', False), owner=body.get('owner', False))) if verb == 'status' else control.command(verb,body)
                self.wfile.write((json.dumps(result,allow_nan=False)+'\n').encode())

        end = threading.Event()
        for sig in (signal.SIGTERM, signal.SIGINT):
            signal.signal(sig, lambda *_: end.set())
        try:
            with LocalServer(str(client.socket), Handler) as server:
                server.timeout = .25
                while not end.is_set():
                    server.handle_request()
                    with control.lock:
                        if (time.monotonic()-last_client[0] > 45 and not control.session
                                and not control.zero_pending and not control.press_id):
                            break
        finally:
            control.close()
            client.socket.unlink(missing_ok=True)


if __name__ == '__main__':
    serve(json.loads(sys.argv[1]))
