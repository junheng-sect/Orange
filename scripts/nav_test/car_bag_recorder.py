#!/usr/bin/env python3
"""Record M65 car-native ROS topics via /robot_ssh and pull the bag back to the board."""
import argparse
import base64
import hashlib
import json
import os
from pathlib import Path
import queue
import re
import secrets
import shlex
import shutil
import signal
import socket
import struct
import subprocess
import sys
import threading
import time
from urllib.parse import urlparse
from urllib.request import urlopen


def _measure_clock(endpoint):
    # 只在录包测时时加载 car_bridge，独立的 RobotSshClient 无需 ROS 工作空间。
    try:
        from car_bridge.clock import measure
    except ModuleNotFoundError as exc:
        if exc.name not in ('car_bridge', 'car_bridge.clock'):
            raise
        sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'src/localization/car_bridge/src'))
        from car_bridge.clock import measure
    return measure(RobotSshClient(endpoint)._open)


def format_clock_offset(offset):
    return '未测得' if offset is None else '%+.3f s' % offset


DEFAULT_TOPICS = (
    '/scan',
    '/scan_1',
    '/cut_angle_marker',
    '/tracked_pose',
    '/raw_odom',
    '/map',
    '/current_floormap',
    '/location_status',
    '/androidmsg_locationstatus',
    '/local_global_score',
    '/move_base_simple/goal',
    '/navi_stop',
    '/navigation_status',
    '/androidmsg_navigationstatus',
    '/cmd_vel',
    '/navi_cmd_vel',
    '/tf',
    '/tf_static',
)

REMOTE_BASE_DIR = '/var/tmp/orange_car_bags'
DEFAULT_BAG_NAME = 'car_m65.bag'
DEFAULT_META_NAME = 'car_bag_meta.json'
DEFAULT_DURATION_S = 1800
MIN_FREE_MB = 500
HTTP_TTL_S = 120
SESSION_RE = re.compile(r'^[A-Za-z0-9._-]+$')

_REMOTE_HTTP_SERVER_PY = r"""
import http.server
import os
import shutil
import socketserver
import sys
import threading

bag_path, token, port_file, ttl_s = sys.argv[1], sys.argv[2], sys.argv[3], float(sys.argv[4])
bag_name = os.path.basename(bag_path)
expected_path = '/' + token + '/' + bag_name


class SingleBagHandler(http.server.BaseHTTPRequestHandler):
    def log_message(self, fmt, *args):
        sys.stderr.write((fmt % args) + '\n')
        sys.stderr.flush()

    def do_GET(self):
        if self.path != expected_path:
            self.send_error(404)
            return
        try:
            size = os.path.getsize(bag_path)
            with open(bag_path, 'rb') as stream:
                self.send_response(200)
                self.send_header('Content-Type', 'application/octet-stream')
                self.send_header('Content-Length', str(size))
                self.end_headers()
                shutil.copyfileobj(stream, self.wfile, 65536)
        finally:
            threading.Thread(target=self.server.shutdown, daemon=True).start()


class ReusableTCPServer(socketserver.TCPServer):
    allow_reuse_address = True


server = ReusableTCPServer(('0.0.0.0', 0), SingleBagHandler)
port = server.server_address[1]
tmp_port = port_file + '.tmp'
with open(tmp_port, 'w') as fh:
    fh.write(str(port) + '\n')
    fh.flush()
    os.fsync(fh.fileno())
os.replace(tmp_port, port_file)
timer = threading.Timer(ttl_s, server.shutdown)
timer.daemon = True
timer.start()
try:
    server.serve_forever(poll_interval=0.2)
finally:
    timer.cancel()
    server.server_close()
""".lstrip()


class CarBagError(RuntimeError):
    pass


def parse_car_endpoint(endpoint):
    raw = str(endpoint or '').strip()
    if raw.startswith('ws://'):
        raw = raw[5:]
    elif raw.startswith('wss://'):
        raw = raw[6:]
    raw = raw.split('/', 1)[0]
    if not raw:
        raise CarBagError('缺少小车 rosbridge 地址')
    if ':' in raw:
        host, port_s = raw.rsplit(':', 1)
        try:
            port = int(port_s)
        except ValueError as exc:
            raise CarBagError('小车 rosbridge 端口无效：%r' % raw) from exc
    else:
        host, port = raw, 9090
    if not host or not (1 <= port <= 65535):
        raise CarBagError('小车 rosbridge 地址无效：%r' % raw)
    return host, port


def make_session_id():
    return '%s_%s' % (time.strftime('%Y%m%d_%H%M%S'), secrets.token_hex(4))


def validate_session_id(session_id):
    if not session_id or not SESSION_RE.fullmatch(session_id):
        raise CarBagError('无效会话 ID：%r' % session_id)
    return session_id


def write_json_atomic(path, payload):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_name('.' + path.name + '.tmp')
    with tmp.open('w', encoding='utf-8') as fh:
        json.dump(payload, fh, ensure_ascii=False, indent=2, allow_nan=False)
        fh.write('\n')
        fh.flush()
        os.fsync(fh.fileno())
    tmp.replace(path)


class _StdlibWebSocket:
    """Minimal RFC6455 text-frame client fallback when websocket-client is absent."""

    def __init__(self, host, port, timeout=10.0):
        self.sock = socket.create_connection((host, port), timeout=timeout)
        self.sock.settimeout(timeout)
        key = base64.b64encode(os.urandom(16)).decode('ascii')
        req = (
            f'GET / HTTP/1.1\r\n'
            f'Host: {host}:{port}\r\n'
            f'Upgrade: websocket\r\n'
            f'Connection: Upgrade\r\n'
            f'Sec-WebSocket-Key: {key}\r\n'
            f'Sec-WebSocket-Version: 13\r\n\r\n'
        )
        self.sock.sendall(req.encode('ascii'))
        buf = b''
        while b'\r\n\r\n' not in buf:
            chunk = self.sock.recv(4096)
            if not chunk:
                raise CarBagError('rosbridge 握手中断')
            buf += chunk
        header, self.buf = buf.split(b'\r\n\r\n', 1)
        if b'101' not in header.split(b'\r\n', 1)[0]:
            raise CarBagError('rosbridge 握手失败')

    def send(self, text):
        payload = text.encode('utf-8')
        mask = os.urandom(4)
        hdr = bytearray([0x81])
        length = len(payload)
        if length < 126:
            hdr.append(0x80 | length)
        elif length < 65536:
            hdr.append(0x80 | 126)
            hdr.extend(struct.pack('!H', length))
        else:
            hdr.append(0x80 | 127)
            hdr.extend(struct.pack('!Q', length))
        hdr.extend(mask)
        masked = bytes(b ^ mask[i & 3] for i, b in enumerate(payload))
        self.sock.sendall(bytes(hdr) + masked)

    def _recv_exact(self, n):
        while len(self.buf) < n:
            chunk = self.sock.recv(65536)
            if not chunk:
                raise EOFError('rosbridge 连接已关闭')
            self.buf += chunk
        out, self.buf = self.buf[:n], self.buf[n:]
        return out

    def recv(self):
        while True:
            hdr = self._recv_exact(2)
            opcode = hdr[0] & 0x0F
            length = hdr[1] & 0x7F
            if length == 126:
                length = struct.unpack('!H', self._recv_exact(2))[0]
            elif length == 127:
                length = struct.unpack('!Q', self._recv_exact(8))[0]
            data = self._recv_exact(length)
            if opcode == 1:
                return data.decode('utf-8')
            if opcode == 8:
                raise EOFError('rosbridge 主动关闭连接')
            if opcode == 9:
                # Pong
                self.sock.sendall(b'\x8a\x80\x00\x00\x00\x00')

    def close(self):
        try:
            self.sock.close()
        except OSError:
            pass


class RobotSshClient:
    """Short-lived rosbridge /robot_ssh RPC caller."""

    def __init__(self, endpoint, timeout=15.0):
        self.host, self.port = parse_car_endpoint(endpoint)
        self.url = f'ws://{self.host}:{self.port}'
        self.timeout = float(timeout)

    def _open(self, timeout):
        try:
            import websocket
            return websocket.create_connection(self.url, timeout=timeout)
        except ImportError:
            return _StdlibWebSocket(self.host, self.port, timeout=timeout)

    def run(self, instruction, timeout=None):
        eff_timeout = self.timeout if timeout is None else float(timeout)
        call_id = 'car-bag-' + secrets.token_hex(4)
        ws = None
        try:
            ws = self._open(eff_timeout)
            ws.send(json.dumps({
                'op': 'call_service',
                'id': call_id,
                'service': '/robot_ssh',
                'args': {'instruction': instruction},
            }))
            deadline = time.monotonic() + eff_timeout
            while time.monotonic() < deadline:
                pkt = json.loads(ws.recv())
                if pkt.get('op') == 'service_response' and pkt.get('id') == call_id:
                    if not pkt.get('result'):
                        raise CarBagError('/robot_ssh 调用失败：%s' % (pkt.get('values'),))
                    vals = pkt.get('values') or {}
                    return int(vals.get('status', -1)), str(vals.get('data', ''))
            raise CarBagError('/robot_ssh 调用超时（%.1f s）' % eff_timeout)
        except CarBagError:
            raise
        except Exception as exc:
            raise CarBagError('小车 /robot_ssh 通信异常：%s' % exc) from exc
        finally:
            if ws is not None:
                try:
                    ws.close()
                except Exception:
                    pass


def _parse_kv(output):
    result = {}
    for line in output.splitlines():
        if '=' in line:
            key, value = line.split('=', 1)
            key = key.strip()
            if key.isupper() or key.startswith('CAR_BAG_'):
                result[key] = value.strip()
    return result


def _find_rosbag_bin():
    for candidate in (shutil.which('rosbag'), '/opt/ros/noetic/bin/rosbag', '/opt/ros/melodic/bin/rosbag'):
        if candidate and os.path.isfile(candidate) and os.access(candidate, os.X_OK):
            return candidate
    return None


def verify_local_bag(path):
    rosbag_bin = _find_rosbag_bin()
    if not rosbag_bin:
        return None
    proc = subprocess.run([rosbag_bin, 'info', str(path)], capture_output=True, text=True, timeout=20)
    if proc.returncode != 0:
        detail = (proc.stderr or proc.stdout).strip().splitlines()[-1:]
        raise CarBagError('本地 rosbag info 校验失败：%s' % (detail[0] if detail else proc.returncode))
    return proc.stdout


def download_file_verified(url, dest_part, expected_size, expected_sha256, timeout=30.0):
    dest_part = Path(dest_part)
    dest_part.parent.mkdir(parents=True, exist_ok=True)
    digest = hashlib.sha256()
    received = 0
    try:
        with urlopen(url, timeout=timeout) as resp, dest_part.open('wb') as out:
            while True:
                chunk = resp.read(65536)
                if not chunk:
                    break
                out.write(chunk)
                digest.update(chunk)
                received += len(chunk)
            out.flush()
            os.fsync(out.fileno())
    except Exception as exc:
        dest_part.unlink(missing_ok=True)
        raise CarBagError('下载小车 bag 失败：%s' % exc) from exc
    actual_sha = digest.hexdigest()
    if received != expected_size:
        dest_part.unlink(missing_ok=True)
        raise CarBagError('小车 bag 字节数不匹配：预期 %d，实收 %d' % (expected_size, received))
    if expected_sha256 and actual_sha != expected_sha256:
        dest_part.unlink(missing_ok=True)
        raise CarBagError('小车 bag SHA-256 校验失败（预期 %s，实测 %s）' % (expected_sha256[:12], actual_sha[:12]))
    return received, actual_sha


class CarBagRecorder:
    """Orchestrate native M65 rosbag recording, graceful stop, HTTP pull and cleanup."""

    def __init__(self, endpoint, ssh_client=None, topics=DEFAULT_TOPICS,
                 duration_s=DEFAULT_DURATION_S, remote_base=REMOTE_BASE_DIR,
                 bag_name=DEFAULT_BAG_NAME, min_free_mb=MIN_FREE_MB,
                 http_ttl_s=HTTP_TTL_S, verify_bag_fn=verify_local_bag,
                 download_fn=download_file_verified, clock_probe=None):
        self.endpoint = endpoint
        self.host, self.port = parse_car_endpoint(endpoint)
        self.ssh = ssh_client or RobotSshClient(endpoint)
        self.topics = tuple(topics)
        self.duration_s = int(duration_s)
        self.remote_base = remote_base.rstrip('/')
        self.bag_name = bag_name
        self.min_free_mb = int(min_free_mb)
        self.http_ttl_s = int(http_ttl_s)
        self.verify_bag_fn = verify_bag_fn
        self.download_fn = download_fn
        self.clock_probe = clock_probe or (lambda: _measure_clock(self.endpoint))

    def _event_clock(self, prefix, car_wall, board_received):
        # The event occurs on the car. Use an independent probe to translate it.
        # Losing timing metadata must never strand an active recorder or its bag.
        try:
            probe = self.clock_probe()
            offset = probe['offset_s']
            error = None
        except Exception as exc:
            probe, offset, error = None, None, str(exc)
        return {
            prefix + '_car_wall_s': car_wall,
            prefix + '_board_wall_s': car_wall + offset if offset is not None else board_received,
            prefix + '_board_time_source': 'car_event_plus_offset' if probe else 'board_receipt',
            prefix + '_clock_offset_s': offset,
            prefix + '_clock_probe': probe,
            prefix + '_clock_error': error,
        }

    def cleanup_stale(self):
        base_q = shlex.quote(self.remote_base)
        cmd = f"""
set -u
BASE={base_q}
stopped=0
for p in /proc/[0-9]*; do
  pid=${{p#/proc/}}
  cmd=$(tr '\\0' ' ' < "$p/cmdline" 2>/dev/null || true)
  case "$cmd" in
    *rosbag*"$BASE/"*|*"$BASE/"*rosbag*)
      kill -INT "$pid" 2>/dev/null && stopped=$((stopped+1))
      ;;
    *"$BASE/"*serve.py*)
      kill -TERM "$pid" 2>/dev/null || true
      ;;
  esac
done
if [ "$stopped" -gt 0 ]; then
  for _ in $(seq 25); do
    alive=0
    for p in /proc/[0-9]*; do
      cmd=$(tr '\\0' ' ' < "$p/cmdline" 2>/dev/null || true)
      case "$cmd" in *rosbag*"$BASE/"*|*"$BASE/"*rosbag*) alive=1 ;; esac
    done
    [ "$alive" -eq 0 ] && break
    sleep 0.2
  done
fi
echo "CAR_BAG_STALE_STOPPED=$stopped"
"""
        _, out = self.ssh.run(cmd, timeout=12.0)
        return int(_parse_kv(out).get('CAR_BAG_STALE_STOPPED', '0'))

    def start(self, state_path, out_dir=None, session_id=None):
        session_id = validate_session_id(session_id or make_session_id())
        remote_dir = f'{self.remote_base}/{session_id}'
        remote_bag = f'{remote_dir}/{self.bag_name}'
        pidfile = f'{remote_dir}/rosbag.pid'
        logfile = f'{remote_dir}/record.log'
        topics_q = ' '.join(shlex.quote(t) for t in self.topics)

        stale_stopped = self.cleanup_stale()
        cmd = f"""
set -u
BASE={shlex.quote(self.remote_base)}
DIR={shlex.quote(remote_dir)}
BAG={shlex.quote(remote_bag)}
PIDF={shlex.quote(pidfile)}
LOGF={shlex.quote(logfile)}
mkdir -p "$DIR" || {{ echo "CAR_BAG_ERR=mkdir_failed"; exit 1; }}
AVAIL_MB=$(df -Pm "$DIR" | awk 'NR==2{{print $4}}')
echo "CAR_BAG_AVAIL_MB=$AVAIL_MB"
if [ -z "$AVAIL_MB" ] || [ "$AVAIL_MB" -lt {self.min_free_mb} ]; then
  echo "CAR_BAG_ERR=low_disk"
  exit 1
fi
setsid -- bash -c '
  pf="$1"; shift; args=("$@")
  s=$(cat /proc/$$/stat); s=${{s##*)}}; set -- $s
  printf "%s %s\\n" "$$" "${{20}}" > "$pf"
  exec rosbag record --lz4 --duration={self.duration_s} -O "${{args[@]}}"
' _ "$PIDF" "$BAG" {topics_q} </dev/null >"$LOGF" 2>&1 &
pid=""; st=""
for _ in $(seq 50); do
  if [ -s "$PIDF" ]; then
    read -r pid st < "$PIDF"
    if [ -n "$pid" ] && kill -0 "$pid" 2>/dev/null; then
      if [ -f "$BAG.active" ] || [ -f "$BAG" ]; then
        echo "CAR_BAG_PID=$pid"
        echo "CAR_BAG_STARTTIME=$st"
        echo "CAR_BAG_CAR_WALL=$(date +%s.%N)"
        echo "CAR_BAG_READY=1"
        exit 0
      fi
    else
      break
    fi
  fi
  sleep 0.1
done
echo "CAR_BAG_READY=0"
echo "CAR_BAG_PID=$pid"
tail -n 15 "$LOGF" 2>/dev/null || true
exit 1
"""
        _, out = self.ssh.run(cmd, timeout=15.0)
        t_after = time.time()
        kv = _parse_kv(out)
        if kv.get('CAR_BAG_ERR') == 'low_disk':
            raise CarBagError('小车磁盘空间不足：%s MB（要求 >= %d MB）' % (kv.get('CAR_BAG_AVAIL_MB', '?'), self.min_free_mb))
        if kv.get('CAR_BAG_READY') != '1' or not kv.get('CAR_BAG_PID') or not kv.get('CAR_BAG_STARTTIME'):
            tail = ' | '.join(line.strip() for line in out.splitlines()[-5:] if line.strip())
            raise CarBagError('小车 rosbag 启动未就绪：%s' % (tail or '无输出'))

        car_wall = float(kv['CAR_BAG_CAR_WALL'])
        state = {
            'session_id': session_id,
            'endpoint': self.endpoint,
            'car_host': self.host,
            'remote_dir': remote_dir,
            'remote_bag': remote_bag,
            'bag_name': self.bag_name,
            'pid': int(kv['CAR_BAG_PID']),
            'starttime': kv['CAR_BAG_STARTTIME'],
            'topics': list(self.topics),
            'compression': 'lz4',
            'duration_limit_s': self.duration_s,
            'avail_mb_at_start': int(kv.get('CAR_BAG_AVAIL_MB', '0')),
            'stale_stopped': stale_stopped,
            **self._event_clock('start', car_wall, t_after),
            'out_dir': str(out_dir) if out_dir else None,
        }
        write_json_atomic(state_path, state)
        return state

    def _stop_remote_recorder(self, state):
        remote_dir = state['remote_dir']
        remote_bag = state['remote_bag']
        pid = int(state['pid'])
        starttime = str(state['starttime'])
        cmd = f"""
set -u
PID={pid}
EXPECTED_ST={shlex.quote(starttime)}
BAG={shlex.quote(remote_bag)}
match_proc() {{
  kill -0 "$PID" 2>/dev/null || return 1
  local s
  s=$(cat "/proc/$PID/stat" 2>/dev/null) || return 1
  s=${{s##*)}}; set -- $s
  [ "${{20:-}}" = "$EXPECTED_ST" ]
}}
sent_int=0
if match_proc; then
  kill -INT "$PID" 2>/dev/null || true
  sent_int=1
  for i in $(seq 75); do
    if ! match_proc && [ ! -f "$BAG.active" ]; then
      break
    fi
    if [ "$i" -eq 50 ] && match_proc; then
      kill -INT "$PID" 2>/dev/null || true
    fi
    sleep 0.2
  done
fi
echo "CAR_BAG_SENT_INT=$sent_int"
echo "CAR_BAG_END_CAR_WALL=$(date +%s.%N)"
if match_proc; then
  echo "CAR_BAG_STILL_RUNNING=1"
  exit 1
fi
if [ -f "$BAG.active" ]; then
  echo "CAR_BAG_ACTIVE_LEFT=1"
  exit 1
fi
if [ ! -f "$BAG" ]; then
  echo "CAR_BAG_MISSING=1"
  ls -la {shlex.quote(remote_dir)} 2>/dev/null || true
  exit 1
fi
SIZE=$(stat -c %s "$BAG")
SHA=$(sha256sum "$BAG" | awk '{{print $1}}')
echo "CAR_BAG_SIZE=$SIZE"
echo "CAR_BAG_SHA256=$SHA"
echo "CAR_BAG_STOPPED=1"
"""
        _, out = self.ssh.run(cmd, timeout=25.0)
        t_after = time.time()
        kv = _parse_kv(out)
        if kv.get('CAR_BAG_STILL_RUNNING') == '1':
            raise CarBagError('小车 rosbag 15 s 内未响应 SIGINT 退出（pid %d）' % pid)
        if kv.get('CAR_BAG_ACTIVE_LEFT') == '1':
            raise CarBagError('小车录包仍停留在 .bag.active，索引未封口')
        if kv.get('CAR_BAG_STOPPED') != '1' or 'CAR_BAG_SIZE' not in kv or 'CAR_BAG_SHA256' not in kv:
            raise CarBagError('小车录包文件缺失或元数据读取失败：%s' % out.strip()[:240])
        car_wall = float(kv['CAR_BAG_END_CAR_WALL'])
        return {
            'size_bytes': int(kv['CAR_BAG_SIZE']),
            'sha256': kv['CAR_BAG_SHA256'],
            **self._event_clock('end', car_wall, t_after),
        }

    def _start_remote_http(self, state, token):
        remote_dir = state['remote_dir']
        remote_bag = state['remote_bag']
        serve_py = f'{remote_dir}/serve.py'
        port_file = f'{remote_dir}/http.port'
        pid_file = f'{remote_dir}/http.pid'
        log_file = f'{remote_dir}/http.log'
        encoded = base64.b64encode(_REMOTE_HTTP_SERVER_PY.encode('utf-8')).decode('ascii')
        cmd = f"""
set -u
DIR={shlex.quote(remote_dir)}
SERVE={shlex.quote(serve_py)}
PORTF={shlex.quote(port_file)}
PIDF={shlex.quote(pid_file)}
LOGF={shlex.quote(log_file)}
BAG={shlex.quote(remote_bag)}
rm -f "$PORTF" "$PIDF"
printf '%s' {shlex.quote(encoded)} | base64 -d > "$SERVE" || exit 1
setsid -- bash -c '
  pf="$1"; shift; args=("$@")
  s=$(cat /proc/$$/stat); s=${{s##*)}}; set -- $s
  printf "%s %s\\n" "$$" "${{20}}" > "$pf"
  exec python3 -u "${{args[@]}}"
' _ "$PIDF" "$SERVE" "$BAG" {shlex.quote(token)} "$PORTF" {self.http_ttl_s} </dev/null >"$LOGF" 2>&1 &
for _ in $(seq 50); do
  if [ -s "$PORTF" ] && [ -s "$PIDF" ]; then
    read -r hpid hst < "$PIDF"
    port=$(cat "$PORTF")
    echo "CAR_BAG_HTTP_PID=$hpid"
    echo "CAR_BAG_HTTP_STARTTIME=$hst"
    echo "CAR_BAG_HTTP_PORT=$port"
    exit 0
  fi
  sleep 0.1
done
tail -n 10 "$LOGF" 2>/dev/null || true
exit 1
"""
        _, out = self.ssh.run(cmd, timeout=12.0)
        kv = _parse_kv(out)
        if not kv.get('CAR_BAG_HTTP_PORT') or not kv.get('CAR_BAG_HTTP_PID'):
            raise CarBagError('小车临时 HTTP 服务启动失败：%s' % out.strip()[:240])
        return int(kv['CAR_BAG_HTTP_PORT']), int(kv['CAR_BAG_HTTP_PID']), kv.get('CAR_BAG_HTTP_STARTTIME', '')

    def _stop_remote_http(self, http_pid, http_starttime):
        if not http_pid:
            return
        cmd = f"""
PID={int(http_pid)}
EXPECTED_ST={shlex.quote(str(http_starttime))}
if kill -0 "$PID" 2>/dev/null; then
  s=$(cat "/proc/$PID/stat" 2>/dev/null || true)
  s=${{s##*)}}; set -- $s
  if [ "${{20:-}}" = "$EXPECTED_ST" ]; then
    kill -TERM "$PID" 2>/dev/null || true
  fi
fi
echo "CAR_BAG_HTTP_STOPPED=1"
"""
        try:
            self.ssh.run(cmd, timeout=6.0)
        except Exception:
            pass

    def _remove_remote_dir(self, remote_dir):
        prefix = self.remote_base + '/'
        if not remote_dir.startswith(prefix) or '..' in Path(remote_dir).parts:
            raise CarBagError('拒绝删除越界远端路径：%r' % remote_dir)
        cmd = f'rm -rf -- {shlex.quote(remote_dir)} && echo "CAR_BAG_CLEANED=1"'
        _, out = self.ssh.run(cmd, timeout=8.0)
        return _parse_kv(out).get('CAR_BAG_CLEANED') == '1'

    def stop(self, state_path, out_dir=None, keep_remote=False, meta_name=DEFAULT_META_NAME):
        state_path = Path(state_path)
        if not state_path.is_file():
            raise CarBagError('找不到小车录包状态文件：%s' % state_path)
        state = json.loads(state_path.read_text(encoding='utf-8'))
        completed_stop = state.pop('completed_stop', None)
        target_dir = Path(out_dir or state.get('out_dir') or '.')
        target_dir.mkdir(parents=True, exist_ok=True)
        bag_name = state.get('bag_name') or self.bag_name
        final_bag = target_dir / bag_name
        part_bag = target_dir / ('.' + bag_name + '.part.bag')
        meta_path = target_dir / meta_name

        meta = {
            **state,
            'local_bag': str(final_bag),
            'pulled': False,
            'remote_cleaned': False,
            'remote_bag_preserved': state['remote_bag'],
            'error': None,
        }
        http_pid = None
        http_st = ''
        try:
            stop_info = completed_stop
            if stop_info is None:
                stop_info = self._stop_remote_recorder(state)
                # Download retries reuse the original event time, digest and clock probe.
                write_json_atomic(state_path, dict(state, completed_stop=stop_info))
            meta.update(stop_info)
            meta['duration_s'] = stop_info['end_board_wall_s'] - state['start_board_wall_s']
            start_probe = state.get('start_clock_probe')
            end_probe = stop_info.get('end_clock_probe')
            meta['clock_offset_s'] = None
            if start_probe and end_probe:
                change = abs(start_probe['offset_s'] - end_probe['offset_s'])
                # Allow 100 ppm relative drift plus the uncertainty of both probes.
                limit = (max(0., meta['duration_s']) * 1e-4 + start_probe['uncertainty_s']
                         + end_probe['uncertainty_s'])
                if change <= limit:
                    meta['clock_offset_s'] = (start_probe['offset_s'] + end_probe['offset_s']) / 2
                else:
                    meta['clock_warning'] = '起止钟差不一致，分段复核时间基准'
            else:
                meta['clock_warning'] = '缺少独立起止探针或为旧版状态，整包钟差未知'

            token = secrets.token_hex(16)
            http_port, http_pid, http_st = self._start_remote_http(state, token)
            url = f'http://{state["car_host"]}:{http_port}/{token}/{bag_name}'
            self.download_fn(url, part_bag, stop_info['size_bytes'], stop_info['sha256'])
            if self.verify_bag_fn is not None:
                self.verify_bag_fn(part_bag)
            part_bag.replace(final_bag)
            meta['pulled'] = True
            meta['remote_bag_preserved'] = None
        except Exception as exc:
            part_bag.unlink(missing_ok=True)
            meta['error'] = str(exc)
            write_json_atomic(meta_path, meta)
            raise
        finally:
            self._stop_remote_http(http_pid, http_st)

        if not keep_remote:
            try:
                if self._remove_remote_dir(state['remote_dir']):
                    meta['remote_cleaned'] = True
            except Exception as exc:
                meta['cleanup_warning'] = str(exc)
        write_json_atomic(meta_path, meta)
        state_path.unlink(missing_ok=True)
        return meta


def _master_online():
    uri = urlparse(os.environ.get('ROS_MASTER_URI', 'http://127.0.0.1:11311'))
    try:
        with socket.create_connection((uri.hostname or '127.0.0.1', uri.port or 11311), timeout=0.3):
            return True
    except OSError:
        return False


class CarBagWatcher:
    """Follow /rc_record/bag_path, /rc_record/status and optional /rc_record/session."""

    def __init__(self, endpoint, bag_dir=None, prefix=None, state_dir=None, recorder_factory=None,
                 log_fn=None, duration_s=DEFAULT_DURATION_S, dynamic_session=False):
        self.endpoint = endpoint
        self.dynamic_session = bool(dynamic_session)
        self.bag_dir = Path(bag_dir).resolve() if bag_dir else None
        self.prefix = prefix
        self.pattern = self._compile_pattern(prefix) if prefix else None
        self.pending_session = None
        self.state_dir = Path(state_dir).resolve() if state_dir else (self.bag_dir or Path('/tmp'))
        self.duration_s = int(duration_s)
        self.recorder_factory = recorder_factory or (
            lambda bag_name: CarBagRecorder(self.endpoint, bag_name=bag_name, duration_s=self.duration_s)
        )
        self._log_fn = log_fn or (
            lambda msg: print('[%s] [car_bag] %s' % (time.strftime('%H:%M:%S'), msg), flush=True)
        )
        self.events = queue.Queue()
        self.stop_event = threading.Event()
        self.active = None
        self.seen = set()
        self.completed = []
        self.errors = []
        self.finished = False

    @staticmethod
    def _compile_pattern(prefix):
        return re.compile(re.escape(prefix) + r'_(\d{6,})\.bag\Z')

    def _set_session_now(self, bag_dir, prefix):
        new_dir = Path(bag_dir).resolve()
        if new_dir == self.bag_dir and prefix == self.prefix:
            return
        self.bag_dir = new_dir
        self.prefix = prefix
        self.pattern = self._compile_pattern(prefix)
        self.log('CH6 小车录包会话已切换：dir=%s prefix=%s' % (self.bag_dir, self.prefix))

    def _apply_pending_session(self):
        if self.active is not None or self.pending_session is None:
            return
        bag_dir, prefix = self.pending_session
        self.pending_session = None
        self._set_session_now(bag_dir, prefix)

    def on_session(self, text):
        if not self.dynamic_session:
            return
        try:
            data = json.loads(str(text or ''))
        except (ValueError, TypeError):
            return
        bag_dir = str(data.get('bag_dir') or '').strip()
        prefix = str(data.get('bag_prefix') or '').strip()
        if not bag_dir or not prefix:
            return
        if self.active is None:
            self.pending_session = None
            self._set_session_now(bag_dir, prefix)
        elif Path(bag_dir).resolve() != self.active['bag_dir'] or prefix != self.active['prefix']:
            self.pending_session = (bag_dir, prefix)

    def log(self, message):
        self._log_fn(message)

    def error(self, message):
        self.errors.append(message)
        self._log_fn('[WARN] ' + message)

    @staticmethod
    def _match_session(source, bag_dir, pattern):
        if not source or bag_dir is None or pattern is None:
            return None
        path = Path(source)
        match = pattern.fullmatch(path.name)
        if not match or path.parent.resolve() != bag_dir:
            return None
        seq = match.group(1)
        return f'car_m65_{seq}.bag', f'car_m65_{seq}_meta.json', seq, bag_dir

    def pair_names(self, source):
        matched = self._match_session(source, self.bag_dir, self.pattern)
        if matched is not None:
            return matched[:3]
        return None

    def _resolve_open_session(self, source):
        matched = self._match_session(source, self.bag_dir, self.pattern)
        if matched is not None:
            return matched[0], matched[1], matched[2], self.bag_dir, self.prefix
        if self.dynamic_session and self.pending_session is not None:
            p_dir = Path(self.pending_session[0]).resolve()
            p_prefix = self.pending_session[1]
            matched = self._match_session(source, p_dir, self._compile_pattern(p_prefix))
            if matched is not None:
                return matched[0], matched[1], matched[2], p_dir, p_prefix
        return None

    def _open(self, source):
        resolved = self._resolve_open_session(source)
        if resolved is None or source in self.seen:
            return
        self.seen.add(source)
        if self.active is not None:
            self._close_active()
        bag_name, meta_name, seq, target_dir, target_prefix = resolved
        if self.dynamic_session and (target_dir != self.bag_dir or target_prefix != self.prefix):
            self.pending_session = None
            self._set_session_now(target_dir, target_prefix)
        final_path = target_dir / bag_name
        if final_path.exists():
            self.error('拒绝覆盖已有小车包：%s' % final_path)
            return
        state_dir = self.state_dir if self.state_dir is not None else target_dir
        state_dir.mkdir(parents=True, exist_ok=True)
        state_tag = hashlib.sha1(str(target_dir).encode('utf-8')).hexdigest()[:8] if self.dynamic_session else ''
        state_file = f'.car_bag_{state_tag}_{seq}.state.json' if state_tag else f'.car_bag_{seq}.state.json'
        state_path = state_dir / state_file
        rec = self.recorder_factory(bag_name)
        try:
            state = rec.start(state_path, out_dir=target_dir)
        except Exception as exc:
            state_path.unlink(missing_ok=True)
            self.error('CH6 开触发小车录包失败（%s）：%s' % (bag_name, exc))
            return
        self.active = {
            'source': source,
            'bag_dir': target_dir,
            'prefix': target_prefix,
            'bag_name': bag_name,
            'meta_name': meta_name,
            'seq': seq,
            'state_path': state_path,
            'recorder': rec,
            'status_count': None,
        }
        self.log(
            'CH6 开：小车本机录包已启动 %s（目录 %s，M65 %s，pid %d，时钟差 %s）'
            % (bag_name, target_dir, state['car_host'], state['pid'], format_clock_offset(state['start_clock_offset_s']))
        )

    def _close_active(self):
        if self.active is None:
            return
        sess = self.active
        self.active = None
        try:
            meta = sess['recorder'].stop(sess['state_path'], out_dir=sess['bag_dir'], meta_name=sess['meta_name'])
            size_mb = meta['size_bytes'] / (1024 * 1024)
            clean_note = '已清理车端临时包' if meta['remote_cleaned'] else '车端临时包未清理'
            self.completed.append(meta)
            self.log(
                'CH6 关：小车录包已回传 %s（%.2f MB，%.1f s，SHA-256 校验通过，%s）'
                % (meta['local_bag'], size_mb, meta['duration_s'], clean_note)
            )
        except Exception as exc:
            self.error('CH6 关收尾小车录包失败（%s）：%s' % (sess['bag_name'], exc))
        finally:
            self._apply_pending_session()

    def on_path(self, text):
        action, _, source = str(text or '').partition(' ')
        if action == 'OPEN':
            if self._resolve_open_session(source) is None:
                return
            self._open(source)
        elif action in ('CLOSED', 'CLOSE_FAILED'):
            if self.active is not None and self.active['source'] == source:
                self._close_active()
                self.seen.add(source)
            elif self.pair_names(source) is not None:
                self.seen.add(source)

    def on_status(self, text):
        match = re.fullmatch(
            r'state=(REC|IDLE) bags=(\d+) last=(.*?) rc_valid=(True|False) healthy=(True|False)',
            str(text or ''),
        )
        if not match:
            return
        state, count, source, _, healthy = match.groups()
        if healthy == 'False':
            if self.active is not None:
                self.error('CH6 录包节点报告故障，收尾当前小车录包')
                self._close_active()
        elif state == 'REC':
            self.on_path('OPEN ' + source)
            if self.active is not None and self.active['source'] == source:
                self.active['status_count'] = int(count)
        elif (self.active is not None and self.active['status_count'] is not None
              and int(count) >= self.active['status_count']):
            self._close_active()

    def drain(self):
        for _ in range(100):
            try:
                kind, text = self.events.get_nowait()
            except queue.Empty:
                break
            if kind == 'session':
                self.on_session(text)
            elif kind == 'path':
                self.on_path(text)
            else:
                self.on_status(text)

    def finish(self):
        if self.finished:
            return
        self.finished = True
        self.drain()
        self._close_active()
        self.log('CH6 小车录包监听已退出（完成 %d 段，%d 条告警）' % (len(self.completed), len(self.errors)))


def watch_ch6(endpoint, bag_dir=None, prefix=None, state_dir=None, ready_file=None,
              duration_s=DEFAULT_DURATION_S, dynamic_session=False):
    watcher = CarBagWatcher(
        endpoint, bag_dir, prefix, state_dir=state_dir, duration_s=duration_s,
        dynamic_session=dynamic_session,
    )
    signal.signal(signal.SIGINT, lambda *_: watcher.stop_event.set())
    signal.signal(signal.SIGTERM, lambda *_: watcher.stop_event.set())
    signal.signal(signal.SIGHUP, lambda *_: watcher.stop_event.set())

    try:
        stale = CarBagRecorder(endpoint).cleanup_stale()
        if stale:
            watcher.log('启动前已清理小车端残留录包进程：%d' % stale)
    except Exception as exc:
        watcher.error('启动前清理小车端残留进程失败（待 CH6 开启时重试）：%s' % exc)

    try:
        while not watcher.stop_event.is_set() and not _master_online():
            watcher.stop_event.wait(0.2)
        if watcher.stop_event.is_set():
            return 0
        import rospy
        from std_msgs.msg import String
        rospy.init_node('car_bag_ch6_watcher', anonymous=True, disable_signals=True)
        session_sub = None
        if dynamic_session:
            session_sub = rospy.Subscriber(
                '/rc_record/session', String,
                lambda msg: watcher.events.put(('session', msg.data)),
                queue_size=20, tcp_nodelay=True,
            )
        path_sub = rospy.Subscriber(
            '/rc_record/bag_path', String,
            lambda msg: watcher.events.put(('path', msg.data)),
            queue_size=100, tcp_nodelay=True,
        )
        status_sub = rospy.Subscriber(
            '/rc_record/status', String,
            lambda msg: watcher.events.put(('status', msg.data)),
            queue_size=100, tcp_nodelay=True,
        )
        if ready_file:
            Path(ready_file).write_text('ready\n', encoding='utf-8')
        if dynamic_session:
            watcher.log('CH6 小车本机录包待命（目标 %s，跟随 /rc_record/session 动态切换会话）' % endpoint)
        else:
            watcher.log('CH6 小车本机录包待命（目标 %s，配对 %s_NNNNNN.bag -> car_m65_NNNNNN.bag）' % (endpoint, prefix))
        while not watcher.stop_event.is_set() and not rospy.is_shutdown():
            watcher.drain()
            watcher.stop_event.wait(0.1)
        if session_sub is not None:
            session_sub.unregister()
        path_sub.unregister()
        status_sub.unregister()
    except Exception as exc:
        watcher.error('CH6 小车录包监听异常：%s' % exc)
    finally:
        watcher.finish()
    return 0


def _resolve_endpoint(cli_car=None):
    if cli_car:
        return cli_car
    scripts_dir = Path(__file__).resolve().parents[1]
    if str(scripts_dir) not in sys.path:
        sys.path.insert(0, str(scripts_dir))
    from tether_car_session import resolve_car_endpoint
    return resolve_car_endpoint()


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest='cmd', required=True)

    p_start = sub.add_parser('start', help='在 M65 小车端启动原生 rosbag 录包')
    p_start.add_argument('--car', default=None, help='小车 rosbridge 地址 host[:port]')
    p_start.add_argument('--state', required=True, type=Path, help='板端会话状态 JSON 路径')
    p_start.add_argument('--out', type=Path, default=None, help='收尾回传目标目录')
    p_start.add_argument('--session-id', default=None)
    p_start.add_argument('--bag-name', default=DEFAULT_BAG_NAME)
    p_start.add_argument('--duration', type=int, default=DEFAULT_DURATION_S)

    p_stop = sub.add_parser('stop', help='停止小车录包，流式拉回并校验，通过后清理车端临时文件')
    p_stop.add_argument('--car', default=None, help='可选覆盖小车地址（默认取状态文件）')
    p_stop.add_argument('--state', required=True, type=Path, help='板端会话状态 JSON 路径')
    p_stop.add_argument('--out', type=Path, default=None, help='拉回目标目录（默认取状态文件）')
    p_stop.add_argument('--keep-remote', action='store_true', help='校验通过后仍保留车端源文件')

    p_clean = sub.add_parser('cleanup-stale', help='清理小车端残留的旧录包进程')
    p_clean.add_argument('--car', default=None)

    p_watch = sub.add_parser('watch', help='监听板端 Channel 6 录包事件，同步启停并回传 M65 小车录包')
    p_watch.add_argument('--car', default=None, help='小车 rosbridge 地址 host[:port]')
    p_watch.add_argument('--bag-dir', type=Path, default=None, help='板端本次任务目录（静态模式必填）')
    p_watch.add_argument('--prefix', default=None, help='板端 bag 前缀（静态模式必填）')
    p_watch.add_argument('--dynamic-session', action='store_true', help='跟随 /rc_record/session 动态切换录包目录与前缀')
    p_watch.add_argument('--state-dir', type=Path, default=None, help='临时状态文件目录（默认 RUN_DIR 或 bag-dir）')
    p_watch.add_argument('--ready-file', type=Path, default=None, help='就绪后创建的哨兵文件')
    p_watch.add_argument('--duration', type=int, default=DEFAULT_DURATION_S)

    args = parser.parse_args(argv)
    try:
        if args.cmd == 'watch':
            if not args.dynamic_session and (args.bag_dir is None or not args.prefix):
                parser.error('watch 非 --dynamic-session 模式必须同时提供 --bag-dir 和 --prefix')
            endpoint = _resolve_endpoint(args.car)
            return watch_ch6(
                endpoint,
                args.bag_dir,
                args.prefix,
                state_dir=args.state_dir,
                ready_file=args.ready_file,
                duration_s=args.duration,
                dynamic_session=args.dynamic_session,
            )
        if args.cmd == 'start':
            endpoint = _resolve_endpoint(args.car)
            rec = CarBagRecorder(endpoint, duration_s=args.duration, bag_name=args.bag_name)
            state = rec.start(args.state, out_dir=args.out, session_id=args.session_id)
            print(
                f'小车录包已启动（M65 {state["car_host"]}，pid {state["pid"]}，'
                f'剩余磁盘 {state["avail_mb_at_start"]} MB，时钟差 {format_clock_offset(state["start_clock_offset_s"])}）',
                flush=True,
            )
            return 0
        if args.cmd == 'stop':
            if not args.state.is_file():
                return 0
            saved = json.loads(args.state.read_text(encoding='utf-8'))
            endpoint = args.car or saved.get('endpoint') or _resolve_endpoint(None)
            rec = CarBagRecorder(endpoint, bag_name=saved.get('bag_name', DEFAULT_BAG_NAME))
            meta = rec.stop(args.state, out_dir=args.out, keep_remote=args.keep_remote)
            size_mb = meta['size_bytes'] / (1024 * 1024)
            clean_note = '已清理车端临时包' if meta['remote_cleaned'] else '车端临时包未清理'
            print(
                f'小车录包已回传：{meta["local_bag"]}（{size_mb:.2f} MB，{meta["duration_s"]:.1f} s，'
                f'SHA-256 校验通过，{clean_note}）',
                flush=True,
            )
            return 0
        endpoint = _resolve_endpoint(args.car)
        count = CarBagRecorder(endpoint).cleanup_stale()
        print(f'已停止小车端残留录包进程：{count}', flush=True)
        return 0
    except Exception as exc:
        print(f'小车录包异常：{exc}', file=sys.stderr, flush=True)
        return 1


if __name__ == '__main__':
    raise SystemExit(main())
