"""M65 rosbridge endpoint parsing and /robot_ssh transport. No ROS imports."""
import base64
import json
import os
import secrets
import socket
import struct
import time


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
