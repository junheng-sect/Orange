"""任务子进程只持有本趟专用的 Unix 报文端。空中单次发送，绝不等待回执。"""
import json
import select
import socket
import time


def send_packet(channel, data):
    encoded = json.dumps(data, separators=(',', ':'), allow_nan=False).encode()
    if channel.send(encoded, socket.MSG_DONTWAIT) != len(encoded):
        raise OSError('拍照报文未完整提交')


def read_packet(channel):
    raw = channel.recv(8192)
    if not raw:
        raise EOFError('拍照进程已退出')
    return json.loads(raw)


class PhotoTrigger:
    def __init__(self, fd):
        self.channel = socket.socket(fileno=fd)
        self.channel.setblocking(False)

    def close(self):
        self.channel.close()

    def point(self, index, name, start_ns, deadline_mono):
        try:
            send_packet(self.channel, [index, name, start_ns, deadline_mono])
        except (OSError, ValueError) as exc:
            return f'本点拍照请求未送达，继续巡检（{exc}）'

    def probe(self, check, seconds):
        """仅首次发车前使用。持续重查地面、停车和开包状态，不重试或复用预热帧。"""
        check()
        deadline = time.monotonic() + seconds
        nonce = time.time_ns()
        try:
            send_packet(self.channel, [0, '', nonce, deadline])
            while time.monotonic() < deadline:
                check()
                left = deadline-time.monotonic()
                if left > 0 and select.select([self.channel], [], [], min(.02, left))[0]:
                    key, error = read_packet(self.channel)
                    if key != nonce or error or time.monotonic() >= deadline:
                        raise RuntimeError(error or '拍照自检回执过期或不匹配')
                    check()
                    return
        except (OSError, EOFError, ValueError) as exc:
            raise RuntimeError(f'拍照自检通信失败，禁止发车（{exc}）') from exc
        raise RuntimeError(f'拍照自检 {seconds:g} 秒内未确认新帧与保存条件，禁止发车')
