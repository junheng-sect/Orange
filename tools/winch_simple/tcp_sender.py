"""一个发送线程只取最新值，短连接写出没有设备执行回执。"""
import os
import socket
import threading


def tcp_options(parser, cfg):
    parser.add_argument("--host", default=os.getenv("WINCH_HOST", cfg["host"]))
    parser.add_argument("--port", type=int, default=os.getenv("WINCH_PORT", cfg["port"]))


class Sender:
    def __init__(self, cfg, changed):
        self.cfg, self.changed = cfg, changed
        self.address = cfg["host"], cfg["port"]
        self.target, self.last_sent_duty = 0, -1
        self.stopping, self.wake = False, threading.Event()
        self.thread = threading.Thread(target=self._run)
        self.thread.start()

    @property
    def tcp_ok(self):
        return self.last_sent_duty >= 0

    def update(self, duty, paused=False):
        if type(duty) is not int or not 0 <= duty <= 500:
            raise ValueError("DUTY 必须是 0～500 的整数")
        target = None if paused else duty
        if target != self.target:
            self.target = target
            self.wake.set()

    def _write(self, zero):
        before = self.last_sent_duty
        try:
            with socket.create_connection(self.address, self.cfg["timeout_s"]) as conn:
                # 连接期间可能已经松手、断流或退出。
                duty = 0 if zero or self.stopping else (self.target or 0)
                conn.sendall(f"DUTY={duty}#".encode("ascii"))
                conn.shutdown(socket.SHUT_WR)
            self.last_sent_duty = duty
        except OSError:
            self.last_sent_duty = -1
        if before != self.last_sent_duty:
            self.changed.set()

    def _run(self):
        retry = False
        while not self.stopping:
            self.wake.clear()
            if self.stopping:
                break
            paused = self.target is None
            self._write(retry)
            if not self.tcp_ok:
                retry = True
                self.wake.wait(1 / self.cfg["status_hz"])
                continue
            if retry and self.target:
                retry = False
                continue
            retry = False
            # OFF 成功写零后静默，避免周期零值覆盖电脑直连点动。
            self.wake.wait(None if paused else self.cfg["resend_s"])
        self._write(True)

    def close(self):
        self.stopping = True
        self.wake.set()
        self.thread.join()
