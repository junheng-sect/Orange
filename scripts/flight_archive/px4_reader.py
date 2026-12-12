"""PX4 历史日志读取器。桌面 --usb 直连，SSH 在板端运行时默认使用 MAVROS。

参数为原 bag 起始 UNIX 纳秒的 JSON 数组。stdout 先给完整候选清单，
每个 file JSON 行后紧跟 size 字节，传输完成后由本机核验 TIMESYNC 配对。
"""
import contextlib
from datetime import datetime, timezone
import json
import re
import secrets
import shutil
import signal
import struct
import subprocess
import sys
import time
import zlib


NS = 1_000_000_000
WINDOW = 5 * NS
MAX_FILE = 256 * 1024 * 1024
HEARTBEAT_TIMEOUT = 3.5
RELAY = "udpout:127.0.0.1:14555"
LOG_DIR = "/fs/microsd/log"

# MAVFTP 只使用只读操作和本会话的关闭。避免通用客户端初始化时 ResetSessions。
HEADER = struct.Struct("<HBBBBBBI")
PAYLOAD = 251 - HEADER.size
TERMINATE, LIST, OPEN_RO, READ, CRC32, BURST = 1, 3, 4, 5, 14, 15
ACK, NACK = 128, 129
EOF, UNSUPPORTED, NOT_FOUND = b"\x06", b"\x07", b"\x0a"


class FileError(Exception):
    """单个日志有问题，允许继续读取清单中的其余候选。"""


class UsbUnavailable(Exception):
    """尚未与 USB 飞控建立会话，允许改走板端。"""


def usb_device():
    from serial.tools.list_ports import comports

    # 只考虑系统枚举出的 PX4 飞控，绝不遍历打开未知串口试探。
    ports = [p.device for p in comports() if p.vid is not None and
             ((p.vid, p.pid) == (0x3185, 0x0038) or (p.product or "").startswith("PX4 FMU"))]
    if not ports:
        raise UsbUnavailable("未检测到 USB 飞控")
    if len(ports) != 1:
        raise UsbUnavailable("检测到多个 USB 飞控端口")
    device = ports[0]
    # pySerial 的 exclusive 是协作锁，先检查没有加锁的串口客户端。
    probe = ["lsof", "-t", device] if sys.platform == "darwin" else ["fuser", "-s", device]
    if shutil.which(probe[0]):
        result = subprocess.run(probe, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, timeout=3)
        if result.returncode == 0:
            raise UsbUnavailable("USB 串口已被占用")
    return device


def emit(output, kind, **fields):
    output.write((json.dumps(dict(type=kind, **fields), ensure_ascii=False) + "\n").encode())
    output.flush()


def candidate_days(starts):
    if not isinstance(starts, list) or any(type(t) is not int or t <= 0 for t in starts):
        raise ValueError("需要 bag 起始 UNIX 纳秒整数数组")
    days = {}
    for start in sorted(set(starts)):
        # PX4 的文件名是 UTC 秒，实验 ID 是北京时间。午夜窗口可能覆盖两个日期。
        for edge in (start - WINDOW, start + WINDOW):
            day = datetime.fromtimestamp(edge // NS, timezone.utc).date().isoformat()
            days.setdefault(day, set()).add(start)
    return days


def discover(reader, days):
    rows = {}
    for day, starts in sorted(days.items()):
        directory = LOG_DIR + "/" + day
        for name, size in reader.files(directory):
            if not re.fullmatch(rb"(?:[01][0-9]|2[0-3])_[0-5][0-9]_[0-5][0-9]\.ulg", name):
                continue
            fname = name.decode("ascii")
            stamp = datetime.strptime(day + fname, "%Y-%m-%d%H_%M_%S.ulg")
            ts = int(stamp.replace(tzinfo=timezone.utc).timestamp()) * NS
            matched = sorted(s for s in starts if abs(s - ts) <= WINDOW)
            if matched:
                path = directory + "/" + fname
                if path in rows or size > 0xffffffff:
                    raise ValueError("飞控日志清单重复或长度异常：" + path)
                rows[path] = dict(path=path, size=size, start_ns=matched)
    return [rows[key] for key in sorted(rows)]


class Reader:
    def __init__(self, link, mode, output, relay=True):
        self.link = link
        self.mode = mode
        self.output = output
        self.relay = relay
        self.peer = None
        self.last_ping = float("-inf")
        self.last_heartbeat = None
        self.session = 0
        self.seq = secrets.randbits(16)
        self.deadline = time.monotonic() + 8

    def check(self):
        now = time.monotonic()
        if self.last_heartbeat is not None and now - self.last_heartbeat > HEARTBEAT_TIMEOUT:
            raise TimeoutError("飞控心跳已过期，停止读取")
        if now >= self.deadline:
            raise TimeoutError("等待飞控心跳超时" if not self.peer else "飞控日志读取超时")

    def receive(self, end):
        while time.monotonic() < end:
            self.check()
            now = time.monotonic()
            if self.relay and now - self.last_ping >= 1:
                # MAVROS quiet mode 只需 PING 保活，不能发地面站心跳。
                self.link.mav.ping_send(time.time_ns() // 1000, 0, 0, 0)
                self.last_ping = now
            msg = self.link.recv_match(type=["HEARTBEAT", "FILE_TRANSFER_PROTOCOL"],
                                       blocking=True, timeout=min(0.25, max(0, end - now)))
            self.check()
            if msg is None:
                continue
            source = msg.get_srcSystem(), msg.get_srcComponent()
            if self.peer and source != self.peer:
                continue
            if msg.get_type() == "HEARTBEAT":
                if (msg.autopilot != self.mode.MAV_AUTOPILOT_PX4 or
                        source[1] != self.mode.MAV_COMP_ID_AUTOPILOT1):
                    continue
                if msg.base_mode & self.mode.MAV_MODE_FLAG_SAFETY_ARMED:
                    raise RuntimeError("飞控已解锁，停止读取")
                self.last_heartbeat = time.monotonic()
                if not self.peer:
                    self.peer = source
                    return
            elif self.peer and (msg.target_system, msg.target_component) == (
                    self.link.source_system, self.link.source_component):
                return bytes(msg.payload)

    def connect(self):
        self.receive(self.deadline)
        if not self.peer:
            raise TimeoutError("等待飞控心跳超时")
        self.deadline = time.monotonic() + 120

    def send(self, opcode, offset=0, data=b"", length=0, retry=False):
        if opcode != TERMINATE:
            self.check()
        # 重发相同序号，PX4 可返回丢失的 Open 响应，避免重复申请会话。
        if not retry:
            self.seq = (self.seq + 2) % 65536
        header = HEADER.pack(self.seq, self.session, opcode, len(data) or length, 0, 0, 0, offset)
        self.link.mav.file_transfer_protocol_send(0, *self.peer, (header + data).ljust(251, b"\0"))

    def response(self, opcode, start, timeout):
        end = time.monotonic() + timeout
        while True:
            packet = self.receive(end)
            if packet is None:
                return None
            seq, session, reply, count, req, last, _, pos = HEADER.unpack_from(packet)
            if req != opcode or (opcode != OPEN_RO and session != self.session):
                continue
            # PX4 每个 burst 包的序号和偏移一起递增，允许丢包和乱序。
            delta = pos - start
            if delta < 0 or delta % PAYLOAD or (opcode != BURST and delta):
                continue
            if seq != (self.seq + 1 + delta // PAYLOAD) % 65536:
                continue
            data = packet[HEADER.size:HEADER.size + count]
            if len(data) != count or reply not in (ACK, NACK):
                raise ValueError("飞控 MAVFTP 应答格式错误")
            if reply == NACK:
                if opcode == LIST and (data == EOF or (start == 0 and data == NOT_FOUND)):
                    return session, pos, True, b""
                if opcode == BURST and data in (EOF, UNSUPPORTED):
                    return None
                error = FileError if opcode in (CRC32, OPEN_RO, READ, BURST) else OSError
                raise error("MAVFTP 操作 {} 失败，错误码 {}".format(opcode, data.hex()))
            return session, pos, bool(last), data

    def request(self, opcode, offset=0, data=b"", length=0, timeout=5):
        for attempt in range(2):
            self.send(opcode, offset, data, length, retry=bool(attempt))
            result = self.response(opcode, offset, timeout)
            if result is not None:
                session, _, last, payload = result
                if opcode == OPEN_RO:
                    self.session = session
                if opcode == LIST and not payload and not last:
                    raise ValueError("飞控日志目录分页为空")
                return payload
        raise TimeoutError("MAVFTP 操作 {} 超时，偏移 {}".format(opcode, offset))

    def files(self, directory):
        offset = 0
        while True:
            page = self.request(LIST, offset, directory.encode("ascii"))
            if not page:
                return
            if not page.endswith(b"\0"):
                raise ValueError("飞控日志目录分页不完整")
            for entry in page[:-1].split(b"\0"):
                offset += 1  # 目录、跳过标记也各占一个位置。
                if entry[:1] in (b"D", b"S"):
                    continue
                name, _, size = entry[1:].rpartition(b"\t")
                if entry[:1] != b"F" or not name or not size.isdigit():
                    raise ValueError("飞控日志目录条目异常")
                yield name, int(size)

    def read_file(self, path, size):
        if not 0 < size <= MAX_FILE:
            raise FileError("飞控日志为空或超过 256 MiB")
        self.deadline = time.monotonic() + 10800
        encoded = path.encode("ascii")
        emit(self.output, "progress", message="读取飞控校验值 " + path, done=0, total=size)
        expected_crc = self.request(CRC32, data=encoded, timeout=25)
        if len(expected_crc) != 4:
            raise FileError("飞控日志 CRC32 应答无效")
        header = self.request(OPEN_RO, data=encoded)
        try:
            if header != struct.pack("<I", size):
                raise FileError("飞控日志大小已变化")
            data = self.read_blocks(path, size)
        except FileError:
            self.request(TERMINATE)
            self.session = 0
            raise
        except BaseException:
            # 包括解锁、心跳过期和 SSH 中断。只关闭已确认属于本次打开的会话。
            with contextlib.suppress(OSError):
                self.send(TERMINATE)
            raise
        self.request(TERMINATE)
        self.session = 0
        crc = zlib.crc32(data, 0xffffffff) ^ 0xffffffff
        if struct.pack("<I", crc) != expected_crc:
            raise FileError("飞控日志 CRC32 不符")
        return data, "{:08x}".format(crc)

    def read_blocks(self, path, size):
        data = bytearray(size)
        seen = bytearray((size + PAYLOAD - 1) // PAYLOAD)
        done, offset, stalls = 0, 0, 0
        next_report = time.monotonic()

        def store(pos, block):
            nonlocal done, next_report
            if pos >= size or len(block) != min(PAYLOAD, size - pos):
                raise FileError("飞控日志数据块长度错误")
            if not seen[pos // PAYLOAD]:
                data[pos:pos + len(block)] = block
                seen[pos // PAYLOAD] = 1
                done += len(block)
                if time.monotonic() >= next_report or done == size:
                    emit(self.output, "progress", message="下载飞控日志 " + path, done=done, total=size)
                    next_report = time.monotonic() + 1

        while offset < size:
            start = offset
            self.send(BURST, start, length=PAYLOAD)
            while offset < size:
                reply = self.response(BURST, start, 0.75)
                if reply is None:
                    break
                _, pos, last, block = reply
                store(pos, block)
                offset = max(offset, pos + len(block))
                if last:
                    break
            # 跳过这轮 burst 所用的应答序号，避免与 PX4 的末包重发缓存冲突。
            self.seq = (self.seq + (offset - start + PAYLOAD - 1) // PAYLOAD) % 65536
            stalls = stalls + 1 if offset == start else 0
            if stalls >= 2:
                # 不支持 burst 或连续丢失，逐块补齐未收到的区间。
                break
        for index, present in enumerate(seen):
            if not present:
                pos = index * PAYLOAD
                store(pos, self.request(READ, pos, length=min(PAYLOAD, size - pos)))
        return data


def run(days, output, usb=False):
    if not days:
        emit(output, "list", candidates=[])
        return
    try:
        address = usb_device() if usb else RELAY
        from pymavlink import mavutil

        mode = mavutil.mavlink
        link = mavutil.mavlink_connection(address, source_system=255,
                                          source_component=mode.MAV_COMP_ID_MISSIONPLANNER,
                                          autoreconnect=False)
    except ImportError as exc:
        if usb:
            raise UsbUnavailable("本机缺少 pyserial 或 pymavlink") from exc
        raise
    except (OSError, subprocess.TimeoutExpired) as exc:
        if usb:
            raise UsbUnavailable("USB 串口不可用，请检查权限或占用") from exc
        raise
    with contextlib.closing(link):
        if usb:
            try:
                link.port.exclusive = True
            except OSError as exc:
                raise UsbUnavailable("无法独占 USB 串口") from exc
        reader = Reader(link, mode, output, relay=not usb)
        try:
            reader.connect()
        except TimeoutError as exc:
            if usb and not reader.peer:
                raise UsbUnavailable("USB 未收到 PX4 心跳") from exc
            raise
        candidates = discover(reader, days)
        emit(output, "list", candidates=candidates)
        errors = []
        for item in candidates:
            try:
                data, crc = reader.read_file(item["path"], item["size"])
            except FileError as exc:
                errors.append("{} {}".format(item["path"], exc))
                continue
            emit(output, "file", path=item["path"], size=len(data), crc32=crc)
            output.write(data)
            output.flush()
            del data
        if errors:
            raise ValueError("，".join(errors))


def interrupted(signum, frame):
    raise InterruptedError("归档已中断")


def main(argv, output):
    try:
        usb = argv[:1] == ["--usb"]
        if usb:
            argv = argv[1:]
        if len(argv) != 1:
            raise ValueError("只接受一个 JSON 数组参数")
        days = candidate_days(json.loads(argv[0]))
        with contextlib.redirect_stdout(sys.stderr):  # 隔离 pymavlink 诊断输出
            run(days, output, usb)
        return 0
    except UsbUnavailable as exc:
        emit(output, "unavailable", message=str(exc))
        return 0
    except (Exception, KeyboardInterrupt) as exc:
        with contextlib.suppress(BrokenPipeError):
            emit(output, "error", message=str(exc) or "归档已中断")
        return 1


if __name__ == "__main__":
    signal.signal(signal.SIGTERM, interrupted)
    signal.signal(signal.SIGHUP, interrupted)
    sys.exit(main(sys.argv[1:], sys.stdout.buffer))
