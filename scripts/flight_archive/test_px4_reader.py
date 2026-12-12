"""纯内存 MAVROS/MAVFTP 交互测试，不打开 UDP、串口或 SSH。"""
from collections import deque
from datetime import datetime, timezone
from io import BytesIO
import json
import struct
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import patch
import zlib

if __package__:
    from . import px4_reader as px4
else:
    import px4_reader as px4


MODE = SimpleNamespace(MAV_AUTOPILOT_PX4=12, MAV_COMP_ID_AUTOPILOT1=1,
                       MAV_MODE_FLAG_SAFETY_ARMED=128, MAV_COMP_ID_MISSIONPLANNER=190)
START = int(datetime(2026, 12, 11, tzinfo=timezone.utc).timestamp()) * px4.NS
DAY = "/fs/microsd/log/2026-12-11"
FILE = DAY + "/00_00_00.ulg"
DATA = bytes(range(256)) * 3 + b"\x00\n{json}\xff"


def message(kind, system=1, component=1, **fields):
    return SimpleNamespace(get_type=lambda: kind, get_srcSystem=lambda: system,
                           get_srcComponent=lambda: component, **fields)


def heartbeat(armed=False, **kw):
    return message("HEARTBEAT", autopilot=12, base_mode=128 if armed else 0, **kw)


class FakeLink:
    source_system, source_component = 255, 190

    def __init__(self):
        self.mav = self
        self.port = SimpleNamespace(exclusive=False)
        self.files = {FILE: DATA}
        self.queue = deque([heartbeat()])
        self.pings = self.now = 0
        self.commands = []
        self.closed = False
        self.on_request = lambda opcode: None
        self.drop_block = None
        self.bad_crc = False
        self.changed = False
        self.renew = False

    def close(self):
        self.closed = True

    def ping_send(self, stamp, seq, system, component):
        self.pings += 1
        if self.renew:
            self.queue.append(heartbeat())

    def recv_match(self, type, blocking, timeout):
        if not self.queue:
            self.now += timeout
            return None
        self.now += 0.01
        return self.queue.popleft()

    def file_transfer_protocol_send(self, network, system, component, packet):
        assert (network, system, component) == (0, 1, 1)
        seq, session, op, size, _, _, _, pos = struct.unpack_from("<HBBBBBBI", packet)
        self.commands.append((op, pos, session, seq))
        if self.on_request(op):
            return

        def reply(data, index=0, last=False, result=128, sid=session):
            header = struct.pack("<HBBBBBBI", (seq + 1 + index) % 65536, sid, result,
                                 len(data), op, int(last), 0, pos + index * 239)
            self.queue.append(message("FILE_TRANSFER_PROTOCOL", target_system=255,
                                      target_component=190, payload=(header + data).ljust(251, b"\0")))

        if op in (3, 4, 14):
            path = packet[12:12 + size].decode()
            assert path.startswith("/fs/microsd/log/")
        if op == 3:
            # 一页只发一项，验证跳过的目录项也参与分页偏移。
            entries = [b"S", b"Dcache"] + [
                ("F%s\t%d" % (name.rsplit("/", 1)[1], len(data))).encode()
                for name, data in self.files.items() if name.rsplit("/", 1)[0] == path]
            if len(entries) == 2:
                reply(b"\x0a", result=129)
            elif pos >= len(entries):
                reply(b"\x06", result=129)
            else:
                reply(entries[pos] + b"\0")
        elif op == 14:
            checksum = zlib.crc32(self.files[path], 0xffffffff) ^ 0xffffffff
            reply(struct.pack("<I", checksum ^ self.bad_crc))
        elif op == 4:
            self.body = self.files[path]
            reply(struct.pack("<I", len(self.body) + self.changed), sid=7)
        elif op == 15:
            assert session == 7
            for index in range(2):
                start = pos + 239 * index
                if start < len(self.body) and start != self.drop_block:
                    reply(self.body[start:start + 239], index, last=index == 1)
        elif op == 5:
            assert session == 7
            reply(self.body[pos:pos + size])
        elif op == 1:
            assert session == 7
            reply(b"")
        else:
            raise AssertionError("非法操作 " + str(op))


class ReaderTest(unittest.TestCase):
    def setUp(self):
        self.link = FakeLink()

    def run_reader(self, starts=None, success=True, partial=False):
        def connect(address, **kw):
            self.assertEqual(address, "udpout:127.0.0.1:14555")
            return self.link

        output = BytesIO()
        fake = SimpleNamespace(mavutil=SimpleNamespace(mavlink=MODE, mavlink_connection=connect))
        with patch.dict(sys.modules, pymavlink=fake), \
                patch.object(px4.time, "monotonic", lambda: self.link.now), \
                patch.object(px4.secrets, "randbits", return_value=65531):
            status = px4.main([json.dumps([START] if starts is None else starts)], output)
        output.seek(0)
        rows = []
        while True:
            line = output.readline()
            if not line:
                break
            row = json.loads(line)
            if row["type"] == "file":
                row["body"] = output.read(row["size"])
            rows.append(row)
        self.assertEqual(status, 0 if success else 1, rows)
        if not success:
            self.assertEqual(rows[-1]["type"], "error")
            self.assertEqual(any(r["type"] == "file" for r in rows), partial)
        return rows

    def test_midnight_multiple_runs_and_binary_framing(self):
        earlier = "/fs/microsd/log/2026-12-10/23_59_55.ulg"
        self.link.files.update({earlier: b"previous", DAY + "/00_00_06.ulg": b"later",
                                DAY + "/00_00_00.ulg.tmp": b"incomplete"})
        rows = self.run_reader([START + 1, START, START])
        self.assertEqual(rows[0], dict(type="list", candidates=[
            dict(path=earlier, size=8, start_ns=[START]),
            dict(path=FILE, size=len(DATA), start_ns=[START, START + 1])]))
        files = [r for r in rows if r["type"] == "file"]
        self.assertEqual([r["body"] for r in files], [b"previous", DATA])
        self.assertEqual(files[1]["crc32"], "%08x" % (zlib.crc32(DATA, 0xffffffff) ^ 0xffffffff))
        self.assertEqual(rows[-2]["done"], len(DATA))
        self.assertTrue(self.link.closed)

    def test_gap_recovered_and_target_checked(self):
        self.link.drop_block = 239
        self.link.queue.append(heartbeat(armed=True, system=2))
        self.link.queue.append(message("FILE_TRANSFER_PROTOCOL", target_system=255,
                                       target_component=191, payload=b"not for us"))
        rows = self.run_reader()
        self.assertEqual(rows[-1]["body"], DATA)
        self.assertEqual([pos for op, pos, _, _ in self.link.commands if op == 5], [239])

    def test_missing_days_and_invalid_input(self):
        self.link.files.clear()
        self.assertEqual(self.run_reader(), [dict(type="list", candidates=[])])
        self.assertEqual(self.run_reader([]), [dict(type="list", candidates=[])])
        for starts in (["hi"], [True], [0], [2.0], {}):
            self.run_reader(starts, success=False)

    def test_usb_only_opens_a_unique_free_px4_port(self):
        generic = SimpleNamespace(device="/dev/ttyACM0", vid=1, pid=2, product=None)
        px = SimpleNamespace(device="/dev/ttyACM1", vid=0x3185, pid=0x0038, product=None)
        other = SimpleNamespace(device="/dev/cu.usbmodem1", vid=1, pid=2, product="PX4 FMU v5")
        ports = SimpleNamespace(comports=lambda: devices)
        with patch.dict(sys.modules, {"serial.tools.list_ports": ports}), \
                patch.object(px4.shutil, "which", return_value="probe"), \
                patch.object(px4.subprocess, "run") as probe:
            for devices in ([], [generic], [px, other]):
                with self.assertRaises(px4.UsbUnavailable):
                    px4.usb_device()
            probe.assert_not_called()
            devices = [generic, px]
            probe.return_value.returncode = 0
            with self.assertRaisesRegex(px4.UsbUnavailable, "占用"):
                px4.usb_device()
            probe.return_value.returncode = 1
            self.assertEqual(px4.usb_device(), px.device)
            devices = [other]
            self.assertEqual(px4.usb_device(), other.device)

    def usb(self):
        def connect(address, **kw):
            self.assertEqual(address, "/dev/ttyACM1")
            self.assertFalse(kw["autoreconnect"])
            return self.link

        fake = SimpleNamespace(mavutil=SimpleNamespace(mavlink=MODE, mavlink_connection=connect))
        with patch.dict(sys.modules, pymavlink=fake), \
                patch.object(px4, "usb_device", return_value="/dev/ttyACM1"), \
                patch.object(px4.time, "monotonic", lambda: self.link.now):
            output = BytesIO()
            code = px4.main(["--usb", json.dumps([START])], output)
            self.assertTrue(self.link.closed)
            self.assertTrue(self.link.port.exclusive)
            self.assertEqual(self.link.pings, 0)
            return code, output.getvalue()

    def test_usb_direct_same_payload_and_no_relay_ping(self):
        code, output = self.usb()
        self.assertEqual(code, 0)
        self.assertEqual(json.loads(output.splitlines()[0])["type"], "list")
        self.assertTrue(output.endswith(DATA))

    def test_usb_unavailable_only_before_connect(self):
        self.link.queue.clear()
        code, output = self.usb()
        self.assertEqual((code, json.loads(output)["type"]), (0, "unavailable"))
        self.link = FakeLink()
        self.link.queue = deque([heartbeat(armed=True)])
        code, output = self.usb()
        self.assertEqual((code, json.loads(output)["type"]), (1, "error"))
        self.assertEqual(self.link.commands, [])
        self.link = FakeLink()
        self.link.on_request = lambda op: True
        code, output = self.usb()
        self.assertEqual((code, json.loads(output)["type"]), (1, "error"))
        self.assertIn("心跳已过期", json.loads(output)["message"])

    def test_local_dependency_and_permission_failures(self):
        for error in (ImportError(), PermissionError(), px4.UsbUnavailable("未连接")):
            with patch.object(px4, "usb_device", side_effect=error):
                output = BytesIO()
                code = px4.main(["--usb", json.dumps([START])], output)
                self.assertEqual((code, json.loads(output.getvalue())["type"]), (0, "unavailable"))

    def test_corruption_or_size_change_does_not_emit_file(self):
        for flag in ("bad_crc", "changed"):
            self.link = FakeLink()
            setattr(self.link, flag, True)
            self.run_reader(success=False)
            self.assertEqual(self.link.commands[-1][0], 1)
            self.assertTrue(self.link.closed)

    def test_no_heartbeat_or_armed_before_read(self):
        for queue in ([], [heartbeat(armed=True)], [heartbeat(component=42)]):
            self.link = FakeLink()
            self.link.queue = deque(queue)
            self.run_reader(success=False)
            self.assertEqual(self.link.commands, [])
            self.assertTrue(self.link.closed)

    def test_armed_during_read_only_closes_own_session(self):
        def interrupt(op):
            if op == 15:
                self.link.queue.append(heartbeat(armed=True))

        self.link.on_request = interrupt
        rows = self.run_reader(success=False)
        self.assertIn("已解锁", rows[-1]["message"])
        self.assertEqual([op for op, *_ in self.link.commands[-2:]], [15, 1])

    def test_lost_heartbeat_is_not_renewed_by_other_system(self):
        def silence(op):
            if op == 14:
                self.link.queue.extend(heartbeat(system=2) for _ in range(400))
                return True

        self.link.on_request = silence
        rows = self.run_reader(success=False)
        self.assertIn("心跳已过期", rows[-1]["message"])
        self.assertGreater(self.link.pings, 1)
        self.assertEqual(self.link.commands[-1][0], 14)

    def test_incomplete_directory_fails_before_list(self):
        self.link.renew = True
        self.link.on_request = lambda op: op == 3 and len(self.link.commands) > 3
        rows = self.run_reader(success=False)
        self.assertEqual(len(rows), 1)
        self.assertIn("超时", rows[0]["message"])
        self.assertEqual(self.link.commands[-1], self.link.commands[-2])

    def test_stalled_burst_falls_back_to_read(self):
        self.link.renew = True
        self.link.on_request = lambda op: op == 15
        rows = self.run_reader()
        self.assertEqual(rows[-1]["body"], DATA)
        self.assertEqual([pos for op, pos, _, _ in self.link.commands if op == 5],
                         list(range(0, len(DATA), 239)))

    def test_stalled_transfer_with_heartbeat_stops(self):
        self.link.renew = True
        self.link.on_request = lambda op: op in (15, 5)
        rows = self.run_reader(success=False)
        self.assertIn("超时", rows[-1]["message"])
        self.assertEqual(self.link.commands[-1][0], 1)

    def test_crc_failure_does_not_skip_remaining_candidates(self):
        self.link.files[DAY + "/00_00_02.ulg"] = b"good"

        def corrupt_first(op):
            if op == 14:
                self.link.bad_crc = not self.link.bad_crc

        self.link.on_request = corrupt_first
        rows = self.run_reader(success=False, partial=True)
        self.assertEqual(len(rows[0]["candidates"]), 2)
        self.assertEqual([r["body"] for r in rows if r["type"] == "file"], [b"good"])
        self.assertIn(FILE, rows[-1]["message"])

    def test_empty_and_oversized_logs_in_list_without_downloading(self):
        self.link.files[FILE] = b""
        self.link.files[DAY + "/00_00_01.ulg"] = range(px4.MAX_FILE + 1)
        self.link.files[DAY + "/00_00_02.ulg"] = b"good"
        rows = self.run_reader(success=False, partial=True)
        self.assertEqual([item["size"] for item in rows[0]["candidates"]], [0, px4.MAX_FILE + 1, 4])
        self.assertEqual([r["body"] for r in rows if r["type"] == "file"], [b"good"])
        self.assertEqual(sum(op == 4 for op, *_ in self.link.commands), 1)


if __name__ == "__main__":
    unittest.main()
