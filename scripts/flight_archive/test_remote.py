"""Exercise reader selection and wire format with local pipes only, no USB or SSH."""
from contextlib import contextmanager
import hashlib
import json
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import Mock
import zlib

if __package__:
    from .remote import Board, Cancelled
else:
    from remote import Board, Cancelled


START = 1797001475875185251
LOG = "/fs/microsd/log/2026-12-11/15_04_35.ulg"
BODY = b"ULog\x00\n{}\xff"
CRC = "%08x" % (zlib.crc32(BODY, 0xffffffff) ^ 0xffffffff)


def line(kind, **fields):
    return (json.dumps(dict(type=kind, **fields)) + "\n").encode()


LIST = line("list", candidates=[dict(path=LOG, size=len(BODY), start_ns=[START])])
FILE = line("file", path=LOG, size=len(BODY), crc32=CRC) + BODY
ABSENT = line("unavailable", message="未检测到 USB 飞控")


class TransportTest(unittest.TestCase):
    def setUp(self):
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.folder = Path(tmp.name)
        self.status = {}
        self.board = Board("test", lambda: None, self.status.update)
        self.usb = LIST + FILE
        self.active = False
        self.board.process = self.local
        self.board.command = Mock(side_effect=self.relay)

    def pipe(self, data):
        args = [sys.executable, "-c", f"import sys; sys.stdout.buffer.write({data!r})"]
        return Board.process(self.board, args, "读取失败")

    @contextmanager
    def local(self, args, error):
        self.assertEqual(args[-2:], ["--usb", json.dumps([START])])
        self.active = True
        try:
            with self.pipe(self.usb) as stream:
                yield stream
        finally:
            self.active = False

    def relay(self, code, payload):
        self.assertFalse(self.active)
        self.assertEqual(json.loads(payload), [START])
        return self.pipe(LIST + FILE)

    def download(self):
        return list(self.board.ulogs([START], self.folder, lambda size: None))

    def test_usb_preferred_and_same_integrity_checks_on_fallback(self):
        for source, response in (("usb", LIST + FILE), ("mavros", ABSENT)):
            self.usb = response
            _, (item, path) = self.download()
            self.assertEqual(item["transport"], source)
            self.assertEqual(self.status["ulog_transport"], source)
            self.assertEqual(item["sha256"], hashlib.sha256(BODY).hexdigest())
            self.assertEqual(item["crc32"], CRC)
            self.assertEqual(path.read_bytes(), BODY)
            self.assertEqual(self.board.command.call_count, int(source == "mavros"))
        self.assertIn("未检测", self.status["usb_note"])

    def test_no_other_source_after_empty_list_error_or_corruption(self):
        self.usb = line("list", candidates=[])
        self.assertEqual(self.download(), [([], None)])
        for response in (b"", line("error", message="飞控已解锁"), LIST, LIST + ABSENT,
                         LIST + FILE[:-1], LIST + FILE[:-1] + b"X"):
            self.usb = response
            with self.assertRaises((OSError, ValueError)):
                self.download()
        self.board.command.assert_not_called()

    def test_cancel_closes_reader_without_fallback(self):
        self.board.check = Mock(side_effect=[None, Cancelled()])
        with self.assertRaises(Cancelled):
            self.download()
        self.assertFalse(self.active)
        self.board.command.assert_not_called()


if __name__ == "__main__":
    unittest.main()
