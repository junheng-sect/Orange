import math
from pathlib import Path
from queue import Queue
from threading import Event
import unittest
from unittest.mock import MagicMock, patch

import yaml
from tools.winch_simple.control import Controller, endpoint
from tools.winch_simple.tcp_sender import Sender

CFG = yaml.safe_load(Path(__file__).with_name("winch.yaml").read_text())
ORIGIN = (0, 0, 0)


class WinchTests(unittest.TestCase):
    def setUp(self):
        self.c = Controller(CFG, "fixed")

    def move(self, speed, count, car=False):
        outputs = []
        for _ in range(count):
            self.i += 1
            self.x += speed / 20
            a, b = ((2 - self.x, 0, 0), (2, 0, 0)) if car else (ORIGIN, (self.x, 0, 0))
            self.c.update(self.i / 20, a, b)
            outputs.append(self.c.output(self.i / 20))
        return outputs

    def test_both_anchors_hysteresis(self):
        for mode in ("fixed", "car"):
            self.c, self.i, self.x = Controller(CFG, mode), 0, 2
            for speed, expected in [(-.035, ("LOW", 0)), (-.08, ("MID", 130)),
                                    (-.035, ("MID", 130)), (-.21, ("HIGH", 140)),
                                    (-.11, ("HIGH", 140)), (-.07, ("MID", 130)), (0, ("LOW", 0))]:
                self.assertEqual(self.move(speed, 20, mode == "car")[-1], expected)

    def test_slack_and_near_anchor(self):
        self.i, self.x = 0, 2
        self.move(0, 10)
        self.assertEqual(self.move(-.015, 199)[-1], ("LOW", 0))
        self.assertEqual(self.move(-.015, 1)[0], ("MID", 130))
        self.assertEqual(self.move(0, 20)[-1], ("LOW", 0))
        self.x = .25
        self.assertIn(("HIGH", 140), self.move(-.2, 14))
        self.assertEqual(self.move(-.2, 2)[-1], ("LOW", 0))

    def test_dropout_and_recovery(self):
        self.i, self.x = 0, 3
        self.assertEqual(self.move(-.2, 20)[-1], ("HIGH", 140))
        self.assertEqual(self.c.output(1.51), ("LOW", 0))
        self.assertTrue(math.isnan(self.c.distance))
        self.i = 32
        self.assertEqual(self.move(-.2, 2), [("LOW", 0)] * 2)
        self.assertEqual(self.move(-.2, 20)[-1], ("HIGH", 140))
        self.c.update(3.1, ORIGIN, (2, 0, 0))
        self.assertEqual(self.c.output(3.1), ("LOW", 0))

    def test_manual_timeout(self):
        for mode, state in [("AUTO", "LOW"), ("OFF", "OFF")]:
            self.c.mode(mode)
            self.c.manual(130, 0)
            self.c.manual(220, .3)
            self.c.manual(501, .4)
            self.assertEqual(self.c.output(.899), ("MANUAL", 220))
            self.assertEqual(self.c.output(.9), (state, 0))

    def test_repeat_auto_and_invalid_sample(self):
        self.i, self.x = 0, 3
        self.move(-.2, 20)
        self.c.mode("AUTO")
        self.assertEqual(self.c.output(1), ("HIGH", 140))
        self.c.update(1.05, ORIGIN, (math.nan, 0, 0))
        self.assertEqual(self.c.output(1.05), ("LOW", 0))

    def test_offset(self):
        x, y, z = endpoint((1, 2, 3), (0, 0, 1, 1), (1, 0, .2))
        for actual, expected in zip((x, y, z), (1, 3, 3.2)):
            self.assertAlmostEqual(actual, expected)

    @patch("socket.create_connection")
    def test_tcp_retry_latest_and_exit(self, connect):
        frames, changed, conn = Queue(), Event(), MagicMock()
        conn.__enter__.return_value.sendall.side_effect = frames.put
        connect.side_effect = [conn, TimeoutError(), conn, conn, conn]
        sender = Sender(CFG, changed)
        try:
            self.assertEqual(frames.get(timeout=1), b"DUTY=0#")
            self.assertTrue(changed.wait(1))
            changed.clear()
            sender.update(140)
            self.assertTrue(changed.wait(1))
            self.assertFalse(sender.tcp_ok)
            sender.update(130)
            self.assertEqual(frames.get(timeout=1), b"DUTY=0#")
            self.assertEqual(frames.get(timeout=1), b"DUTY=130#")
        finally:
            sender.close()
        self.assertEqual(frames.get(timeout=1), b"DUTY=0#")
        self.assertTrue(sender.tcp_ok)
