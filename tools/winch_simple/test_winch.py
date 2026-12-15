import argparse, math, unittest
from contextlib import closing
from pathlib import Path
from queue import Queue
from threading import Event
from unittest.mock import MagicMock, patch
import yaml
from tools.winch_simple.control import Controller, endpoint, pose_remaining
from tools.winch_simple.tcp_sender import Sender, tcp_options

CFG = yaml.safe_load(Path(__file__).with_name("winch.yaml").read_text())
LOW, MID, HIGH = ("LOW", 0), ("MID", 130), ("HIGH", 140)


class WinchTests(unittest.TestCase):
    def setUp(self):
        self.c, self.i, self.x = Controller(CFG, "fixed"), 0, 2

    def move(self, speed, count, car=False):
        for _ in range(count):
            self.i += 1
            self.x += speed / 20
            a, b = ((2 - self.x, 0, 0), (2, 0, 0)) if car else ((0, 0, 0), (self.x, 0, 0))
            self.c.update(self.i / 20, a, b)
        return self.c.output(self.i / 20)

    def test_both_anchors_hysteresis(self):
        for mode in ("fixed", "car"):
            self.c, self.i, self.x = Controller(CFG, mode), 0, 2
            for speed, expected in zip([-.035, -.08, -.035, -.21, -.11, -.07, 0],
                                       [LOW, MID, MID, HIGH, HIGH, MID, LOW]):
                self.assertEqual(self.move(speed, 20, mode == "car"), expected)

    def test_slack_and_near_anchor(self):
        self.move(0, 10)
        self.c.peak = math.nan
        for v, count, expected in [(-.015, 200, LOW), (-.015, 1, MID), (0, 20, LOW)]:
            self.assertEqual(self.move(v, count), expected)
        self.x = .25
        self.assertEqual(self.move(-.2, 14), HIGH)
        self.assertEqual(self.move(-.2, 2), LOW)

    def test_dropout_and_recovery(self):
        self.move(-.2, 20)
        self.c.mode("AUTO")
        self.assertEqual(self.c.output(1), HIGH)
        self.assertEqual(self.c.output(1.51), LOW)
        self.i = 32
        self.assertEqual(self.move(-.2, 2), LOW)
        self.assertEqual(self.move(-.2, 20), HIGH)
        self.i = 61
        self.assertEqual(self.move(-.2, 1), LOW)
        self.c.update(3.2, (0, 0, 0), (math.nan, 0, 0))
        self.assertTrue(math.isnan(self.c.distance))

    def test_manual_timeout(self):
        for mode, state in [("AUTO", "LOW"), ("OFF", "OFF")]:
            self.c.mode(mode)
            for duty, stamp in [(130, 0), (220, .3), (501, .4)]:
                self.c.manual(duty, stamp)
            self.assertEqual(self.c.output(.899), ("MANUAL", 220))
            self.assertEqual(self.c.output(.9), (state, 0))

    def test_drone_attachment_then_map_transform(self):
        hook = endpoint((1, 2, 3), (0, 0, 1, 1), (1, 0, .2))
        mapped = endpoint((5, 6, .5), (0, 0, 1, 1), hook)
        self.assertAlmostEqual(math.dist(mapped, (2, 7, 3.7)), 0)

    def test_age_boundaries(self):
        for age, left in [(-.05, .5), (-.01, .5), (0, .5), (.49, .01)]:
            self.assertAlmostEqual(pose_remaining(CFG, age), left)
        for age in (-.050001, .5, math.nan):
            self.assertRaises(ValueError, pose_remaining, CFG, age)

    def test_tcp_address(self):
        def parse(args, **env):
            parser = argparse.ArgumentParser()
            with patch.dict("os.environ", env, clear=True):
                tcp_options(parser, CFG)
            return vars(parser.parse_args(args.split()))
        env = dict(WINCH_HOST="env", WINCH_PORT="9000")
        self.assertEqual(parse(""), dict(host=CFG["host"], port=CFG["port"]))
        self.assertEqual(parse("--host cli", **env), dict(host="cli", port=9000))
        self.assertEqual(parse("--port 1234", **env), dict(host="env", port=1234))

    @patch("socket.create_connection")
    def test_tcp_retry_latest_and_exit(self, connect):
        frames, changed, conn = Queue(), Event(), MagicMock()
        conn.__enter__.return_value.sendall.side_effect = frames.put
        connect.side_effect = [conn, TimeoutError(), conn, conn, conn]
        with closing(Sender(CFG, changed)) as sender:
            self.assertTrue(changed.wait(1))
            changed.clear()
            sender.update(140)
            self.assertTrue(changed.wait(1))
            self.assertFalse(sender.tcp_ok)
            sender.update(130)
            for duty in (0, 0, 130):
                self.assertEqual(frames.get(timeout=1), f"DUTY={duty}#".encode())
        self.assertEqual(frames.get(timeout=1), b"DUTY=0#")
