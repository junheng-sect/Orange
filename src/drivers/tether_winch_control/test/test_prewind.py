#!/usr/bin/env python3
import os
from pathlib import Path
import signal
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[4] / 'scripts'))
import tether_fixed_console as console


class PrewindTests(unittest.TestCase):
    def setUp(self):
        self.clock = 0.0
        self.client = Mock()
        self.client.send_duty.return_value = {'online': True}
        self.check = Mock()

    def sleep(self, duration):
        self.clock += duration

    def run_pulse(self):
        with patch.object(console.time, 'sleep', side_effect=self.sleep), \
             patch.object(console.time, 'monotonic', side_effect=lambda: self.clock):
            console.prewind(self.client, 220, self.check)

    def duties(self):
        return [call.args[0] for call in self.client.send_duty.call_args_list]

    def test_pulse_and_settle(self):
        sent_at = []
        def record(duty):
            sent_at.append(self.clock)
            return {'online': True}
        self.client.send_duty.side_effect = record
        self.run_pulse()
        self.assertEqual(self.duties(), [220, 220, 220, 220, 0])
        self.assertAlmostEqual(sent_at[-1] - sent_at[0], 2.5)
        self.assertAlmostEqual(self.clock, 3.0)

    def test_flight_entry_selects_prewind_duty(self):
        with patch.object(console, 'prepare_winch') as prepare, \
             patch.object(console.signal, 'signal'), patch.object(console.subprocess, 'Popen') as launch:
            launch.return_value.__enter__.return_value.wait.return_value = 0
            for override, expected in ((None, 220), (180, 180), (300, 220)):
                with self.subTest(override=override):
                    self.assertEqual(console.run(override), 0)
                    self.assertEqual(prepare.call_args.args[2], expected)

    def test_disarmed_connected_and_fresh(self):
        stamp = Mock()
        stamp.to_sec.return_value = console.time.time()
        state = SimpleNamespace(connected=True, armed=False, header=SimpleNamespace(stamp=stamp))
        console.check_state(state)
        for connected, armed, age in ((True, True, 0), (False, False, 0), (True, False, 4)):
            state.armed, state.connected = armed, connected
            stamp.to_sec.return_value = console.time.time() - age
            self.check.side_effect = lambda: console.check_state(state)
            with self.assertRaises(ValueError):
                self.run_pulse()
            self.assertEqual(self.duties(), [])

    def test_interruption_sends_final_zero(self):
        for sig in (signal.SIGINT, signal.SIGTERM):
            self.client.reset_mock()
            def send(duty):
                if duty:
                    os.kill(os.getpid(), sig)
                return {'online': True}
            self.client.send_duty.side_effect = send
            with self.assertRaises(SystemExit) as exit_status:
                self.run_pulse()
            self.assertEqual(exit_status.exception.code, 128 + sig)
            self.assertEqual(self.duties(), [220, 0])

    def test_failed_send_attempts_zero_and_aborts(self):
        self.client.send_duty.side_effect = [{'online': False, 'error': 'TCP'}, {'online': True}]
        with self.assertRaisesRegex(OSError, '220'):
            self.run_pulse()
        self.assertEqual(self.duties(), [220, 0])

    def test_failed_zero_aborts(self):
        self.client.send_duty.side_effect = lambda d: {'online': bool(d), 'error': 'TCP'}
        with self.assertRaisesRegex(OSError, 'DUTY=0'):
            self.run_pulse()
        self.assertEqual(self.duties()[-1], 0)

    def test_state_loss_during_pulse_sends_zero(self):
        self.check.side_effect = [None, None, ValueError('state lost')]
        with self.assertRaisesRegex(ValueError, 'state lost'):
            self.run_pulse()
        self.assertEqual(self.duties(), [220, 0])

    def test_mock_or_skip_never_prewinds(self):
        with patch.object(console, 'prewind_guard') as gate, \
             patch.object(console, 'resolve_winch_config', return_value=('127.0.0.1', 8080)), \
             patch.object(console.socket, 'create_connection') as connect:
            console.prepare_winch({'transport': 'mock'}, {}, 140, False)
            connect.assert_not_called()
            console.prepare_winch({'transport': 'tcp', 'tcp': {'timeout_sec': .2}}, {}, 140, True)
            self.assertEqual(connect.call_count, 1)
            gate.assert_not_called()
