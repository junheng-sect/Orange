#!/usr/bin/env python3
import os
from contextlib import nullcontext
from pathlib import Path
import tempfile
import signal
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[4] / 'scripts'))
import tether_car_session as car_session
import tether_fixed_console as console


class PrewindTests(unittest.TestCase):
    def setUp(self):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        env = patch.dict(os.environ, ORANGE_WINCH_STATE_DIR=directory.name)
        env.start()
        self.addCleanup(env.stop)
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

    def test_prewind_takeover_suppresses_pending_and_final_frames(self):
        owner = console.Authority()
        def check():
            if self.duties() and owner.read()['mode'] == 'auto':
                owner.command('take', 'd'*64, owner.read()['revision'])
        self.check.side_effect = check
        with self.assertRaisesRegex(ValueError, '让权'):
            self.run_pulse()
        self.assertEqual(self.duties(), [220])
        self.client.reset_mock()
        with self.assertRaisesRegex(ValueError, '让权'):
            self.run_pulse()
        self.assertEqual(self.duties(), [])

    def test_idle_handback_allows_only_a_new_prewind(self):
        owner = console.Authority()
        token = 'd'*64
        def take_and_return():
            if self.duties() == [220] and not owner.read().get('handoffs'):
                granted = owner.command('take', token, owner.read()['revision'])
                owner.command('restore', token, granted['revision'])
        self.check.side_effect = take_and_return
        with self.assertRaisesRegex(ValueError, '让权'):
            self.run_pulse()
        self.assertEqual(self.duties(), [220])
        self.client.reset_mock()
        self.run_pulse()
        self.assertEqual(self.duties(), [220, 220, 220, 220, 0])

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

    def test_fixed_probe_retries_same_endpoint_before_one_prewind(self):
        sock = Mock()
        settings = {'transport': 'tcp', 'tcp': {'timeout_sec': .5}}
        env = {}
        with patch.object(console, 'resolve_winch_config', return_value=('127.0.0.1', 8080)), \
             patch.object(console.socket, 'create_connection', side_effect=[TimeoutError(), nullcontext(sock)]) as connect, \
             patch.object(console.time, 'sleep') as sleep, patch.object(console, 'prewind_guard'), \
             patch.object(console, 'prewind') as pulse:
            console.prepare_winch(settings, env, 220, False)
        self.assertEqual(connect.call_count, 2)
        for attempt in connect.call_args_list:
            self.assertEqual(attempt.args, (('127.0.0.1', 8080),))
            self.assertEqual(attempt.kwargs, {'timeout': 2.})
        sleep.assert_called_once_with(.5)
        sock.sendall.assert_not_called()
        pulse.assert_called_once()
        self.assertEqual(env, dict(ORANGE_FIXED_WINCH_HOST='127.0.0.1', ORANGE_FIXED_WINCH_PORT='8080'))

    def test_fixed_probe_exhaustion_stops_before_prewind(self):
        with patch.object(console, 'resolve_winch_config', return_value=('127.0.0.1', 8080)), \
             patch.object(console.socket, 'create_connection', side_effect=TimeoutError('timed out')) as connect, \
             patch.object(console.time, 'sleep'), patch.object(console, 'prewind_guard') as gate:
            with self.assertRaisesRegex(OSError, r'127\.0\.0\.1:8080 连接失败.*3 次.*timed out'):
                console.prepare_winch({'transport':'tcp', 'tcp':{'timeout_sec':.5}}, {}, 220, False)
        self.assertEqual(connect.call_count, 3)
        gate.assert_not_called()


class CarFlightPrewindTests(unittest.TestCase):
    def setUp(self):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        env = patch.dict(os.environ, ORANGE_WINCH_STATE_DIR=directory.name)
        env.start()
        self.addCleanup(env.stop)
        self.clock = 0.0

    def sleep(self, duration):
        self.clock += duration

    def make_args(self, mode='flight', mock=False, no_prewind=False):
        return SimpleNamespace(mode=mode, mock=mock, no_prewind=no_prewind)

    def test_flight_runs_2_5s_duty_220_prewind(self):
        sent = []
        clock_ref = self

        class RecordingClient:
            def __init__(self, host, port, timeout):
                self.args = (host, port, timeout)

            def send_duty(self, duty):
                sent.append((clock_ref.clock, duty))
                return {'online': True}

        @car_session.contextmanager
        def fake_guard():
            yield Mock()

        cfg = {'transport': 'tcp', 'tcp': {'timeout_sec': 0.5}}
        with patch.object(car_session.socket, 'create_connection') as connect, \
             patch.object(car_session, 'flight_prewind_guard', side_effect=fake_guard), \
             patch.object(car_session, 'WinchClient', RecordingClient), \
             patch.object(console.time, 'sleep', side_effect=self.sleep), \
             patch.object(console.time, 'monotonic', side_effect=lambda: self.clock):
            car_session.prepare_flight_prewind(self.make_args(), cfg, '127.0.0.1', 8080)

        connect.assert_called_once_with(('127.0.0.1', 8080), timeout=0.5)
        self.assertEqual([duty for _, duty in sent], [220, 220, 220, 220, 0])
        self.assertAlmostEqual(sent[-1][0] - sent[0][0], 2.5)
        self.assertAlmostEqual(self.clock, 3.0)

    def test_skips_for_non_flight_mock_or_no_prewind(self):
        cases = [
            (self.make_args(mode='handheld'), {'transport': 'tcp'}),
            (self.make_args(mode='attach'), {'transport': 'tcp'}),
            (self.make_args(mode='flight', mock=True), {'transport': 'tcp'}),
            (self.make_args(mode='flight', no_prewind=True), {'transport': 'tcp'}),
            (self.make_args(mode='flight'), {'transport': 'mock'}),
        ]
        for args, cfg in cases:
            with self.subTest(args=args, cfg=cfg):
                with patch.object(car_session.socket, 'create_connection') as connect, \
                     patch.object(car_session, 'flight_prewind_guard') as guard:
                    car_session.prepare_flight_prewind(args, cfg, '127.0.0.1', 8080)
                    connect.assert_not_called()
                    guard.assert_not_called()

    def test_tcp_connect_failure_aborts_before_guard(self):
        cfg = {'transport': 'tcp', 'tcp': {'timeout_sec': 0.3}}
        with patch.object(car_session.socket, 'create_connection', side_effect=OSError('refused')), \
             patch.object(car_session, 'flight_prewind_guard') as guard:
            with self.assertRaisesRegex(OSError, '连接失败'):
                car_session.prepare_flight_prewind(self.make_args(), cfg, '127.0.0.1', 8080)
            guard.assert_not_called()

    def test_resolve_car_endpoint_precedence(self):
        import tempfile
        with tempfile.TemporaryDirectory() as tmp:
            env_file = Path(tmp) / '.env'
            env_file.write_text('CAR_HOST=192.0.2.10\nCAR_ROSBRIDGE_URL=ws://192.0.2.20:9091/\n')
            with patch.dict(os.environ, {}, clear=True):
                self.assertEqual(car_session.resolve_car_endpoint('192.0.2.30', env_file), '192.0.2.30:9090')
                self.assertEqual(car_session.resolve_car_endpoint('192.0.2.30:9999', env_file), '192.0.2.30:9999')
                self.assertEqual(car_session.resolve_car_endpoint(None, env_file), '192.0.2.10:9090')
                env_file.write_text('CAR_ROSBRIDGE_URL="ws://192.0.2.20:9091/"\n')
                self.assertEqual(car_session.resolve_car_endpoint(None, env_file), '192.0.2.20:9091')
                self.assertEqual(car_session.resolve_car_endpoint(None, Path(tmp) / 'missing'), 'spirit.local:9090')
            with patch.dict(os.environ, {'CAR_HOST': '192.0.2.40'}, clear=True):
                self.assertEqual(car_session.resolve_car_endpoint(None, env_file), '192.0.2.40:9090')


class CarConsoleTests(unittest.TestCase):
    def make_status(self, mode='DISABLED', reason='', distance=float('nan'),
                    vr=float('nan'), target=float('nan'), sent=0.0, comm_err='', valid=False):
        return SimpleNamespace(
            mode=mode,
            reason=reason,
            distance_m=distance,
            radial_velocity_mps=vr,
            target_duty=target,
            last_sent_duty=sent,
            communication_error=comm_err,
            input_valid=valid,
        )

    def test_deduplicated_startup_levels_and_fault_reset(self):
        lines = []
        ui = car_session.CarConsole('flight', verbose=False, emit=lines.append)
        ui.on_winch_missing()
        ui.on_winch_missing()
        ui.on_winch_status(self.make_status('DISABLED', 'car: car offline'))
        ui.on_winch_status(self.make_status('DISABLED', 'car: car offline'))
        ui.on_drone_status({'valid': True, 'state': 'LOCALIZED', 'map': 'indoor_fly'})
        ui.on_drone_status({'valid': True, 'state': 'LOCALIZED', 'map': 'indoor_fly'})
        ui.on_car_status({'valid': True, 'online': True, 'map_ok': True, 'drone_map_ok': True, 'map_name': '10.21'})
        ui.on_winch_status(self.make_status('LOW', 'enabled at low level', distance=0.72, target=0, valid=True))
        ui.on_winch_status(self.make_status('LOW', 'stationary', distance=0.73, target=0, valid=True))
        ui.on_winch_status(self.make_status('MID', 'sustained approach', distance=1.10, target=130, valid=True))
        ui.on_winch_status(self.make_status('LOW', 'approach ended', distance=1.05, target=0, valid=True))
        ui.on_winch_status(self.make_status('FAULT', 'car pose timeout'))
        ui.on_winch_status(self.make_status('FAULT', 'car pose timeout'))
        ui.on_winch_status(self.make_status('LOW', 'enabled at low level', distance=0.80, target=0, valid=True))

        self.assertEqual(lines, [
            '等待绞盘状态……',
            '等待中：小车离线（未连上 rosbridge）',
            '[ OK ] 无人机重定位完成（地图 indoor_fly）',
            '[ OK ] 小车定位在线（地图 10.21）',
            '[ OK ] 绞盘自动控制已启用（联合页 /tether）。降落上锁后按 Ctrl+C 结束。',
            'LOW 放线 / 静止，目标 DUTY=0（距离 0.72 m）',
            'MID 慢收，目标 DUTY=130（距离 1.10 m）',
            '[FAULT] 绞盘 car pose timeout',
            '[ OK ] 绞盘自动控制已启用（联合页 /tether）。降落上锁后按 Ctrl+C 结束。',
            'LOW 放线 / 静止，目标 DUTY=0（距离 0.80 m）',
        ])

    def test_core_log_tailer_forwards_key_events_only(self):
        import tempfile
        emitted, raw = [], []
        with tempfile.TemporaryDirectory() as tmp:
            log = Path(tmp) / 'core.log'
            tailer = car_session.CoreLogTailer(log, emit=emitted.append, emit_raw=raw.append)
            log.write_text(
                '\x1b[32m[21:30:10] [ OK ] 录包节点已注册\x1b[0m\n'
                '[21:30:10] 普通调试行\n'
                '[21:30:11] [WARN] 绕线器启动即发送备用值\n'
                '[21:30:12] [WARN] 激光帧率偏低\n'
                '[core_watch 21:30:13] LAG dt=0.25s\n'
            )
            tailer.poll()
            tailer.poll()
        self.assertEqual(emitted, ['[ OK ] 通道 6 录包待命'])
        self.assertEqual(raw, [
            '[21:30:12] [WARN] 激光帧率偏低',
            '[core_watch 21:30:13] LAG dt=0.25s',
        ])
