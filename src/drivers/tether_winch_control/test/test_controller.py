#!/usr/bin/env python3
from dataclasses import replace
import math
import unittest

from tether_winch_control.controller import Config, Controller, attachment_position
from tether_winch_control.transport import make_transport


class Harness:
    def __init__(self, config=None, radius=2.0):
        self.controller = Controller(config or Config())
        self.now = 1.0
        self.radius = radius

    def sample(self, speed=0.0, dt=0.02, **overrides):
        self.now += dt
        self.radius += speed * dt
        values = dict(stamp=1000 + self.now, position=(self.radius, 0, 0),
                      orientation=(0, 0, 0, 1), frame_id='drone_odom', child_frame_id='drone_base',
                      now=self.now, source_now=1000 + self.now)
        values.update(overrides)
        return self.controller.observe(**values)

    def samples(self, count=30, **kwargs):
        return [self.sample(**kwargs) for _ in range(count)]

    def enable(self):
        return self.controller.enable(self.now, 1000 + self.now)

    def level(self, stamp, velocity, distance):
        # Exercise exact selector boundaries without regression-window lag.
        self.controller._velocity, self.controller._distance = velocity, distance
        self.controller._select_level(stamp)
        return self.controller.status()

    def ready(self):
        self.samples()
        assert self.enable()[0]
        return self


class ConfigTests(unittest.TestCase):
    def test_default_and_integer_boundaries(self):
        h = Harness(Config()).ready()
        self.assertEqual(h.controller.status().target_duty, 0)
        self.assertEqual(Config(low_duty=0, high_duty=500, fallback_duty=0).high_duty, 500)
        for field in ('low_duty', 'mid_duty', 'high_duty', 'fallback_duty'):
            for value in (-1, 501, 0.5, 100.0, True, False, None, '100'):
                with self.subTest(field=field, value=value), self.assertRaises(ValueError):
                    Config(**{field: value})
        for low, high in ((100, 100), (300, 100)):
            with self.assertRaises(ValueError):
                Config(low_duty=low, high_duty=high)

    def test_invalid_configuration(self):
        for parameters in [dict(low_duty=0.2), dict(low_duty=-0.1, high_duty=0.3),
                           dict(low_duty=0.4, high_duty=0.4), dict(low_duty=0.5, high_duty=0.2),
                           dict(low_duty=0.2, high_duty=1.01),
                           dict(low_duty=math.nan, high_duty=0.5),
                           dict(low_duty=True, high_duty=0.5),
                           dict(window_sec=0), dict(window_sec=0.5), dict(timeout_sec=math.inf),
                           dict(min_samples=2), dict(min_samples=3.5), dict(max_samples=2),
                           dict(max_samples=3, min_samples=4),
                           dict(enter_speed_mps=0), dict(exit_speed_mps=-0.1),
                           dict(enter_hold_sec=-1), dict(high_enter_hold_sec=-1),
                           dict(high_enter_speed_mps=-0.10), dict(high_exit_speed_mps=-0.05),
                           dict(mid_duty=150, high_duty=140), dict(anchor=(0, math.nan, 0)),
                           dict(attachment_offset=(0, 0)), dict(frame_id=''),
                           dict(child_frame_id=True), dict(near_anchor_m=-1)]:
            with self.subTest(parameters=parameters), self.assertRaises(ValueError):
                Config(**parameters)

        for field in ('slack_enter_m', 'slack_retract_sec', 'slack_abort_depart_speed_mps'):
            for value in (-0.01, math.nan, math.inf, -math.inf):
                with self.subTest(field=field, value=value), self.assertRaises(ValueError):
                    Config(**{field: value})
        with self.assertRaises(ValueError):
            Config(slack_retract_sec=0.0)

    def test_slack_defaults_and_zero_depart_boundary(self):
        config = Config()
        self.assertEqual((config.slack_enter_m, config.slack_retract_sec,
                          config.slack_abort_depart_speed_mps), (0.15, 1.0, 0.03))
        self.assertEqual(Config(slack_abort_depart_speed_mps=0).slack_abort_depart_speed_mps, 0)

    def test_geometry_rotates_body_offset_and_normalizes_quaternion(self):
        q = (0, 0, math.sqrt(2), math.sqrt(2))  # non-unit +90 degrees yaw
        p = attachment_position((2, 3, 4), q, (1, 0, 0))
        for actual, expected in zip(p, (2, 4, 4)):
            self.assertAlmostEqual(actual, expected)
        h = Harness(Config(anchor=(2, 4, 3), attachment_offset=(1, 0, 0)))
        state = h.sample(position=(2, 3, 4), orientation=q)
        self.assertAlmostEqual(state.distance_m, 1.0)


class MotionTests(unittest.TestCase):
    def test_starts_disabled_and_needs_fresh_samples(self):
        h = Harness()
        self.assertEqual(h.controller.status().mode, 'DISABLED')
        self.assertFalse(h.enable()[0])
        h.samples(2)
        self.assertFalse(h.enable()[0])
        h.sample()
        self.assertTrue(h.enable()[0])
        self.assertEqual(h.controller.status().mode, 'LOW')

    def test_stationary_and_outward_are_low(self):
        h = Harness().ready()
        for state in h.samples(60) + h.samples(60, speed=0.3):
            self.assertEqual(state.mode, 'LOW')
            self.assertEqual(state.target_duty, 0)

    def test_approach_high_then_stop_and_reverse_low(self):
        h = Harness().ready()
        states = h.samples(50, speed=-0.3)
        self.assertEqual(states[-1].mode, 'HIGH')
        self.assertEqual(states[-1].target_duty, 140)
        self.assertAlmostEqual(states[-1].radial_velocity_mps, -0.3, places=8)
        stopped = h.samples(20)
        first_low = next(index for index, state in enumerate(stopped) if state.mode == 'LOW')
        self.assertLessEqual((first_low + 1) * 0.02, h.controller.config.window_sec + 0.04)
        h.samples(40, speed=-0.3)
        self.assertEqual(h.controller.status().mode, 'HIGH')
        self.assertEqual(h.samples(20, speed=0.3)[-1].mode, 'LOW')

    def test_equal_radius_movement_never_high(self):
        h = Harness().ready()
        for i in range(100):
            angle = i * 0.01
            state = h.sample(position=(2 * math.cos(angle), 2 * math.sin(angle), 0))
            self.assertEqual(state.mode, 'LOW')
            self.assertAlmostEqual(state.radial_velocity_mps, 0, places=8)

    def test_three_dimensional_approach(self):
        h = Harness()
        for _ in range(20):
            h.sample(position=(0, 0, 2))
        self.assertTrue(h.enable()[0])
        for i in range(40):
            state = h.sample(position=(0, 0, 2 - 0.006 * (i + 1)))
        self.assertEqual(state.mode, 'HIGH')

    def test_small_stationary_noise_does_not_switch(self):
        h = Harness().ready()
        for i in range(200):
            state = h.sample(position=(2 + 0.001 * math.sin(i * 0.7), 0, 0))
            self.assertEqual(state.mode, 'LOW')

    def test_hysteresis_and_hold(self):
        h = Harness().ready()
        states = h.samples(5, speed=-0.1)
        self.assertTrue(all(s.mode == 'LOW' for s in states))
        h.samples(40, speed=-0.1)
        self.assertEqual(h.controller.status().mode, 'MID')
        # A speed between thresholds preserves MID, but does not enter it from LOW.
        self.assertEqual(h.samples(40, speed=-0.035)[-1].mode, 'MID')
        h.samples(30)
        self.assertEqual(h.samples(40, speed=-0.035)[-1].mode, 'LOW')

    def test_fast_entry_hold_and_hysteresis(self):
        h = Harness(radius=1.0).ready()
        def level(t, vr, distance=1.0):
            return h.level(t, vr, distance).mode
        self.assertEqual(level(2.00, -0.20), 'LOW')
        self.assertEqual(level(2.14, -0.20), 'LOW')
        self.assertEqual(level(2.15, -0.20), 'MID')
        self.assertEqual(level(2.29, -0.20), 'MID')
        self.assertEqual(level(2.30, -0.20), 'HIGH')
        self.assertEqual(level(2.40, -0.11), 'HIGH')
        self.assertEqual(level(2.50, -0.10), 'MID')
        self.assertEqual(level(2.60, -0.20), 'MID')
        self.assertEqual(level(2.70, -0.12), 'MID')
        self.assertEqual(level(2.75, -0.20), 'MID')
        self.assertEqual(level(2.90, -0.20), 'HIGH')
        self.assertEqual(level(3.00, -0.02), 'LOW')
        for t in [3.1, 3.25, 3.40]:
            level(t, -0.2)
        self.assertEqual(h.controller.mode, 'HIGH')
        self.assertEqual(level(3.50, -0.20, 0.1), 'LOW')
        self.assertEqual(level(3.51, -0.20), 'LOW')

    def test_slow_slack_threshold_hold_and_rearm(self):
        h = Harness().ready()

        def approach(frames, mode):
            for _ in range(frames):
                state = h.sample(speed=-0.015, dt=0.1)
                self.assertEqual(state.mode, mode, state)
            return state

        for _ in range(2):
            approach(99, 'LOW')  # 0.1485 m since enable or last expiry
            entered = approach(1, 'MID')
            self.assertEqual((entered.reason, entered.target_duty), ('accumulated slack', 130))
            approach(9, 'MID')
            self.assertEqual(approach(1, 'LOW').reason, 'slack retract ended')

    def slack_mid(self):
        h = Harness().ready()
        entered = h.level(2.0, -0.015, 1.85)
        self.assertEqual((entered.mode, entered.reason), ('MID', 'accumulated slack'))
        return h

    def test_slack_expiry_hands_off_to_velocity(self):
        h = self.slack_mid()
        for t in (2.99, 3.0, 3.1):
            self.assertEqual(h.level(t, -0.03, 1.82).mode, 'MID')
        self.assertEqual(h.level(3.2, -0.02, 1.82).mode, 'LOW')

    def test_slack_departure_aborts_immediately(self):
        for speed in (0.03, 0.05):
            with self.subTest(speed=speed):
                h = self.slack_mid()
                self.assertEqual(h.level(2.1, 0.0299, 1.853).mode, 'MID')
                state = h.level(2.2, speed, 1.857)
                self.assertEqual((state.mode, state.reason), ('LOW', 'slack retract aborted: departing'))

    def test_near_anchor_inhibits_slack_entry_and_ends_hold(self):
        for in_hold in (False, True):
            with self.subTest(in_hold=in_hold):
                h = Harness(radius=0.26).ready()
                if in_hold:
                    self.assertEqual(h.level(2.0, -0.015, 0.11).mode, 'MID')
                state = h.level(2.7, -0.015, 0.10)
                self.assertEqual((state.mode, state.reason), ('LOW', 'near anchor: retract inhibited'))
                self.assertEqual(h.level(2.8, 0.015, 0.101).mode, 'LOW')

    def test_slack_uses_peak_not_sum_of_oscillations(self):
        h = Harness().ready()
        self.assertEqual(h.level(3, 0.03, 2.2).mode, 'LOW')
        for t in range(4, 12, 2):
            self.assertEqual(h.level(t, -0.015, 2.10).mode, 'LOW')
            self.assertEqual(h.level(t + 1, 0.015, 2.19).mode, 'LOW')
        self.assertEqual(h.level(12, -0.015, 2.05).reason, 'accumulated slack')

    def test_zero_threshold_disables_slack_entry(self):
        h = Harness(Config(slack_enter_m=0.0)).ready()
        for state in h.samples(200, speed=-0.015, dt=0.1):
            self.assertEqual(state.mode, 'LOW')

    def test_slack_fast_approach_hands_off_to_high(self):
        h = self.slack_mid()
        self.assertEqual(h.level(2.10, -0.20, 1.83).mode, 'MID')
        self.assertEqual(h.level(2.24, -0.20, 1.802).mode, 'MID')
        self.assertEqual(h.level(2.25, -0.20, 1.80).mode, 'HIGH')
        self.assertEqual(h.level(2.30, -0.10, 1.795).mode, 'MID')
        self.assertEqual(h.level(2.35, 0, 1.795).mode, 'LOW')

    def test_fast_on_slack_entry_starts_high_hold_immediately(self):
        h = Harness().ready()
        entered = h.level(2.0, -0.20, 1.85)
        self.assertEqual((entered.mode, entered.reason), ('MID', 'accumulated slack'))
        self.assertEqual(h.level(2.14, -0.20, 1.822).mode, 'MID')
        self.assertEqual(h.level(2.15, -0.20, 1.820).mode, 'HIGH')

    def test_completed_velocity_hold_takes_precedence_over_slack(self):
        h = Harness().ready()
        self.assertEqual(h.level(2.00, -0.10, 1.865).mode, 'LOW')
        entered = h.level(2.15, -0.10, 1.850)
        self.assertEqual((entered.mode, entered.reason), ('MID', 'sustained approach'))
        self.assertEqual(h.level(2.16, 0, 1.850).mode, 'LOW')

    def test_equal_retract_duties_keep_single_retract_level(self):
        h = Harness(Config(mid_duty=130, high_duty=130)).ready()
        self.assertEqual({s.mode for s in h.samples(70, speed=-0.3)}, {'LOW', 'MID'})

    def test_near_anchor_inhibits_high(self):
        h = Harness(radius=0.09).ready()
        self.assertTrue(all(s.mode == 'LOW' for s in h.samples(30, speed=-0.1)))

    def test_repeated_enable_is_idempotent_and_disable_has_no_command(self):
        h = Harness().ready()
        h.samples(40, speed=-0.2)
        self.assertTrue(h.enable()[0])
        self.assertEqual(h.controller.status().mode, 'HIGH')
        state = h.controller.disable()
        self.assertEqual(state.mode, 'DISABLED')
        self.assertIsNone(state.target_duty)
        self.assertTrue(all(s.target_duty is None for s in h.samples(20, speed=-0.2)))

    def test_epoch_timestamp_regression(self):
        h = Harness().ready()
        # Separate session to avoid intentionally tripping a large source-clock gap.
        c = Controller(h.controller.config)
        for i in range(30):
            stamp = 1800000000.0 + i * 0.02
            state = c.observe(stamp, (2 - 0.1 * i * 0.02, 0, 0),
                              (0, 0, 0, 1), 'drone_odom', 'drone_base', 1 + i * 0.02, stamp)
        self.assertAlmostEqual(state.radial_velocity_mps, -0.1, places=5)


class FaultTests(unittest.TestCase):
    def test_invalid_localization_latches_fault(self):
        cases = [dict(stamp=0), dict(stamp=math.nan), dict(stamp=1000),
                 dict(stamp=10000), dict(position=(math.nan, 0, 0)),
                 dict(position=(math.inf, 0, 0)), dict(position=(1e308, 1e308, 1e308)),
                 dict(orientation=(0, 0, 0, 0)), dict(orientation=(0, math.nan, 0, 1)),
                 dict(frame_id='odom'), dict(child_frame_id='body'), dict(position=(3, 0, 0))]
        for bad in cases:
            with self.subTest(bad=bad):
                h = Harness().ready()
                h.samples(30, speed=-0.2)
                state = h.sample(**bad)
                self.assertEqual(state.mode, 'FAULT')
                self.assertIsNone(state.target_duty)
                self.assertFalse(state.input_valid)
                recovered = h.samples(30)[-1]
                self.assertTrue(recovered.input_valid)
                self.assertEqual(recovered.mode, 'FAULT')
                self.assertIsNone(recovered.target_duty)
                self.assertTrue(h.enable()[0])
                self.assertEqual(h.controller.status().mode, 'LOW')

    def test_duplicate_and_out_of_order_samples(self):
        for delta in (0, -0.01):
            h = Harness().ready()
            old = h.now + 1000
            self.assertEqual(h.sample(stamp=old + delta).mode, 'FAULT')

    def test_timeout_uses_wall_clock_even_with_frozen_source_clock(self):
        h = Harness().ready()
        h.samples(30, speed=-0.2)
        state = h.controller.tick(h.now + 0.51, 1000 + h.now)
        self.assertEqual(state.mode, 'FAULT')
        self.assertIsNone(state.target_duty)
        self.assertFalse(h.controller.enable(h.now + 0.52, 1000 + h.now)[0])

    def test_gap_is_detected_even_without_watchdog_tick(self):
        h = Harness().ready()
        self.assertEqual(h.sample(dt=0.6).mode, 'FAULT')

    def test_fresh_arrival_of_stale_data_is_rejected(self):
        h = Harness().ready()
        self.assertEqual(h.sample(stamp=1000 + h.now - 0.6).mode, 'FAULT')

    def test_clock_rewind_recovery_requires_explicit_enable(self):
        h = Harness().ready()
        state = h.controller.tick(h.now + 0.01, 500)
        self.assertEqual(state.mode, 'FAULT')
        for i in range(20):
            source = 500 + 0.02 * (i + 1)
            state = h.controller.observe(source, (2, 0, 0), (0, 0, 0, 1),
                                         'drone_odom', 'drone_base', h.now + 0.02 * (i + 1), source)
        self.assertTrue(state.input_valid)
        self.assertEqual(state.mode, 'FAULT')
        self.assertTrue(h.controller.enable(h.now + 0.4, 500.4)[0])

    def test_bad_clocks_and_forward_source_jump(self):
        for now, source in [(math.nan, 1002), (0, 1002), (2, 0), (2, math.inf), (2, 5000)]:
            with self.subTest(now=now, source=source):
                h = Harness().ready()
                self.assertEqual(h.controller.tick(now, source).mode, 'FAULT')

    def test_sample_rate_loss_does_not_hold_high(self):
        h = Harness().ready()
        h.samples(30, speed=-0.2)
        self.assertEqual(h.controller.status().mode, 'HIGH')
        # Within timeout, but no longer enough samples within the regression window.
        self.assertEqual(h.sample(dt=0.35).mode, 'FAULT')

    def test_disable_does_not_clear_latched_fault(self):
        h = Harness().ready()
        h.sample(frame_id='wrong')
        self.assertEqual(h.controller.disable().mode, 'FAULT')
        self.assertFalse(h.enable()[0])


class TransportTests(unittest.TestCase):
    def test_real_backends_are_rejected(self):
        for name in ('udp', 'http', 'esp32', '', None):
            with self.assertRaises(ValueError):
                make_transport(name)

    def test_mock_does_not_report_applied_output_and_falls_back_on_fault(self):
        transport = make_transport('mock')
        h = Harness().ready()
        transport.update(h.controller.status(), h.now)
        self.assertEqual(transport.last_command.duty, 0)
        self.assertFalse(transport.hardware_feedback_valid)
        h.sample(frame_id='wrong')
        transport.update(h.controller.status(), h.now)
        self.assertEqual(transport.last_command.duty, 0)
        self.assertEqual(len(transport.commands), 2)

    def test_bounded_mock_history_and_invalid_duty(self):
        transport = make_transport('mock')
        h = Harness().ready()
        for i in range(1200):
            transport.update(h.controller.status(), h.now + i * 0.02)
        self.assertEqual(len(transport.commands), 1000)
        with self.assertRaises(ValueError):
            transport.update(replace(h.controller.status(), target_duty=2.0), h.now)


if __name__ == '__main__':
    unittest.main()
