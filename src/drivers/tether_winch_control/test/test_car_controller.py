import math
import unittest

from tether_winch_control.car_controller import CarConfig, CarController, interpolate_car

Q = (0.0, 0.0, 0.0, 1.0)
CFG = CarConfig(min_samples=4, window_sec=0.4, low_duty=10, high_duty=220)
SITE = dict(valid=True, online=True, map_ok=True, drone_map_ok=True, drone_map='indoor', map_id=42)
RELOC = dict(valid=True, state='LOCALIZED', map='indoor')


class MovingAnchorTests(unittest.TestCase):
    def setUp(self):
        self.c = CarController(CFG)
        self.t = 100.0
        self.ready()

    def ready(self):
        self.c.transform('drone_map', (0, 0, 0.156833), Q)
        self.c.transform('car_map', (0, 0, 0), Q)
        self.health()

    def health(self):
        for side, msg in [('drone', RELOC), ('car', SITE)]:
            self.c.observe_status(side, dict(msg, stamp=self.t), self.t, self.t)

    def frame(self, car=0.0, drone=0.0, z=0.5, q=Q):
        self.t += 0.1
        self.health()
        self.c.observe_pose('drone', self.t, (drone, 0, z - 0.156833), q, 'drone_map', self.t, self.t)
        self.c.observe_pose('car', self.t, (car, 0, 0.2), Q, 'map', self.t, self.t)

    def enable(self):
        for _ in range(6):
            self.frame()
        self.assertTrue(self.c.enable(self.t, self.t)[0])

    def test_vertical_and_yaw(self):
        for yaw in (0, math.pi / 2, math.pi, -math.pi / 4):
            self.frame(z=0.70, q=(0, 0, math.sin(yaw / 2), math.cos(yaw / 2)))
            self.assertAlmostEqual(self.c.status().distance_m, 0.30)
            self.assertAlmostEqual(self.c.endpoints[1][2], 0.40)

    def test_one_meter_slow_car_follow(self):
        # 10 Hz paired poses: car travels from x=-2 to -1, drone hovers at z=0.70.
        for _ in range(6):
            self.frame(car=-2, z=0.70)
        self.assertTrue(self.c.enable(self.t, self.t)[0])
        reference = math.hypot(2, 0.30)
        pulses = 0
        for step in range(1, 401):
            x = -2 + step / 400  # 0.025 m/s; radial speed alone cannot trigger MID
            distance = math.hypot(x, 0.30)
            self.frame(car=x, z=0.70)
            state = self.c.status()
            self.assertAlmostEqual(state.distance_m, distance)
            self.assertGreater(state.radial_velocity_mps, -0.05)
            if reference - distance < 0.15:
                self.assertEqual(state.mode, 'LOW')
                continue
            self.assertAlmostEqual(state.radial_velocity_mps, -0.025, delta=0.002)
            self.assertEqual((state.mode, state.reason, state.target_duty),
                             ('MID', 'accumulated slack', 130))
            # Pause here: once stationary the 1 s pulse must expire, not hand off.
            for tick in range(1, 11):
                self.frame(car=x, z=0.70)
                self.assertEqual(self.c.mode, 'MID' if tick < 10 else 'LOW')
            self.assertEqual(self.c.reason, 'slack retract ended')
            pulses += 1
            reference = distance
        self.assertEqual(pulses, 6)

    def test_asynchronous_parallel(self):
        for i in range(40):
            t = 100.0 + i * 0.1
            self.t = t
            self.health()
            self.c.observe_pose('car', t, (t - 100, 0, 0.2), Q, 'map', t, t)
            self.c.observe_pose(
                'drone', t + 0.04, (t + 0.04 - 99, 0, 0.5), Q, 'drone_map', t + 0.04, t + 0.04
            )
            if i == 6:
                self.assertTrue(self.c.enable(t + 0.04, t + 0.04)[0])
            if i > 6:
                self.assertEqual(self.c.mode, 'LOW')
                self.assertAlmostEqual(self.c.status().radial_velocity_mps, 0.0, places=8)

    def test_approach_separate_and_hold(self):
        for i in range(6):
            self.frame(car=-1)
        self.assertTrue(self.c.enable(self.t, self.t)[0])
        for i in range(10):
            self.frame(car=-1 + 0.025 * i)
        self.assertEqual(self.c.mode, 'HIGH')
        for _ in range(8):
            self.frame(car=-0.775)
        self.assertEqual(self.c.mode, 'LOW')
        for i in range(10):
            self.frame(car=-0.775 - 0.02 * i, drone=0.02 * i)
        self.assertEqual(self.c.mode, 'LOW')
        for i in range(12):
            self.frame(car=-0.955 + 0.02 * i, drone=0.18 - 0.02 * i)
        self.assertEqual(self.c.mode, 'HIGH')

    def test_mid_localization_loss_latches_fault(self):
        for _ in range(6):
            self.frame(car=-2)
        self.assertTrue(self.c.enable(self.t, self.t)[0])
        for i in range(14):
            self.frame(car=-2 + 0.009 * i)
        self.assertEqual(self.c.mode, 'MID')
        self.c.observe_status('car', dict(SITE, valid=False, stamp=self.t), self.t, self.t)
        self.assertEqual(self.c.mode, 'FAULT')
        self.assertIsNone(self.c.status().target_duty)

    def test_faults_and_explicit_recovery(self):
        self.enable()
        self.c.observe_status('car', dict(SITE, map_ok=False, stamp=self.t), self.t, self.t)
        self.assertEqual(self.c.mode, 'FAULT')
        for _ in range(7):
            self.frame()
        self.assertTrue(self.c.status().input_valid)
        self.assertEqual(self.c.mode, 'FAULT')
        self.assertTrue(self.c.enable(self.t, self.t)[0])
        self.c.transform('drone_map', (0, 0, 0.156833), (0, 0, 0, -1))
        self.assertEqual(self.c.mode, 'LOW')
        self.c.transform('car_map', (0.05, 0, 0), Q)
        self.assertEqual(self.c.mode, 'FAULT')

    def test_missing_car_clears_pair(self):
        self.enable()
        for i in range(14):
            self.t += 0.1
            self.c.observe_pose('drone', self.t, (0, 0, 0.4), Q, 'drone_map', self.t, self.t)
        self.assertEqual(self.c.mode, 'FAULT')
        self.assertIsNone(self.c.endpoints)

    def test_startup_order_recovery_and_map_mismatch(self):
        self.c = CarController(CFG)
        self.frame()
        self.assertFalse(self.c.status().input_valid)
        self.assertEqual(self.c.mode, 'DISABLED')
        self.ready()
        self.enable()
        self.c.observe_status('drone', dict(RELOC, map='other', stamp=self.t), self.t, self.t)
        self.assertEqual(self.c.mode, 'FAULT')

    def test_invalid_inputs(self):
        for case in ('jump', 'stamp', 'frame', 'quaternion', 'status', 'clock'):
            with self.subTest(case=case):
                self.setUp()
                self.enable()
                t = self.t + 0.1
                if case == 'status':
                    self.c.observe_status('drone', None, t, t)
                elif case == 'clock':
                    self.c.tick(t, t - 10)
                else:
                    self.c.observe_pose(
                        'car',
                        self.t if case == 'stamp' else t,
                        (99 if case == 'jump' else 0, 0, 0.2),
                        (0, 0, 0, 0) if case == 'quaternion' else Q,
                        'error' if case == 'frame' else 'map',
                        t,
                        t,
                    )
                self.assertEqual(self.c.mode, 'FAULT')
                self.assertFalse(self.c.status().input_valid)

    def test_each_heartbeat_expires_with_both_pose_streams_healthy(self):
        for missing in ('car', 'drone'):
            with self.subTest(missing=missing):
                self.setUp()
                self.enable()
                other = 'drone' if missing == 'car' else 'car'
                msg = RELOC if other == 'drone' else SITE
                for _ in range(27):
                    self.t += 0.1
                    self.c.observe_status(other, dict(msg, stamp=self.t), self.t, self.t)
                    for side, frame in [('drone', 'drone_map'), ('car', 'map')]:
                        self.c.observe_pose(
                            side,
                            self.t,
                            (0, 0, 0.4 if side == 'drone' else 0.2),
                            Q,
                            frame,
                            self.t,
                            self.t,
                        )
                self.assertEqual(self.c.mode, 'FAULT')
                self.assertIn(missing + ' status timeout', self.c.reason)

    def test_car_rotates_offset_across_pi(self):
        anchor = interpolate_car(
            (1.0, (0, 0, 0.2), math.radians(179)),
            (1.2, (0, 0, 0.2), math.radians(-179)),
            1.1,
            (0.1, 0, 0.03),
        )
        for value, expected in zip(anchor, (-0.1, 0, 0.23)):
            self.assertAlmostEqual(value, expected)

    def test_worst_case_10hz_phase_slip_with_drone_lag_stays_healthy(self):
        # Reproduce 10 Hz streams where drone header trails car header by 1 ms with 40 ms processing lag.
        for i in range(40):
            car_t = 100.0 + i * 0.102
            drone_hdr = car_t + 0.001
            drone_rx = drone_hdr + 0.040
            self.t = car_t
            self.health()
            self.c.observe_pose('car', car_t, (0.0, 0.0, 0.2), Q, 'map', car_t, car_t)
            self.t = drone_rx
            self.health()
            self.c.observe_pose(
                'drone', drone_hdr, (0.0, 0.0, 0.5), Q, 'drone_map', drone_rx, drone_rx
            )
            self.c.tick(car_t + 0.095, car_t + 0.095)
            if i == 7:
                self.assertTrue(self.c.enable(car_t + 0.095, car_t + 0.095)[0])
            if i > 7:
                self.assertEqual(self.c.mode, 'LOW')
        # Stopping car poses still trips FAULT promptly within timeout_sec (0.5 s).
        for step in range(1, 7):
            now = self.t + 0.095 + step * 0.1
            self.c.tick(now, now)
        self.assertEqual(self.c.mode, 'FAULT')
        self.assertEqual(self.c.reason, 'time-aligned pose pair timeout')

    def test_disabled_keeps_specific_car_offline_reason_across_ticks(self):
        c = CarController(CFG)
        c.transform('drone_map', (0, 0, 0.156833), Q)
        c.transform('car_map', (0, 0, 0), Q)
        c.observe_status('drone', dict(RELOC, stamp=100.0), 100.0, 100.0)
        c.observe_status(
            'car',
            dict(SITE, valid=False, online=False, why='car offline', stamp=100.0),
            100.0,
            100.0,
        )
        self.assertEqual(c.mode, 'DISABLED')
        self.assertEqual(c.reason, 'car: car offline')
        c.tick(100.5, 100.5)
        self.assertEqual(c.reason, 'car: car offline')
        c.observe_status('car', dict(SITE, stamp=101.0), 101.0, 101.0)
        c.tick(101.1, 101.1)
        self.assertEqual(c.reason, 'waiting for fresh time-aligned car and drone poses')
