"""Controller diagnostics with analytic signals and tiny in-memory PX4 datasets."""
import unittest
from types import SimpleNamespace
from unittest.mock import patch

import numpy as np
from scipy.signal import lfilter

from tools.bag_review import control, step_response, ulog
from tools.bag_review.model import Report


def dataset(name, timestamps, instance=0, **fields):
    data = {k: np.asarray(v) for k, v in fields.items()}
    data['timestamp'] = np.rint(np.asarray(timestamps)*1e6).astype(np.uint64)
    return SimpleNamespace(name=name, multi_id=instance, data=data)


def metrics(report):
    return {m['label']: m['value'] for m in report.metrics}


class SelectionTests(unittest.TestCase):
    def test_skip_unrequested_sources_and_analysis(self):
        self.assertEqual(set(ulog.SECTION_TOPICS), control.ULOG_SECTIONS)
        for name in ('imu', 'spectrum'):
            self.assertEqual(control.topics((name,)), control.TOPICS)
        self.assertFalse(control.topics({'attitude', 'power', 'response'}))
        with patch('pyulog.ULog') as reader, patch.object(control, '_imu') as imu, \
                patch.object(control, '_spectra') as spectra, patch.object(control, '_loop') as loop, \
                patch.object(control, '_holds') as holds:
            control.analyze(Report(), 'test.ulg', 0, {}, sections={'position', 'lambda'})
            for function in (reader, imu, spectra, loop, holds):
                function.assert_not_called()

    def test_winch_and_car_get_only_their_ulog_inputs(self):
        t = np.arange(3)
        log = SimpleNamespace(file_corruption=False, data_list=[
            dataset('vehicle_attitude', t, **{f'q[{i}]': [int(i == 0)]*3 for i in range(4)}),
            dataset('vehicle_thrust_setpoint', t, **{'xyz[2]': [-.3]*3}),
            dataset('vehicle_angular_velocity', t, **{f'xyz[{i}]': [i]*3 for i in range(3)}),
            dataset('estimator_status', t, reset_count_quat=[0, 1, 2]),
        ])
        for section, expected, keys in (
                ('winch', {'vehicle_attitude', 'vehicle_thrust_setpoint'},
                 {'ulog.roll', 'ulog.pitch', 'ulog.thrust'}),
                ('car', {'vehicle_angular_velocity'}, {'ulog.rate.pitch'})):
            r = Report(0, 2)
            with patch('pyulog.ULog', return_value=log) as reader:
                control.analyze(r, 'test.ulg', 0, {}, sections={section})
                self.assertEqual(set(reader.call_args.kwargs['message_name_filter_list']), expected)
            self.assertEqual(set(r.series), keys)
            self.assertFalse(r.charts or r.events or r.metrics or r.warnings)

    def test_spectrum_only_preserves_imu_and_motor_inputs_without_extra_charts(self):
        t = np.arange(0, 8, .01)
        wave = np.sin(2*np.pi*t)
        log = SimpleNamespace(file_corruption=False, data_list=[
            dataset('actuator_motors', t, **{'control[0]': wave, 'control[1]': wave/2}),
            dataset('sensor_combined', t, **{'gyro_rad[1]': wave})])
        r = Report(0, 8)
        with patch('pyulog.ULog', return_value=log) as reader:
            control.analyze(r, 'test.ulg', 0, {}, sections=('spectrum',))
            self.assertEqual(set(reader.call_args.kwargs['message_name_filter_list']),
                             {'sensor_combined', 'actuator_motors', 'vehicle_angular_velocity'})
        self.assertIn('fft.ulog.motor.1', r.series)
        self.assertIn('psd.ulog.gyro.y', r.series)
        self.assertNotIn('ulog.motor_spread', r.series)
        self.assertEqual({c['group'] for c in r.charts}, {control.SPECTRA, control.STFT})
        self.assertEqual({m['group'] for m in r.metrics}, {control.SPECTRA})


class UlogTests(unittest.TestCase):
    def test_power_from_logged_channels_and_numeric_parameter_allowlist(self):
        t = np.arange(6)
        log = SimpleNamespace(file_corruption=False, initial_parameters={
            'MC_ROLLRATE_P': np.float32(.125), 'EKF2_EV_CTRL': 11, 'MPC_Z_P': '1',
            'MPC_XY_P': np.nan, 'MAV_SYS_ID': 2, 'CAL_ACC0_ID': 123, 'IMU_DEVICE_ID': 456,
        }, data_list=[
            dataset('battery_status', t, voltage_v=[25, 25, 24, 23, 22, 25],
                    current_a=[-1, 0, 10, 11, 12, 0], discharged_mah=[20, 20, 21, 22, 24, 24]),
            dataset('vehicle_control_mode', t, flag_armed=[0, 0, 1, 1, 1, 0]),
            dataset('actuator_motors', t, **{'control[0]': [.3]*6, 'control[1]': [.4]*6,
                                             'control[2]': [np.nan]*6}),
        ])
        r = Report(0, 5)
        with patch('pyulog.ULog', return_value=log):
            ulog.load(r, 'test.ulg', 0)
        self.assertEqual(r.ulog_params, {'MC_ROLLRATE_P': .125, 'EKF2_EV_CTRL': 11})
        np.testing.assert_allclose(r.series['ulog.motor_spread'][1], [.1]*6)
        np.testing.assert_allclose(r.series['ulog.sag'][1], [np.nan, np.nan, 1., 2., 3., np.nan])
        np.testing.assert_allclose(r.series['ulog.power'][1], [np.nan, 0, 240, 253, 264, 0])
        self.assertEqual(metrics(r)['本段耗电量'], 4)

    def test_no_voltage_baseline_or_discharge_across_counter_reset(self):
        t = np.arange(3)
        r = Report(0, 2)
        signals = ulog.Signals(r, [
            dataset('battery_status', t, voltage_v=[24, 24, 24], discharged_mah=[10, 0, 3]),
            dataset('vehicle_control_mode', t, flag_armed=[1, 1, 0])], 0)
        signals.tracking()
        signals.power()
        self.assertNotIn('ulog.sag', r.series)
        self.assertNotIn('ulog.used_mah', r.series)
        self.assertNotIn('ulog.power', r.series)
        self.assertTrue(r.warnings)

    def test_reset_increment_relative_heights_and_healthy_imu_only(self):
        t = np.arange(4)
        data = [
            dataset('vehicle_local_position', t, z=[.1, -.9, -1.9, -2.9],
                    xy_reset_counter=[254, 254, 255, 0]),
            dataset('estimator_status', t, reset_count_pos_ne=[254, 254, 255, 0],
                    reset_count_pod_d=[7, 7, 7, 7]),
            dataset('vehicle_air_data', t, baro_alt_meter=[-100, -99, -98, -97]),
            dataset('estimator_aid_src_ev_hgt', t, observation=[1, 0, -1, -2]),
            dataset('vehicle_imu_status', t, instance=0, temperature_accel=[35, 35, 36, 36]),
            dataset('sensors_status_imu', t, **{
                'accel_healthy[0]': [1]*4, 'accel_healthy[1]': [0, 1, 1, 0],
                'accel_healthy[2]': [0]*4, 'accel_inconsistency_m_s_s[0]': [.1]*4,
                'accel_inconsistency_m_s_s[1]': [.1]*4, 'accel_inconsistency_m_s_s[2]': [0]*4}),
        ]
        r = Report(0, 3)
        signals = ulog.Signals(r, data, 0)
        signals.ekf()
        signals.imu()
        self.assertEqual(metrics(r)['水平位置重置增量'], 2)
        self.assertEqual(metrics(r)['垂直位置重置增量'], 0)
        self.assertEqual([e['t'] for e in r.events], [2., 3.])
        for key in ('local', 'baro', 'ev_obs'):
            np.testing.assert_allclose(r.series['ulog.height.' + key][1], [0, 1, 2, 3])
        np.testing.assert_allclose(r.series['ulog.accel.inconsistency.0'][1], [np.nan, .1, .1, np.nan])
        self.assertNotIn('ulog.accel.inconsistency.2', r.series)
        self.assertEqual(r.info['ulog.accel.temperature.0']['unit'], '°C')

    def test_pair_only_and_clock_ned_and_attitude_conversions(self):
        clock = [5., 6., 7., 8.]
        q = np.sqrt(.5)
        log = SimpleNamespace(file_corruption=False, data_list=[
            dataset('vehicle_local_position', clock, x=[1]*4, y=[2]*4, z=[3]*4),
            dataset('vehicle_local_position_setpoint', clock, vx=[1]*4, vy=[2]*4, vz=[-3]*4),
            dataset('vehicle_attitude', clock, **{'q[0]': [q]*4, 'q[1]': [0]*4,
                                                  'q[2]': [0]*4, 'q[3]': [q]*4}),
            dataset('vehicle_angular_velocity', clock, **{'xyz[1]': [np.pi]*4}),
            dataset('vehicle_thrust_setpoint', clock, **{'xyz[2]': [-.3]*4}),
            dataset('actuator_motors', clock, **{'control[0]': [.27]*4, 'control[1]': [np.nan]*4}),
        ])
        r = Report(106*10**9, 1.)
        with patch('pyulog.ULog', return_value=log) as reader:
            control.analyze(r, 'test.ulg', None)
            reader.assert_not_called()
            control.analyze(r, 'test.ulg', 100*10**9)
            self.assertIn('vehicle_rates_setpoint', reader.call_args.kwargs['message_name_filter_list'])
        for key, value in [('x', 2), ('y', 1), ('z', -3), ('sp.vx', 2), ('sp.vy', 1), ('sp.vz', 3),
                           ('yaw', 90), ('rate.pitch', 180), ('thrust', .3), ('motor.1', .27)]:
            times, samples = r.series['ulog.' + key]
            np.testing.assert_allclose(times, [0., 1.])
            np.testing.assert_allclose(samples, [value]*2)
        self.assertNotIn('ulog.motor.2', r.series)

    def test_selected_ekf_only_rejection_events_and_missing_fusion(self):
        t = np.arange(5)
        r = Report(0, 4)
        data = [
            dataset('estimator_selector_status', t, primary_instance=[1]*5),
            dataset('estimator_aid_src_ev_yaw', t, 0, fused=[1]*5),
            dataset('estimator_aid_src_ev_yaw', t, 1, innovation=[np.pi/2]*5,
                    fused=[1, 0, 0, 0, 1], innovation_rejected=[0, 1, 1, 0, 0]),
        ]
        ulog.Signals(r, data, 0).ekf()
        np.testing.assert_allclose(r.series['ulog.ev_yaw.innovation.0'][1], np.full(5, 90.))
        self.assertEqual(metrics(r)['EV 航向融合记录'], 2)
        self.assertEqual(metrics(r)['EV 航向拒绝记录'], 2)
        self.assertEqual([e['t'] for e in r.events], [1.])
        data[0] = dataset('estimator_selector_status', t, primary_instance=[1, 1, 0, 0, 0])
        switched = Report(0, 4)
        ulog.Signals(switched, data, 0).ekf()
        self.assertTrue(switched.warnings)
        self.assertFalse(switched.series)


class SignalTests(unittest.TestCase):
    def test_analytic_first_order_unit_response_and_weak_excitation(self):
        # Adapted from Log analysis/tests/test_step_response.py.
        x = np.random.default_rng(3).normal(0, .4, 6000)
        dt, tau = .005, .05
        alpha = dt/(tau+dt)
        y = lfilter([alpha], [1., alpha-1], x)
        result = step_response.identify(x, y, dt, rates=True)
        self.assertIsNotNone(result)
        self.assertAlmostEqual(result['rise'], tau*np.log(9), delta=.025)
        self.assertAlmostEqual(result['gain'], 1., delta=.1)
        self.assertLess(result['overshoot'], .05)
        self.assertIsNone(step_response.identify(x*.01, y, dt, rates=True))
        self.assertIsNone(step_response.identify(x[:1000], y[:1000], dt, rates=True))

    def test_oscillating_tail_does_not_report_settling(self):
        t = np.arange(100)*.01
        response = np.ones(100)
        response[:5] = [0, .1, .5, .9, 1.3]
        response[-1] = .8
        result = step_response.metrics(t, response)
        self.assertAlmostEqual(result['rise'], .02)
        self.assertAlmostEqual(result['overshoot'], .3)
        self.assertIsNone(result['settling'])

    def test_lag_and_phase_sign(self):
        t = np.arange(2000)*.01
        x = np.sin(2*np.pi*2*t)
        y = np.sin(2*np.pi*2*(t-.05))
        result = step_response.frequency_response(x, y, .01, .15)
        self.assertAlmostEqual(result['lag'], .05, delta=.01)
        self.assertAlmostEqual(result['phase'][result['peak']], -36., delta=1.)
        self.assertIsNone(step_response.frequency_response(x, 0*x, .01, .15))

    def test_gaps_never_count_as_fresh_data(self):
        t = np.r_[np.arange(0., 3., .05), np.arange(10000., 10002., .05)]
        y = np.sin(t)
        self.assertIsNone(step_response.uniform([(t, y)]))
        for step in (True, False):
            values = step_response.sample(t, y, np.array([-1., 0., 5000., 10003.]), step=step)
            np.testing.assert_allclose(values, [np.nan, 0., np.nan, np.nan])
        y[30] = np.nan
        self.assertIsNone(step_response.uniform([(t, y)], 2.5))

    def test_single_bag_spectra_and_no_false_inner_loop(self):
        r = Report(0, 20.)
        t = np.arange(2000)*.01
        x = np.sin(2*np.pi*3*t)
        y = np.roll(x, 5)
        r.add('sp.vx', t, x, '前馈', 'm/s')
        r.add('px4.vx', t, y, '实测', 'm/s')
        r.add('err.vx', t, y-x, '误差', 'm/s')
        control.analyze(r)
        self.assertAlmostEqual(metrics(r)['本地速度 VX 主峰'], 3., places=4)
        self.assertAlmostEqual(r.series['fft.px4.vx'][1].max(), 1., places=3)
        self.assertIn('psd.err.vx', r.series)
        self.assertIn('phase.sp.vx', r.series)
        self.assertFalse(any(c['kind'] == 'response' for c in r.charts))
        h = next(c for c in r.charts if c['kind'] == 'heatmap')
        self.assertEqual(h['z'].shape, (len(h['f']), len(h['t'])))
        self.assertTrue(np.isfinite(h['z']).all())
        self.assertAlmostEqual(h['f'][np.argmax(h['z'].mean(axis=1))], 3., delta=.5)

    def test_inner_loop_requires_airborne_broadband_input(self):
        t = np.arange(0., 30., .01)
        x = np.random.default_rng(4).normal(0., .3, len(t))
        y = lfilter([.1], [1., -.9], x)
        for enabled, broadband in ((False, True), (True, False), (True, True)):
            with self.subTest(enabled=enabled, broadband=broadband):
                r = Report(0, 30.)
                r.span(4., 29., '空中', 'airborne')
                r.add('ulog.enabled.velocity', t, np.full_like(t, enabled), '速度环')
                ref = x if broadband else np.sin(2*np.pi*t)
                r.add('ulog.sp.vx', t, ref, '目标')
                r.add('ulog.vx', t, y if broadband else np.roll(ref, 5), '实测')
                control.analyze(r)
                steps = [c for c in r.charts if c['kind'] == 'response']
                self.assertEqual(len(steps), int(enabled and broadband))
                if steps:
                    self.assertIn('4.00–', steps[0]['note'])

    def test_raw_livox_units_and_rate_gap(self):
        t = np.arange(0., 8., .005)
        accel = SimpleNamespace(x=0., y=0., z=1.)
        gyro = SimpleNamespace(x=0., y=.1, z=0.)
        msg = SimpleNamespace(linear_acceleration=accel, angular_velocity=gyro)
        r = Report(0., 8.)
        rows = {'/livox/imu': [(s, msg) for s in t if s < 3 or s > 6]}
        control.analyze(r, rows=rows)
        self.assertEqual(r.info['livox.accel.z']['unit'], 'g')
        self.assertEqual(r.info['livox.gyro.y']['unit'], 'rad/s')
        self.assertNotIn('psd.livox.gyro.y', r.series)

    def test_ellipse_and_hold_exclude_ground_and_moving_target(self):
        t = np.arange(0., 20., .025)
        r = Report(0, 20.)
        r.add('state.air', t, (t >= 2) & (t < 15), '空中', step=True)
        for a, scale in zip('xyz', (1., 1., 0.)):
            sp = np.maximum(0., t-12.)
            error = scale*.02*np.sin(2*np.pi*.5*t)
            r.add('sp.'+a, t, sp, '参考')
            r.add('px4.'+a, t, sp+error, '实测')
            r.add('err.'+a, t, error, '误差')
        control.analyze(r)
        self.assertEqual(len(r.ranges), 1)
        self.assertEqual(r.ranges[0]['start'], 2.)
        self.assertEqual(r.ranges[0]['end'], 12.)
        self.assertAlmostEqual(metrics(r)['水平长轴方向（从 +X 逆时针）'], 45.)
        self.assertAlmostEqual(metrics(r)['长轴振幅'], np.sqrt(2)*20.)
        self.assertAlmostEqual(metrics(r)['X 峰峰值'], 40.)
        self.assertIn('hold.ellipse.x', r.series)
        self.assertAlmostEqual(r.series['hold.swing'][0][0], 2.5)
        self.assertIsNone(control.ellipse(np.zeros((100, 2)))[2])


if __name__ == '__main__':
    unittest.main()
