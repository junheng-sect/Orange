"""Selected PX4 signals on the primary bag clock.

Adapted from Log analysis/tools/{ulog_signals,alignment_logs}.py and
scripts/{summarize_flight_health,analyze_tether_test2}.py. The caller verifies
the recording pair. Do not infer an offset from a response being analysed.
"""

import numpy as np

from .model import Report
from .sections import SPECS, ULOG_SECTIONS

AXES = ('roll', 'pitch', 'yaw')
NAMES = ('横滚', '俯仰', '偏航')
TRACK = 'PX4 内部目标'
ATT = '姿态与角速度'
POWER = '动力与分配'
EKF = 'EKF 融合'
IMU = '惯性传感器'
SOURCES = {
    'ev_pos': ('EV 水平位置', 'm', ('北', '东')),
    # EV velocity can be supplied in BODY_FRD. Preserve the logged components
    # rather than interpreting estimator innovations as a local ENU vector.
    'ev_vel': ('EV 速度', 'm/s', ('分量 0', '分量 1', '分量 2')),
    'ev_hgt': ('EV 高度', 'm', ('下',)),
    'ev_yaw': ('EV 航向', '°', ('航向',)),
    'baro_hgt': ('气压高度', 'm', ('下',)),
}
SECTION_TOPICS = {key: set(spec['ulog']) for key, spec in SPECS.items() if spec['ulog']}
TOPICS = set().union(*SECTION_TOPICS.values())
GROUPS = {TRACK: 'px4', ATT: 'attitude', POWER: 'power', IMU: 'imu', EKF: 'ekf'}
# Exact names only. Do not expose calibration serials, device IDs or arbitrary
# user-defined parameters through the browser.
PARAMS = set("""
    MPC_XY_P MPC_Z_P MPC_THR_HOVER MPC_THR_MAX MPC_THR_MIN MPC_USE_HTE
    MPC_XY_VEL_MAX MPC_XY_CRUISE MPC_Z_VEL_MAX_UP MPC_Z_VEL_MAX_DN
    MPC_ACC_HOR MPC_ACC_HOR_MAX MPC_ACC_UP_MAX MPC_ACC_DOWN_MAX MPC_JERK_MAX
    MPC_TKO_SPEED MPC_TKO_RAMP_T MPC_LAND_SPEED MPC_TILTMAX_AIR MPC_TILTMAX_LND
    MPC_VELD_LP MPC_VEL_LP MC_YAW_WEIGHT MC_YAW_TQ_CUTOFF MC_AIRMODE
    MC_RR_INT_LIM MC_PR_INT_LIM MC_YR_INT_LIM
    EKF2_EV_CTRL EKF2_EV_DELAY EKF2_EV_NOISE_MD EKF2_EV_QMIN EKF2_DELAY_MAX
    EKF2_EV_POS_X EKF2_EV_POS_Y EKF2_EV_POS_Z EKF2_EVA_NOISE EKF2_EVP_NOISE
    EKF2_EVV_NOISE EKF2_EVP_GATE EKF2_EVV_GATE EKF2_HGT_REF EKF2_BARO_CTRL
    EKF2_BARO_DELAY EKF2_BARO_NOISE EKF2_BARO_GATE EKF2_GPS_CTRL EKF2_RNG_CTRL
    EKF2_IMU_CTRL EKF2_MULTI_IMU EKF2_ACC_NOISE EKF2_GYR_NOISE EKF2_ACC_B_NOISE
    EKF2_GYR_B_NOISE EKF2_TAU_POS EKF2_TAU_VEL EKF2_PREDICT_US
    IMU_ACCEL_CUTOFF IMU_GYRO_CUTOFF IMU_DGYRO_CUTOFF IMU_GYRO_RATEMAX
""".split())
PARAMS.update(f'MC_{axis}{name}' for axis in ('ROLL', 'PITCH', 'YAW')
              for name in ('_P', 'RATE_P', 'RATE_I', 'RATE_D', 'RATE_K', 'RATE_FF', 'RATE_MAX'))
PARAMS.update(f'MPC_{axis}_VEL_{term}_ACC' for axis in ('XY', 'Z') for term in 'PID')


def _angles(q):
    """PX4 q(w,x,y,z), FRD to NED. Leave malformed samples missing."""
    n = np.linalg.norm(q, axis=0)
    w, x, y, z = q / np.where(np.isfinite(n) & (n > 1e-6), n, np.nan)
    return np.degrees([
        np.arctan2(2 * (w*x + y*z), 1 - 2 * (x*x + y*y)),
        np.arcsin(np.clip(2 * (w*y - x*z), -1., 1.)),
        np.arctan2(2 * (w*z + x*y), 1 - 2 * (y*y + z*z)),
    ])


class Signals:
    """Map only present, finite fields. Old firmware may omit entire topics."""

    def __init__(self, report: Report, datasets, offset_ns, sections=None):
        self.r = report
        self.sections = ULOG_SECTIONS if sections is None else sections
        self.data = {}
        delta = (int(offset_ns) - int(report.start_ns)) * 1e-9
        for d in datasets:
            if not len(d.data.get('timestamp', ())):
                continue
            t = np.asarray(d.data['timestamp'], dtype=float) * 1e-6 + delta
            order = np.flatnonzero((t >= 0) & (t <= report.duration))
            if not len(order):
                continue
            if (np.diff(t[order]) < 0).any():
                report.warn(f'ULog {d.name}[{d.multi_id}] 时间回退，跳过该数据流。')
                continue
            # Keep the last value at a duplicated timestamp.
            ix = order[np.r_[np.diff(t[order]) > 0, True]]
            self.data[d.name, d.multi_id] = (t[ix], ix, d.data)
        selected = self.data.get(('estimator_selector_status', 0))
        self.estimator = 0
        if selected and 'primary_instance' in selected[2]:
            ids = np.unique(selected[2]['primary_instance'][selected[1]])
            if len(ids) == 1:
                self.estimator = int(ids[0])
            else:
                self.estimator = None
                if 'ekf' in self.sections:
                    report.warn('ULog 存在主 EKF 实例切换，已省略跨实例的融合分析。')

    def field(self, topic, field, instance=0):
        if topic.startswith('estimator_'):
            instance = self.estimator
        item = self.data.get((topic, instance))
        if not item or field not in item[2]:
            return None
        t, ix, data = item
        return t, np.asarray(data[field][ix], dtype=float), f'{topic}[{instance}].{field}'

    def add(self, topic, field, key, label, unit='', *, scale=1., step=False, frame='', instance=0):
        values = self.field(topic, field, instance)
        if values is None or not np.isfinite(values[1]).any():
            return None
        t, y, source = values
        return self.r.add('ulog.' + key, t, y * scale, label, unit, source, step=step, frame=frame)

    def plot(self, group, title, keys, note=''):
        present = [k for k in keys if k]
        if present and GROUPS[group] in self.sections:
            self.r.plot(group, title, present, note=note, unit=self.r.info[present[0]]['unit'])

    def tracking(self):
        if self.sections & {'hold', 'response'}:
            self.add('vehicle_control_mode', 'flag_armed', 'enabled.armed', 'flag_armed', step=True)
            self.add('vehicle_land_detected', 'landed', 'landed', '已着陆', step=True)
        if 'response' in self.sections:
            for name in ('velocity', 'rates'):
                field = 'flag_control_' + name + '_enabled'
                self.add('vehicle_control_mode', field, 'enabled.' + name, field, step=True)
        valid = []
        for prefix, component, label, unit in (('', 'position', '位置', 'm'), ('v', 'velocity', '速度', 'm/s')):
            if 'px4' not in self.sections and ('response' if prefix else 'hold') not in self.sections:
                continue
            for axes in ('xy', 'z'):
                name = ('v_' if prefix else '') + axes + '_valid'
                valid.append(self.add('vehicle_local_position', name, 'valid.' + name,
                                      axes.upper()+' '+label, step=True))
            for axis, i, sign in zip('xyz', (1, 0, 2), (1, 1, -1)):
                # ULog local vectors are NED. Convert once to match MAVROS ENU.
                key, field = prefix + axis, prefix + 'xyz'[i]
                keys = [self.add(topic, field_name, group + key, name, unit,
                                 frame='ENU', scale=sign, step=step) for topic, field_name, group, name, step in (
                    ('trajectory_setpoint', f'{component}[{i}]', 'traj.', '轨迹输入', True),
                    ('vehicle_local_position_setpoint', field, 'sp.', '控制器目标', True),
                    ('vehicle_local_position', field, '', '本地估计', False),
                )]
                self.plot(TRACK, label + ' · ' + key.upper(), keys,
                          'ULog 本地 NED 已转 ENU。轨迹输入速度可含前馈，速度环使用控制器目标。')
        self.plot(TRACK, '本地估计有效标志', valid)
        if 'px4' not in self.sections:
            return
        for axis, i, sign in zip('xyz', (1, 0, 2), (1, 1, -1)):
            keys = [self.add(topic, field, key + axis, name, 'm/s²', scale=sign, frame='ENU', step=step)
                    for topic, field, key, name, step in (
                        ('trajectory_setpoint', f'acceleration[{i}]', 'traj.a', '轨迹前馈', True),
                        ('vehicle_local_position_setpoint', f'acceleration[{i}]', 'sp.a', '控制器目标', True),
                        ('vehicle_local_position', 'a' + 'xyz'[i], 'a', '本地估计', False))]
            self.plot(TRACK, '加速度 · A' + axis.upper(), keys,
                      '控制器设定值包含起降和停桨期间的特殊指令，实测运动请参考本地估计。')

    def angles(self):
        for topic, q, prefix, label in (('vehicle_attitude', 'q', '', '估计'),
                                        ('vehicle_attitude_setpoint', 'q_d', 'sp.', '目标')):
            quat = [self.field(topic, f'{q}[{i}]') for i in range(4)]
            if any(v is None for v in quat):
                continue
            for axis, values in zip(AXES, _angles(np.array([v[1] for v in quat]))):
                if 'attitude' not in self.sections and (prefix or axis == 'yaw'):
                    continue
                if np.isfinite(values).any():
                    self.r.add('ulog.' + prefix + axis, quat[0][0], values, label, '°',
                               topic + '.' + q, frame='FRD → NED')

    def attitude(self):
        if self.sections & {'attitude', 'winch'}:
            self.angles()
        integral = []
        for i, (axis, name) in enumerate(zip(AXES, NAMES)):
            if not self.sections & {'attitude', 'response', 'spectrum'} and not (
                    'ugv' in self.sections and axis == 'pitch'):
                continue
            angles = [k for k in ('ulog.sp.' + axis, 'ulog.' + axis) if k in self.r.series]
            self.plot(ATT, name + '角', angles, 'PX4 原生 FRD / NED，偏航从北顺时针计，±180° 处换向显示。')
            keys = [self.add(topic, field, prefix + axis, label, '°/s', scale=180/np.pi, frame='FRD')
                    for topic, field, prefix, label in (
                        ('vehicle_rates_setpoint', axis, 'sp.rate.', '目标'),
                        ('vehicle_angular_velocity', f'xyz[{i}]', 'rate.', '实测'))]
            self.plot(ATT, name + '角速度', keys, '机体系 FRD')
            integral.append(self.add('rate_ctrl_status', axis + 'speed_integ', 'integ.' + axis, name))
        self.plot(ATT, '角速度控制器积分项', integral, 'rate_ctrl_status 直接记录的积分项。')

    def thrust(self):
        return self.add('vehicle_thrust_setpoint', 'xyz[2]', 'thrust', '归一化推力', scale=-1.)

    def motors(self):
        return [self.add('actuator_motors', f'control[{i}]', f'motor.{i+1}', f'M{i+1}')
                for i in range(12)]

    def power(self):
        if 'ulog.enabled.armed' not in self.r.series:
            self.add('vehicle_control_mode', 'flag_armed', 'enabled.armed', 'flag_armed', step=True)
        self.plot(POWER, '向上推力指令', [self.thrust()], '机体系 −Z 指令，不能据此推算实测拉力。')
        self.plot(POWER, '力矩指令', [
            self.add('vehicle_torque_setpoint', f'xyz[{i}]', 'torque.' + axis, name, frame='FRD')
            for i, (axis, name) in enumerate(zip(AXES, NAMES))])
        motors = self.motors()
        self.plot(POWER, '各电机归一化指令', motors, '只展示有记录的控制量。转速和实际输出需独立反馈。')
        active = [k for k in motors if k]
        if len(active) > 1:
            t = self.r.series[active[0]][0]
            spread = np.ptp([self.r.series[k][1] for k in active], axis=0)
            if np.isfinite(spread).any():
                key = self.r.add('ulog.motor_spread', t, spread, '最大 − 最小', '',
                                 'actuator_motors.control')
                self.plot(POWER, '电机指令差异', [key], '同一时刻各已用通道的极差，缺测时留空。')
                self.r.metric(POWER, '全程电机指令极差 P95', np.nanpercentile(spread, 95))
        allocator = 'control_allocator_status'
        achieved = [self.add(allocator, key + '_setpoint_achieved', key + '_achieved', name, step=True)
                    for key, name in (('torque', '力矩'), ('thrust', '推力'))]
        self.plot(POWER, '控制分配达成标志', achieved, '1 表示控制分配器报告已达成。')
        for kind, label in (('torque', '力矩'), ('thrust', '推力')):
            self.plot(POWER, '未分配' + label, [
                self.add(allocator, f'unallocated_{kind}[{i}]', f'unallocated.{kind}.{axis}', axis, frame='FRD')
                for i, axis in enumerate('XYZ')])
        saturations = []
        for i in range(16):
            field = f'actuator_saturation[{i}]'
            item = self.field(allocator, field)
            if item is not None and np.any(item[1] != 0):
                saturations.append(self.add(allocator, field, f'saturation.{i}', f'通道 {i+1}', step=True))
        self.plot(POWER, '执行器饱和标志', saturations, '仅列出出现非零状态的分配通道。')
        for field, key, name, unit, scale in (
                ('voltage_v', 'voltage', '电池电压', 'V', 1.),
                ('current_a', 'current', '电池电流', 'A', 1.),
                ('remaining', 'remaining', '电池余量', '%', 100.)):
            self.plot(POWER, name, [self.add('battery_status', field, key, name, unit, scale=scale)])
        self.battery()

    def battery(self):
        """Use the logged discharge counter, and measure sag from pre-arm voltage."""
        connected = self.field('battery_status', 'connected')
        online = connected[1] == 1 if connected else True
        counter = self.field('battery_status', 'discharged_mah')
        if counter:
            t, y, source = counter
            ok = online & np.isfinite(y) & (y >= 0)
            if ok.sum() > 1 and (np.diff(y[ok]) >= 0).all():
                used = np.where(ok, y - y[ok][0], np.nan)
                key = self.r.add('ulog.used_mah', t, used, '本段耗电量', 'mAh', source)
                self.plot(POWER, '累计耗电量', [key], '飞控电量计与共同时间段首个有效值之差。')
                self.r.metric(POWER, '本段耗电量', used[ok][-1], 'mAh')
            elif ok.sum() > 1:
                self.r.warn('电池累计放电量发生回退，省略本段耗电量。')
        if 'ulog.voltage' not in self.r.series:
            return
        t, voltage = self.r.series['ulog.voltage']
        ok = online & np.isfinite(voltage) & (voltage > 0)
        if 'ulog.current' in self.r.series:
            current = self.r.series['ulog.current'][1]
            watts = np.where(ok & (current >= 0), voltage*current, np.nan)
            if np.isfinite(watts).any():
                key = self.r.add('ulog.power', t, watts, '放电功率', 'W',
                                 'battery_status.voltage_v × current_a')
                self.plot(POWER, '电池放电功率', [key], '同一帧电压乘电流，断连和负电流留空。')
                self.r.metric(POWER, '峰值放电功率', np.nanmax(watts), 'W')
        armed = self.r.series.get('ulog.enabled.armed')
        if armed is None or armed[1][0] != 0 or not (armed[1] == 1).any():
            return
        start = armed[0][armed[1] == 1][0]
        ends = armed[0][(armed[0] > start) & (armed[1] == 0)]
        stop = ends[0] if len(ends) else armed[0][-1]
        before = ok & (t < start) & (t >= start-3)
        during = ok & (t >= start) & (t < stop)
        if before.sum() >= 2 and during.any():
            baseline = np.median(voltage[before])
            sag = np.where(during, baseline-voltage, np.nan)
            key = self.r.add('ulog.sag', t, sag, '相对压降', 'V', 'battery_status.voltage_v')
            self.plot(POWER, '首次解锁期间的相对压降', [key],
                      f'基线为解锁前 3 s 内有效电压中位数 {baseline:.2f} V。含电量变化与负载影响。')
            self.r.metric(POWER, '首次解锁段最大压降', np.nanmax(sag), 'V')

    def resets(self):
        keys = []
        for field, fallback, label in (
                ('xy', 'pos_ne', '水平位置'), ('z', 'pod_d', '垂直位置'),
                ('vxy', 'vel_ne', '水平速度'), ('vz', 'vel_d', '垂直速度'),
                ('heading', None, '航向'), ('quat', 'quat', '姿态')):
            topic = 'vehicle_attitude' if field == 'quat' else 'vehicle_local_position'
            counter = self.field(topic, field + '_reset_counter')
            if counter is None and fallback:
                counter = self.field('estimator_status', 'reset_count_' + fallback)
            if counter is None:
                continue
            t, values, source = counter
            # The counters are uint8. An initial non-zero value predates this log.
            delta = np.diff(values)
            delta[(values[:-1] == 255) & (values[1:] == 0)] = 1
            for i in np.flatnonzero(delta != 0):
                event = f'重置 +{int(delta[i])}' if delta[i] > 0 else '计数器回退'
                self.r.event(t[i+1], 'EKF ' + label + event, 'warn')
            keys.append(self.r.add('ulog.reset.'+field, t, values, label, '次', source, step=True))
            self.r.metric(EKF, label + '重置增量', int(delta[delta > 0].sum()), '次')
        self.plot(EKF, 'EKF 状态重置计数器', keys, '显示原始累计值，事件和增量只统计记录段内的变化。')

    def heights(self):
        keys = []
        for topic, field, label, key, sign in (
                ('vehicle_local_position', 'z', '本地估计', 'local', -1.),
                ('vehicle_air_data', 'baro_alt_meter', '气压计', 'baro', 1.),
                ('estimator_aid_src_baro_hgt', 'observation', 'EKF 气压观测', 'baro_obs', -1.),
                ('estimator_aid_src_ev_hgt', 'observation', 'EKF EV 观测', 'ev_obs', -1.)):
            row = self.field(topic, field)
            if row is None:
                continue
            t, values, source = row
            valid = np.isfinite(values)
            if topic == 'vehicle_local_position':
                flag = self.field(topic, 'z_valid')
                if flag:
                    valid &= flag[1] == 1
            if not valid.any():
                continue
            h = np.where(valid, sign*(values-values[valid][0]), np.nan)
            keys.append(self.r.add('ulog.height.' + key, t, h, label, 'm', source, frame='向上为正'))
        self.plot(EKF, '相对高度来源对照', keys,
                  '各通道以首个有效样本归零。高度观测是否融合请核对融合标志。')
        self.plot(EKF, '气压计气压', [
            self.add('vehicle_air_data', 'baro_pressure_pa', 'pressure', '气压', 'Pa')])
        self.plot(EKF, '气压高度偏差估计', [
            self.add('estimator_baro_bias', 'bias', 'baro_bias', '估计偏差', 'm')])

    def ekf(self):
        if self.estimator is None:
            return
        self.resets()
        self.heights()
        flag_keys = []
        flags = 'estimator_status_flags'
        for aid, (label, unit, axes) in SOURCES.items():
            flag_keys.append(self.add(flags, 'cs_' + aid, 'cs.' + aid, label, step=True))
            topic = 'estimator_aid_src_' + aid
            for field, title in (('innovation', '创新'), ('test_ratio', '检验比')):
                scale = 180/np.pi if field == 'innovation' and unit == '°' else 1.
                keys = []
                frame = 'ULog 原始分量' if aid == 'ev_vel' else 'NED'
                for i, name in enumerate(axes):
                    suffix = f'[{i}]' if len(axes) > 1 else ''
                    keys.append(self.add(topic, field + suffix, f'{aid}.{field}.{i}', name,
                                         unit if field == 'innovation' else '', scale=scale, frame=frame))
                self.plot(EKF, label + ' · ' + title, keys, f'实例 {self.estimator}，按 ULog 发布时间。')
            keys = []
            for field, name in (('fused', '融合'), ('innovation_rejected', '拒绝')):
                key = self.add(topic, field, aid + '.' + field, name, step=True)
                if key:
                    keys.append(key)
                    t, y = self.r.series[key]
                    self.r.metric(EKF, label + name + '记录', int(np.sum(y == 1)), '条')
                    if field == 'innovation_rejected':
                        for stamp in t[(y == 1) & np.r_[True, y[:-1] != 1]]:
                            prefix = '0105/ULog · ' if aid.startswith('ev_') else ''
                            self.r.event(stamp, prefix + label + '创新拒绝', 'warn')
            self.plot(EKF, label + ' · 融合与拒绝', keys,
                      '仅统计记录帧，未融合不等于被拒绝。创新反映估计一致性，绝对精度需外部真值。')
        self.plot(EKF, 'EKF 融合通道启用状态', flag_keys, '状态标志与逐条观测的 fused 分开显示。')
        for field, label in (('filter_fault_flags', '滤波器故障位'), ('timeout_flags', '超时位')):
            key = self.add('estimator_status', field, 'ekf.' + field, label, step=True)
            if key:
                t, y = self.r.series[key]
                for index in np.flatnonzero((y > 0) & np.r_[True, np.diff(y) != 0]):
                    self.r.event(t[index], f'EKF {label} 0x{int(y[index]):X}', 'warn')
        for kind, name, unit in (('gyro', '陀螺仪', 'rad/s'), ('accel', '加速度计', 'm/s²')):
            self.plot(EKF, name + '零偏估计', [
                self.add('estimator_sensor_bias', f'{kind}_bias[{i}]', f'bias.{kind}.{axis}', axis, unit)
                for i, axis in enumerate('XYZ')])

    def imu(self):
        for field, key, label, unit in (('accelerometer_m_s2', 'accel', '加速度', 'm/s²'),
                                        ('gyro_rad', 'gyro', '角速度', 'rad/s')):
            self.plot(IMU, '飞控 IMU · ' + label, [
                self.add('sensor_combined', f'{field}[{i}]', f'{key}.{axis}', axis.upper(), unit, frame='FRD')
                for i, axis in enumerate('xyz')])
            if 'imu' not in self.sections:
                continue
            ids = sorted(i for name, i in self.data if name == 'vehicle_imu_status')
            vibration = []
            for instance in ids:
                vibration.append(self.add('vehicle_imu_status', key + '_vibration_metric',
                                          f'{key}.vibration.{instance}', f'IMU {instance}', instance=instance))
            self.plot(IMU, '飞控 IMU · ' + label + '振动指标', vibration,
                      '按 vehicle_imu_status 实例显示，实例序号不代表优先级。')
            sensor = '加速度计' if key == 'accel' else '陀螺仪'
            self.plot(IMU, sensor + '温度', [
                self.add('vehicle_imu_status', 'temperature_' + key, f'{key}.temperature.{i}',
                         f'IMU {i}', '°C', instance=i) for i in ids])
            self.consistency(key, sensor, unit)
            device = self.field('estimator_status', key + '_device_id')
            if device:
                selected = {int(i) for i in np.unique(device[1]) if np.isfinite(i) and i > 0}
                for instance in ids:
                    field = self.field('vehicle_imu_status', key + '_device_id', instance)
                    if field and selected.intersection(field[1]):
                        self.r.metric(IMU, f'EKF 使用过的{label}设备', f'IMU {instance}')
        if 'imu' not in self.sections:
            return
        self.plot(IMU, '飞控 IMU · 削顶位掩码', [
            self.add('sensor_combined', f + '_clipping', f + '.clip', n, step=True)
            for f, n in (('accelerometer', '加速度计'), ('gyro', '陀螺仪'))])

    def consistency(self, key, sensor, unit):
        topic = 'sensors_status_imu'
        field = 'accel_inconsistency_m_s_s' if key == 'accel' else 'gyro_inconsistency_rad_s'
        healthy = [self.field(topic, f'{key}_healthy[{i}]') for i in range(4)]
        if sum(h is not None for h in healthy) < 2:
            return
        count = np.sum([h[1] == 1 for h in healthy if h], axis=0)
        keys = []
        for i, flag in enumerate(healthy):
            row = self.field(topic, f'{field}[{i}]')
            if not row or not flag:
                continue
            t, y, source = row
            values = np.where((count >= 2) & (flag[1] == 1), y, np.nan)
            if np.isfinite(values).any():
                keys.append(self.r.add(f'ulog.{key}.inconsistency.{i}', t, values,
                                       f'通道 {i}', unit, source))
        self.plot(IMU, sensor + '多实例一致性', keys,
                  'PX4 记录的各通道相对均值偏差，仅显示至少两个健康通道同时在线的时段。')


def load(report: Report, path, offset_ns, sections=None):
    """Use pyulog only for a verified pair. ROS-only reports do not require it."""
    selected = ULOG_SECTIONS if sections is None else ULOG_SECTIONS.intersection(sections)
    if not selected:
        return
    from pyulog import ULog

    topics = set().union(*(SECTION_TOPICS[key] for key in selected))
    log = ULog(str(path), message_name_filter_list=sorted(topics))
    if log.file_corruption:
        raise ValueError('ULog 数据损坏')
    report.firmware = str(getattr(log, 'msg_info_dict', {}).get('ver_sw') or '')[:12]
    signals = Signals(report, (d for d in log.data_list if d.name in topics), offset_ns, selected)
    if not signals.data:
        if not selected.intersection(GROUPS.values()):
            return
        raise ValueError('共同时间段内没有支持的 PX4 数据')
    report.ulog_params = {
        k: float(v) for k, v in getattr(log, 'initial_parameters', {}).items()
        if k in PARAMS and isinstance(v, (int, float, np.integer, np.floating)) and np.isfinite(v)
    }
    if selected & {'px4', 'hold', 'response'}:
        signals.tracking()
    if selected & {'attitude', 'response', 'winch', 'ugv', 'spectrum'}:
        signals.attitude()
    if 'power' in selected:
        signals.power()
    else:
        if 'winch' in selected:
            signals.thrust()
        if 'spectrum' in selected:
            signals.motors()
    if 'ekf' in selected:
        signals.ekf()
    if selected & {'imu', 'spectrum'}:
        signals.imu()
