"""Offline hold, vibration and controller diagnostics.

Based on Log analysis/scripts/analyze_posctl_hold.py, analyze_control_frequency.py
and analyze_vsp_step_response.py. No dependency on an external archive checkout.
"""
import numpy as np
from scipy import signal

from . import step_response as response
from . import ulog
from .model import Report
from .sections import ULOG_SECTIONS, section_inputs

TOPICS = {t for t in section_inputs(['imu']) if t.startswith('/')}
HOLD, SPECTRA, STFT, LOOP = '悬停与摆动', '频谱与峰值', '时频图', '控制响应'


def topics(sections=None):
    return TOPICS if sections is None or not {'imu', 'spectrum'}.isdisjoint(sections) else set()


def _gate(r, t, names):
    valid = np.ones(len(t), bool)
    for name in names:
        if name in r.series:
            valid &= response.sample(*r.series[name], t, step=True) == 1
        elif name.startswith('state.'):
            kind = {'state.air': 'airborne', 'state.armed': 'armed', 'state.offboard': 'mode'}[name]
            spans = [s for s in r.ranges if s['kind'] == kind]
            if spans:
                active = np.zeros(len(t), bool)
                for span in spans:
                    if kind != 'mode' or span['label'] == 'OFFBOARD':
                        active |= (t >= span['start']) & (t < span['end'])
                valid &= active
    return valid


def _imu(r, rows, display=True):
    for topic, prefix, title, accel_unit in (
            ('/livox/imu', 'livox', 'Livox', 'g'),
            ('/mavros/imu/data', 'mavimu', 'MAVROS', 'm/s²')):
        messages = rows.get(topic)
        if not messages:
            continue
        t = np.asarray([s for s, _ in messages])
        frame = getattr(getattr(messages[0][1], 'header', None), 'frame_id', '')
        for field, key, label, unit in (('linear_acceleration', 'accel', '加速度', accel_unit),
                                        ('angular_velocity', 'gyro', '角速度', 'rad/s')):
            if not hasattr(messages[0][1], field):
                continue
            vectors = [getattr(msg, field) for _, msg in messages]
            if prefix == 'livox' and key == 'accel':
                # The Orange Livox driver keeps raw SDK acceleration in g.
                magnitude = np.median([np.hypot(np.hypot(v.x, v.y), v.z) for v in vectors[:200]])
                if not .5 <= magnitude <= 1.5:
                    unit = '原始值'
            keys = [r.add(f'{prefix}.{key}.{axis}', t, [getattr(v, axis) for v in vectors],
                          axis.upper(), unit, topic + '.' + field, frame=frame) for axis in 'xyz']
            note = '按 Orange Livox 驱动原始 g 记录。' if unit == 'g' else ''
            if display:
                r.plot(ulog.IMU, title + ' · ' + label, keys, note=note, unit=unit)


def ellipse(xy):
    """Gaussian 95% covariance ellipse, centre, major axis and its direction."""
    values, vectors = np.linalg.eigh(np.cov(xy.T))
    theta = np.linspace(0, 2*np.pi, 181)
    radii = np.sqrt(-2*np.log(.05) * np.maximum(0., values))
    outline = ((np.array([np.cos(theta), np.sin(theta)]).T * radii) @ vectors.T
               + xy.mean(axis=0))
    direction = vectors[:, 1]
    angle = np.degrees(np.arctan2(direction[1], direction[0])) % 180
    if values[1] <= 1.05*values[0] or values[1] < 1e-14:
        angle = None
    return outline, direction, angle


def _hold_detail(r, index, times, errors):
    """Describe the longest identified hold in the local ENU frame."""
    xy = errors[:, :2]*1000
    outline, direction, angle = ellipse(xy)
    radius = np.linalg.norm(xy, axis=1)
    keys = []
    for name, label, p in (('delta', '水平误差', xy), ('ellipse', '95% 椭圆', outline)):
        t = times if name == 'delta' else np.linspace(times[0], times[-1], len(p))
        keys.append([r.add(f'hold.{name}.{a}', t, p[:, i], label + ' ' + a.upper(), 'mm',
                           '悬停 XY 误差', frame='ENU') for i, a in enumerate('xy')])
    r.plot(HOLD, f'最长保持段 #{index} · XY 误差与 95% 椭圆', keys, kind='xy', unit='mm',
           note=f'{times[0]:.2f}–{times[-1]:.2f} s，剔除起始 0.5 s。按二维正态协方差绘制，'
                '椭圆以误差均值为中心，描述离散程度，不代表绝对精度。')
    r.metric(HOLD, '最长段 XY 误差 P95', np.percentile(radius, 95), 'mm')
    r.metric(HOLD, '最长段 XY 误差 RMS', np.sqrt(np.mean(radius**2)), 'mm')
    r.metric(HOLD, '水平长轴方向（从 +X 逆时针）', angle if angle is not None else '方向不明显',
             '°' if angle is not None else '')
    for i, axis in enumerate('XYZ'):
        r.metric(HOLD, axis + ' 峰峰值', np.ptp(errors[:, i])*1000, 'mm')
    if angle is None:
        return
    principal = (xy - xy.mean(axis=0)) @ direction
    key = r.add('hold.swing', times, principal, '长轴分量', 'mm', '悬停 XY 误差投影')
    r.plot(HOLD, '最长保持段 · 水平长轴摆动', [key], unit='mm',
           note='方向为无符号主轴，振幅按去均值后峰峰值的一半统计。')
    r.metric(HOLD, '长轴振幅', np.ptp(principal)/2, 'mm')
    window = response.uniform([(times, principal)], 4.)
    if window is not None:
        t, values, dt = window
        f, psd = signal.periodogram(values[0], fs=1/dt, window='hann', detrend='linear')
        band = (f >= max(.05, 2/(len(t)*dt))) & (f <= 2.5)
        if band.any() and psd[band].sum() > 1e-12:
            r.metric(HOLD, '长轴主频（0.05–2.5 Hz，至少两周期）', f[band][np.argmax(psd[band])], 'Hz')


def _holds(r):
    # In POSCTL there need not be any ROS PositionTarget messages. Use only
    # finite PX4 *position* targets in that case, never velocity-loop outputs.
    ros = all('err.' + a in r.series and 'sp.' + a in r.series and 'px4.' + a in r.series for a in 'xyz')
    actual, target = ('px4.', 'sp.') if ros else ('ulog.', 'ulog.sp.')
    if not all(p+a in r.series for p in (actual, target) for a in 'xyz'):
        return
    t = r.series[actual+'x'][0]
    if len(t) < 16:
        return
    ref = np.column_stack([response.sample(*r.series[target+a], t, step=True) for a in 'xyz'])
    if ros:
        delta = np.column_stack([response.sample(*r.series['err.'+a], t) for a in 'xyz'])
    else:
        delta = np.column_stack([response.sample(*r.series[actual+a], t) for a in 'xyz']) - ref
    valid = np.isfinite(delta).all(axis=1) & np.isfinite(ref).all(axis=1)
    valid &= _gate(r, t, ['state.air', 'state.armed', 'ulog.enabled.armed'])
    if ros:
        valid &= _gate(r, t, ['state.offboard'])
    else:
        valid &= _gate(r, t, ['ulog.valid.xy_valid', 'ulog.valid.z_valid'])
    if 'state.air' not in r.series and 'ulog.landed' in r.series:
        valid &= response.sample(*r.series['ulog.landed'], t, step=True) == 0
    # Only classify a fixed target. Detecting from estimated speed alone would
    # reject the oscillations this section is meant to quantify.
    step = np.linalg.norm(np.diff(ref, axis=0), axis=1)
    valid[1:] &= step <= .02*np.diff(t) + 1e-7
    holds = []
    for run in response.segments(t, valid, 3*response.period(t)):
        start, stop = t[run][[0, -1]]
        if stop-start < 2 or np.linalg.norm(np.ptp(ref[run], axis=0)) > .03:
            continue
        holds.append((start, stop, slice(np.searchsorted(t, start+.5), run.stop)))
        r.span(start, stop, f'自动保持 #{len(holds)}', 'hold')
    if not holds:
        return
    r.metric(HOLD, '稳定目标 ≥2 s', len(holds), '段')
    if not any(k in r.series for k in ('state.air', 'ulog.landed')):
        r.metric(HOLD, '离地状态', '缺少着陆状态，只确认固定参考段')
    radial = np.full(len(t), np.nan)
    for _, _, run in holds:
        radial[run] = np.linalg.norm(delta[run, :2], axis=1)*1000
    radius = r.add('hold.radius', t, radial, 'XY 误差', 'mm', actual+'xy − '+target+'xy')
    reference = 'ROS 下发目标' if ros else 'ULog 内部位置目标'
    r.plot(HOLD, '各保持段 · 水平误差', [radius], unit='mm',
           note=f'{reference}连续 ≥2 s，目标速度 ≤0.02 m/s，三轴跨度合成 ≤3 cm。'
                '各段首 0.5 s 留空，椭圆与摆动统计使用最长段。')
    i, (_, _, run) = max(enumerate(holds, 1), key=lambda entry: entry[1][1]-entry[1][0])
    if len(t[run]) >= 3:
        _hold_detail(r, i, t[run], delta[run])


def _spectra(r, prefix, title, keys):
    keys = [k for k in keys if k in r.series]
    if not keys:
        return
    window = response.uniform([r.series[k] for k in keys])
    if window is None:
        r.metric(SPECTRA, title, '有效连续样本不足或采样抖动过大')
        return
    t, values, dt = window
    unit = r.info[keys[0]]['unit'] or '归一化'
    note = (f'最长连续段 {t[0]:.2f}–{t[-1]:.2f} s，{1/dt:.1f} Hz 等距重采样，'
            '去线性趋势，Hann 窗。频峰只反映该时段的信号成分。')
    length = len(t)
    psd_unit = f'({unit})²/Hz'
    f, psd = signal.welch(values, fs=1/dt, window='hann', nperseg=min(length, round(8/dt)),
                          detrend='linear')
    # Full-resolution single-sided FFT with coherent-gain correction.
    hann = np.hanning(length)
    fft = 2*np.abs(np.fft.rfft(signal.detrend(values)*hann, axis=-1))/hann.sum()
    frequencies = np.fft.rfftfreq(length, dt)
    fft[:, 0] *= .5
    if not length % 2:
        fft[:, -1] *= .5
    spectra, amplitudes = [], []
    for key, density, amplitude in zip(keys, psd, fft):
        label = key.rsplit('.', 1)[-1].upper()
        if prefix == 'motor':
            label = 'M' + label
        spectra.append(r.add('psd.'+key, f, density, label, psd_unit, key))
        amplitudes.append(r.add('fft.'+key, frequencies, amplitude, label, unit, key))
        if np.max(amplitude[2:]) > 1e-9:
            i = np.argmax(amplitude[2:])+2
            r.metric(SPECTRA, f'{title} {label} 主峰', frequencies[i], 'Hz')
    r.plot(SPECTRA, title + ' · Welch 功率谱密度', spectra, note=note,
           kind='spectrum', xlabel='频率 (Hz)', unit=psd_unit)
    r.plot(SPECTRA, title + ' · FFT 单边幅值', amplitudes, note=note + ' 峰值至少覆盖两周期。',
           kind='spectrum', xlabel='频率 (Hz)', unit=unit)
    # Bound the browser payload for long IMU logs.
    size = min(length//2, max(16, round(2/dt)), 384)
    freq, stamps, z = signal.spectrogram(values, fs=1/dt, window='hann', nperseg=size,
                                         noverlap=3*size//4, detrend='linear')
    z = z.sum(axis=0)
    stride = int(np.ceil(z.shape[1]/240))
    starts = np.arange(0, z.shape[1], stride)
    db = 10*np.log10(np.maximum(1e-18, np.maximum.reduceat(z, starts, axis=1)))
    r.heatmap(STFT, title + ' · 时频功率', t[0]+stamps[starts], freq, np.round(db, 2),
              unit='dB', note=note+f' 各通道功率求和，按 1 {psd_unit} 取 dB，时间分箱保留峰值。')


def _loop(r, axis, name, *, rates=False, external=False):
    sp = ('sp.' if external else 'ulog.sp.') + axis
    actual = ('px4.' if external else 'ulog.') + axis
    if sp not in r.series or actual not in r.series or (external and 'err.'+axis not in r.series):
        return
    flags = ['state.air', 'state.armed']
    if external:
        flags.append('state.offboard')
    else:
        flags.extend(['ulog.enabled.armed', 'ulog.enabled.rates' if rates else 'ulog.enabled.velocity'])
        if not rates:
            flags.append('ulog.valid.v_z_valid' if axis == 'vz' else 'ulog.valid.v_xy_valid')

    def gate(t):
        valid = _gate(r, t, flags)
        if 'state.air' not in r.series and 'ulog.landed' in r.series:
            valid &= response.sample(*r.series['ulog.landed'], t, step=True) == 0
        return valid

    command = r.series[sp]
    if external:
        # Match the exact held reference already used for the error chart,
        # including type masks, stale targets and OFFBOARD gating.
        measured_t, measured_y = r.series[actual]
        err_t, err_y = r.series['err.' + axis]
        if np.array_equal(err_t, measured_t):
            command = measured_t, measured_y - err_y
    window = response.uniform([command, r.series[actual]], min_seconds=5., gate=gate)
    if window is None:
        r.metric(LOOP, name, '连续窗口或采样质量不足')
        return
    t, (x, y), dt = window
    if rates:
        x, y = np.radians([x, y])
    if np.ptp(x) < (.1 if rates else .05):
        r.metric(LOOP, name, '目标变化不足')
        return
    transfer = response.frequency_response(x, y, dt, .15 if rates else 1.)
    if transfer is None:
        r.metric(LOOP, name, '激励或相干性不足')
        return
    note = (f'{t[0]:.2f}–{t[-1]:.2f} s，{1/dt:.1f} Hz。'
            '互相关正时差表示实测滞后，不能直接解释为传输延迟。'
            '相位取输入能量高于峰值 −36 dB 且相干性 ≥0.45 的频点。')
    if external:
        note += ' ROS 下发速度可含前馈，该比较未使用 PX4 内部速度目标。'
    if transfer['lag'] is not None:
        r.metric(LOOP, name + ' · 互相关时差', transfer['lag']*1000, 'ms')
        r.metric(LOOP, name + ' · 互相关系数', transfer['corr'])
    peak = transfer['peak']
    r.metric(LOOP, f"{name} · {transfer['f'][peak]:.2f} Hz 相位差", transfer['phase'][peak], '°')
    r.metric(LOOP, name + ' · 主激励频点相干性', transfer['coherence'][peak])
    key = r.add('phase.' + sp, transfer['f'], transfer['phase'], name, '°', sp+' → '+actual)
    r.plot(LOOP, name + ' · 等效相位差', [key], note=note, unit='°',
           kind='spectrum', xlabel='频率 (Hz)')
    if external:
        return
    # A tone and its neighbouring Hann bins can describe a phase shift but
    # do not establish a broadband unit step. Also reject ambiguous lag peaks.
    if transfer['lag'] is None or not transfer['broadband']:
        r.metric(LOOP, name + ' · 阶跃估计', '互相关峰不明确或有效激励频点不足')
        return
    result = response.identify(x, y, dt, rates=rates)
    if result is None:
        r.metric(LOOP, name + ' · 阶跃估计', '激励、采样率或窗口数量不足')
        return
    source = sp + ' → ' + actual
    keys = [r.add('response.' + sp, result['t'], result['response'], '估计响应', '', source),
            r.add('unit.' + sp, result['t'], np.ones_like(result['t']), '单位参考', '', source)]
    note = (f"{t[0]+result['first']:.2f}–{t[0]+result['last']:.2f} s，{result['count']} 个 5 s 重叠窗。"
            'Wiener 反卷积估计。输入频带和正则化会影响增益。末 20% 中位数作稳态值，'
            '稳态误差为 1 减稳态值，上升、超调与调节相对该值计算。')
    r.plot(LOOP, name + ' · 单位阶跃估计', keys, note=note, kind='response', xlabel='响应时间 (s)')
    for field, label, scale, unit in (('rise', '10%–90% 上升时间', 1000., 'ms'),
                                      ('overshoot', '超调', 100., '%'), ('error', '稳态误差', 100., '%'),
                                      ('settling', '±5% 调节时间', 1000., 'ms')):
        value = result[field]
        r.metric(LOOP, name+' · 估计'+label, value*scale if value is not None else '窗口内未稳定',
                 unit if value is not None else '')


def analyze(report: Report, ulog_path=None, offset_ns=None, rows=None, sections=None):
    selected = ULOG_SECTIONS if sections is None else ULOG_SECTIONS.intersection(sections)
    if selected and ulog_path is not None and offset_ns is not None:
        try:
            ulog.load(report, ulog_path, offset_ns, selected)
        except (ImportError, OSError, ValueError, KeyError) as exc:
            report.warn(f'无法加载 ULog 控制数据。{exc}')
    if topics(selected):
        _imu(report, rows or {}, display='imu' in selected)
    if 'hold' in selected:
        _holds(report)
    if 'response' in selected:
        for axis, name in zip(ulog.AXES, ulog.NAMES):
            _loop(report, 'rate.'+axis, name+'角速度环', rates=True)
        for axis in 'xyz':
            external = 'ulog.sp.v'+axis not in report.series
            _loop(report, 'v'+axis, axis.upper()+(' 下发速度' if external else ' 速度环'), external=external)
    if 'spectrum' not in selected:
        return
    for prefix, title in (('err', '位置误差'), ('px4.v', '本地速度'), ('err.v', '速度误差'),
                          ('livox.accel', 'Livox 加速度'), ('livox.gyro', 'Livox 角速度'),
                          ('mavimu.accel', 'MAVROS 加速度'), ('mavimu.gyro', 'MAVROS 角速度'),
                          ('ulog.accel', '飞控加速度'), ('ulog.gyro', '飞控角速度')):
        stem = prefix if prefix.endswith('.v') else prefix+'.'
        _spectra(report, prefix, title, [stem+a for a in 'xyz'])
    _spectra(report, 'angle', '姿态角', ['px4.roll', 'px4.pitch', 'px4.heading'])
    _spectra(report, 'rate', '机体角速度', ['ulog.rate.'+k for k in ulog.AXES])
    _spectra(report, 'motor', '电机指令', [f'ulog.motor.{i}' for i in range(1, 13)])
