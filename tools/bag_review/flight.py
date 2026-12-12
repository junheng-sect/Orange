"""ROS 1 flight review. All plotted local setpoints use MAVROS' ROS-side ENU axes."""
import json

import numpy as np

from .model import Report
from .sections import SPECS, topics_for

POSE = '/mavros/local_position/pose'
VELOCITY = '/mavros/local_position/velocity_local'
ODOM = '/mavros/local_position/odom'
STATE = '/mavros/state'
LANDED = '/mavros/extended_state'
ESTIMATOR = '/mavros/estimator_status'
SYNC = '/mavros/timesync_status'
SP = '/mavros/setpoint_raw/local'
PREVIEW = '/drone_nav/setpoint_preview'
NAV = '/drone_nav/odom'
COMMAND = '/drone_nav/command'
ROOF = '/drone_nav/roof_follow_command'
RAW = '/Odometry'
LIO = '/fastlio/odom_world'
SPEED = '/fastlio/velocity'
EV = ('/mavros/odometry/out', '/mavros/vision_pose/pose_cov',
      '/mavros/vision_pose/pose', '/fastlio/vision_odom')
RELOC = '/drone_reloc/pose'
DLL = '/dll_localization/pose'
DLL_STATUS = '/dll_localization/status'
CORRECTION = '/dll_localization/correction'
RELOC_STATUS = '/drone_reloc/status'

POS = ('x', 'y', 'z')
VEL = ('vx', 'vy', 'vz')
ACC = ('ax', 'ay', 'az')
ATT = ('roll', 'pitch', 'yaw')
TRACK = '位置与速度'
ATTITUDE = '姿态与航向'
NAVIGATION = '导航跟踪'
LOCALIZATION = '定位对比'
HEALTH = '飞行状态'
TRACKING = frozenset({'position', 'velocity', 'attitude'})
FLIGHT_SECTIONS = {key for key, spec in SPECS.items() if spec['module'] == 'flight'}
NEED_NAV = {'navigation', 'localization', 'mission', 'car', 'landing', 'winch'}


def _tracking_fields(sections):
    """Resolve dependent signals separately from the plots requested by the user."""
    errors = set(sections & TRACKING)
    if 'spectrum' in sections:
        errors.update(TRACKING)
    if 'hold' in sections:
        errors.add('position')
    if 'response' in sections:
        errors.add('velocity')
    actual, targets = errors.copy(), errors.copy()
    if 'localization' in sections:
        actual.update(TRACKING)
    if sections & {'winch', 'landing'}:
        actual.update(('position', 'velocity'))
        targets.add('velocity')
    if 'winch' in sections:
        targets.add('position')
    if 'velocity' in sections:
        targets.add('acceleration')
    if 'status' in sections:
        targets.add('status')
    return actual, targets, errors


TOPICS = topics_for(FLIGHT_SECTIONS)


def required_topics(sections=None):
    """Compatibility for callers that only run the flight analyser."""
    if sections is None:
        return set(TOPICS)
    flight_inputs = FLIGHT_SECTIONS | NEED_NAV | {'spectrum', 'hold', 'response'}
    return TOPICS.intersection(topics_for(flight_inputs.intersection(sections)))


def samples(report, rows, topic):
    """Rows are sorted. Keep the last sample if a publisher repeated a stamp."""
    data = rows.get(topic, ())
    t = np.fromiter((s for s, _ in data), dtype=float, count=len(data))
    if len(t) > 1 and np.any(t[1:] == t[:-1]):
        keep = np.r_[t[1:] != t[:-1], True]
        report.warn(f'{topic} 有 {int((~keep).sum())} 个重复时间戳，采用同刻最后一条。')
        return t[keep], [data[i][1] for i in np.flatnonzero(keep)]
    return t, [m for _, m in data]


def _period(t):
    return float(np.median(np.diff(t))) if len(t) > 1 else 0.


def _previous(t, values, at, max_age):
    """Causal zero-order hold. Stop at invalid references and stale samples."""
    i = np.searchsorted(t, at, side='right') - 1
    return np.where((i >= 0) & (at - t[i] <= max_age + 1e-9), values[i], np.nan)


def _wrap(y):
    return (y + 180.) % 360. - 180.


def _unwrap(t, y):
    result = y.copy()
    j = np.flatnonzero(np.isfinite(y))
    gaps = (np.diff(j) > 1) | (np.diff(t[j]) > 3 * _period(t))
    for idx in np.split(j, np.flatnonzero(gaps) + 1):
        result[idx] = np.rad2deg(np.unwrap(np.deg2rad(y[idx])))
    return result


def xyz(v):
    return v.x, v.y, v.z


def quaternion(q):
    return q.x, q.y, q.z, q.w


def _pose(m):
    return getattr(m.pose, 'pose', m.pose)


def rotation(q):
    """Unit quaternion xyzw to rotation matrix. Invalid attitudes stay missing."""
    q = np.asarray(q, dtype=float)
    norm = np.linalg.norm(q, axis=-1, keepdims=True)
    x, y, z, w = np.moveaxis(q / np.where(np.isfinite(norm) & (norm > 0), norm, np.nan), -1, 0)
    return np.stack([1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w),
                     2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w),
                     2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)], axis=-1).reshape(q.shape[:-1]+(3, 3))


def _frame(m, fallback=''):
    return getattr(getattr(m, 'header', None), 'frame_id', '') or fallback


def _plot(report, group, title, keys, note=''):
    available = [k for k in keys if k in report.series]
    if group in (TRACK, ATTITUDE, NAVIGATION) and len({report.info[k]['frame'] for k in available}) > 1:
        for k in available:
            _plot(report, group, title+' · '+report.info[k]['frame'], [k], '坐标系不同，分开显示。')
        return
    if available:
        report.plot(group, title, available, unit=report.info[available[0]]['unit'], note=note)


def _vectors(report, prefix, t, data, fields, label, unit, topic, frame, step=False):
    for col, y in zip(fields, np.asarray(data, dtype=float).T):
        if np.isfinite(y).any():
            report.add(f'{prefix}.{col}', t, y, f'{label} {col.upper()}', unit, topic, frame=frame, step=step)


def _motion(report, rows, prefix, label, pose_topic=None, velocity_topic=None, frame='', fields=TRACKING):
    """Odometry.twist is body-frame. velocity_local already contains ENU components."""
    if pose_topic:
        t, ms = samples(report, rows, pose_topic)
        frame = _frame(ms[0], frame)
        poses = [_pose(m) for m in ms]
        if 'position' in fields:
            _vectors(report, prefix, t, [xyz(p.position) for p in poses], POS, label, 'm', pose_topic, frame)
        if 'attitude' in fields or velocity_topic == pose_topic:
            r = rotation([quaternion(p.orientation) for p in poses])
        if 'attitude' in fields:
            angles = np.stack([np.arctan2(r[:, 2, 1], r[:, 2, 2]),
                               np.arcsin(np.clip(-r[:, 2, 0], -1., 1.)),
                               np.arctan2(r[:, 1, 0], r[:, 0, 0])], axis=1)
            _vectors(report, prefix, t, np.rad2deg(angles), ATT, label, '°', pose_topic, frame)
    if velocity_topic:
        if velocity_topic != pose_topic:
            t, ms = samples(report, rows, velocity_topic)
        if velocity_topic == VELOCITY:
            v = [xyz(m.twist.linear) for m in ms]
        else:
            if velocity_topic != pose_topic:
                if not pose_topic:
                    frame = _frame(ms[0], frame)
                r = rotation([quaternion(_pose(m).orientation) for m in ms])
            v = np.einsum('nij,nj->ni', r, [xyz(m.twist.twist.linear) for m in ms])
        _vectors(report, prefix, t, v, VEL, label, 'm/s', velocity_topic, frame)


def _magnitude(report, prefix, fields, suffix, label):
    keys = [f'{prefix}.{k}' for k in fields]
    if all(k in report.series for k in keys):
        ys = [report.series[k][1] for k in keys]
        v = np.linalg.norm(ys, axis=0)
        if np.isfinite(v).any():
            meta = report.info[keys[0]]
            report.add(f'{prefix}.{suffix}', report.series[keys[0]][0], v, label,
                       meta['unit'], meta['source'], step=meta['step'], frame=meta['frame'])


def _status_spans(report, t, values, kind, label, max_age):
    starts = np.r_[0, np.flatnonzero((values[1:] != values[:-1]) | (np.diff(t) > max_age)) + 1]
    for start, end in zip(starts, np.r_[starts[1:], len(t)]):
        if values[start]:
            stop = min(t[end] if end < len(t) else report.duration, t[end-1] + max_age)
            report.span(t[start], stop, label or str(values[start]), kind)


def _states(report, rows, show):
    state = None
    if rows.get(STATE):
        t, ms = samples(report, rows, STATE)
        mode = np.asarray([m.mode for m in ms])
        armed = np.asarray([m.armed for m in ms], dtype=bool)
        connected = np.asarray([getattr(m, 'connected', True) for m in ms], dtype=bool)
        age = 3 * (_period(t) or 1.)
        _status_spans(report, t, np.where(connected, mode, ''), 'mode', '', age)
        _status_spans(report, t, armed & connected, 'armed', '已解锁', age)
        for i in range(len(ms)):
            if not i or mode[i] != mode[i-1]:
                report.event(t[i], '飞行模式 ' + str(mode[i]))
            if not i or armed[i] != armed[i-1]:
                report.event(t[i], '已解锁' if armed[i] else '已上锁')
            if (not i and not connected[i]) or (i and connected[i] != connected[i-1]):
                report.event(t[i], '飞控已连接' if connected[i] else '飞控连接中断',
                             'info' if connected[i] else 'warn')
        state = t, armed & connected & (mode == 'OFFBOARD'), age
        for name, data, label in [('connected', connected, '飞控连接'), ('armed', armed, '解锁'),
                                  ('offboard', mode == 'OFFBOARD', 'OFFBOARD')]:
            report.add('state.'+name, t, data, label, source=STATE, step=True)
    if rows.get(LANDED):
        t, ms = samples(report, rows, LANDED)
        land = np.asarray([m.landed_state for m in ms])
        names = {0: '着地状态未知', 1: '在地面', 2: '空中', 3: '起飞中', 4: '降落中'}
        for i in np.r_[0, np.flatnonzero(np.diff(land)) + 1]:
            report.event(t[i], 'PX4 ' + names.get(land[i], str(land[i])))
        _status_spans(report, t, land == 2, 'airborne', '空中', 3*(_period(t) or .2))
        report.add('state.air', t, np.where(land == 0, np.nan, land == 2),
                   '空中 IN_AIR', source=LANDED, step=True)
    if not show:
        return state
    _plot(report, HEALTH, '连接、解锁与飞行状态',
          ['state.connected', 'state.armed', 'state.offboard', 'state.air'],
          '1 表示状态成立，飞行模式及起降切换见事件时间线。')
    if rows.get(ESTIMATOR):
        t, ms = samples(report, rows, ESTIMATOR)
        flags = []
        for flag, label in [('attitude', '姿态有效'), ('pos_horiz_rel', '水平相对位置有效'),
                            ('pos_vert_abs', '垂直位置有效'), ('velocity_horiz', '水平速度有效'),
                            ('velocity_vert', '垂直速度有效'), ('const_pos_mode', '恒位置模式'),
                            ('accel_error', '加速度异常')]:
            a = np.asarray([getattr(m, flag + '_status_flag', np.nan) for m in ms], dtype=float)
            if not np.isfinite(a).any():
                continue
            flags.append(report.add('state.'+flag, t, a, label, source=ESTIMATOR, step=True))
            for i in np.flatnonzero(np.diff(a) != 0) + 1:
                bad = bool(a[i]) == (flag in ('const_pos_mode', 'accel_error'))
                report.event(t[i], f'{label} → {int(a[i])}', 'warn' if bad else 'info')
        _plot(report, HEALTH, 'PX4 估计器状态标志', flags)
    return state


def _relocation_states(report, rows):
    last = None
    for t, m in rows.get(RELOC_STATUS, ()):
        try:
            status = json.loads(m.data)
        except (ValueError, TypeError, AttributeError):
            continue
        if not isinstance(status, dict) or not status.get('state') or status['state'] == last:
            continue
        last = status['state']
        failed = status.get('valid') is False
        report.event(t, '重定位 '+str(last)[:90], 'warn' if failed else 'info')


def _commands(report, rows, topic, prefix, label, frame, channels):
    t, ms = samples(report, rows, topic)
    mavros = topic in (SP, PREVIEW)
    frame = _frame(ms[0], frame)
    mask = np.asarray([m.type_mask for m in ms], dtype=int) if mavros else np.zeros(len(t), dtype=int)
    if mavros:
        if 'status' in channels:
            report.add(prefix+'.mask', t, mask, 'type_mask', source=topic, step=True)
            for i in np.r_[0, np.flatnonzero(np.diff(mask)) + 1]:
                report.event(t[i], f'{label} type_mask {mask[i]}')
        if not channels & TRACKING:
            return
        local = np.asarray([m.coordinate_frame == 1 and _frame(m, frame) == frame for m in ms])
        if not local.all():
            report.warn(f'{topic} 有 {int((~local).sum())} 帧不属于 FRAME_LOCAL_NED 或参考系变化，跳过这些帧的 ENU 对照。')
    else:
        local = np.asarray([_frame(m, frame) == frame for m in ms])
    for fields, channel, unit, bit in [(POS, 'position', 'm', 0), (VEL, 'velocity', 'm/s', 3),
                                       (ACC, 'acceleration', 'm/s²', 6)]:
        key = 'acceleration_or_force' if mavros and channel == 'acceleration' else channel
        if channel not in channels or not hasattr(ms[0], key):
            continue
        values = np.asarray([xyz(getattr(m, key)) for m in ms], dtype=float)
        values[~local | ((bit == 6) & ((mask & 512) != 0))] = np.nan
        values[(mask[:, None] & (1 << np.arange(bit, bit + 3))) != 0] = np.nan
        _vectors(report, prefix, t, values, fields, label, unit, topic, frame, step=True)
    if 'attitude' in channels:
        yaw = np.rad2deg([getattr(m, 'yaw', np.nan) for m in ms])
        yaw[~local | ((mask & 1024) != 0)] = np.nan
        if np.isfinite(yaw).any():
            report.add(prefix+'.yaw', t, _wrap(yaw), label+' YAW', '°', topic, frame=frame, step=True)
    _magnitude(report, prefix, VEL[:2], 'vxy', label+' 水平速度')


def _errors(report, actual, target, diff, label, state=None, channels=TRACKING):
    warned = False
    fields = {'position': POS, 'velocity': VEL, 'attitude': ('yaw',)}
    for col in (c for section, cols in fields.items() if section in channels for c in cols):
        a, b = actual+'.'+col, target+'.'+col
        if a not in report.series or b not in report.series:
            continue
        meta, ref = report.info[a], report.info[b]
        if meta['frame'] != ref['frame']:
            if not warned:
                report.warn(f'{label} 坐标系不一致（{meta["frame"]}、{ref["frame"]}），跳过相减。')
                warned = True
            continue
        t, y = report.series[a]
        ts, sp = report.series[b]
        delta = y - _previous(ts, sp, t, 3*_period(ts))
        if state is not None:
            tm, on, age = state
            delta[_previous(tm, on, t, age) != 1] = np.nan
        if not np.isfinite(delta).any():
            continue
        report.add(diff+'.'+col, t, _wrap(delta) if col == 'yaw' else delta, f'{label} {col.upper()}',
                   meta['unit'], meta['source']+' − '+ref['source'], frame=meta['frame'])
    for fields, suffix, name in [(POS[:2], 'xy', '水平位置'), (POS, 'xyz', '三维位置'),
                                  (VEL[:2], 'vxy', '水平速度'), (VEL, 'vxyz', '三维速度')]:
        _magnitude(report, diff, fields, suffix, label+' '+name)


def _trajectory(report, group, prefixes, title, note=''):
    for dims in ('xy', 'xyz'):
        frames = {}
        for p in prefixes:
            keys = [p+'.'+s for s in dims]
            if all(k in report.series for k in keys):
                frames.setdefault(report.info[keys[0]]['frame'], []).append(keys)
        for frame, traces in frames.items():
            name = title+' · '+frame if len(frames) > 1 else title
            report.plot(group, name+(' · XY' if dims == 'xy' else ' · 三维'), traces,
                        kind=dims, unit='m', note=note)


def _tracking(report, rows, state, sections, actual, targets, errors):
    pt = vt = None
    fallback = ODOM if rows.get(ODOM) else None
    if actual & {'position', 'attitude'}:
        pt = POSE if rows.get(POSE) else fallback
    if 'velocity' in actual:
        vt = VELOCITY if rows.get(VELOCITY) else fallback
    if actual:
        _motion(report, rows, 'px4', 'PX4 估计', pt, vt, 'px4_map', actual)
    if vt:
        _magnitude(report, 'px4', VEL[:2], 'vxy', 'PX4 水平速度')
        _magnitude(report, 'px4', VEL, 'speed', 'PX4 三维速度')
    topic = None
    if targets and rows.get(SP):
        topic = SP
    elif sections & (TRACKING | {'status'}) and rows.get(PREVIEW):
        topic = PREVIEW
    note = '误差为 PX4 估计减下发目标，限已解锁 OFFBOARD。目标前值保持最多三个采样周期。'
    if topic:
        _commands(report, rows, topic, 'sp', '下发目标' if topic == SP else '仅预览',
                  _frame(rows[pt or vt][0][1], 'px4_map') if pt or vt == ODOM else 'px4_map', targets)
        if 'status' in sections:
            _plot(report, HEALTH, '设定值有效位', ['sp.mask'],
                  '2048 启用位置、速度、加速度前馈，2496 忽略加速度，2500 还忽略 Z 位置。')
        if topic == PREVIEW and sections & TRACKING:
            note = '仅预览设定值，缺少实际下发话题，不计算飞控跟踪误差。'
            report.warn(note)
        elif topic == SP and errors:
            if state is None and sections & TRACKING:
                note = '缺少 /mavros/state，显示全段 PX4 估计减目标参考差，无法确认控制是否生效。'
                report.warn(note)
            _errors(report, 'px4', 'sp', 'err', '误差' if state is not None else '参考差', state, errors)
    elif (pt or vt) and sections & TRACKING:
        note = '缺少 /mavros/setpoint_raw/local，仅显示飞控估计。'
        report.warn(note)
    for channel, cols, title, suffix in [('position', POS, '位置', 'xy'), ('velocity', VEL, '速度', 'vxy')]:
        if channel not in sections:
            continue
        for col in cols:
            _plot(report, TRACK, col.upper()+' '+title, ['sp.'+col, 'px4.'+col], note)
        _plot(report, TRACK, title+'各轴误差', ['err.'+k for k in cols], note)
        _plot(report, TRACK, title+'误差模长', ['err.'+suffix, 'err.'+suffix+'z'], note)
    if 'velocity' in sections:
        _plot(report, TRACK, '水平速度模长', ['sp.vxy', 'px4.vxy'])
        _plot(report, TRACK, '加速度前馈', ['sp.'+k for k in ACC], '仅显示有效加速度指令，排除力指令。')
    if 'position' in sections:
        _trajectory(report, '飞行轨迹', ['px4', 'sp'], '飞控局部轨迹', note)
    if 'position' in sections and all('px4.' + k in report.series for k in POS):
        xyz_path = np.column_stack([report.series['px4.'+k][1] for k in POS])
        good = xyz_path[np.isfinite(xyz_path).all(axis=1)]
        if len(good) > 1:
            diff = good[-1]-good[0]
            report.metric('飞行轨迹', '首末水平位移', np.linalg.norm(diff[:2]), 'm')
            report.metric('飞行轨迹', '首末垂直位移', diff[2], 'm')
            report.metric('飞行轨迹', '高度跨度', np.ptp(good[:, 2]), 'm')
    for p in ('px4', 'sp'):
        if p+'.yaw' in report.series:
            t, y = report.series[p+'.yaw']
            meta = report.info[p+'.yaw']
            report.add(p+'.heading', t, _unwrap(t, y), **meta)
    if 'attitude' in sections:
        _plot(report, ATTITUDE, '横滚与俯仰', ['px4.roll', 'px4.pitch'])
        _plot(report, ATTITUDE, '航向', ['sp.yaw', 'px4.yaw'], note)
        _plot(report, ATTITUDE, '航向误差', ['err.yaw'], note+' 差值归一到 [−180°, 180°)。')
        _plot(report, ATTITUDE, '连续航向', ['sp.heading', 'px4.heading'], '各连续区间独立展开，保留完整转圈。')


def _navigation(report, rows, sections):
    show = 'navigation' in sections
    if rows.get(NAV):
        fields = TRACKING if show or 'localization' in sections else {'position'}
        velocity = NAV if 'velocity' in fields or 'winch' in sections else None
        _motion(report, rows, 'nav', '导航估计', NAV, velocity, 'drone_odom', fields)
    if not show:
        if 'car' in sections and rows.get(ROOF):
            _commands(report, rows, ROOF, 'roof', '车顶跟随目标', 'drone_odom',
                      {'position', 'velocity', 'acceleration'})
        return
    targets = []
    for topic, prefix, label in [(COMMAND, 'cmd', '规划目标'), (ROOF, 'roof', '车顶跟随目标')]:
        if rows.get(topic):
            targets.append(prefix)
            _commands(report, rows, topic, prefix, label, 'drone_odom', TRACKING | {'acceleration'})
            _errors(report, 'nav', prefix, prefix+'_err', label+'差')
    if not targets:
        _plot(report, NAVIGATION, '导航参考点位置', ['nav.'+k for k in POS])
        _plot(report, NAVIGATION, '导航参考点速度', ['nav.'+k for k in VEL])
        return
    note = '导航控制参考点与同系指令对照。差值取估计减指令，不代表飞控已执行。'
    for col in (*POS, *VEL, 'yaw'):
        _plot(report, NAVIGATION, '导航 '+col.upper(), [p+'.'+col for p in [*targets, 'nav']], note)
    for fields, title in [(POS, '位置差'), (VEL, '速度差'), (ACC, '加速度前馈')]:
        suffix = '.' if fields == ACC else '_err.'
        _plot(report, NAVIGATION, '导航 '+title, [p+suffix+f for p in targets for f in fields], note)
    _trajectory(report, NAVIGATION, ['nav', *targets], '导航轨迹', note)


def _time_sync(report, rows):
    if not rows.get(SYNC):
        return
    t, ms = samples(report, rows, SYNC)
    rtt = np.array([m.round_trip_time_ms for m in ms])
    # Subtract integer nanoseconds before converting the Unix/boot-time offset to ms.
    base = int(ms[0].estimated_offset_ns)
    observed = np.array([(int(m.observed_offset_ns)-base)/1e6 for m in ms])
    estimate = np.array([(int(m.estimated_offset_ns)-base)/1e6 for m in ms])
    for key, v, label in [('rtt', rtt, '往返时间'), ('estimate', estimate, '估计偏移变化'),
                          ('observed', observed, '观测偏移变化'), ('residual', observed-estimate, '观测减估计')]:
        report.add('sync.'+key, t, v, label, 'ms', SYNC)
    _plot(report, HEALTH, 'TIMESYNC 往返时间与偏差', ['sync.rtt', 'sync.residual'])
    _plot(report, HEALTH, 'TIMESYNC 时钟偏移变化', ['sync.observed', 'sync.estimate'],
          '基准取第一条估计偏移。时间同步的往返值不能反映单程传感器延迟。')


def _lio_speed(report, rows):
    if rows.get(SPEED):
        t, ms = samples(report, rows, SPEED)
        _vectors(report, 'raw', t, [xyz(m.vector) for m in ms], VEL, '滤波器速度', 'm/s',
                 SPEED, _frame(ms[0], 'camera_init'))
    if all('raw.'+k in report.series for k in POS):
        t = report.series['raw.x'][0]
        if len(t) > 1:
            p = np.column_stack([report.series['raw.'+k][1] for k in POS])
            dt = np.diff(t)
            v = np.diff(p, axis=0)/dt[:, None]
            v[dt > 3*_period(t)] = np.nan
            _vectors(report, 'diff', (t[1:]+t[:-1])/2, v, VEL, '位置差分', 'm/s',
                     RAW, report.info['raw.x']['frame'])
    for col in VEL:
        keys = ['raw.'+col, 'diff.'+col]
        if all(k in report.info for k in keys) and report.info[keys[0]]['frame'] != report.info[keys[1]]['frame']:
            report.warn('FAST-LIO 位置与速度不在同一坐标系，跳过对照。')
            break
        _plot(report, LOCALIZATION, 'FAST-LIO '+col.upper(), keys,
              '位置差分取相邻扫描的中点时刻，间隔超过三周期留空。与滤波器速度同源。')


def _position_reference(report, ref):
    """Compare relative displacements in gravity-aligned frames, never subtract raw maps."""
    if not all(p+'.'+k in report.series for p in ('px4', ref) for k in (*POS, 'yaw')):
        return
    t = report.series[ref+'.x'][0]
    tx = report.series['px4.x'][0]
    if len(tx) < 2:
        return
    # Bracket each observation, refusing gaps, non-overlap or extrapolation.
    i = np.clip(np.searchsorted(tx, t), 1, len(tx)-1)
    ok = (tx[0] <= t) & (t <= tx[-1]) & (tx[i]-tx[i-1] <= 3*_period(tx))
    px = np.column_stack([np.interp(t, tx, report.series['px4.'+k][1]) for k in (*POS, 'heading')])
    local = np.column_stack([report.series[ref+'.'+k][1] for k in (*POS, 'yaw')])
    valid = ok & np.isfinite(px).all(axis=1) & np.isfinite(local).all(axis=1)
    if valid.sum() < 2:
        return
    j = np.flatnonzero(valid)[0]
    offset = px[j, 3]-local[j, 3]
    c, s = np.cos(np.deg2rad(offset)), np.sin(np.deg2rad(offset))
    rotation_xy = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])
    delta = (local[:, :3]-local[j, :3]) @ rotation_xy.T - (px[:, :3]-px[j, :3])
    dyaw = _wrap(local[:, 3]+offset-px[:, 3])
    delta[~valid] = np.nan
    dyaw[~valid] = np.nan
    label = {'nav': '导航估计', 'world': 'FAST-LIO', 'ev': '外部视觉'}[ref]
    source = report.info[ref+'.x']['source']+' − '+report.info['px4.x']['source']
    note = (f'{label} 减 PX4。以首对样本（{t[j]:.2f} s）对齐平移和航向，假设两系重力对齐。'
            '结果受共用观测、安装杆臂和时间差影响，不能作为独立真值。')
    _vectors(report, 'relative', t, delta, POS, '相对差', 'm', source, '首帧对齐')
    report.add('relative.yaw', t, dyaw, '航向变化差', '°', source, frame='首帧对齐')
    _plot(report, LOCALIZATION, label+' 与 PX4 位移差', ['relative.'+k for k in POS], note)
    _plot(report, LOCALIZATION, label+' 与 PX4 航向变化差', ['relative.yaw'], note)


def _dll_reference(report, rows):
    """Match summarize_replay.py for legacy DLL replays that omit the observer pose."""
    if rows.get(RELOC):
        return 'reloc', '重定位传播'
    if not rows.get(DLL) or not rows.get(CORRECTION) or not rows.get(LIO):
        return None, ''
    _, tr = rows[CORRECTION][0]
    if _frame(tr) != 'drone_map' or tr.child_frame_id != 'drone_odom':
        return None, ''
    if not all('world.'+k in report.series for k in POS) or report.info['world.x']['frame'] != tr.child_frame_id:
        return None, ''
    t = report.series['world.x'][0]
    world = np.column_stack([report.series['world.'+k][1] for k in POS])
    poses = {ts: _pose(m) for ts, m in rows[LIO]}
    r = rotation(quaternion(tr.transform.rotation))
    points = world @ r.T + xyz(tr.transform.translation)
    orientation = r @ rotation([quaternion(poses[ts].orientation) for ts in t])
    yaw = np.rad2deg(np.arctan2(orientation[:, 1, 0], orientation[:, 0, 0]))
    source = LIO+' + '+CORRECTION
    _vectors(report, 'fixed', t, points, POS, '首帧校正传播', 'm', source, 'drone_map')
    report.add('fixed.yaw', t, yaw, '首帧校正航向', '°', source, frame='drone_map')
    return 'fixed', '首次记录的校正固定后传播'


def _dll(report, rows):
    for topic, prefix, label in [(RELOC, 'reloc', '重定位传播'), (DLL, 'dll', 'DLL')]:
        if rows.get(topic):
            _motion(report, rows, prefix, label, topic, frame='drone_map')
    reference, title = _dll_reference(report, rows)
    if reference and rows.get(DLL):
        keys = (reference+'.x', 'dll.x')
        if all(k in report.series for k in keys) and report.info[keys[0]]['frame'] == report.info[keys[1]]['frame']:
            note = f'DLL 减{title}。同时间戳、同地图坐标系的相对差，不能判定绝对定位误差。'
            t, i, j = np.intersect1d(*(report.series[k][0] for k in keys), return_indices=True)
            if len(t):
                for col in (*POS, 'yaw'):
                    a, b = 'dll.'+col, reference+'.'+col
                    if a in report.series and b in report.series:
                        d = report.series[a][1][j]-report.series[b][1][i]
                        report.add('dll_diff.'+col, t, _wrap(d) if col == 'yaw' else d,
                                   '相对差 '+col.upper(), report.info[a]['unit'], DLL+' − '+report.info[b]['source'],
                                   frame=report.info[a]['frame'])
                _magnitude(report, 'dll_diff', POS, 'xyz', '三维相对差')
                _plot(report, LOCALIZATION, 'DLL 位置差', ['dll_diff.'+k for k in POS], note)
                _plot(report, LOCALIZATION, 'DLL 三维相对差', ['dll_diff.xyz'], note)
                _plot(report, LOCALIZATION, 'DLL 航向差', ['dll_diff.yaw'], note)
            else:
                report.warn(f'DLL 与{title}无相同时间戳，跳过逐帧相减。')
        else:
            report.warn(f'DLL 与{title}坐标系不一致或位置缺失，跳过对照。')
            reference = None
    _trajectory(report, LOCALIZATION, [reference, 'dll'] if reference else ['dll'], '地图定位')
    last = None
    data = {}
    for stamp, m in rows.get(DLL_STATUS, ()):
        for status in m.status:
            if status.name != 'fastlio_dll':
                continue
            fields = {p.key: p.value for p in status.values}
            state = (status.message, status.level)
            if state != last:
                report.event(stamp, 'DLL '+status.message, 'warn' if status.level else 'info')
                last = state
            data[stamp] = fields
    for key, title, unit in [('correction_age_s', '校正龄期', 's'), ('inlier_rmse_m', '内点 RMSE', 'm'),
                             ('solve_ms', '求解耗时', 'ms')]:
        valid = []
        for t, fields in data.items():
            try:
                value = float(fields[key])
            except (KeyError, TypeError, ValueError):
                continue
            if np.isfinite(value) and value >= 0:
                valid.append((t, value))
        if valid:
            t, y = zip(*valid)
            report.add('dll.'+key, t, y, title, unit, DLL_STATUS)
            _plot(report, LOCALIZATION, 'DLL '+title, ['dll.'+key])


def _localization(report, rows):
    if rows.get(RAW):
        _motion(report, rows, 'raw', 'FAST-LIO 原始', RAW, frame='camera_init')
        _plot(report, LOCALIZATION, 'FAST-LIO 原始位置', ['raw.'+k for k in POS])
        _plot(report, LOCALIZATION, 'FAST-LIO 原始姿态', ['raw.'+k for k in ATT])
        _trajectory(report, LOCALIZATION, ['raw'], 'FAST-LIO 原始轨迹')
    _lio_speed(report, rows)
    if rows.get(LIO):
        _motion(report, rows, 'world', '重力对齐', LIO, frame='drone_odom')
        _plot(report, LOCALIZATION, 'FAST-LIO 重力对齐位置', ['world.'+k for k in POS])
    ev = next((topic for topic in EV if rows.get(topic)), None)
    if ev:
        _motion(report, rows, 'ev', '外部视觉', ev,
                ev if ev in (EV[0], EV[-1]) else None, 'drone_odom')
        _plot(report, LOCALIZATION, '外部视觉位置', ['ev.'+k for k in POS],
              '本地回显，不能确认飞控收到。' if ev == EV[-1] else '记录的是 MAVROS 输入，不代表飞控已融合。')
        _plot(report, LOCALIZATION, '外部视觉速度', ['ev.'+k for k in VEL],
              'Odometry 机体系速度按同帧姿态旋转到父坐标系。')
        _magnitude(report, 'ev', VEL[:2], 'vxy', 'EV 水平速度')
    _magnitude(report, 'nav', VEL[:2], 'vxy', '导航水平速度')
    for name in ('nav', 'world', 'ev'):
        if name+'.x' in report.series:
            _position_reference(report, name)
            break
    if any(k in report.series for k in ('nav.vxy', 'ev.vxy')):
        _plot(report, LOCALIZATION, '水平速度对照', ['px4.vxy', 'nav.vxy', 'ev.vxy'],
              '导航和飞控为控制参考点估计，EV 为雷达 IMU 原点，旋转时可能受杆臂影响。')
    _dll(report, rows)


def analyze(report: Report, rows, sections=None):
    sections = FLIGHT_SECTIONS if sections is None else frozenset(sections)
    state = _states(report, rows, 'status' in sections)
    actual, targets, errors = _tracking_fields(sections)
    if actual or targets:
        _tracking(report, rows, state, sections, actual, targets, errors)
    if sections & NEED_NAV:
        _navigation(report, rows, sections)
    if 'localization' in sections:
        _relocation_states(report, rows)
    if 'status' in sections:
        _time_sync(report, rows)
    if 'localization' in sections:
        _localization(report, rows)
