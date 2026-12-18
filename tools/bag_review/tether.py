"""Offline mission, tether and M65 diagnostics. All time axes use the primary bag."""
import json
import math
from operator import attrgetter

import numpy as np

from scripts.rc_record.recording_registry import TOPICS as REGISTERED_TOPICS

from .flight import ROOF, SP, quaternion, rotation, xyz
from .model import Report
from .sections import SPECS, section_inputs

WINCH = '/tether_winch_control/status'
ENDPOINTS = '/tether_winch_control/endpoints'
COMMAND = ROOF
GATEWAY = '/uav_nav/gateway_status'
UGV_TOPICS = {t for t, spec in REGISTERED_TOPICS.items() if spec['source'] == 'ugv'}
NAV_STATUS = {'/uav_nav/input_status': '导航输入', '/uav_nav/executor_status': '执行器',
              '/uav_nav/planner_status': '规划器'}
SECTION_TOPICS = {
    key: {t for t in section_inputs([key]) if t.startswith('/')}
    for key, spec in SPECS.items() if spec['module'] == 'tether' or key == 'status'
}
TOPICS = set().union(*SECTION_TOPICS.values())
MISSION, LAND, LINE, UGV, FOLLOW = '任务过程', '降落', '系留与绞盘', 'M65 小车', '车顶跟随'


def required_topics(sections=None):
    """Include the inputs to the shared nav and MAVROS series built in flight.py."""
    return set().union(*(topics for key, topics in SECTION_TOPICS.items() if sections is None or key in sections))


def _number(v):
    return isinstance(v, (int, float)) and math.isfinite(v)


def _records(obj, key):
    vals = obj.get(key)
    return [v for v in vals if isinstance(v, dict)] if isinstance(vals, list) else []


def _time(report, obj, *names):
    for k in names:
        value = obj.get(k)
        if _number(value) and value > 0:
            if k.endswith('_ns'):
                return (value - report.start_ns) * 1e-9
            return value - report.start_ns * 1e-9
    return None


def _series(r, key, t, y, label, unit, source, **kwargs):
    if np.isfinite(y).any():
        r.add(key, t, y, label, unit, source, **kwargs)


def _plot(r, group, title, keys, note=''):
    keys = [key for key in keys if key in r.series]
    if keys:
        r.plot(group, title, keys, note=note, unit=r.info[keys[0]]['unit'])


def _interp(t, y, q):
    """No extrapolation, and no bridging sensor outages."""
    out = np.interp(q, t, y, left=np.nan, right=np.nan)
    dt = np.diff(t)
    if len(dt):
        right = np.searchsorted(t, q).clip(1, len(t) - 1)
        gap = min(0.35, 3 * np.median(dt[dt > 0])) if (dt > 0).any() else 0
        out[(dt[right - 1] > gap) & (q > t[right - 1]) & (q < t[right])] = np.nan
    return out


def _phase_axis(r, flight, events):
    """Phase bands are useful on every chart even without mission analysis."""
    end = _time(r, flight, 'end_ros', 'end_wall')
    phases = []
    for p in _records(flight, 'phases'):
        start = _time(r, p, 'ros', 'wall')
        if start is not None and p.get('phase'):
            phases.append((start, str(p['phase'])))
    phases.sort()
    for (start, phase), stop in zip(phases, [t for t, _ in phases[1:]] + [end]):
        r.span(max(start, 0.), min(stop if stop is not None else r.duration, r.duration), phase)
        if events and 0 <= start <= r.duration:
            r.event(start, phase)


def _precision(r, flight, group, key, t, values, label, unit, source, section, parameter, peak_label=None):
    """Use only the settings captured for this flight. Old trips can still show peaks."""
    values = np.asarray(values, dtype=float)
    valid = np.isfinite(values)
    if not valid.any():
        return
    r.add(key, t, values, label, unit, source)
    peak = float(np.max(np.abs(values[valid])))
    r.metric(group, peak_label or label + ' · 绝对峰值', peak, unit)
    limits = (flight.get('thresholds') or {}).get('values', {})
    limit = limits.get(section, {}).get(parameter)
    if not _number(limit):
        return
    if unit == 'mm':
        limit *= 1000
    over = int(np.count_nonzero(np.abs(values[valid]) > limit))
    r.metric(group, f'{label} · 超过 {limit:g} {unit} 的样本占比', 100 * over / int(valid.sum()), '%')


def _carry(r, flight):
    rows = flight.get('carry_samples') or []
    rows = [row for row in rows if isinstance(row, list) and len(row) == 4 and all(map(_number, row))]
    if not rows:
        return
    t, xy, z, angle = np.array(sorted(rows)).T
    t -= r.start_ns / 1e9
    for key, y, label, unit in [('carry_xy_m', xy*1000, '载机归位水平偏差', 'mm'),
                                ('carry_z_m', z*1000, '载机归位高度偏差', 'mm'),
                                ('carry_yaw_deg', angle, '载机归位航向偏差', '°')]:
        _precision(r, flight, FOLLOW, key, t, y, label, unit, 'flight.carry_samples', 'follow', key)
    _plot(r, FOLLOW, '载机归位 · 位置', ['carry_xy_m', 'carry_z_m'])
    _plot(r, FOLLOW, '载机归位 · 航向', ['carry_yaw_deg'])


def _ugv_deviation(r, flight, m65):
    if _number(m65.get('stop_yaw_error_deg')):
        r.metric(UGV, '停车航向误差', m65['stop_yaw_error_deg'], '°')
    start = _time(r, m65, 'goal_wall')
    if start is None:
        return
    path = [p[:2] for p in m65.get('plan_map') or [] if isinstance(p, list)
            and len(p) >= 2 and all(map(_number, p[:2]))]
    rows = [(row[0], *row[3][:2]) for row in m65.get('samples') or []
            if isinstance(row, list) and len(row) >= 4 and _number(row[0])
            and isinstance(row[3], list) and len(row[3]) >= 2 and all(map(_number, row[3][:2]))]
    if len(path) < 2 or not rows:
        return
    # M65 source stamps are on the ugv clock. The mission supplies monotonic time since goal.
    data = np.asarray(sorted(rows))
    p = data[:, 1:]
    distance = np.full(len(p), np.inf)
    for a, b in zip(np.asarray(path)[:-1], np.asarray(path)[1:]):
        delta = b - a
        u = np.clip(((p-a) @ delta) / max(1e-12, delta @ delta), 0, 1)
        distance = np.minimum(distance, np.linalg.norm(p-a-u[:, None]*delta, axis=1))
    limit = 'lap_cross_m' if m65.get('mode') == 'track_lap' else 'corridor_y_m'
    _precision(r, flight, UGV, 'ugv.plan_distance', data[:, 0]+start, distance*1000,
               '小车距计划线', 'mm', 'flight.m65.samples + plan_map', 'ugv', limit)
    _plot(r, UGV, '小车走线偏差', ['ugv.plan_distance'],
          '采用车姿到计划折线的最近距离。时间按发车时刻和相对秒数还原。')


def _takeoff_drift(r, flight):
    home = flight.get('home_odom')
    if not (isinstance(home, list) and len(home) >= 2 and all(map(_number, home[:2]))):
        return
    if not all(k in r.series and r.info[k]['frame'] in ('', 'uav_odom') for k in ('nav.x', 'nav.y')):
        return
    t, x = r.series['nav.x']
    ty, y = r.series['nav.y']
    if not np.array_equal(t, ty):
        return
    drift = np.full_like(t, np.nan)
    for span in r.ranges:
        if span['kind'] == 'phase' and span['label'] in ('TAKEOFF', 'HOVER'):
            mask = (t >= span['start']) & (t < span['end'])
            drift[mask] = 1000 * np.hypot(x[mask] - home[0], y[mask] - home[1])
        if span['kind'] == 'phase' and span['label'] == 'ROUTE':
            break
    _precision(r, flight, MISSION, 'takeoff.drift', t, drift, '起飞与初始悬停水平漂移',
               'mm', 'flight.home_odom + /uav_nav/odom', 'takeoff', 'hover_xy_m')
    _plot(r, MISSION, '相对起飞点的水平漂移', ['takeoff.drift'])


def _mission(r, flight, goal):
    _takeoff_drift(r, flight)
    for key, label in [('return_max_z_error_m', '返航高度最大偏差'), ('max_horizontal_drift_m', '任务记录的最大水平漂移'),
                       ('takeoff_xy_error_m', '起飞停稳水平偏差')]:
        if _number(flight.get(key)):
            r.metric(MISSION, label, flight[key]*1000, 'mm')
    for step in _records(flight, 'tether_steps'):
        t = _time(r, step, 'wall')
        if t is not None:
            r.event(t, step.get('step', '系留任务'))
    result = flight.get('end') or goal.get('end')
    if result:
        reason = flight.get('reason') or goal.get('reason')
        msg = str(result) + (' · ' + str(reason) if reason else '')
        r.metric(MISSION, str(flight.get('test') or goal.get('test') or '任务结果'), msg)
        end = _time(r, flight, 'end_ros', 'end_wall')
        if end is None:
            end = _time(r, goal, 'end_ros', 'end_wall')
        if end is not None:
            r.event(end, msg, 'info' if result == 'SUCCEEDED' else 'error')
    takeoff = _time(r, flight, 'takeoff_request_wall')
    if takeoff is not None:
        r.event(takeoff, '请求起飞')
    _legs(r, goal)
    _scans(r, goal)


def _legs(r, goal):
    legs = _records(goal, 'legs')
    if not legs:
        return
    r.metric(MISSION, '成功航段 / 记录航段', f"{sum(g.get('end') == 'SUCCEEDED' for g in legs)} / {len(legs)}")
    track = None
    if all('nav.' + a in r.series and r.info['nav.' + a]['frame'] in ('', 'uav_odom') for a in 'xyz'):
        t = r.series['nav.x'][0]
        track = np.column_stack([_interp(*r.series['nav.' + a], t) for a in 'xyz'])
        distance = np.full_like(t, np.nan)
    errors, targets = [], []
    for i, leg in enumerate(legs, 1):
        name = f"航段 {leg.get('index', i)} · {leg.get('direction') or leg.get('name') or ''}"
        start = _time(r, leg, 'sent_ros', 'sent_wall', 'start_wall')
        stop = _time(r, leg, 'end_ros', 'end_wall')
        if start is not None:
            r.event(start, name)
        if stop is not None:
            err = leg.get('end_error_m', leg.get('final_error_m'))
            status = leg.get('end', '')
            detail = f' · 终点误差 {err * 1000:.1f} mm' if _number(err) else ''
            if _number(err):
                errors.append(err * 1000)
            if start is not None and stop >= start:
                r.metric(MISSION, name + ' 用时', stop - start, 's')
            r.event(stop, f'{name} · {status}{detail}', 'warn' if status and status != 'SUCCEEDED' else 'info')
        point = leg.get('goal_odom')
        if (track is not None and start is not None and stop is not None
                and isinstance(point, list) and len(point) == 3 and all(map(_number, point))):
            targets.append((start, *point))
            active = (t >= start) & (t <= stop)
            distance[active] = np.linalg.norm(track[active] - point, axis=1)
        for field, label, scale, unit in [('hold_peak_error_m', '停留位置偏差峰值', 1000, 'mm'),
                                          ('hold_peak_yaw_deg', '停留航向偏差峰值', 1, '°')]:
            if _number(leg.get(field)):
                r.metric(MISSION, name+' '+label, leg[field]*scale, unit)
        hold = _time(r, leg, 'hold_start_ros', 'hold_start_wall')
        if hold is not None and _number(leg.get('hold_elapsed_s')) and leg['hold_elapsed_s'] >= .1:
            r.span(hold, hold + leg['hold_elapsed_s'], name + ' 悬停', 'hold')
    if targets:
        ts, *coords = np.asarray(sorted(targets)).T
        for a, y in zip('xyz', coords):
            r.add('goal.'+a, ts, y, '目标点 '+a.upper(), 'm', 'goal.legs', frame='uav_odom')
        for kind in ('xy', 'xyz'):
            r.plot(MISSION, '任务航点 · '+kind.upper(),
                   [[prefix+'.'+a for a in kind] for prefix in ('nav', 'goal')], kind=kind, unit='m',
                   note='航点按指令时刻标记，航迹来自导航里程计。')
    if errors:
        r.metric(MISSION, '航段最大终点误差', max(errors), 'mm')
    if track is not None:
        _series(r, 'leg.distance', t, distance, '到当前航点的距离', 'm', 'goal.legs + /uav_nav/odom')
        _plot(r, MISSION, '各航段剩余直线距离', ['leg.distance'], '仅计算具有 goal_odom 的航段，悬停和未执行段留空。')


def _scans(r, goal):
    counts = goal.get('tag_counts')
    if isinstance(counts, dict):
        for k, name in [('discovered', '发现'), ('passed_precheck', '通过预检'),
                        ('arrived', '抵达'), ('read_ok', '读码成功')]:
            if _number(counts.get(k)):
                r.metric(MISSION, 'Tag ' + name, counts[k], '个')
    if goal.get('test') == 'tether_test7':
        missing = [b for b in _records(goal, 'batches') if b.get('status') == 'failed']
        r.metric(MISSION, '缺失观察点', len(missing), '个')
        for b in missing:
            r.metric(MISSION, '观察缺失 · ' + str(b.get('name', '')), b.get('reason') or '缺少数据')
    detections = []
    for batch in _records(goal, 'batches'):
        observed = []
        for obs in _records(batch, 'observations'):
            t = _time(r, obs, 'stamp_ns')
            if t is not None:
                observed.append(t)
                if _number(obs.get('reprojection_rms_px')):
                    detections.append((t, obs['reprojection_rms_px']))
        if observed:
            order = batch.get('order') or []
            r.event(min(observed), f"观察点 {batch.get('name', '')} · {batch.get('frames', '?')} 帧 · Tag 顺序 {order}")
    if detections:
        t, px = np.array(sorted(detections)).T
        r.add('tag.reprojection', t, px, '重投影 RMS', 'px', 'goal.batches.observations')
        r.metric(MISSION, 'Tag 重投影 RMS P95', float(np.percentile(px, 95)), 'px')
        _plot(r, MISSION, 'Tag 检测质量', ['tag.reprojection'], '每个观测对应一个检测结果，同一图像可包含多个 Tag。')
    for scan in _records(goal, 'scans'):
        t = _time(r, scan, 'frame_ns', 'started_ns', 'end_wall', 'start_wall')
        if t is None:
            continue
        status = scan.get('status', '')
        code = scan.get('qr') or scan.get('code') or scan.get('codes') or ''
        text = f"Tag {scan.get('id', scan.get('tag_id', '?'))} · {status} {code}"
        if _number(scan.get('elapsed_s')):
            text += f" · {scan['elapsed_s']:.2f} s"
        r.event(t, text, 'info' if status == 'success' else 'warn')


def _json_rows(rows, topic):
    for t, msg in rows.get(topic, ()):
        try:
            obj = json.loads(msg.data)
        except (ValueError, TypeError, AttributeError):
            continue
        if isinstance(obj, dict):
            yield t, obj
        elif topic.endswith('planner_status') and isinstance(obj, (str, int)):
            yield t, {'state': str(obj)}


def _transitions(r, records, label, field, reason='reason'):
    last = None
    for t, row in records:
        status = row.get(field)
        if status == last:
            continue
        last = status
        if status is None or status == '':
            continue
        detail = row.get(reason)
        warn = str(status).upper() in {'ERROR', 'FAULT', 'ABORTED', 'FAILED', 'INVALID', 'STALE'}
        # An intentional arrival/cancel is reported as FAULT by the legacy gateway.
        if detail == 'task stopped; prepare before next route' and status == 'FAULT':
            warn = False
        r.event(t, f'{label} {status}' + (' · ' + str(detail) if detail else ''), 'warn' if warn else 'info')


def _landing(r, flight, gateway):
    for key, label in [('land_service_wall', '调用降落服务'), ('landed_wall', '任务确认着陆'),
                       ('posctl_confirmed_wall', '确认 POSCTL')]:
        t = _time(r, flight, key)
        if t is not None:
            r.event(t, label)
    for key, name in [('landing_max_xy_error_m', '任务记录的最大车顶水平误差'),
                      ('landing_xy_limit_m', '车顶水平误差限值')]:
        if _number(flight.get(key)):
            r.metric(LAND, name, flight[key] * 1000, 'mm')
    for attempt in _records(flight, 'landing_attempts'):
        t = _time(r, attempt, 'end_wall')
        if t is not None:
            result = attempt.get('result', '')
            r.event(t, f"降落尝试 {attempt.get('attempt', '')} · {result}", 'info' if result == 'landed' else 'warn')
    records = [(t, o) for t, o in gateway if o.get('land')]
    source = GATEWAY if records else 'flight.landing_states'
    if not records:
        for p in _records(flight, 'landing_states'):
            t = _time(r, p, 'ros', 'wall')
            if t is not None and isinstance(p.get('state'), dict):
                records.append((t, p['state']))
    _transitions(r, records, '降落', 'land')
    _transitions(r, records, '上锁响应', 'land_disarm_result')
    _transitions(r, records, '下压触发', 'land_press_source')
    start = _time(r, flight, 'land_service_wall', 'land_request_wall')
    stop = _time(r, flight, 'landed_wall', 'end_wall')
    if start is None and records:
        start = records[0][0]
    if start is None:
        return
    if stop is None:
        stop = records[-1][0] if records else r.duration
    if _number(flight.get('landing_s')):
        r.metric(LAND, '任务记录降落用时', flight['landing_s'], 's')
    for field, label, unit in [('land_target_z', '降落目标高度', 'm'), ('land_ground_z', '地面基准', 'm'),
                               ('land_limit_z', '高度下限', 'm'), ('land_command_vz', '降落速度指令', 'm/s')]:
        _series(r, field, [t for t, _ in records], [o[field] if _number(o.get(field)) else np.nan for _, o in records],
                label, unit, source)
    for key in ('px4.z', 'px4.vz', 'px4.vx', 'px4.vy', 'sp.vz'):
        if key in r.series:
            t, y = r.series[key]
            active = (t >= start - .5) & (t <= stop + .5)
            info = r.info[key]
            _series(r, 'land.' + key, t[active], y[active], info['label'], info['unit'], info['source'], step=info['step'])
            valid = (t >= start) & (t <= stop) & np.isfinite(y)
            if key == 'px4.vz' and valid.any():
                r.metric(LAND, '降落 Vz 最小值', float(y[valid].min()), 'm/s')
    _plot(r, LAND, '着陆高度与地面基准', ['land.px4.z', 'land_target_z', 'land_ground_z', 'land_limit_z'])
    _plot(r, LAND, '着陆垂向速度', ['land.px4.vz', 'land.sp.vz', 'land_command_vz'])
    _plot(r, LAND, '着陆水平速度', ['land.px4.vx', 'land.px4.vy'])
    if 'nav.x' in r.series and 'nav.y' in r.series:
        t, x = r.series['nav.x']
        y = _interp(*r.series['nav.y'], t)
        valid = (t >= start) & (t <= stop) & np.isfinite(x + y)
        if not valid.any():
            return
        pos = np.column_stack((x[valid], y[valid]))
        drift = np.linalg.norm(pos - pos[0], axis=1) * 1000
        r.add('land.drift', t[valid], drift, '相对下降首帧的位移', 'mm', '/uav_nav/odom')
        r.metric(LAND, '下降首帧至最大水平位移', float(max(drift)), 'mm')
        anchors = _records(flight, 'landing_anchor')
        goal = anchors[-1].get('target_xy_odom') if anchors else flight.get('landing_goal_odom')
        if isinstance(goal, list) and len(goal) >= 2 and all(map(_number, goal[:2])):
            error = np.linalg.norm(pos - goal[:2], axis=1) * 1000
            r.add('land.anchor', t[valid], error, '相对降落锚点的偏差', 'mm', 'flight + /uav_nav/odom')
        _plot(r, LAND, '下降期间的水平偏移', ['land.drift', 'land.anchor'],
              '首帧位移、固定锚点偏差和任务用实时车姿计算的车顶误差各有独立基准。')


def _endpoint_series(r, rows):
    points = []
    for t, msg in rows:
        if len(getattr(msg, 'poses', ())) >= 2:
            points.append([t] + [getattr(pose.position, a) for pose in msg.poses[:2] for a in 'xyz'])
    if not points:
        return
    data = np.array(points)
    t, anchor, attach = data[:, 0], data[:, 1:4], data[:, 4:]
    delta = attach - anchor
    length = np.linalg.norm(delta, axis=1)
    xy = np.linalg.norm(delta[:, :2], axis=1)
    tilt = np.where(length > 0, np.degrees(np.arctan2(xy, delta[:, 2])), np.nan)
    for key, val, label, unit in [('length', length, '两端直线距离', 'm'), ('xy', xy, '水平间距', 'm'),
                                  ('dz', delta[:, 2], '高度差', 'm'), ('tilt', tilt, '相对竖直向上的夹角', '°')]:
        _series(r, 'line.' + key, t, val, label, unit, ENDPOINTS)
        if np.isfinite(val).any():
            r.metric(LINE, label + '最大值', float(np.nanmax(val)), unit)
    for key, vec, label in [('anchor', anchor, '车端锚点'), ('attach', attach, '机端挂点')]:
        for axis, y in zip('xy', vec.T):
            r.add('line.' + key + '.' + axis, t, y, label + ' ' + axis.upper(), 'm', ENDPOINTS, frame='map')
    r.plot(LINE, '车机两端轨迹', [['line.anchor.x', 'line.anchor.y'], ['line.attach.x', 'line.attach.y']],
           kind='xy', unit='m', note='同一 map 系的车端锚点与机端挂点。两者均含安装偏移。')
    _plot(r, LINE, '两端连线倾角', ['line.tilt'], '由端点直线计算，未观测缆绳垂度和张力。')
    # Same four-period projection as analyze_tether_test2.py. Break at gaps.
    if len(t) <= 4:
        return
    dt = t[4:] - t[:-4]
    gaps = np.diff(t)
    ok = (gaps > 0) & (gaps <= .3)
    valid = (np.convolve(ok.astype(int), np.ones(4), 'valid') == 4) & (length[4:] > 0)
    if not valid.any():
        return
    def velocity(p):
        return (p[4:] - p[:-4]) / np.where(valid, dt, np.nan)[:, None]

    axis = delta[4:] / np.where(valid, length[4:], np.nan)[:, None]
    ugv = -(velocity(anchor) * axis).sum(axis=1)
    uav = velocity(attach) * axis
    horizontal, vertical = uav[:, :2].sum(axis=1), uav[:, 2]
    for key, y, label in [('ugv', ugv, '车端贡献'), ('horizontal', horizontal, '飞机水平贡献'),
                          ('vertical', vertical, '飞机垂向贡献'), ('sum', ugv + horizontal + vertical, '投影之和')]:
        _series(r, 'line.radial.' + key, t[4:], y, label, 'm/s', ENDPOINTS)


def _winch(r, rows):
    status = rows.get(WINCH, [])
    ep = rows.get(ENDPOINTS, [])
    if not status and not ep:
        return
    _endpoint_series(r, ep)
    if status:
        t, msgs = zip(*status)
        mode = {'DISABLED': 0, 'LOW': 1, 'MID': 2, 'HIGH': 3, 'PREWIND': 4, 'MANUAL': 5, 'FAULT': -1}
        states = [getattr(m, 'mode', '') for m in msgs]
        _series(r, 'winch.mode', t, [mode.get(s, np.nan) for s in states], '状态', '', WINCH, step=True)
        switches = 0
        for i, (time, m) in enumerate(status):
            if not i or states[i] != states[i-1]:
                switches += int(i > 0)
                level = 'error' if states[i] == 'FAULT' else 'info'
                r.event(time, '绞盘 ' + states[i] + ' · ' + getattr(m, 'reason', ''), level)
            err = getattr(m, 'communication_error', '')
            if err and (not i or err != getattr(msgs[i-1], 'communication_error', '')):
                r.event(time, f'绞盘通信异常 · {err}', 'error')
        r.metric(LINE, '绞盘状态切换', switches, '次')
        for name, label, unit, guard in [('target_duty', '目标 DUTY', 'DUTY', 'command_valid'),
                                         ('last_sent_duty', '最后成功写入 TCP', 'DUTY', None),
                                         ('distance_m', '控制器几何距离', 'm', 'input_valid'),
                                         ('radial_velocity_mps', '控制器径向速度', 'm/s', 'input_valid')]:
            vals = [getattr(m, name, np.nan) if not guard or getattr(m, guard, True) else np.nan for m in msgs]
            _series(r, 'winch.' + name, t, vals, label, unit, WINCH, step=unit == 'DUTY')
        _plot(r, LINE, '绞盘工作状态', ['winch.mode'], ' · '.join(f'{v} {k}' for k, v in mode.items() if k in states))
        _plot(r, LINE, '绞盘目标与发送记录', ['winch.target_duty', 'winch.last_sent_duty'],
              '最后发送值仅代表 TCP 写入成功，设备未提供执行回执。')
    _plot(r, LINE, '系留几何', ['line.length', 'line.xy', 'line.dz', 'winch.distance_m'],
          '高度差为机端减车端。几何距离不能代表实际放线长度。')
    _plot(r, LINE, '收放线方向与径向速度分解',
          ['winch.radial_velocity_mps', 'line.radial.sum', 'line.radial.ugv', 'line.radial.horizontal', 'line.radial.vertical'],
          '正值表示两端远离。用相隔 4 个采样周期的速度向当前连线投影，控制器滤波会带来差异。')
    _plot(r, LINE, '绞盘切换期间的高度', ['px4.z', 'sp.z', 'nav.z'])
    _plot(r, LINE, '绞盘切换期间的垂向速度', ['px4.vz', 'sp.vz', 'nav.vz'])
    _plot(r, LINE, '绞盘切换期间的姿态', ['ulog.roll', 'ulog.pitch'])
    _plot(r, LINE, '绞盘切换期间的推力指令', ['ulog.thrust'], '归一化向上推力指令，不能换算为缆绳拉力。')


def _ugv_status(r, rows):
    for topic, fields in [
        ('/map/status', [('online', '在线', ''), ('valid', '车姿有效', ''), ('score', '定位评分', ''),
                         ('receive_age_s', '距最近接收', 'ms'), ('pose_age_s', '位姿年龄', 'ms'),
                         ('pose_age_at_receive_s', '接收时位姿年龄', 'ms')]),
        ('/ugv_motion/status', [('stopped', '已停车', ''), ('stop_confirmed', '确认停稳', ''),
                                ('allow_landing', '允许降落', ''), ('lease_age_s', '租约年龄', 'ms')])]:
        if topic == '/map/status' and any(hasattr(m,'ugv_ready') for _,m in rows.get(topic,())):
            items = [(t,dict(online=bool(m.actual_ugv_map_id),valid=m.ugv_ready))
                     for t,m in rows[topic] if hasattr(m,'ugv_ready')]
        else:
            items = list(_json_rows(rows, topic))
        if not items:
            continue
        _transitions(r, items, '小车', 'state')
        for k, name, unit in fields:
            values = [row[k] if _number(row.get(k)) else np.nan for t, row in items]
            values = np.asarray(values) * (1000 if unit == 'ms' else 1)
            _series(r, 'ugv.' + k, [t for t, _ in items], values, name, unit, topic, step=not unit and k != 'score')
            if unit and np.isfinite(values).any():
                r.metric(UGV, name + ' P95', float(np.nanpercentile(values, 95)), unit)
    _plot(r, UGV, '桥接时延与数据年龄', ['ugv.receive_age_s', 'ugv.pose_age_s', 'ugv.pose_age_at_receive_s', 'ugv.lease_age_s'])
    _plot(r, UGV, '通信与定位状态', ['ugv.online', 'ugv.valid', 'ugv.score'])
    _plot(r, UGV, '停车与降落条件', ['ugv.stopped', 'ugv.stop_confirmed', 'ugv.allow_landing'])


def _sustained(t, cond, duration):
    # Require consecutive wheel samples; missing packets cannot prove a standstill.
    idx = np.flatnonzero(cond)
    if len(idx):
        breaks = (np.diff(idx) != 1) | (np.diff(t[idx]) > .1)
        for group in np.split(idx, np.flatnonzero(breaks) + 1):
            if t[group[-1]] - t[group[0]] >= duration - 1e-8:
                return group[0]
    return None


def _drive_response(r, commands, odometry):
    """Measure the first complete longitudinal motion bracketed by command edges."""
    if not commands or not odometry:
        return
    seq = [(t, m.linear.x) for t, m in commands]
    onset = next((i for i, (_, v) in enumerate(seq) if abs(v) > 1e-6), None)
    if onset is None:
        return
    start, speed = seq[onset]
    stop = next((t for t, v in seq[onset+1:] if abs(v) <= 1e-6), None)
    t, v = np.array([(t, m.twist.twist.linear.x) for t, m in odometry]).T
    if t[0] > start or t[-1] < start:
        return
    moving = (t >= start) & (v * np.sign(speed) >= .015)
    if stop is not None:
        moving &= t < stop
    i = _sustained(t, moving, .045)
    if i is None or abs(v[np.searchsorted(t, start)]) >= .015:
        return
    r.metric(UGV, '首段起步延时', float(t[i] - start), 's')
    r.event(t[i], 'M65 起步 · 沿指令方向 ≥ 0.015 m/s 持续 45 ms')
    if stop is None:
        return
    rest = (t >= stop) & (np.abs(v) < .01)
    next_start = next((t for t, v in seq if t > stop and abs(v) > 1e-6), None)
    if next_start is not None:
        rest &= t < next_start
    j = _sustained(t, rest, .20)
    if j is None:
        return
    r.event(stop, 'M65 首段纵向速度指令归零')
    r.event(t[j], 'M65 纵向停稳 · |v| < 0.01 m/s 持续 0.20 s')
    r.metric(UGV, '首段发零到纵向停稳', float(t[j] - stop), 's')
    k = np.searchsorted(t, stop)
    pose0, pose1 = (odometry[idx][1].pose.pose for idx in (k, j))
    direction = np.array([math.cos(_yaw(pose0.orientation)), math.sin(_yaw(pose0.orientation))])
    delta = np.array([pose1.position.x - pose0.position.x, pose1.position.y - pose0.position.y])
    roll = np.sign(speed) * np.dot(delta, direction)
    if np.isfinite(roll):
        r.metric(UGV, '首段发零后纵向余滚', float(roll * 1000), 'mm')


def _yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def _ugv(r, rows, paired, meta, flight):
    _ugv_status(r, rows)
    if flight.get('test') == 'tether_test7':
        for name, error, stage in [('P1', 'start_error', 'approach'), ('P2', 'stop_error', 'm65')]:
            result = flight.get(error) or {}
            for key, title, scale, unit in [('xy_m', '标称位置偏差', 1000, 'mm'), ('yaw_deg', '航向偏差', 1, '°')]:
                if _number(result.get(key)):
                    r.metric(UGV, name + ' ' + title, result[key]*scale, unit)
            remaining = (flight.get(stage) or {}).get('remaining_m')
            if _number(remaining):
                r.metric(UGV, name + ' 停车剩余路径', remaining*1000, 'mm')
    raw = paired if any(paired.get(k) for k in UGV_TOPICS) else rows
    if _number(meta.get('clock_offset_s')):
        r.metric(UGV, '板端减车端时钟偏移', meta['clock_offset_s'], 's')
    if _number(meta.get('start_clock_offset_s')) and _number(meta.get('end_clock_offset_s')):
        r.metric(UGV, '首尾时钟偏移变化', 1000 * (meta['end_clock_offset_s'] - meta['start_clock_offset_s']), 'ms')
    for t, m in raw.get('/navigation_status', []):
        if hasattr(m, 'status'):
            r.event(t, f'M65 导航状态 {m.status}')
    for topic, source, prefix, name in [('/tracked_pose', raw, 'm65', '小车原始定位'),
                                        ('/ugv/pose_map', rows, 'bridge', '飞行端桥接车姿')]:
        poses = source.get(topic)
        if not poses:
            continue
        t, x, y, yaw = np.asarray([(t, m.pose.position.x, m.pose.position.y, _yaw(m.pose.orientation)) for t, m in poses]).T
        for letter, v, unit in [('x', x, 'm'), ('y', y, 'm'), ('yaw', np.degrees(np.unwrap(yaw)), '°')]:
            _series(r, prefix + '.' + letter, t, v, name + ' ' + letter.upper(), unit, topic)
            if np.isfinite(v).any():
                r.metric(UGV, name + ' ' + letter.upper() + ' 跨度', float(np.nanmax(v) - np.nanmin(v)), unit)
    _plot(r, UGV, '车身航向', ['m65.yaw', 'bridge.yaw'], '小车原图与飞行地图的航向零点各自独立。')
    if 'm65.x' in r.series and 'm65.y' in r.series:
        r.plot(UGV, 'M65 原图轨迹', [['m65.x', 'm65.y']], kind='xy', unit='m')
    m65 = flight.get('m65')
    if isinstance(m65, dict):
        _ugv_deviation(r, flight, m65)
        if _number(m65.get('stop_error_m')):
            r.metric(UGV, '任务记录的停车误差', m65['stop_error_m'] * 1000, 'mm')
        for key, name in [('goal_wall', '发送目标'), ('confirmed_wall', '停车确认')]:
            t = _time(r, m65, key)
            if t is not None:
                r.event(t, 'M65 ' + name)
    for topic, source, prefix, label, get in [
            ('/raw_odom', raw, 'm65', '轮里程计', attrgetter('twist.twist')),
            ('/ugv/twist_map', rows, 'bridge', '飞行端桥接', attrgetter('twist')),
            ('/navi_cmd_vel', raw, 'navi', '导航指令', lambda m: m),
            ('/cmd_vel', raw, 'cmd', '速度指令', lambda m: m)]:
        samples = source.get(topic)
        if not samples:
            continue
        t, v, w = np.array([(t, get(m).linear.x, get(m).angular.z) for t, m in samples]).T
        for k, data, unit in [('v', v, 'm/s'), ('w', w, 'rad/s')]:
            _series(r, 'ugv.' + prefix + '.' + k, t, data, label, unit, topic, step=prefix in ('cmd', 'navi'))
        if topic == '/raw_odom' and np.isfinite(v).any():
            r.metric(UGV, '轮里程计峰值纵向速率', float(np.nanmax(np.abs(v))), 'm/s')
    _drive_response(r, raw.get('/navi_cmd_vel') or raw.get('/cmd_vel'), raw.get('/raw_odom'))
    for k, name in [('v', '纵向速度'), ('w', '偏航角速度')]:
        _plot(r, UGV, 'M65 ' + name + '跟踪', ['ugv.' + p + '.' + k for p in ('cmd', 'navi', 'm65', 'bridge')],
              '速度指令以车端录包时间为准。首段响应使用轮里程计，余滚为发零后沿初始行驶方向的位移投影。')


def _map_tracks(r, rows):
    """Overlay the ugv, navigation control point and optional roof reference in map."""
    poses = rows.get('/ugv/pose_map')
    if not poses or not all(getattr(getattr(m, 'header', None), 'frame_id', '') == 'map' for _, m in poses):
        return
    if not all(k in r.series for k in ('bridge.x', 'bridge.y')):
        return
    static = [tr.transform for _, msg in rows.get('/tf_static', []) for tr in msg.transforms
              if (tr.header.frame_id, tr.child_frame_id) == ('map', 'uav_map')]
    if not static:
        return
    rs = rotation(quaternion(static[0].rotation))
    shift = np.asarray(xyz(static[0].translation))
    if not all(np.allclose(rs, rotation(quaternion(tr.rotation))) and np.allclose(shift, xyz(tr.translation))
               for tr in static):
        return
    confirmed = []
    for _, msg in rows.get('/uav_reloc/result', []):
        try:
            d = json.loads(msg.data)
            if d.get('ok') and d.get('confirmed'):
                tf = d['transform']
                confirmed.append((rotation(tf['q_xyzw']), np.asarray(tf['translation'], dtype=float)))
        except (ValueError, TypeError, KeyError, AttributeError):
            continue
    if not confirmed:
        return
    rot, trans = confirmed[0]
    if not all(np.allclose(rot, a) and np.allclose(trans, b) for a, b in confirmed):
        r.warn('重定位变换发生切换，省略跨地图车机叠图。')
        return
    traces = []
    for prefix, label in [('nav', '飞机导航位置'), ('roof', '车顶跟随目标')]:
        keys = [prefix+'.'+a for a in 'xyz']
        if not all(k in r.series and r.info[k]['frame'] == 'uav_odom' for k in keys):
            continue
        t = r.series[keys[0]][0]
        pose = np.column_stack([r.series[k][1] for k in keys])
        world = (pose @ rot.T + trans) @ rs.T + shift
        source = r.info[keys[0]]['source']+' + /uav_reloc/result + /tf_static'
        traces.append([r.add('map.'+prefix+'.'+a, t, y, label+' '+a.upper(), 'm', source, frame='map')
                       for a,y in zip('xy', world.T)])
    if traces:
        r.plot(UGV, '车机同图轨迹', traces + [['bridge.x', 'bridge.y']], kind='xy', unit='m',
               note='按已确认的重定位和静态 TF 转到 map。车姿原点、车顶跟随目标与系留锚点分别有安装偏移。')


def _follow(r, flight, rows):
    f = flight.get('follow')
    if not isinstance(f, dict) or not f.get('samples'):
        if rows.get(COMMAND):
            r.warn('未提供 flight.follow.samples，仅显示跟随指令和导航估计。绞盘水平间距不能替代车顶跟随误差。')
        return
    cols = f.get('columns') or ['ros_time', 'along_m', 'cross_m', 'roof_mps', 'reference_mps',
                                'uav_mps', 'pose_age_s', 'twist_age_s']
    try:
        vals = np.asarray(f['samples'], dtype=float)
        if vals.ndim != 2 or not isinstance(cols, list):
            raise ValueError()
        data = dict(zip(cols, vals.T))
        order = np.flatnonzero(np.isfinite(data['ros_time']))
        order = order[np.argsort(data['ros_time'][order])]
        data = {k: v[order] for k, v in data.items()}
        t = data['ros_time'] - r.start_ns * 1e-9
        along, cross = data['along_m'] * 1000, data['cross_m'] * 1000
    except (ValueError, TypeError, KeyError):
        r.warn('flight.follow 的列格式不兼容，跳过车顶跟随误差。')
        return
    xy = np.hypot(along, cross)
    valid = np.isfinite(xy)
    if not valid.any():
        return
    if flight.get('ugv_mode'):
        r.metric(FOLLOW, '跟随模式', f"{flight['ugv_mode']} · {flight.get('follow_profile') or '未记录参考类型'}")
    for key, y, name in [('along', along, '飞机 − 车顶 · 纵向'), ('cross', cross, '飞机 − 车顶 · 横向'),
                         ('xy', xy, '水平距离')]:
        if key == 'xy':
            _precision(r, flight, FOLLOW, 'follow.xy', t, y, name, 'mm', 'flight.follow.samples', 'follow',
                       'xy_error_m', peak_label='跟随 XY 峰值')
        else:
            r.add('follow.' + key, t, y, name, 'mm', 'flight.follow.samples')
    for key in ('relative_yaw_error_rad', 'shelf_yaw_error_rad'):
        if key in data:
            _precision(r, flight, FOLLOW, 'follow.yaw_error', t, np.degrees(data[key]),
                       '随动航向误差', '°', 'flight.follow.samples', 'follow', 'yaw_error_deg')
            _plot(r, FOLLOW, '随动航向误差', ['follow.yaw_error'])
            break
    for label, value in [('跟随 XY P95', np.percentile(xy[valid], 95)),
                         ('最大滞后', max(0, -min(along[valid]))), ('最大超前', max(0, max(along[valid]))),
                         ('最大横向偏差', max(abs(cross[valid])))]:
        r.metric(FOLLOW, label, float(value), 'mm')
    i = np.nanargmax(np.where(valid, xy, np.nan))
    r.event(t[i], f'跟随水平误差最大 {xy[i]:.1f} mm')
    _plot(r, FOLLOW, '飞机相对车顶的水平误差', ['follow.along', 'follow.cross', 'follow.xy'],
          '采用任务记录的有符号投影，纵向正为超前、负为滞后，横向正指向行进方向左侧。')
    for k, label in [('roof_mps', '车顶'), ('reference_mps', '参考'), ('uav_mps', '飞机'),
                     ('pose_age_s', '车姿年龄'), ('twist_age_s', '车速年龄')]:
        if k in data:
            rate = k.endswith('mps')
            _series(r, 'follow.' + k, t, data[k] * (1 if rate else 1000), label, 'm/s' if rate else 'ms',
                    'flight.follow.samples')
    _plot(r, FOLLOW, '水平速率', ['follow.roof_mps', 'follow.reference_mps', 'follow.uav_mps'])
    _plot(r, FOLLOW, '跟随回路使用的车端数据年龄', ['follow.pose_age_s', 'follow.twist_age_s'])
    _decompose(r, flight, t, along, cross)


def _decompose(r, flight, t, along, cross):
    routes = _records(flight, 'routes')
    route = routes[-1].get('corridor_odom') if routes else None
    required = [p + '.' + axis for p in ('nav', 'roof') for axis in 'xy']
    if not route or not all(k in r.series and r.info[k]['frame'] in ('', 'uav_odom') for k in required):
        return
    if not all(isinstance(p, list) and len(p) >= 2 and all(map(_number, p[:2])) for p in (route[0], route[-1])):
        return
    axis = np.subtract(route[-1][:2], route[0][:2])
    norm = np.linalg.norm(axis)
    if norm < 1e-5:
        return
    axis = axis / norm
    tc = r.series['roof.x'][0]
    dx, dy = [(_interp(*r.series['nav.' + a], tc) - _interp(*r.series['roof.' + a], tc)) * 1000 for a in 'xy']
    for name, label, total, err in [('along', '纵向', along, dx * axis[0] + dy * axis[1]),
                                    ('cross', '横向', cross, dy * axis[0] - dx * axis[1])]:
        source = '/uav_nav/odom + ' + COMMAND + ' + flight.routes'
        _series(r, 'follow.tracking.' + name, tc, err, '飞机 − 参考', 'mm', source)
        residual = total - _interp(tc, err, t)
        _series(r, 'follow.reference.' + name, t, residual, '参考 − 车顶（估计）', 'mm', source + ' + flight.follow')
        _plot(r, FOLLOW, label + '误差分解', ['follow.' + name, 'follow.tracking.' + name, 'follow.reference.' + name],
              '以走廊首尾连线近似任务纵轴。飞机减参考按指令时刻插值，参考减车顶由总误差扣除该项。无重叠时段留空。')
    for field, title, unit in [('v', '纵向参考速度', 'm/s'), ('a', '纵向参考加速度', 'm/s²')]:
        keys = ['roof.' + field + a for a in 'xy']
        if all(k in r.series for k in keys):
            y = sum(_interp(*r.series[k], tc) * s for s, k in zip(axis, keys))
            _series(r, 'follow.' + field, tc, y, title, unit, COMMAND)
            _plot(r, FOLLOW, title, ['follow.' + field])


def _smoothness(r, rows):
    """Same 2–9 Hz band as the tether_test5 report, only on continuous PVA runs."""
    # Takeoff also uses PVA. Restrict the window before checking continuity.
    bounds = next(((s['start'], s['end']) for s in r.ranges if s['kind'] == 'phase' and s['label'] == 'ROUTE'), None)
    commands = rows.get(COMMAND)
    if bounds is None and commands:
        bounds = commands[0][0], commands[-1][0]
    if bounds is None:
        return
    samples = [(t, m.acceleration_or_force.x * math.cos(m.yaw) + m.acceleration_or_force.y * math.sin(m.yaw))
               for t, m in rows.get(SP, ())
               if bounds[0] <= t <= bounds[1] and m.type_mask == 2048 and m.coordinate_frame == 1]
    if len(samples) < 50:
        return
    from scipy.signal import butter, sosfiltfilt
    t, ax = np.array(samples).T
    if not np.isfinite(ax).all() or np.max(np.diff(t)) > .1 or t[-1] - t[0] < 1:
        return
    signs = np.sign(ax[abs(ax) > .2])
    r.metric(FOLLOW, 'PVA 前向加速度换向（|a| > 0.2 m/s²）', int(np.count_nonzero(np.diff(signs))), '次')
    grid = np.arange(t[0], t[-1], .005)
    sos = butter(3, [2., 9.], btype='bandpass', fs=200, output='sos')
    axes = [('ax', '前向加速度指令', ax[np.searchsorted(t, grid, side='right') - 1], 'm/s²', SP)]
    if 'ulog.rate.pitch' in r.series:
        axes.append(('pitch', '俯仰角速度', _interp(*r.series['ulog.rate.pitch'], grid), '°/s', 'ULog vehicle_angular_velocity'))
    for key, label, y, unit, source in axes:
        if np.isfinite(y).all():
            bp = sosfiltfilt(sos, y)
            r.metric(FOLLOW, label + ' 2–9 Hz RMS', float(np.sqrt(np.mean(bp**2))), unit)
            r.add('follow.band.' + key, grid, bp, label, unit, source)
            _plot(r, FOLLOW, label + ' · 2–9 Hz', ['follow.band.' + key],
                  '取连续 type_mask=2048 的 PVA 指令段，按 200 Hz 重采样后做三阶 Butterworth 零相位带通。')


def analyze(report: Report, rows, ugv_rows, flight, goal, ugv_meta, sections=None):
    selected = SECTION_TOPICS.keys() if sections is None else sections
    _phase_axis(report, flight, events='mission' in selected)
    if 'mission' in selected:
        _mission(report, flight, goal)
    if 'status' in selected or 'landing' in selected:
        gateway = list(_json_rows(rows, GATEWAY))
        if 'status' in selected:
            _transitions(report, gateway, '网关', 'state')
            _transitions(report, gateway, '起飞', 'takeoff')
            _transitions(report, gateway, '车顶跟随', 'roof_follow')
            for topic, label in NAV_STATUS.items():
                _transitions(report, _json_rows(rows, topic), label, 'state')
        if 'landing' in selected:
            _landing(report, flight, gateway)
    if 'winch' in selected:
        _winch(report, rows)
    if 'ugv' in selected:
        _ugv(report, rows, ugv_rows, ugv_meta, flight)
        _map_tracks(report, rows)
        _follow(report, flight, rows)
        _carry(report, flight)
        if rows.get(COMMAND) or flight.get('follow'):
            _smoothness(report, rows)
