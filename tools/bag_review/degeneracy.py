"""FAST-LIO diagnostics at scan end time, independent of the main bag's clock origin."""
import numpy as np

from ..lio_degeneracy_analysis import (
    DIAGNOSTIC,
    ODOM,
    low_intervals,
    reconstruct_hth,
    schur_spectra,
    stamp_ns,
)
from .flight import LANDED, quaternion, rotation, samples, xyz
from .model import Report
from .sections import topics_for

TF = '/tf_static'
TOPICS = topics_for(['lambda'])
GROUP = 'FAST-LIO 退化'
AXES = '方向约束'
LABELS = {'pose': '联合', 'trans': '平移', 'rot': '旋转'}


def _join(report, rows, ms):
    """A zero/unknown header stamp cannot prove a common laser scan."""
    _, odom = samples(report, rows, ODOM)
    lookup = {(stamp_ns(m), m.header.frame_id): m for m in odom if stamp_ns(m)}
    position = np.full((len(ms), 3), np.nan)
    attitude = np.full((len(ms), 4), np.nan)
    for i, m in enumerate(ms):
        matched = lookup.get((stamp_ns(m), m.header.frame_id))
        if matched is None:
            continue
        position[i] = xyz(matched.pose.pose.position)
        if matched.child_frame_id == 'body':
            attitude[i] = quaternion(matched.pose.pose.orientation)
    return position, rotation(attitude)


def _basis(rows, t, attitude):
    """Maps camera_init translation and body rotation axes into physically named frames."""
    yield 'native', '原始', None, None
    fixed = {}
    for _, msg in rows.get(TF, ()):
        for tr in msg.transforms:
            key = (tr.header.frame_id, tr.child_frame_id)
            if key not in (('body', 'drone_base'), ('drone_odom', 'camera_init')):
                continue
            r = rotation(quaternion(tr.transform.rotation))
            if key in fixed and not np.allclose(fixed[key], r):
                # Conflicting extrinsics mean no single static mapping is justified.
                return
            fixed[key] = r
    mount = fixed.get(('body', 'drone_base'))
    if mount is None or not np.isfinite(mount).all() or not np.isfinite(attitude).any():
        return
    yield 'flu', '机体 FLU', np.swapaxes(attitude @ mount, 1, 2), mount.T
    align = fixed.get(('drone_odom', 'camera_init'))
    if align is None or not np.isfinite(align).all():
        return
    previous = None
    for ts, m in rows.get(LANDED, ()):
        if m.landed_state == 2 and previous in (1, 3):
            j = int(np.argmin(np.abs(t-ts)))
            if abs(t[j]-ts) > .2 or not np.isfinite(attitude[j]).all():
                return
            forward = (align @ attitude[j] @ mount)[:, 0]
            if np.linalg.norm(forward[:2]) < 1e-6:
                return
            yaw = np.arctan2(forward[1], forward[0])
            c, s = np.cos(yaw), np.sin(yaw)
            launch = np.array([[c, s, 0], [-s, c, 0], [0, 0, 1]]) @ align
            yield 'launch', '起飞航向', launch, launch @ attitude
            return
        previous = m.landed_state


def _directions(report, rows, t, attitude, matrices, weak):
    for mode, name, rt, rr in _basis(rows, t, attitude):
        for i, (key, r) in enumerate([('trans', rt), ('rot', rr)]):
            kind = LABELS[key]
            frame = ('camera_init', 'body')[i] if mode == 'native' else name
            block = matrices[:, i*3:i*3+3, i*3:i*3+3]
            axis = weak[:, i, :]
            if r is not None:
                block = r @ block @ np.swapaxes(r, -1, -2)
                axis = (r @ axis[..., None])[..., 0]
            note = {'native': '平移在 camera_init，旋转在雷达 body。',
                    'flu': '用同帧里程计姿态和安装 TF 转到机体前、左、上。',
                    'launch': '取首次离地 IN_AIR 附近的机头水平投影为前方，重力对齐后固定。'}[mode]
            for kind_key, title, values, explanation in [
                    ('strength', '轴向约束', np.diagonal(block, axis1=1, axis2=2),
                     '各轴强度为 eᵀAe，固定其他自由度，和按大小排序的特征值含义不同。'),
                    ('weak', '最弱轴分量', np.abs(axis),
                     '绝对分量表示与各坐标轴的平行程度。特征向量无正负，最小特征值接近重根时方向不唯一。')]:
                if not np.isfinite(values).any():
                    continue
                keys = [report.add(f'lio.{mode}.{key}.{kind_key}.{d}', t, y, d.upper(),
                                   source=DIAGNOSTIC, frame=frame) for d, y in zip('xyz', values.T)]
                report.plot(AXES, f'{name} · {kind}{title}', keys, note=explanation+note)


def _thresholds(report, t, valid, flags):
    low = flags['trans'] | flags['rot']
    intervals = low_intervals(t, low)
    spans = [float(t[b]-t[a]) for a, b in intervals]
    for a, b in intervals:
        causes = '、'.join(LABELS[k] for k, f in flags.items() if f[a:b+1].any())
        label = f'{causes}低值 · {b-a+1} 帧'
        report.event(t[a], label, 'warn')
        report.span(t[a], t[b], label, 'low')
    for k, f in {**flags, 'any': low}.items():
        title = LABELS.get(k, '任一分块')
        report.metric(GROUP, title+'低值帧', int(f.sum()), '帧')
    report.metric(GROUP, '低值占有效帧', float(100*low.sum()/valid.sum()), '%')
    report.metric(GROUP, '低值区间数', len(intervals), '段')
    report.metric(GROUP, '低值累计观测跨度', sum(spans), 's')
    report.metric(GROUP, '最长低值观测跨度', max(spans, default=0.), 's')


def analyze(report: Report, rows):
    if not rows.get(DIAGNOSTIC):
        topics = {topic['topic'] for topic in getattr(report, 'topics', [])} | set(rows)
        if {'/livox/lidar', '/livox/imu'} <= topics:
            report.warn('无 /fastlio/degeneracy，原始雷达与 IMU 需要 FAST-LIO 离线回放才能补算 λ。')
        elif ODOM in topics or '/fastlio/odom_world' in topics:
            report.warn('未录制 /fastlio/degeneracy，无法从里程计恢复 λ。')
        return
    t, ms = samples(report, rows, DIAGNOSTIC)
    if not all(hasattr(ms[0], k) for k in ('valid', 'eig_pose', 'eig_trans', 'eig_rot')):
        report.warn('退化诊断消息缺少 valid 或特征谱，无法计算 λ。')
        return
    valid = np.array([m.valid for m in ms], dtype=bool)
    report.metric(GROUP, '有效诊断帧', int(valid.sum()), '帧')
    report.metric(GROUP, '无效诊断帧', int((~valid).sum()), '帧')
    report.add('lio.valid', t, valid, '有效扫描', source=DIAGNOSTIC, step=True)
    report.plot(GROUP, '诊断有效性', ['lio.valid'], note='无效帧不计入特征值和低值占比。')
    if not valid.any():
        report.warn('诊断均为无效帧，无法计算 λ。')
        return

    def add(key, values, title, unit=''):
        return report.add('lio.'+key, t, values, title, unit, DIAGNOSTIC)

    def column(key):
        return np.array([getattr(m, key, np.nan) for m in ms], dtype=float)

    def quality(title, columns, unit=''):
        keys = []
        for key, name in columns.items():
            y = column(key)
            if key not in ('downsampled_points', 'effct_feat_num', 'eskf_iterations'):
                y[~valid] = np.nan
            if np.isfinite(y).any():
                keys.append(add(key, y, name, unit))
        if keys:
            report.plot(GROUP, title, keys, unit=unit)

    point_count = column('effct_feat_num')
    flags, normalized = {}, []
    for key, title in LABELS.items():
        eig = np.asarray([getattr(m, 'eig_'+key) for m in ms], dtype=float)
        eig[~valid] = np.nan
        series = [add(key+str(i), y, f'{title} λ{i}') for i, y in enumerate(eig.T, 1)]
        text = '谱按大小升序排列。联合值含平移与旋转，受采样点数与力臂影响。'
        if key != 'pose':
            threshold = column('eig_threshold_'+key)
            flags[key] = valid & (eig[:, 0] < threshold)
            if np.isfinite(threshold).any():
                series.append(add(key+'_threshold', threshold, title+'阈值'))
            text = '仅在有效帧按最小特征值严格低于当帧阈值标记。断档、无效帧切断区间，跨度按首末帧计算。'
        report.plot(GROUP, f'{title}特征谱', series, note=text)
        if np.isfinite(eig[:, 0]).any():
            report.metric(GROUP, title+' λ 最小值', float(np.nanmin(eig[:, 0])))
            for q, value in zip((5, 50, 95), np.nanpercentile(eig[:, 0], [5, 50, 95])):
                report.metric(GROUP, f'{title} λ₁ P{q}', value)
        norm = eig[:, 0]/np.where(point_count > 0, point_count, np.nan)
        if np.isfinite(norm).any():
            normalized.append(add(key+'_norm', norm, title+' λ₁ / m'))
    if normalized:
        report.plot(GROUP, '最小特征值 / 有效匹配点数', normalized,
                    note='m 取 effct_feat_num。只比较相同雷达处理配置和同一类谱。')
    if all('lio.'+k+'_threshold' in report.series for k in flags):
        _thresholds(report, t, valid, flags)
    else:
        report.warn('诊断未包含完整分块阈值，跳过低值统计。')
    quality('几何条件数', {'cond_'+k: title for k, title in LABELS.items()})
    quality('点云质量', {'downsampled_points': '降采样点数', 'effct_feat_num': '有效匹配点'}, '点')
    downsampled = column('downsampled_points')
    ratio = point_count * 100. / np.where(valid & (downsampled > 0), downsampled, np.nan)
    if np.isfinite(ratio).any():
        k = add('effective_ratio', ratio, '有效匹配比例', '%')
        report.plot(GROUP, '有效匹配点占降采样点比例', [k], unit='%')
    quality('平均点面残差', {'res_mean': '残差均值'}, 'm')
    quality('滤波器迭代', {'eskf_iterations': '迭代次数'}, '次')

    position, attitude = _join(report, rows, ms)
    matched = np.isfinite(position).all(axis=1)
    report.metric(GROUP, '同帧里程计匹配', int(matched.sum()), '帧')
    if np.any(matched & valid):
        keys = [report.add('lio.'+d, t, np.where(valid, y, np.nan), '雷达 '+d.upper(), 'm',
                           ODOM, frame=ms[0].header.frame_id) for d, y in zip('xyz', position.T)]
        for dim in ('xy', 'xyz'):
            report.plot(GROUP, '几何约束轨迹 · '+('XY' if dim == 'xy' else '三维'), [keys[:len(dim)]],
                        kind=dim, unit='m', colors=['lio.pose1'],
                        note='仅显示与诊断时间戳和坐标系精确匹配的里程计。低值表示几何约束偏弱，不能直接推断漂移。')
    else:
        report.warn('无同一时间戳、同坐标系的 /Odometry，保留 λ 时序，省略约束轨迹。')

    matrices = np.full((len(ms), 6, 6), np.nan)
    schur = np.full((len(ms), 2, 3), np.nan)
    weak = np.full_like(schur, np.nan)
    failed = 0
    for i in np.flatnonzero(valid):
        m = ms[i]
        for j, field in enumerate(('degen_dir_trans', 'degen_dir_rot')):
            if hasattr(m, field):
                weak[i, j] = xyz(getattr(m, field))
        upper = getattr(m, 'hth_upper', None)
        if upper is not None and np.shape(upper) == (21,) and np.isfinite(upper).all():
            matrices[i] = reconstruct_hth(upper)
            try:
                schur[i] = schur_spectra(matrices[i])
                continue
            except (ValueError, np.linalg.LinAlgError):
                pass
        failed += 1
    if failed:
        report.warn(f'{failed} 个有效帧缺少可用的 HᵀH 或 Schur 补异常，已跳过相应计算。')
    for index, title in enumerate(('平移', '旋转')):
        if np.isfinite(schur[:, index]).any():
            keys = [add(f'schur{index}.{i}', y, f'{title} λ{i}')
                    for i, y in enumerate(schur[:, index].T, 1)]
            report.plot(GROUP, title+' Schur 补特征谱', keys,
                        note='从 HᵀH 消去另一分块，采用对称伪逆。分块退化阈值不适用于这组谱。')
    if any(m.header.frame_id != 'camera_init' for m in ms):
        report.warn('诊断坐标系与 camera_init 不一致，省略各轴约束投影。')
    else:
        _directions(report, rows, t, attitude, matrices, weak)
