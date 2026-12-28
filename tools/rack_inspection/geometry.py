"""MN、MNPQ 两张调平图的离线架面量测。所有长度为 m，坐标为 (u, v, map_z)。

沿用 12 月 19 日及 24 日的分带统计法。下列搜索窗和卷积尺度用于分割这两张
5 cm 体素图的回波，不参与车机运行判定。前柱和梁边沿均是点云估计值。
"""
import numpy as np
from scipy.ndimage import gaussian_filter1d, uniform_filter, uniform_filter1d
from scipy.signal import find_peaks

from .optics import rot


# 现用调平点云的体素大小和顶格量测带上限。两者只描述离线图的取样范围。
VOXEL_M = .05
TOP_LIMIT_M = 8.


def _posts(x, y, h, front, start, end, wall):
    # 沿 11 × 7 cm 的窄直柱按 12 cm 高度分带，限制每带贡献以降低货物的影响。
    ue = np.arange(start-.35, end+.36, .01)
    ve = np.arange(front-.15, front+.155, .01)
    keep = x > wall+.041
    grid = np.histogramdd((x[keep], y[keep], h[keep]),
                          [ue, ve, np.arange(.26, 5.71, .12)])[0]
    counts = uniform_filter(grid, (11, 7, 1))*77
    support = np.clip(counts/3, 0, 1).mean(axis=2)
    density = (support*counts.mean(axis=2)).max(axis=1)
    score = gaussian_filter1d(support.max(axis=1)+.004*density, 1.4)
    ids = find_peaks(score, distance=28, height=.92)[0]
    ids = [i for i in ids if start <= ue[i]+.005 <= end]
    # 第二走廊的端墙有两层回波，内侧墙面与端柱距离约 0.4 m。
    if len(ids) >= 2 and ue[ids[1]]-ue[ids[0]] < .60 and ue[ids[0]] < wall+.25:
        ids.pop(0)
    # 跨中连续堆放的货箱会贡献竖线。仅剔除夹在两个更强柱峰间、且三峰
    # 总跨度仍在单跨范围内的弱回波。发现异常大跨度时拒绝把两跨并作一跨。
    for i in sorted(ids[1:-1], key=lambda j: density[j]):
        j = ids.index(i)
        a, b = ids[j-1], ids[j+1]
        if ue[b]-ue[a] < 3.15 and density[i] < min(density[a], density[b]):
            ids.remove(i)
    if (len(ids) < 2 or np.any(np.diff(ue[ids]) > 3.25)
            or ue[ids[0]]-start > 1.5 or end-ue[ids[-1]] > 1.5):
        raise ValueError('前柱回波不足或出现异常大跨，需复核漏柱')
    result = []
    for i in ids:
        center = ue[i]+.005
        # 各层等权，避免某一层托盘或横梁的回波将立柱位置拉偏。
        for _ in range(3):
            near = keep & (abs(x-center) < .095) & (h >= .30) & (h < 5.80)
            xx, hh = x[near], h[near]
            strips = [xx[(hh >= z0) & (hh < z0+.25)] for z0 in np.arange(.30, 5.8, .25)]
            strips = [s for s in strips if len(s) >= 3]
            if not strips:
                raise ValueError('未找到连续的前柱回波')
            center = np.median([np.median(s) for s in strips])
        low, high = np.median([np.percentile(s, [5, 95]) for s in strips], axis=0)
        result.append((float(low), float(high), float(np.median(y[near])), len(strips)))
    return result


def _levels(h, y):
    # 取窄深度范围内持续最密的水平带，避免把 0.95 m 左右的底部货顶当作梁。
    edges = np.arange(0, 7.01, .01)
    hist = np.histogram2d(h, y, [edges, np.arange(-.14, .15, .01)])[0]
    score = gaussian_filter1d(uniform_filter(hist, (5, 5)).max(axis=1), 2)
    z = edges[:-1]+.005
    bands = [(1., 1.75), (2.50, 2.88), (4.25, 4.59), (5.65, 6.34)]
    return [z[np.argmax(score*((z > lo) & (z < hi)))] for lo, hi in bands]


def _beam(x, y, h, left, right, seed):
    # 避开连接件，在该跨独立寻找连续横向回波。沿 u 分箱使局部堆垛无法
    # 单靠点数形成一整条梁。进入候选梁带之后以高度分布的上升沿及下降沿估边。
    heights = seed+np.arange(-.25, .251, .01)
    depths = np.arange(-.12, .121, .01)
    grid = np.histogramdd((h, y, x), [np.r_[heights-.005, heights[-1]+.005],
                                      np.r_[depths-.005, depths[-1]+.005],
                                      np.linspace(left+.14, right-.14, 25)])[0]
    score = np.clip(uniform_filter(grid, (5, 7, 1))*35, 0, 1).mean(axis=2)
    fraction = float(uniform_filter1d(score, 11, axis=0)[17:34].max())
    e = np.arange(seed-.20, seed+.30, .005)
    z = (e[:-1]+e[1:])/2
    hist = np.histogram2d(h, y, [e, np.arange(-.14, .15, .01)])[0]
    density = uniform_filter(hist, (7, 7))
    j = np.argmax(density[(z >= seed-.025) & (z < seed+.05)].mean(axis=0))
    grad = np.gradient(gaussian_filter1d(density[:, j], 3))
    # 以整排峰下约半个梁高为弱先验，降低货顶和托盘边缘的干扰。
    lower = (z >= seed-.115) & (z <= seed-.005)
    if seed < 1.4:
        lower &= z > .99
    weighted = grad*np.exp(-.5*((z-seed+.06)/.043)**2)
    bottom = z[np.argmax(np.where(lower, weighted, -np.inf))]
    upper = (z >= bottom+.11) & (z <= bottom+.18)
    top = z[np.argmin(np.where(upper, grad, np.inf))]
    surface = y[(abs(y-(-.135+.01*j)) < .065) & (h >= bottom) & (h <= top)]
    return [left, right, float(bottom), float(top)], fraction, surface


def _post_top(x, y, h, post, last):
    # 横梁上方仍可能有一段立柱，取柱中心带最后连续的回波，不延伸至货顶。
    mask = (x > post[0]) & (x < post[1]) & (abs(y-post[2]) < .07)
    counts, edges = np.histogram(h[mask], np.arange(5.50, 8.01, .05))
    gaps = np.flatnonzero((edges[:-1] > last) &
                          (uniform_filter1d(counts.astype(float), 4, origin=-1) < 2))
    return float(edges[gaps[0]]) if len(gaps) else float(last)


def _top(heights, bottom, limit):
    # 由最高梁向上跟踪连续回波。接近 8 m 的回波也可能来自构件，单独保留观测值。
    z = heights[(heights >= bottom) & (heights < limit)]
    bins = np.arange(bottom, limit+.05, .05)
    hits = np.flatnonzero(np.histogram(z, bins)[0] >= 3)
    if not len(hits):
        return None
    end = np.flatnonzero(np.diff(np.r_[0, hits]) >= 5)
    if len(end):
        hits = hits[:end[0]]
    if not len(hits) or hits[-1] < 3:
        return None
    return float(z[z <= bins[hits[-1]+1]].max())


def _plan_tops(bays, upper_beams):
    """顶层开口按同排结构定义，不以当前堆货高度缩短，无货时仍有完整的拍摄面。"""
    if not upper_beams:
        raise ValueError('无可靠的第二至第四梁组合，无法估计顶格上界')
    z2, z3, z4 = np.asarray(upper_beams).T
    pitch = float(np.median(z3-z2))
    # 第二、三梁之间的标准层距较稳定。首层离地、最高梁至下一梁的间距随排而变。
    nominal = np.median(z4) + pitch
    observed = max((b['echo_top'] for b in bays if b['echo_top'] is not None), default=0.)
    top = min(TOP_LIMIT_M, np.ceil(max(nominal, observed)/VOXEL_M)*VOXEL_M)
    for b in bays:
        b.update(top=round(float(top), 2), top_pitch=pitch)


def _weak_note(seed, support):
    return f'约 {seed:.2f} m 处横梁有遮挡，横向回波支持 {support:.0%}，边缘待核'


def confirm_beams(bays, frame, reference, reference_frame, registration):
    """用同一排另一张调平图复核受遮挡的梁，保留本图的量测值及无关提示。

    只在两柱内缘的平面位置、梁上下沿逐一落到一个点云体素内时交叉确认。
    这里不处理缺梁、缺层、车道净空或空域实测缺口。
    """
    if len(bays) != len(reference):
        return
    transform = np.asarray(registration['transform'][:3])
    rotation = rot(registration['yaw_deg'])
    for bay, ref in zip(bays, reference):
        if len(bay['beams']) != len(ref['beams']):
            continue
        for item in bay.get('weak_beams', []):
            index = item['beam']-1
            if any(w['beam'] == index+1 for w in bay.get('corroborated', [])):
                continue
            ratio = ref['beam_support'][index]
            if ratio < .90 or any(w['beam'] == index+1 for w in ref.get('weak_beams', [])):
                continue
            local, peer = bay['beams'][index], ref['beams'][index]
            distances = []
            for u, u_ref in zip(local[:2], peer[:2]):
                xy = transform[:2]+rotation @ reference_frame.xy(u_ref, ref['v'])
                distances.append(float(np.linalg.norm(xy-frame.xy(u, bay['v']))))
            delta_z = np.subtract(peer[2:], local[2:])+transform[2]
            if not (max(distances) <= VOXEL_M and np.all(abs(delta_z) <= VOXEL_M)):
                continue
            weak = _weak_note(item['seed'], bay['beam_support'][index])
            for k in (index, index+1):
                note = bay['notes'][k]
                bay['notes'][k] = note.replace(weak, '').strip('，')
            bay.setdefault('corroborated', []).append(dict(
                beam=index+1, support=ratio, xy_m=distances, z_m=delta_z.tolist()))


def measure(u, v, z, front, sign, umin, umax):
    """从端墙向入口提取结构，返回按入口到端墙排列的逐跨矩形与质量说明。"""
    if sign not in (-1, 1) or umin >= umax:
        raise ValueError('架面方向或范围错误')
    mask = (u > umin-.25) & (u < umax+.25) & (abs(v-front) < .14)
    x, y, h = u[mask], v[mask], z[mask]
    aisle = (abs(v-front+.90*sign) < .45)
    wall_mask = aisle & (u < umin+1) & (u > umin-.50) & (z > .35) & (z < 5.4)
    counts, edges = np.histogram(u[wall_mask], np.arange(umin-.50, umin+1, .01))
    wall = edges[counts.argmax()]+.005 if counts.any() else umin-.50
    posts = _posts(x, y, h, front, umin, umax, wall)
    seeds = _levels(h, y-front)
    ground = aisle & (abs(z) < .15)
    gx, gz = u[ground], z[ground]
    # 只取前排货物。8 m 附近有跨越多跨的连续构件，限制上边界搜索，另作标注。
    near = (u >= umin) & (u <= umax) & (abs(v-front) < .50) & (z > 5.5)
    tx, ty, tz = u[near], v[near], z[near]
    bays, upper_beams = [], []
    for a, b in zip(posts[:-1], posts[1:]):
        left, right = a[1], b[0]
        floor_z = gz[(gx > left) & (gx < right)]
        if not len(floor_z):
            raise ValueError('该跨前方无可用地面回波')
        floor = float(np.median(floor_z))
        inside = (x > left+.14) & (x < right-.14)
        beams, support, faces, weak_beams = [], [], [], []
        heights_by_level = {}
        notes = ['']
        for level, seed in enumerate(seeds, 1):
            box, rate, surface = _beam(x[inside], y[inside]-front, h[inside], left, right, seed)
            if rate < .50 or not len(surface):
                missing = f'约 {seed:.2f} m 处未见贯通横梁，按连续开口估计，需核实'
                notes[-1] = '，'.join(filter(None, [notes[-1], missing]))
                continue
            beams.append(box)
            support.append(round(rate, 3))
            faces.append(float(np.median(surface)+front))
            weak = _weak_note(seed, support[-1]) if rate < .90 else ''
            if weak:
                notes[-1] = '，'.join(filter(None, [notes[-1], weak]))
                weak_beams.append(dict(beam=len(beams), seed=float(seed)))
            else:
                heights_by_level[level] = box[3]
            notes.append(weak)
        if not beams:
            raise ValueError('该跨无可辨的横梁')
        if {2, 3, 4} <= heights_by_level.keys():
            upper_beams.append([heights_by_level[k] for k in (2, 3, 4)])
        face = float(np.median(faces))
        offset = sign*(ty-face)
        heights = tz[(tx > left+.06) & (tx < right-.06) & (offset >= -.285) & (offset <= .34)]
        echo = _top(heights, beams[-1][3], TOP_LIMIT_M)
        bays.append(dict(posts=[[p[0], p[1], floor, beams[-1][3]] for p in (a, b)],
                         beams=beams, floor=floor, echo_top=echo, v=face, weak_beams=weak_beams,
                         notes=notes, post_bands=[a[3], b[3]], beam_support=support))
    # 同一根柱的两个邻跨共享柱底、柱顶，跨内地面仍独立量测。
    for i, post in enumerate(posts):
        adjacent = bays[max(0, i-1):i+1]
        last = max(b['beams'][-1][3] for b in adjacent)
        top = _post_top(x, y, h, post, last)
        rect = [post[0], post[1], min(b['floor'] for b in adjacent), top]
        if i:
            bays[i-1]['posts'][1] = rect
        if i < len(bays):
            bays[i]['posts'][0] = rect
    _plan_tops(bays, upper_beams)
    return list(reversed(bays))
