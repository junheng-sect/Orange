"""逐格矩形并集、独立厘米网格及前排回波深度校验。"""
import math
import numpy as np


def area(b):
    return (b[1]-b[0])*(b[3]-b[2])


def union(box, boxes):
    """精确分割矩形，返回覆盖面积、重复覆盖面积及不重叠的缺口。"""
    a, b, c, d = box
    xs = np.unique(np.clip([a, b]+[v for r in boxes for v in r[:2]], a, b))
    ys = np.unique(np.clip([c, d]+[v for r in boxes for v in r[2:]], c, d))
    x = (xs[:-1]+xs[1:])/2
    y = (ys[:-1]+ys[1:])/2
    n = counts(x, y, boxes)
    weights = np.outer(np.diff(ys), np.diff(xs))
    # 先按行合并，再沿竖直方向合并相同的空白段。
    holes, active = [], {}
    for j, row in enumerate(n):
        edges = np.flatnonzero(np.diff(np.r_[False, row == 0, False]))
        spans = list(zip(edges[::2], edges[1::2]))
        for k in set(active) - set(spans):
            holes.append(active.pop(k))
        for l, r in spans:
            if (l, r) in active:
                active[l, r][3] = ys[j+1]
            else:
                active[l, r] = [xs[l], xs[r], ys[j], ys[j+1]]
    holes.extend(active.values())
    return weights[n>0].sum(), weights[n>1].sum(), [r for r in holes if area(r)>1e-12]


def counts(x, y, boxes):
    count = np.zeros((len(y), len(x)), np.int16)
    for l, r, b, t in boxes:
        count += np.outer((y >= b) & (y <= t), (x >= l) & (x <= r))
    return count


def gridcheck(slot, camera, sign, points, holes):
    """四角、四边和内部间隔均不超过 1 cm。用光轴与内参独立反投，不按画幅框计数。"""
    a, b, c, d = slot['box']
    x = np.linspace(a, b, math.ceil((b-a)*100)+1)
    y = np.linspace(c, d, math.ceil((d-c)*100)+1)
    mask = np.zeros((len(y), len(x)), bool)
    for p in points:
        depth = sign*(slot['v']-p['lens_v'])
        ix = sign*(x-p['u'])/depth
        iy = (p['h']-y)/depth
        mask |= np.outer((iy >= -camera.up-1e-12) & (iy <= camera.down+1e-12),
                         (ix >= -camera.left-1e-12) & (ix <= camera.right+1e-12))
    # 覆盖画幅是闭集，缺口与画幅共用边上不重复计作漏拍。
    may_gap = counts(x, y, holes) > 0
    definitely_gap = counts(x, y, [[l+1e-10,r-1e-10,b0+1e-10,t-1e-10]
                                  for l,r,b0,t in holes]) > 0
    if np.any(~mask & ~may_gap) or np.any(mask & definitely_gap):
        raise ValueError(f"{slot['id']} 解析画幅与厘米网格不匹配")
    return int(mask.size), int((~mask).sum())


def views(points, slot, camera, sign):
    a, b, c, d = slot['box']
    for p in points:
        depth = sign*(slot['v']-p['lens_v'])
        if depth <= 0:
            continue
        l, r, bottom, top = camera.footprint(p['u'], p['h'], sign, depth)
        if r > a and l < b and top > c and bottom < d:
            yield p, [l, r, bottom, top]


def returns(samples, slot, camera, sign, points):
    """回波投影到原图，架面后方的回波需穿过本格净开口。"""
    u, v, z = samples
    a, b, c, d = slot['box']
    off = sign * (v-slot['v'])
    hit = np.zeros(u.size, bool)
    geometric = hit.copy()
    for p in points:
        depth = sign*(v-p['lens_v'])
        safe = np.where(depth > 0, depth, 1.)
        dx, dz = (u-p['u'])/safe, (z-p['h'])/safe
        seen = (depth > 0) & camera.valid(sign*dx, -dz)
        geometric |= seen
        uq, hq = u-off*dx, z-off*dz
        hit |= seen & ((off <= 0) | ((uq > a) & (uq < b) & (hq > c) & (hq < d)))
    return hit, geometric


def evaluate(face, data, sign, camera, *, partial_slots=()):
    """只把本格自主拍摄计入新设计，确保单格可以独立使用。"""
    u, v, z = data
    misses = []
    face['gaps'] = {k:[] for k in ('all', 'old')}
    gaps = []
    for s in face['slots']:
        local = [p for p in face['points'] if p['slot']==s['id']]
        a, b, c, d = s['box']
        s['area'] = area(s['box'])
        # 沿用 1219 前排回波带；不把机架外壳、后排或货顶当作开口面积。
        off = sign*(v-s['v'])
        use = (u>a)&(u<b)&(z>c)&(z<d)&(off>=-.285)&(off<=.34)
        sample = u[use], v[use], z[use]
        s['samples'] = int(use.sum())
        for mode, key, pp in [('all','coverage',local),
                              ('old','baseline',face['old'])]:
            selected = list(views(pp, s, camera, sign))
            points = [p for p, _ in selected]
            covered, repeated, holes = union(s['box'], [b0 for _, b0 in selected])
            s[key] = min(100., 100.*covered/s['area']) if holes else 100.
            s[key+'_overlap'] = 100.*repeated/s['area']
            s[key+'_missing_m2'] = sum(map(area, holes))
            face['gaps'][mode].extend(holes)
            n, missed = gridcheck(s, camera, sign, points, holes)
            s['grid_n'], s[key+'_grid_missing'] = n, missed
            if mode == 'all' and (holes or missed) and s['id'] not in partial_slots:
                raise ValueError(f"{s['id']} 净开口存在未规划的漏拍区")
            for l, r, bottom, top in holes:
                why = '原固定矩阵边缘或接缝' if mode == 'old' else '开口与画幅边界'
                gaps.append(dict(slot=s['id'], mode=mode, u_min=l, u_max=r, z_min=bottom, z_max=top,
                                 width_m=r-l, height_m=top-bottom, area_m2=(r-l)*(top-bottom), reason=why))
            # 外伸物品实际入镜范围会变化，检查周围其他画面能否补足。
            pool = face['old'] if mode == 'old' else pp
            pool = [p for p in pool if a-1.4<p['u']<b+1.4 and c-1.2<p['h']<d+1.2]
            seen, proj = returns(sample, s, camera, sign, pool)
            s[key+'_out'] = int((~proj).sum())
            s[key+'_blocked'] = int((proj & ~seen).sum())
            s[key+'_seen'] = int(seen.sum())
            if mode == 'all':
                su, sv, sz = sample
                for j in np.flatnonzero(~seen):
                    misses.append(dict(slot=s['id'],u=su[j],v=sv[j],z=sz[j],
                                       depth_offset_m=sign*(sv[j]-s['v']),
                                       reason='梁柱遮挡候选' if proj[j] else '实际深度投影超画幅'))
    face['misses'] = [[pt['u'],pt['z']] for pt in misses]
    return gaps, misses
