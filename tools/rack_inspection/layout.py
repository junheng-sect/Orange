"""按每跨净宽共享列，按梁间净高分行。旧方案为同图复原或等间距外推。"""
import math

import numpy as np

from .optics import ROOT, config, rot


# 本次库位设计尺寸，单位 m。顶层是联合 map 光轴 Z，底层是控制点离当地地面高度。
TOP_Z = {'S1L': (6.35, 7.13), 'D1L': (6.35, 7.13),
         'S1R': (6.75, 7.53), 'D1R': (6.75, 7.53),
         'D2L': (6.75, 7.53), 'D2R': (6.75, 7.53)}
BOTTOM_AGL = .75


def divide(a, b, before, after, overlap=.20):
    """最少画面数，等距对称布点。短格不把首末光轴推到边界。"""
    width = b-a
    span = before + after
    if width <= 0 or not 0 <= overlap < 1 or min(before, after) <= 0:
        raise ValueError('无效库位或投影尺寸')
    step = span*(1-overlap)
    n = 1 + max(0, math.ceil((width - span)/step - 1e-12))
    # 对称的是画幅，保留主点不在图像几何中心产生的偏移。
    mid = (a+b+before-after)/2
    if n == 1:
        return np.array([np.clip(mid, a+width/4, b-width/4)])
    step = min(step, width/n)
    return mid + (np.arange(n)-(n-1)/2)*step


def openings(bays, face):
    result = []
    for i, bay in enumerate(bays, 1):
        (lo, hi) = bay['posts']
        bottom = [bay['floor']] + [b[3] for b in bay['beams']]
        top = [b[2] for b in bay['beams']] + [bay['top']]
        if len(bay['notes']) != len(bottom):
            raise ValueError('层数与测量记录不符')
        for k, (a, b, note) in enumerate(zip(bottom, top, bay['notes']), 1):
            if not (lo[1] < hi[0] and b > a):
                raise ValueError(f'{face} 第{i}跨第{k}层边界交叉')
            result.append(dict(id=f'{face}-B{i:02}-L{k:02}', bay=i, level=k,
                               box=[lo[1], hi[0], a, b], v=bay['v'], reason=note))
    return result


def inspection_area(bays, face):
    """两图第一廊共用同一处无底梁大开口。保留原层号，独立记录剔除的实测范围。"""
    slots = openings(bays, face)
    if face not in ('S1L', 'D1L'):
        return slots, []
    excluded = [s for s in slots if s['bay'] == 10 and s['level'] == 1]
    if len(excluded) != 1 or len(bays[9]['beams']) != 3 or '未见贯通横梁' not in excluded[0]['reason']:
        raise ValueError('截图对应的 B10 下方开口与本次测量不一致，请重新定位')
    excluded[0]['reason'] = '按指定区域排除，不设拍摄点，不计入巡检面积'
    return [s for s in slots if s not in excluded], excluded


def centres(camera, frame, face, sign, bays, slots):
    """以同排稳健架面建立直线车道，飞机逐跨补偿架面前后变化。"""
    points = []
    car_v = np.median([b['v'] for b in bays]) - sign*1.78
    by_station = {}
    left, right = (camera.left, camera.right) if sign > 0 else (camera.right, camera.left)
    for slot in slots:
        a, b, c, d = slot['box']
        bay = bays[slot['bay']-1]
        cols = divide(a, b, left, right)
        bottom = slot['level'] == 1
        # B10 缺少低梁，不能按固定的层号选顶格。
        top = slot['level'] == len(bay['beams']) + 1
        if bottom:
            rows = [bay['floor'] + BOTTOM_AGL + camera.lever[2]]
        elif top:
            rows = TOP_Z[face]
        else:
            rows = divide(c, d, camera.down, camera.up)
        slot.update(cols=len(cols), rows=len(rows))
        for j, u in enumerate(cols, 1):
            st = f"{face}-B{slot['bay']:02}-C{j:02}"
            key = (-slot['bay'], j)
            for k, h in enumerate(rows, 1):
                if not a < u < b or not c < h < d:
                    raise ValueError(f"{slot['id']} 光轴超出开口，请检查梁柱或设计行高")
                # 最外两行分别包住下沿和上沿。中间接缝用画幅并集再独立复核。
                distance = max(1., (h-c)/camera.down if k == 1 else 0.,
                               (d-h)/camera.up if k == len(rows) else 0.)
                distance = math.ceil(100*distance)/100
                pose = camera.pose(frame, sign, u, h, bay['v'], distance, car_v)
                if st in ('S1L-B12-C01', 'D1L-B12-C01', 'S1R-B11-C01', 'D1R-B11-C01'):
                    # 沿用原端墙车站的前移量，不改变机位和光轴。
                    pose['car_x'], pose['car_y'] = frame.xy(u+sign*camera.lever[1]+.17, car_v)
                by_station.setdefault(key, []).append(dict(
                    id=f"{slot['id']}-C{j:02}-R{k:02}", station=st, slot=slot['id'],
                    status='design', ground=bay['floor'], agl=pose['z']-bay['floor'],
                    is_top=top, is_bottom=bottom, **pose))
    for idx, key in enumerate(sorted(by_station)):
        group = station_order(by_station[key], descending=idx%2)
        for p in group:
            p['order'] = len(points)+1
            points.append(p)
    return points


def station_order(points, descending):
    """中层进出，底格和顶格都留在站内。相邻列反向，保持蛇形。"""
    ordered = sorted(points, key=lambda p: p['h'])
    middle = [p for p in ordered if not (p['is_bottom'] or p['is_top'])]
    if len(middle) < 2:
        raise ValueError(f"{ordered[0]['station']} 缺少两个中层进出点")
    first, last = middle[0], middle[-1]
    group = [first, *(p for p in ordered if p is not first and p is not last), last]
    return group[::-1] if descending else group


def transfers(points):
    """每个架面独立列出换站两端，不生成飞行指令或额外拍照点。"""
    links = []
    for a, b in zip(points, points[1:]):
        if a['station'] == b['station']:
            continue
        if any(p['is_bottom'] or p['is_top'] for p in (a,b)):
            raise ValueError(f"{a['station']} 至 {b['station']} 换站端点必须在中层")
        links.append(dict(start=a['station'], end=b['station'], leave=a['id'], enter=b['id'],
                          z_from=a['z'], z_to=b['z']))
    return links


def baseline(camera, frame, face, sign, bays, slots, single_frame, transform):
    """将当前 MN 02 行和间距向上下外推。双图首廊按原配准迁移，次廊无历史，从首柱排布。"""
    directory = ROOT/'config/routes/mn_follow/level'
    right = config(directory/'four_stations.yaml')
    cfg = right if sign > 0 else config(directory/'four_left.yaml')
    step, dz = right['spacing_m'], cfg['row_spacing_m']
    center = single_frame.xy(right['s29_u_m']-cfg['s29_u_m'],
                             right['control_v_m']-cfg['control_v_m'])
    z02 = cfg['row02_uav_map_z_m'] + single_frame.tf['z']
    axis_yaw = single_frame.yaw
    if transform is not None:
        center = np.array(transform['transform'][:2])+rot(transform['yaw_deg'])@center
        z02 += transform['transform'][2]
        axis_yaw += transform['yaw_deg']
    u0, cv = frame.uv(*center)
    slope = math.radians(axis_yaw-frame.yaw)
    if face.startswith('D2'):
        u0 = bays[0]['posts'][1][1] - step*28.5
        cv = np.median([b['v'] for b in bays]) - sign*(1.+camera.lever[0])
        slope = 0.
    side = face[-1]
    points = []
    for col in range(30, 0, -1):
        offset = (29-col)*step
        u = u0 + math.cos(slope)*offset - sign*camera.lever[1]
        v = cv + offset*math.sin(slope)
        bay = min(bays, key=lambda b: max(b['posts'][0][0]-u, 0, u-b['posts'][1][1]))
        distance = sign*(bay['v']-v)-camera.lever[0]
        for q in range(10):
            row = q+1 if col%2 == 0 else 10-q
            h = z02 + dz*(row-2) + camera.lever[2]
            slot = next((s['id'] for s in slots if s['box'][0]<u<s['box'][1] and
                         s['box'][2]<h<s['box'][3]), '')
            pose = camera.pose(frame, sign, u, h, bay['v'], distance, v)
            points.append(dict(id=f'{side}{col:02}-{row:02}', station=f'{side}{col:02}',
                               slot=slot, status='old', order=len(points)+1,
                               reason='固定间距对照，含外推行列', **pose))
    return points


def clearances(points, posts, beams):
    def distance(box):
        a, b, c, d = box
        return math.hypot(max(a-u, 0, u-b), max(c-h, 0, h-d))
    for p in points:
        u, h = p['u'], p['h']
        p['post_gap'] = min(map(distance, posts))
        p['beam_gap'] = min(map(distance, beams))


def fit_depth(camera, frame, sign, slots, points, sample):
    """外伸回波会缩小画幅。保持车站与光轴落点，只为需补边的格内视角加最小后移量。

    从每个外伸点到画面四条边反推所需深度，选择需额外后退最少的一张。
    近地开口也按真实深度补足下边缘。
    """
    u, v, z = sample
    for s in slots:
        a,b,c,d = s['box']
        off = sign*(v-s['v'])
        use = (u>a)&(u<b)&(z>c)&(z<d)&(off>=-.285)&(off<0)
        group = [p for p in points if p['slot']==s['id']]
        if not group:
            raise ValueError(f"{s['id']} 缺少设计点")
        def key(p):
            return p['station'] if p.get('is_top') else (p['u'], p['h'])
        distances = {}
        required = []
        for p in group:
            dx, dh = sign*(u[use]-p['u']), z[use]-p['h']
            depth = np.maximum.reduce((dx/camera.right, -dx/camera.left,
                                       dh/camera.up, -dh/camera.down))
            required.append(depth-off[use])
        required = np.array(required)
        owner = required.argmin(axis=0)
        for i, p in enumerate(group):
            need = float(np.max(required[i,owner==i], initial=1.))
            distances[key(p)] = max(distances.get(key(p), 0.), p['distance'], math.ceil(need*100)/100)
        # 空顶格没有回波也要合并两行架距。只改变架面法向距离，车姿及光轴均不变。
        for p in group:
            distance = distances[key(p)]
            if distance <= p['distance']:
                continue
            _, car_v = frame.uv(p['car_x'],p['car_y'])
            adjusted = camera.pose(frame, sign, p['u'], p['h'], s['v'], distance, car_v)
            for name in ('car_x','car_y','car_yaw_deg'):
                adjusted[name] = p[name]
            p.update(adjusted)
