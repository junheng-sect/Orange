"""双走廊固定七行图纸。沿架 u 向入口增大，三张图的入口均在左侧。"""
from collections import defaultdict

import numpy as np
from PIL import Image, ImageColor, ImageDraw

from .coverage import counts
from .report import BASE, BLUE, BORDER, FOG, INK, MEAS, font


WIDTH = 4080
ALERT = '#C13B19'
LENS = '#007D78'
GAP = '#FFC3B8'
SINGLE = '#ADE4E0'
MULTIPLE = '#39A7A0'
EXCLUDED = '#DEE6EC'
K_POINT = '#7B4DAB'


def _blocked(point):
    return point['axis_hit'] in ('横梁', '立柱')


def _stations(face):
    # 每站各行共用车机平面位置和光心平面位置。
    return list({p['station']: p for p in face['points']}.values())


def _sheet(data, height, title, subtitle, keys):
    image = Image.new('RGB', (WIDTH, height), BASE)
    draw = ImageDraw.Draw(image)

    def text(x, y, s, size=30, color=INK, bold=False, anchor='lm'):
        draw.text((x, y), str(s), fill=color, font=font(size, bold), anchor=anchor)

    draw.rectangle((0, 0, WIDTH, 155), fill=INK)
    draw.rounded_rectangle((90, 36, 219, 119), 13, fill='#6CE1CE')
    text(155, 75, 'V4', 46, INK, True, 'mm')
    text(257, 75, '双走廊   /   '+title, 56, 'white', True)
    text(WIDTH-90, 77, data['map_id']+'   ·   '+data['sha256'][:12], 30, '#C9DAE6', False, 'rm')
    text(90, 222, subtitle, 31, INK)
    x = WIDTH-90
    for color, label in reversed(keys):
        text(x, 222, label, 29, INK, False, 'rm')
        x -= draw.textlength(label, font=font(29))+52
        draw.rounded_rectangle((x, 206, x+34, 240), 6, fill=color)
        x -= 62
    return image, draw, text


def _paint_slots(image, face, rectangle):
    """按净开口裁切同跨全部画幅。光轴落梁的画幅仍可能覆盖梁上下两格。"""
    frames = defaultdict(list)
    for p in face['points']:
        frames[p['bay']].append(p['box'])
    colors = np.array([ImageColor.getrgb(c) for c in (GAP, SINGLE, MULTIPLE)], dtype=np.uint8)
    for s in face['slots']:
        a, b, c, d = s['box']
        left, top, right, bottom = rectangle(s['box'])
        w, h = right-left, bottom-top
        u = b-(np.arange(w)+.5)*(b-a)/w
        z = d-(np.arange(h)+.5)*(d-c)/h
        overlap = counts(u, z, frames[s['bay']])
        image.paste(Image.fromarray(colors[np.minimum(overlap, 2)]), (left, top))


def _elevation(out, data, clouds, coverage):
    faces = data['faces']
    summary = data['summary']
    if coverage:
        title = '设计画幅与重叠'
        subtitle = (f"净开口覆盖 {summary['all']['percent']:.2f}%   ·   "
                    f"中层 {summary['middle']['percent']:.2f}%   ·   顶层 {summary['top']['percent']:.2f}%"
                    "   ·   底格和 D1L 的 B10 下方开口不计入面积")
        keys = [(SINGLE, '单张覆盖'), (MULTIPLE, '多张重叠'), (GAP, '未覆盖'),
                ('#37758B', '画幅边线'), (ALERT, '光轴落梁柱'), (EXCLUDED, '排除区')]
    else:
        title = '航点与梁柱'
        subtitle = (f"{summary['points']} 个航点中有 {summary['axis_hits']} 个光轴落在梁柱上。"
                    "按架面和数字查点，跨号从入口起算。")
        keys = [(BLUE, '光轴落点'), (ALERT, '光轴落梁柱'), (MEAS, '实测梁柱'),
                ('#A4BDCE', '点云切片'), (EXCLUDED, '排除区')]
    pitch = 1260
    image, draw, text = _sheet(data, 365+pitch*len(faces), title, subtitle, keys)
    for index, face in enumerate(faces):
        y0 = 286+pitch*index
        draw.rounded_rectangle((58, y0, WIDTH-58, y0+pitch-34), 25, 'white', BORDER, 2)
        draw.rounded_rectangle((98, y0+23, 231, y0+92), 12, INK)
        text(165, y0+56, face['id'], 35, 'white', True, 'mm')
        text(263, y0+55, face['title'], 38, INK, True)
        pts = face['points']
        n = face['summary']['axis_hits']
        if coverage:
            stats = face['summary']['all']
            detail = f"覆盖率 {stats['percent']:.2f}%      未覆盖 {stats['missing_m2']:.2f} m²"
        else:
            detail = f'{len(face["bays"])} 跨      {len(_stations(face))} 站      {len(pts)} 点'
        text(WIDTH-455, y0+57, detail, 32, INK, False, 'rm')
        text(WIDTH-110, y0+57, f'光轴落梁柱  {n} 点', 32, ALERT, True, 'rm')
        a, b, c, d = face['extent']
        w, h, ox, oy = WIDTH-316, 989, 176, y0+166

        def x(u):
            return ox+round((b-u)*w/(b-a))

        def y(z):
            return oy+round((d-z)*h/(d-c))

        def rect(box):
            lo, hi, bottom, top = box
            return x(hi), y(top), x(lo), y(bottom)

        if coverage:
            draw.rectangle((ox, oy, ox+w, oy+h), fill=BASE)
            _paint_slots(image, face, rect)
        else:
            img = clouds[index].convert('RGB').resize((w, h), Image.Resampling.LANCZOS)
            image.paste(img, (ox, oy))
        for k in range(int(np.ceil(c)), int(np.floor(d))+1):
            text(ox-22, y(k), k, 23, FOG, False, 'rm')
            if not coverage:
                for xx in range(ox, ox+w, 24):
                    draw.line((xx, y(k), xx+4, y(k)), '#A2B9C8')
        text(ox-15, oy-38, 'Z / m', 22, FOG, False, 'rm')
        text(ox+4, oy-38, '入口', 24, LENS, True)
        text(ox+w-4, oy-38, '端墙', 24, LENS, True, 'rm')
        for i, bay in enumerate(face['bays'], 1):
            center = (bay['posts'][0][1]+bay['posts'][1][0])/2
            text(x(center), oy-38, f'B{i:02}', 27, MEAS, True, 'mm')
        if coverage:
            for p in pts:
                draw.rectangle(rect(p['box']), outline='#37758B', width=1)
            for box in face['gaps']['all']:
                draw.rectangle(rect(box), outline='#E27764', width=2)
        for box in face['posts']+face['beams']:
            draw.rectangle(rect(box), fill=MEAS)
        for item in face['excluded']:
            l, t, r, q = rect(item['box'])
            draw.rectangle((l, t, r, q), fill=EXCLUDED, outline=FOG, width=2)
            text((l+r)/2, (t+q)/2, '开口排除', 26, FOG, True, 'mm')
        for p in pts:
            px, py = x(p['u']), y(p['h'])
            color = ALERT if _blocked(p) else BLUE
            if coverage:
                radius = 11 if _blocked(p) else 6
                draw.ellipse((px-radius, py-radius, px+radius, py+radius), color, 'white', 2)
            else:
                draw.rounded_rectangle((px-28, py-18, px+28, py+18), 10, color, 'white', 2)
                text(px, py-1, p['order'], 21, 'white', True, 'mm')
        for k in range(int(np.ceil(a)), int(np.floor(b))+1):
            text(x(k), oy+h+30, k, 22, FOG, False, 'mm')
        text(ox-12, oy+h+30, 'u / m', 22, FOG, False, 'rm')
    note = ('粉色表示架面几何漏拍区。各开口按同跨所有画幅的并集统计，光轴落梁柱的点也参与计算。实际遮挡和识读效果需实拍核对。'
            if coverage else '纵轴为联合 map 光轴高度，横轴沿货架朝入口递增。站内各行车机共用 XY。橙红色编号保留原位，表示光轴中心与梁柱重合。')
    text(93, image.height-56, note, 28, FOG)
    image.save(out/(title+'.png'))


def _symbol(draw, x, y, color, r):
    draw.ellipse((x-r, y-r, x+r, y+r), color, 'white', 2)


def _dimension(draw, text, x1, x2, y, label, color):
    draw.line((x1, y, x2, y), color, 3)
    for x, sign in ((x1, 1), (x2, -1)):
        draw.polygon([(x, y), (x+sign*16, y-7), (x+sign*16, y+7)], fill=color)
    text((x1+x2)/2, y-36, label, 29, color, True, 'mm')


def _plan_view(out, data):
    faces = data['faces']
    n = sum(len(_stations(f)) for f in faces)
    keys = [(MEAS, '实测架面'), (BLUE, '车机共用 XY'), (LENS, '光心'), (K_POINT, '跨廊参考点')]
    image, draw, text = _sheet(data, 2220, '俯视图',
                               f'{n} 个车站   ·   入口在左，端墙在右   ·   每条细线表示镜头朝向', keys)
    draw.rounded_rectangle((58, 285, WIDTH-58, 1595), 26, 'white', BORDER, 2)
    # u、v 同比例；各跨按实测前架面画，不补画未测量的货架进深。
    def x(u):
        return round(3110-107*u)

    def y(v):
        return round(623+107*v)

    text(105, 352, '入口   /   K 通道', 34, INK, True)
    text(WIDTH-104, 352, '端墙', 34, INK, True, 'rm')
    for face in faces:
        side = -1 if face['id'].endswith('L') else 1
        bays = face['bays']
        py = y(np.median([b['v'] for b in bays]))
        text(108, py+side*36, face['id'], 40, INK, True)
        for i, bay in enumerate(bays, 1):
            a, b = bay['posts']
            ly = y(bay['v'])
            left, right = x(b[1]), x(a[0])
            draw.line((left, ly, right, ly), MEAS, 7)
            for u in (a[0], b[1]):
                draw.rectangle((x(u)-5, ly-10, x(u)+5, ly+10), fill=MEAS)
            text((left+right)/2, ly+side*34, f'B{i:02}', 24, FOG, True, 'mm')
        points = sorted(_stations(face), key=lambda p: -p['car_u'])
        lane = [(x(p['car_u']), y(p['car_v'])) for p in points]
        draw.line(lane, '#AEC9E8', 4)
        for p, (cx, cy) in zip(points, lane):
            lx, ly = x(p['u']), y(p['lens_v'])
            fy = y(bays[p['bay']-1]['v'])
            draw.line((cx, cy, lx, ly, lx, fy), LENS, 3)
            draw.polygon([(lx, fy), (lx-6, fy-side*12), (lx+6, fy-side*12)], fill=LENS)
            _symbol(draw, lx, ly, LENS, 8)
            _symbol(draw, cx, cy, BLUE, 12)
            text(cx, cy-side*24, p['station'].split('-')[-1], 16, FOG, False, 'mm')
    for k in data['transit']:
        px, py = x(k['u']), y(k['v'])
        draw.polygon([(px, py-17), (px+17, py), (px, py+17), (px-17, py)], K_POINT)
        text(px-34, py, k['id'], 30, K_POINT, True, 'rm')
    for u in range(-6, 25, 2):
        text(x(u), 1535, u, 23, FOG, False, 'mm')
        draw.line((x(u), 1492, x(u), 1508), BORDER, 3)
    text(108, 1535, 'u / m', 25, FOG)
    draw.line((x(24), 1492, x(-6), 1492), BORDER, 2)

    draw.rounded_rectangle((58, 1640, WIDTH-58, 2160), 26, 'white', BORDER, 2)
    text(108, 1704, '架面法向距离', 38, INK, True)
    text(426, 1704, '沿光轴方向投影', 27, FOG)
    # 镜头沿机头向前 0.196 m。下方尺寸为法向分量，不是光心与控制点的空间距离。
    wall, control = 245, 2075
    lens = round(wall+(control-wall)/1.196)
    for px, color in ((wall, MEAS), (lens, LENS), (control, BLUE)):
        draw.line((px, 1765, px, 2108), color, 2)
    draw.rectangle((wall-10, 1870, wall+10, 1960), MEAS)
    draw.line((wall, 1915, control, 1915), LENS, 4)
    _symbol(draw, lens, 1915, LENS, 15)
    _symbol(draw, control, 1915, BLUE, 19)
    _dimension(draw, text, wall, lens, 1829, '1.00 m', LENS)
    _dimension(draw, text, lens, control, 1829, '0.196 m', MEAS)
    _dimension(draw, text, wall, control, 2094, '1.196 m', BLUE)
    for px, label, color in ((wall, '架面', MEAS), (lens, '光心', LENS), (control, '车机控制点', BLUE)):
        text(px+24, 1975, label, 28, color, True)
    text(2490, 1704, '读图说明', 38, INK, True)
    text(2490, 1796, '同列各行共用 XY。D1L 的 B10 只保留 05–08 行。', 31)
    text(2490, 1866, '车站按各跨实测架面定位，浅蓝线连接同排车站。', 31)
    text(2490, 1936, '架面上的 B 表示跨号，车站旁的 C 表示跨内列号。', 31)
    text(2490, 2038, 'K-A、K-B 为跨廊参考点，联合 map 高度 1.20 m。', 32, K_POINT, True)
    text(2490, 2104, '图中只标注站位，实际转场路径由任务单独编排。', 29, FOG)
    image.save(out/'俯视图.png')


def generate(out, data, clouds):
    """从同一份 V4 数据生成检查图，不依赖显示窗口或 ROS。"""
    _elevation(out, data, clouds, False)
    _elevation(out, data, clouds, True)
    _plan_view(out, data)
