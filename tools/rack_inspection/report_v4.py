"""双廊 V4 独立导出。保留既有航点表的坐标字段，增加行号、实测架面与车机架距。"""
import base64
import hashlib
import io
import json
from pathlib import Path

import numpy as np

from .report import cloud, write


def csvs(out, data, checks):
    pts, slots, links, excluded = [], [], [], []
    for face in data['faces']:
        face_id = face['id']
        for p in face['points']:
            a, b, c, d = p['box']
            pts.append(dict(p, map_id=data['map_id'], face=face_id, a=a, b=b, c=c, d=d,
                            row_text=f"{p['row']:02}"))
        for s in face['slots']:
            a, b, c, d = s['box']
            slots.append(dict(s, face=face_id, a=a, b=b, c=c, d=d, layer='顶层' if s['is_top'] else '中层',
                              status='未覆盖' if s['coverage'] == 0 else
                              '局部缺口' if s['coverage_missing_m2'] else '完整覆盖'))
        links.extend(dict(link, face=face_id, step=i) for i, link in enumerate(face['transfers'], 1))
        for s in face['excluded'] + face['omitted']:
            a, b, c, d = s['box']
            excluded.append(dict(id=s['id'], a=a, b=b, c=c, d=d, reason=(
                'B10 灰色开口，排除 02–04 行' if s in face['excluded'] else '底层不计入覆盖统计')))

    columns = dict(map_id='地图', face='架面', order='架面顺序', station='车站', id='航点', slot='库位',
                   bay='跨号', row_text='固定行', x='map_X_m', y='map_Y_m', z='map_Z_m', yaw_deg='yaw_deg',
                   car_x='车map_X_m', car_y='车map_Y_m', car_yaw_deg='车yaw_deg', u='光轴u_m', h='光轴Z_m',
                   lens_v='光心v_m', distance='光心架距_m', car_distance='车机控制点架距_m',
                   car_u='车机u_m', car_v='车机v_m', front_v='前架面v_m',
                   a='画幅u_min_m', b='画幅u_max_m', c='画幅Z_min_m', d='画幅Z_max_m',
                   post_gap='柱边距_m', beam_gap='梁边距_m', axis_hit='光轴落点',
                   ground='局部地面map_Z_m', agl='控制点离地_m')
    write(out, '航点坐标.csv', pts, columns)
    write(out, '光轴落梁柱.csv', (p for p in pts if p['axis_hit'] in ('横梁', '立柱')), columns)
    write(out, '跨廊参考点.csv', data['transit'], dict(
        id='过渡点', station='对齐车站', x='map_X_m', y='map_Y_m', z='map_Z_m', yaw_deg='yaw_deg',
        car_x='车map_X_m', car_y='车map_Y_m', car_yaw_deg='车yaw_deg', u='沿架u_m', v='横向v_m'))
    write(out, '换站明细.csv', links, dict(face='架面', step='换站顺序', start='出发车站', end='到达车站',
          leave='离站点', enter='进站点', z_from='离站控制点map_Z_m', z_to='进站控制点map_Z_m'))
    write(out, '库位明细.csv', slots, dict(
        face='架面', id='库位', bay='跨号', layer='所在层', status='正面覆盖', a='u_min_m', b='u_max_m',
        c='Z_min_m', d='Z_max_m', v='前架面v_m', area='开口面积_m2', coverage='覆盖率_pct',
        coverage_missing_m2='盲区_m2', overlap_m2='重叠_m2', grid_n='厘米网格点数', grid_missing='未覆盖网格点数',
        samples='前排回波', seen='投影命中', blocked='梁柱遮挡候选', outside='实际深度超画幅'))
    write(out, '盲区明细.csv', checks['gaps'], dict(
        slot='库位', u_min='u_min_m', u_max='u_max_m', z_min='Z_min_m', z_max='Z_max_m', area='缺口面积_m2'))
    write(out, '未入镜回波.csv', checks['misses'], dict(slot='库位', u='u_m', v='v_m', z='Z_m', reason='原因'))
    write(out, '排除区域.csv', excluded, dict(
        id='库位', a='u_min_m', b='u_max_m', c='Z_min_m', d='Z_max_m', reason='原因'))


def render(out, source):
    from .figures_v4 import generate
    data = json.loads((out/'data.json').read_bytes())
    if data['version'] != 4 or data['source_sha256'] != hashlib.sha256((source/'data.json').read_bytes()).hexdigest():
        raise ValueError('校验失败，请使用制作 V4 的对应双廊 V3 实测数据')
    csvs(out, data, json.loads((out/'checks.json').read_bytes()))
    clouds = []
    for face in data['faces']:
        with np.load(source/(face['id']+'.npz')) as sample:
            image = cloud(face, sample)
        clouds.append(image)
        buf = io.BytesIO()
        image.save(buf, format='PNG')
        face['cloud'] = 'data:image/png;base64,' + base64.b64encode(buf.getvalue()).decode('ascii')
    template = Path(__file__).with_name('viewer_v4.html').read_text(encoding='utf-8')
    payload = json.dumps(data, ensure_ascii=False, separators=(',', ':'), allow_nan=False).replace('<', r'\u003c')
    (out/'巡检覆盖.html').write_text(template.replace('__INSPECTION_DATA__', payload), encoding='utf-8')
    generate(out, data, clouds)
