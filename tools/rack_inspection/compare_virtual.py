"""按同一站序、历史姿态及配准对照两种静态先验。"""
import argparse
import csv
import json
import time
import xml.etree.ElementTree as ET

import numpy as np
from itertools import groupby
from pathlib import Path

from .build_virtual_walls import SURVEYS
from .verify_routes_v4 import check_route, routes, pc


def clearance_report(faces, site, out):
    """按实测坐标到已外扩架面计算。EGO 半径与机体包络独立使用。"""
    from map_manager.virtual_walls import load
    from .optics import config
    root = pc.plan.ROOT
    model = load(pc.plan.resources(site,'aisle-virtual')[1]['planning']['virtual_walls'],site)
    boxes = {b['id']:b for b in model.data['boxes']}
    half = config(root/'tools/uav/uav.yaml')['body_half_extent']
    body = np.linalg.norm(half[:2])
    radius = float(ET.parse(root/'tools/uav/uav.launch').find("arg[@name='radius']").get('default'))
    with (out/(site.site_id+'.clearance.csv')).open('w',encoding='utf-8-sig',newline='') as f:
        writer = csv.writer(f)
        writer.writerow(['航点','架体','控制点距虚拟架面_m','机体旋转包络余量_m','EGO轴对齐名义余量_m'])
        for face,groups in faces.items():
            b = boxes.get(face) or boxes['D1R_D2L']
            for group in groups:
                for p in group:
                    v = model.uvz([p['x'],p['y'],p['z']])[1]
                    distance = v-b['hi'][1] if face.endswith('L') else b['lo'][1]-v
                    writer.writerow([p['id'],b['id'],distance,distance-body,distance-radius])


def compare(name, maps, design, history, registration, out):
    aisle, version, _ = SURVEYS[name]
    data = json.loads((design/version/aisle/'data.json').read_text())
    base = pc.plan.load_site(name, validate_routes=False, allow_unbound=True)
    if (data['map_id'] != base.uav['map_id'] or data['sha256'] != base.uav['map_sha256']
            or data['map_from_uav_map'] != base.uav['map_from_uav_map']):
        raise ValueError('核验资料不属于本场地')
    if name == pc.BCLEAR:
        faces,refs = routes(data)
    else:
        faces = {f['id']: [list(rows) for _,rows in groupby(f['points'],key=lambda p:p['station'])]
                 for f in data['faces']}
        refs = {}
    folder = maps/aisle/'uav'/data['map_id']
    with (history/'runs.csv').open(encoding='utf-8-sig') as f:
        ids = [x['id'] for x in csv.DictReader(f)]
    samples = {'名义': ((0.,0.,0.),None)}
    samples.update(zip(ids,pc._samples(base,history,registration),strict=True))
    result = {}
    errors = []
    for virtual in (False,True):
        before = time.perf_counter()
        failures = []
        checks = {k:check_route(k,group,base,folder,samples,failures,reference=k in refs,virtual=virtual)
                  for k,group in {**faces,**refs}.items()}
        result['virtual' if virtual else 'rack'] = dict(seconds=time.perf_counter()-before,checks=checks)
        errors.append({tuple(row[k] for k in ('route','sample','kind','segment')):row['reason']
                       for row in failures})
    out.mkdir(parents=True,exist_ok=True)
    clearance_report(faces,base,out)
    (out/(name+'.checks.json')).write_text(json.dumps(result,indent=2,ensure_ascii=False)+'\n')
    with (out/(name+'.diff.csv')).open('w',encoding='utf-8-sig',newline='') as f:
        w=csv.writer(f)
        w.writerow(['架面','样本','检查项','区段','原先验','虚拟墙','说明'])
        for k in sorted(set(errors[0])|set(errors[1])):
            reasons = [e.get(k,'通过') for e in errors]
            why = ''
            if k not in errors[1]:
                why = ('原栅格缺少观测，核验净空内几何无冲突' if '未观测' in reasons[0]
                       else '原检查拒绝，需核对该处原始证据与新包络')
            w.writerow([*k,*reasons,why])


if __name__ == '__main__':
    outputs = Path.home()/'Log analysis/outputs'
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--maps',type=Path,default=Path('maps'))
    parser.add_argument('--design',type=Path,default=Path('dist'))
    parser.add_argument('--out',type=Path,default=Path('dist/virtual-walls'))
    parser.add_argument('--history',type=Path,default=outputs/'2026-12-25/MN_调平Z复盘')
    parser.add_argument('--registration',type=Path,
                        default=outputs/'2026-12-27/1228_Monitor两图八任务/verification/registration.json')
    args = parser.parse_args()
    for site in SURVEYS:
        compare(site,**vars(args))
