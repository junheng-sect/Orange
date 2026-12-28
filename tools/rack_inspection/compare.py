"""按上版完整航点标识追踪复核结果。格内重新分行后不按序号猜对应关系。"""
import argparse
from collections import Counter
import csv
from pathlib import Path
from .report import write


def rows(path):
    with path.open(encoding='utf-8-sig') as f:
        return list(csv.DictReader(f))


def compare_design(old, new, output):
    """以 V2 拍摄点 ID 关联 V3，检查保留情况并只比较几何量。"""
    before = {p['航点']: p for p in old}
    if (len(before) != len(old) or len(old) != len(new)
            or set(before) != {p['航点'] for p in new}):
        raise ValueError('V2 与 V3 航点编号缺失、重复或不一致')
    fields = ['架面', '库位', '车站', '航点', '所在层']
    values = ['架面顺序', '光轴u_m', '光轴Z_m', '光心架距_m', '柱边距_m', '梁边距_m']
    records = []
    for p in new:
        q = before[p['航点']]
        if any(q[k] != p[k] for k in ('地图', '库位', '车站', '车map_X_m', '车map_Y_m', '车yaw_deg')):
            raise ValueError(p['航点']+' 所属库位或车站变化')
        record = {k: p[k] for k in fields}
        for k in values:
            record['V2_'+k] = q[k]
            record['V3_'+k] = p[k]
        records.append(record)
    write(output, 'V2与V3逐点对比.csv', records, {k:k for k in records[0]})
    for version in ('V2', 'V3'):
        columns = {}
        for r in records:
            if r['所在层'] == '顶层':
                columns.setdefault(r['车站'],set()).add(r[version+'_光轴u_m'])
        print(output.name,version,len(records),'点，顶层错位',sum(len(v)>1 for v in columns.values()),
              '/',len(columns),'列，最小柱、梁边距 cm',
              *(round(min(float(r[version+'_'+k]) for r in records)*100, 2) for k in values[-2:]))


def compare(previous, output):
    old = rows(previous/'航点坐标.csv')
    new = rows(output/'航点坐标.csv')
    if {p['地图'] for p in old} != {p['地图'] for p in new}:
        raise ValueError('两版所属地图不符')
    if new and '所在层' in new[0]:
        return compare_design(old, new, output)
    removed = {s['原库位'] for s in rows(output/'排除区域.csv')}
    by_id = {p['航点']:p for p in new}
    records = []
    for p in old:
        q = by_id.get(p['航点'])
        if q:
            change = q['状态']
            why = q['原因']
        elif p['库位'] in removed:
            change, why = '指定排除', '原第 10 跨下部大开口不巡检'
        else:
            change, why = '格内合并', '底格抬高退距后合并成单行，见对应库位覆盖率'
        records.append(dict(face=p['架面'],slot=p['库位'],id=p['航点'],old=p['状态'],reason=p['原因'],
                            status=change,why=why,order=q['架面顺序'] if q else '',
                            z0=p['map_Z_m'],z1=q['map_Z_m'] if q else ''))
    write(output,'上版逐点复核.csv',records,dict(face='架面',slot='库位',id='原航点',old='原状态',reason='原原因',
          status='本版状态',why='复核结论',order='本版设计序号',z0='原Z_m',z1='本版Z_m'))
    for status in ('离线预检通过','仅供预览','待核实'):
        print(output.name,status,dict(Counter(p['status'] for p in records if p['old']==status)))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('previous', type=Path)
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    for name in ('single_aisle','double_aisle'):
        compare(args.previous/name,args.output/name)
