"""离线逐段核验双廊 V4。只读设计点和现用地图，不生成执行任务。"""
import argparse
import csv
import hashlib
from itertools import groupby
import json
import os
from pathlib import Path

from . import precheck as pc
from .report import write
from .v4 import COUNTS, CROSS_Z
from tools.uav.missions.four_route import TURN_STEPS, approach, needs_turns
from uav_mapping import prior_grid
from map_manager.validator import validation_reads


def routes(data):
    faces = {face['id']: [list(rows) for _, rows in groupby(face['points'], key=lambda p: p['station'])]
             for face in data['faces']}
    if (len(data['faces']) != len(COUNTS)
            or {name: (len(g), sum(map(len, g))) for name, g in faces.items()} != COUNTS):
        raise ValueError('双走廊 V4 的架面、车站或航点数量不符')
    groups = [rows for face in faces.values() for rows in face]
    points = [p for rows in groups for p in rows]
    if (len(groups) != len({rows[0]['station'] for rows in groups})
            or len(points) != len({p['id'] for p in points})):
        raise ValueError('车站分组不连续或航点编号重复')

    def low(face, index):
        # 仅从指定端的真实车站选 02 行，不能用全架蛇形末点代替低位。
        rows = faces[face][index]
        candidates = [p for p in rows if p['row'] == 2]
        if len(candidates) != 1:
            raise ValueError(rows[0]['station']+' 缺少唯一 02 行')
        return candidates

    if ([p['id'] for p in data['transit']] != ['K-A', 'K-B']
            or any(p['z'] != CROSS_Z for p in data['transit'])):
        raise ValueError('跨廊参考需按 V4 设计高度依次经过 K-A 和 K-B')
    # transit 的 station 记录来源列，核验时按两个独立车站处理，所有坐标保持原值。
    turns = [[dict(p, station=p['id'])] for p in data['transit']]
    refs = {'D05': [low('D1L', -1), low('D1R', 0)],
            'D06': [low('D1R', -1), *turns, low('D2L', 0)]}
    return faces, refs


def transfer(cc, i, offset, odom):
    start = cc.track['points'][i+1]
    if not needs_turns(cc.track, i):
        cc.check_leg(i, start, offset, odom)
        return
    bearing = None
    for phase in range(len(TURN_STEPS)):
        _, start = cc.check_crossing(i, phase, start, offset, odom, bearing)
        bearing = start[2]


@validation_reads()
def check_route(name, groups, base, folder, samples, failures, *, reference, virtual=False):
    profile = 'aisle-rack-second' if name.startswith('D2') else 'aisle-rack'
    if virtual:
        profile = profile.replace('rack', 'virtual')
    _, original, revision = pc.plan.resources(base, profile)
    track = pc._custom(base, original, [pc._station(rows) for rows in groups])
    site = pc.flight_site(base, track)
    prior = site.verify_map(folder, navigation=True)
    cc = pc.FourCorridor(site, track, prior)
    poses = track['points'][1:]
    labels = track['labels'][1:]
    tests, separate = {}, {}

    def check(sample, kind, label, fn, *args, auxiliary=False, **kwargs):
        table = separate if auxiliary else tests
        records = table.setdefault(kind, {})
        record = records.setdefault(label, [0, 0])
        record[0] += 1
        try:
            fn(*args, **kwargs)
        except ValueError as exc:
            record[1] += 1
            failures.append(dict(route=name, sample=sample, kind=kind, segment=label,
                                 scope='单独参考' if auxiliary else '低位换面' if reference else '架面巡检',
                                 reason=str(exc)))

    for i, pose in enumerate(poses):
        check('车图', '车站', labels[i], pc._check_footprint, cc, pose)
        if i:
            check('车图', '车轨', labels[i-1]+' → '+labels[i], pc.require_clear,
                  track, [poses[i-1], pose], cc.pnc)
    if not reference:
        check('车图', '预检起点进站', labels[0], approach, track, track['points'][0], cc.pnc, auxiliary=True)

    for sample, (offset, odom) in samples.items():
        for i, rows in enumerate(groups):
            # 与 FourCorridor._check_imported 一致，独立记录每段，首处失败不掩盖后面的航点。
            start_z = groups[i-1][-1]['z'] if i else rows[0]['z']
            end_z = rows[-1]['z']
            anchor, enter = cc.project_roof(poses[i], offset, odom, start_z)
            _, leave = cc.project_roof(poses[i], offset, odom, end_z)
            path = [('进站车顶', enter)]
            for p in rows:
                check(sample, '航点', p['id'], pc._candidate, cc, i, p, [(offset, odom)])
                path.append((p['id'], [p[k] for k in 'xyz']))
            path.append(('回到车顶', leave))
            for (a, p), (b, q) in zip(path, path[1:]):
                link = a+' → '+b
                check(sample, '站内连接', link, cc.check_link, i, link, anchor, p, q, odom)
            if i+1 < len(groups):
                check(sample, '随车转场', labels[i]+' → '+labels[i+1], transfer, cc, i, offset, odom)

        # 整个架面未必能作为一趟任务。只对有真实车顶偏置的历史样本另列起降假设。
        if not reference and odom is not None:
            for i, kind, point in [(0, '首站起飞通道', groups[0][0]), (-1, '末站返顶通道', groups[-1][-1])]:
                check(sample, kind, labels[i], cc.check_volume, [poses[i], poses[i]], point['z'],
                      offset, odom, include_roof=True, auxiliary=True)
            check(sample, '相对起飞高度', labels[0], check_rise, site, groups[0][0], offset, odom, auxiliary=True)

    def summarize(table):
        return {kind: dict(total=len(values), failed=sum(bool(f) for _, f in values.values()),
                           checks=sum(n for n, _ in values.values()), failed_checks=sum(f for _, f in values.values()))
                for kind, values in table.items()}

    summary = summarize(tests)
    result = dict(profile=profile, profile_revision=revision, prior_sha256=(track['planning']['virtual_walls']['sha256']
                  if virtual else site.uav['prior_sha256']),
                  grid_sha256=None if virtual else track['grid']['sha256'], points=sum(map(len, groups)), stations=len(groups),
                  length_m=track['length_m'], first=labels[0], last=labels[-1],
                  passed=not any(count['failed'] for count in summary.values()), checks=summary)
    if reference:
        result['targets'] = [dict(station=rows[0]['station'], id=rows[0]['id'], z_m=rows[0]['z']) for rows in groups]
    else:
        result['separate'] = summarize(separate)
    print(name, result['points'], '点', result['stations'], '站，各项未通过数',
          {k: v['failed'] for k, v in summary.items()}, flush=True)
    return result


def check_rise(site, point, offset, odom):
    reason = pc._takeoff_error(site, point, [(offset, odom)])
    if reason:
        raise ValueError(reason)


def inspect(out, maps, history, registration):
    raw = (out/'data.json').read_bytes()
    data = json.loads(raw)
    base = pc.plan.load_site(pc.BCLEAR, validate_routes=False, allow_unbound=True)
    if (data.get('version') != 4 or data.get('frame') != 'map' or data['map_id'] != base.uav['map_id']
            or data['sha256'] != base.uav['map_sha256'] or data['map_from_uav_map'] != base.uav['map_from_uav_map']):
        raise ValueError('双走廊 V4 资料与场地不匹配')
    faces, refs = routes(data)
    folder = maps/'double_aisle'/'uav'/data['map_id']
    with (history/'runs.csv').open(encoding='utf-8-sig') as stream:
        ids = [row['id'] for row in csv.DictReader(stream)]
    samples = {'名义': ((0., 0., 0.), None)}
    samples.update(zip(ids, pc._samples(base, history, registration), strict=True))
    failures = []
    result = dict(map_id=data['map_id'], map_sha256=data['sha256'], data_sha256=hashlib.sha256(raw).hexdigest(),
                  site=base.site_id, calibration_sha256=base.calibration_sha256, history=ids,
                  registration_sha256=prior_grid.sha256(registration), faces={}, references={},
                  notes=[
                      '四架面按原始站序各自核验。参考段独立取两端 02 行，无全仓连续任务或起降许可含义。',
                      '转场保持前站末点的联合 map Z，进入目标站再变高。机体及系留检查沿用 FourCorridor。',
                      '车图检查一次。机体、系留按名义零偏置及六组单廊实测偏置与配准变换复核，局部边界只验历史组。',
                      'total 和 failed 按独立点或段统计，任一组缺证据即未通过。checks 和 failed_checks 按检查次数统计。',
                      'separate 仅为独立进站与架面首末起降假设，不并入 passed。失败详见通道未通过.csv。',
                      '未检查实时 EGO、动态飞行、续航、当次定位及现场净空。'])
    for reference, sections in [(False, faces), (True, refs)]:
        for name, groups in sections.items():
            section = result['references' if reference else 'faces']
            section[name] = check_route(name, groups, base, folder, samples, failures, reference=reference)
    result['points'] = sum(r['points'] for r in result['faces'].values())
    result['stations'] = sum(r['stations'] for r in result['faces'].values())
    write(out, '通道未通过.csv', failures, dict(scope='范围', route='架面或参考段', sample='样本',
                                         kind='检查项', segment='点位或区段', reason='未通过原因'))
    (out/'通道核验.json').write_text(json.dumps(result, ensure_ascii=False, allow_nan=False, indent=2)+'\n',
                                  encoding='utf-8')
    return result


if __name__ == '__main__':
    outputs = Path(os.getenv('LOG_ANALYSIS_DIR', Path.home()/'Log analysis'))/'outputs'
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--out', type=Path, required=True)
    parser.add_argument('--maps', type=Path, default=pc.plan.ROOT/'maps')
    parser.add_argument('--history', type=Path, default=outputs/'2026-12-25/MN_调平Z复盘')
    parser.add_argument('--registration', type=Path,
                        default=outputs/'2026-12-27/1228_Monitor两图八任务/verification/registration.json')
    inspect(**vars(parser.parse_args()))
