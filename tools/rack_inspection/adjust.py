"""从已观测通道反推可用的拍摄距离。只改离线几何，所有结果仍交给原通道检查器。"""
import numpy as np

from tools.uav.missions.four_route import check_grid_coverage
from tools.uav.missions.roof_route import check_bounds


def audit_bounds(cc, points, samples):
    """包括待核点。对六次 map 到里程计变换、地图机体包络及 5 cm 先验逐项验界。"""
    plan = cc.track['planning']
    grid = dict(resolution=.1, ground_height=-1., virtual_ceil_height=plan['ego_ceil_z_m'],
                nav_radius=.4, nav_half_height=.3, map_size_x=plan['ego_size_x_m'],
                map_size_y=plan['ego_size_y_m'], map_center_x_active=plan['ego_center_x_m'])
    check_grid_coverage(cc.cfg, grid, '库位规划')
    xyz = np.array([[p[k] for k in ('x','y','z')] for p in points])
    local = np.vstack([xyz @ r.T + t for _, (r,t) in samples])
    lower, upper = cc.cfg['bounds_min'], cc.cfg['bounds_max']
    check_bounds(local, lower, upper, '控制点 uav_odom')
    body = cc.cfg['body_half_extent']
    pad = np.array([np.linalg.norm(body[:2])]*2+[body[2]])
    check_bounds(xyz, cc.cfg['warehouse_min_m'], cc.cfg['warehouse_max_m'], '机体 map', pad)
    air = xyz @ cc.air_from_map[:3,:3].T + cc.air_from_map[:3,3]
    end = cc.origin + np.array(cc.cells.shape)*cc.ds
    check_bounds(air, cc.origin, np.nextafter(end, cc.origin), '机体先验 uav_map', pad)
    return dict(points=len(points), samples=len(samples), local_min=local.min(axis=0),
                local_max=local.max(axis=0), bounds_min=lower, bounds_max=upper, prior_min=cc.origin,
                prior_max=end, map_min=xyz.min(axis=0), map_max=xyz.max(axis=0),
                planning=plan, start=cc.track['points'][0], grid=grid)


def alternatives(point, slot, camera, frame, sign):
    """保持原光轴所在格。增加的视场完全包含原画幅，前伸回波也不丢失。"""
    yield point
    u, h, d = point['u'], point['h'], point['distance']
    a,b,c,t = slot['box']
    _, car_v = frame.uv(point['car_x'], point['car_y'])
    # 优先少退，顶层可在本格内降低光轴，保留两行的上下顺序和距梁空间。
    for step in range(1, 24):
        depth = d+.05*step
        if depth > 2.15+1e-9:
            break
        down = min(camera.up*(depth-d), h-c-.12, .5)
        across = min(camera.left*(depth-d), camera.right*(depth-d), .16)
        for shift, dz in ((0.,0.), (0., down), (across,down), (-across,down),
                          (across,0.), (-across,0.)):
            if not a < u+shift < b or dz < 0 or (slot['level']==1 and dz):
                continue
            pose = camera.pose(frame, sign, u+shift, h-dz, slot['v'], depth, car_v)
            for k in ('car_x','car_y','car_yaw_deg'):
                pose[k] = point[k]
            yield dict(point, **pose)


def _xyz(p):
    return np.array([p['x'],p['y'],p['z']])


def refine(cc, index, rows, slots, camera, frame, sign):
    """自中层向两端搜索，某个端点未知时保留同站已验证的其余点。"""
    pose = cc.track['points'][index+1]
    anchor, _ = cc.project_roof(pose, (0.,0.,0.), None, rows[0]['z'])
    ordered = sorted(rows, key=lambda p:p['h'])
    middle = [p for p in ordered if slots[p['slot']]['level'] > 1]
    if not middle:
        raise ValueError('没有中层进站点')
    start = middle[0]
    # 同一跨层间共用车站。先验只用于筛除不可达点，绝不将未知体素补为空闲。
    sequence = middle + [p for p in ordered if slots[p['slot']]['level']==1]
    previous = None
    for p in sequence:
        slot = slots[p['slot']]
        prev = start if slot['level']==1 and start['status']=='eligible' else previous
        cause = ''
        for alt in alternatives(p, slot, camera, frame, sign):
            dest = _xyz(alt)
            try:
                cc.check_link(index, p['id'], anchor, dest, dest, None)
                if prev is not None:
                    cc.check_link(index, p['id'], anchor, _xyz(prev), dest, None)
            except ValueError as exc:
                cause = cause or str(exc)
                continue
            if alt is not p:
                p['adjustment'] = (f"原机位或连线受限，架距 {p['distance']:.2f} → "
                                   f"{alt['distance']:.2f} m，原因为 {cause}")
                p.update(alt)
            previous = p
            break
        else:
            p.update(status='review', reason=cause+'，格内替代视角未通过')


def snake(rows, cc, index):
    """以中低层进出站，近地和最高行仅在停稳后访问，不在车顶附近或棚顶换列。"""
    group = sorted(rows, key=lambda p:p['h'])
    entry = next((p for p in group if not p['slot'].endswith('-L01')), None)
    if entry is None:
        return group
    group.remove(entry)
    # 以第 3 层上行转场，返程逐列对称。缺梁跨按实际高度选最接近的中层。
    if not group:
        return [entry]
    pose = cc.track['points'][index+1]
    anchor, _ = cc.project_roof(pose, (0.,0.,0.), None, entry['z'])
    for last in sorted(group, key=lambda p:abs(p['z']-4.)):
        if last['slot'].endswith('-L01'):
            continue
        order = [entry, *(p for p in group if p is not last), last]
        try:
            cc.check_link(index, last['id'], anchor, _xyz(order[-2]), _xyz(last), None)
            return order
        except ValueError:
            continue
    return [entry, *group]


def endpoints(cc, groups, samples, can_start):
    """端墙的低处可能缺少起降证据。改在最近的合格列起降，其余列照常验收。"""
    def viable(i):
        if not groups[i]:
            return False
        pos = cc.track['points'][i+1]
        try:
            for offset, odom in samples:
                cc.check_volume([pos,pos], groups[i][0]['z'], offset, odom, include_roof=True)
            return True
        except ValueError:
            return False

    n = len(groups)
    first = next((i for i in range(n) if viable(i) and can_start(groups[i][0])), None)
    last = next((i for i in reversed(range(n)) if viable(i)), None)
    if first is not None and last is not None and first < last:
        groups = groups[first::-1] + groups[first+1:last] + groups[:last-1:-1]
    return [g[::(-1 if i%2 else 1)] for i,g in enumerate(groups)]


def join_ego(directory, code, points, history_ids, samples, audit, uav):
    """将隔离 EGO 输出逐点绑定到本轮地图、先验、控制点、里程计变换和栅格。"""
    import csv
    import json
    import hashlib
    from map_manager.validator import bounded

    directory = directory/code
    csv_path = directory/'validation.csv'
    meta = json.loads((directory/'meta.json').read_bytes())
    digest = hashlib.sha256(csv_path.read_bytes()).hexdigest()
    if (meta['csv_sha256'] != digest or meta['history'] != history_ids
            or meta['map_sha256'] != uav['map_sha256'] or meta['prior_sha256'] != uav['prior_sha256']):
        raise ValueError('EGO 汇总指纹不一致')
    prefix = points[0]['id'][:3]
    # 一个架面独立生成，整图 CSV 中其他面的点由相应架面复核。
    lookup = {p['id']:p for p in points}
    if len(lookup) != len(points) or len(history_ids) != len(samples) or len(set(history_ids)) != 6:
        raise ValueError('航点或历史记录缺少唯一标识')
    odoms = {k: v[1] for k,v in zip(history_ids, samples)}
    reasons = {'unknown footprint':'机体包络存在未知体素', 'unknown path center':'控制点体素未知',
               'occupied inflated footprint':'机体进入膨胀占用区'}
    for name in history_ids:
        info = json.loads((bounded(directory, name)/'summary.json').read_text())
        grid = info['grid']
        if (info['history'] != name or info['map_id'] != uav['map_id']
                or info['prior_sha256'] != uav['prior_sha256']
                or grid['prior_map_sha256'] != uav['map_sha256']
                or grid.get('column_inflation') is not True
                or grid.get('column_inflation_active') is not True
                or grid.get('column_inflation_layers') != int(np.ceil(
                    (audit['grid']['virtual_ceil_height']-audit['grid']['ground_height'])/audit['grid']['resolution']))
                or any(grid[k] != v for k,v in audit['grid'].items())):
            raise ValueError(f'{name} 的 EGO 验证地图、先验或栅格配置不一致')
    results = {k:{} for k in lookup}
    with csv_path.open(encoding='utf-8-sig') as stream:
        for row in csv.DictReader(stream):
            key, name = row['id'], row['history']
            if not key.startswith(prefix+'-'):
                continue
            if key not in lookup or name not in odoms or name in results[key]:
                raise ValueError(f'{key} 的 EGO 记录不属于本次计算或重复')
            r,t = odoms[name]
            xyz = np.array([lookup[key][k] for k in 'xyz'])
            for frame, expected in [('map',xyz),('odom',r@xyz+t)]:
                measured = [float(row[frame+'_'+k]) for k in 'xyz']
                if not np.allclose(measured, expected, rtol=0, atol=1e-7):
                    raise ValueError(f'{key} 的 {frame} 坐标与 EGO 复核输入不一致')
            raw = row['reason'].split(' at ')[0]
            if raw not in {'clear', *reasons} or row['valid'] != str(raw=='clear'):
                raise ValueError(f'{key} 的 EGO 复核结果异常，{raw}')
            results[key][name] = reasons.get(raw, '')
    audit['validation_sha256'] = digest
    for key, checks in results.items():
        if checks.keys() != odoms.keys():
            raise ValueError(key+' 缺少六组 EGO 复核')
        p = lookup[key]
        failures = {k:v for k,v in checks.items() if v}
        p['ego_clear'] = len(checks)-len(failures)
        p['ego_failed_runs'] = '、'.join(failures)
        p['ego_reason'] = '、'.join(dict.fromkeys(failures.values()))
        if failures:
            msg = f"EGO 六组中 {len(failures)} 组未通过，{p['ego_reason']}"
            p.update(status='review', reason='。'.join(filter(None, [p['reason'], msg])))


def options(points, slots, camera, frame, sign):
    """为受货顶、地面及外伸物影响的行预备视角，随主视角一并交给真实 EGO。"""
    candidates = {}
    for p in points:
        slot = slots[p['slot']]
        if slot['level'] != 1 and p['z'] < 5.3:
            continue
        group = []
        for alt in alternatives(p, slot, camera, frame, sign):
            if alt is p:
                continue
            step = round((alt['distance']-p['distance'])*20)
            if slot['level'] != 1:
                if step not in (3,6,9,12,15,18,21,23) or alt['h']>=p['h']:
                    continue
                if p['id'].endswith('R02') and alt['h'] < slot['box'][2]+.85:
                    continue
            elif step not in (1,2,4,6):
                continue
            # 该扩张同时包住参考面和前伸回波，所需额外距离已在 alternatives 内计算。
            group.append(dict(alt, id=p['id']+f'-V{len(group)+1:02}'))
        if group:
            candidates[p['id']] = group
    return candidates


def pick_variant(cc, index, rows, variants):
    """仅从六组均通过的替代视角中选择，并再次检查两端连线与绳路。"""
    accepted = sorted((p for p in rows if p['status']=='candidate'), key=lambda p:p['h'])
    pos = cc.track['points'][index+1]
    anchor, _ = cc.project_roof(pos, (0.,0.,0.), None, 1.)
    for p in sorted(rows, key=lambda p:p['h']):
        if p['status']!='review' or p.get('ego_clear',6)==6:
            continue
        for alt in variants.get(p['id'], []):
            if alt['ego_clear'] != 6:
                continue
            insert = sum(x['h'] < alt['h'] for x in accepted)
            adjacent = accepted[max(0,insert-1):insert+1]
            try:
                cc.check_link(index, alt['id'], anchor, _xyz(alt), _xyz(alt), None)
                for other in adjacent:
                    cc.check_link(index, alt['id'], anchor, _xyz(other), _xyz(alt), None)
            except ValueError:
                continue
            note = f"原视角 {p['ego_clear']}/6 组通过。换用 {alt['id']}，六组均通过"
            p.update({k:alt[k] for k in ('x','y','z','distance','h','u','lens_v','box',
                                         'ego_clear','ego_failed_runs','ego_reason')})
            p.update(ego_id=alt['id'], adjustment=note, status='candidate', reason='',
                     profile=alt['profile'])
            accepted.insert(insert, p)
            break
