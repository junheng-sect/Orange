"""独立核对 V3 坐标和既有规划窗口，仅写范围表，不读取占据状态或修改点位。"""
import argparse
import json
from pathlib import Path

from . import precheck as pc
from .adjust import audit_bounds
from .report import write


def inspect(out, planning_maps, history, registration):
    for name, site_id in [('single_aisle', pc.MN_LEVEL), ('double_aisle', pc.BCLEAR)]:
        folder = out/name
        data = json.loads((folder/'data.json').read_bytes())
        base = pc.plan.load_site(site_id, validate_routes=False, allow_unbound=True)
        if (data.get('version') != 3 or data['map_id'] != base.uav['map_id']
                or data['sha256'] != base.uav['map_sha256']
                or data['map_from_uav_map'] != base.uav['map_from_uav_map']):
            raise ValueError(f'{name} V3 资料与场地不匹配')
        samples = list(pc._samples(base, history, registration))
        windows = []
        for face in data['faces']:
            profile = 'aisle-rack-second' if face['id'].startswith('D2') else 'aisle-rack'
            _, track, _ = pc.plan.resources(base, profile)
            site = pc.flight_site(base, track)
            prior = site.verify_map(planning_maps/data['map_id'], navigation=True)
            corridor = pc.FourCorridor(site, track, prior)
            result = audit_bounds(corridor, face['points'], samples)
            grid = result['grid']
            center = grid['map_center_x_active']
            x, y = grid['map_size_x']/2, grid['map_size_y']/2
            low = [center-x, -y, grid['ground_height']]
            high = [center+x, y, grid['virtual_ceil_height']]
            for i, axis in enumerate('XYZ'):
                windows.append(dict(face=face['id'], profile=profile, axis=axis,
                                    lo=low[i], hi=high[i], low=result['bounds_min'][i],
                                    high=result['bounds_max'][i], v0=result['local_min'][i],
                                    v1=result['local_max'][i], points=result['points'], n=len(samples)))
            print(face['id'], result['points'], '点', len(samples), '组变换，uav_odom 极值',
                  result['local_min'].round(4), result['local_max'].round(4))
        write(folder, '规划范围.csv', windows, dict(
            face='架面', profile='策略', axis='uav_odom轴', lo='EGO下界_m', hi='EGO上界_m',
            low='控制点下界_m', high='控制点上界_m', v0='实算最小值_m', v1='实算最大值_m',
            points='设计点', n='历史变换数'))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    for key in ('out', 'planning-maps', 'history', 'registration'):
        parser.add_argument('--'+key, type=Path, required=True)
    inspect(**vars(parser.parse_args()))
