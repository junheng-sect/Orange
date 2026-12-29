"""由指定版本的实测架面和离线测量窗口生成场地模型，保留残差分布供复核。"""
import argparse
import hashlib
import json
from pathlib import Path

import numpy as np

from . import precheck as pc
from .optics import Frame, rot
from map_manager.virtual_walls import geometry_signature

# 实测通行区内界。端墙按点云峰内侧截断，K 通道上空有横向构件。
# 矩形按 u_min,v_min,u_max,v_max 排列。各段交叠，覆盖转角。
SURVEYS = {
    pc.MN_LEVEL: ('single_aisle', 'rack-v3/output', [(-1.56,-1.52,29.,.82)]),
    pc.BCLEAR: ('double_aisle', 'rack-v4', [(-6.86,-1.10,26.45,1.32),
                                         (-6.86,4.32,26.45,6.86), (24.12,-1.10,26.45,6.86)]),
}


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def cloud(path):
    with path.open('rb') as f:
        header = {}
        for line in f:
            key, *values = line.decode().split()
            header[key] = values
            if key == 'DATA':
                break
        if (header['DATA'] != ['binary'] or header['FIELDS'] != ['x','y','z','intensity']
                or header['TYPE'] != ['F']*4 or header['SIZE'] != ['4']*4):
            raise ValueError('需二进制 XYZI 测量点云')
        return np.fromfile(f, '<f4').reshape(int(header['POINTS'][0]),4)


def box(name, lo, hi, kind):
    return dict(id=name, lo=list(lo), hi=list(hi), kind=kind)


def build(name, maps, design, report):
    aisle, version, survey = SURVEYS[name]
    site = pc.plan.load_site(name, validate_routes=False, allow_unbound=True)
    source = design/version/aisle/'data.json'
    data = json.loads(source.read_text())
    folder = maps/aisle/'uav'/data['map_id']
    pcd = folder/'map_world.pcd'
    if (data['map_id'] != site.uav['map_id'] or data['sha256'] != site.uav['map_sha256']
            or sha(pcd) != data['sha256'] or data['map_from_uav_map'] != site.uav['map_from_uav_map']
            or data['frame'] != 'map'):
        raise ValueError('测量数据与场地不符')
    axis = data['axis']
    frame = Frame(np.array(axis['offset_m']), axis['uav_rotation_deg'], data['map_from_uav_map'])
    u,v,z = frame.unfold(cloud(pcd))
    # 在联合 map 中测顶，不能拿 uav_odom 的局部上界代替仓库高度。
    _, track, _ = pc.plan.resources(site,'aisle-rack')
    roof_band = track['planning']['warehouse_max_z_m']
    rooms, walls, audit = [], [], []
    for i,(a,b,c,d) in enumerate(survey):
        inside = (u>=a)&(u<=c)&(v>=b)&(v<=d)
        overhead = z[inside & (z>=roof_band)]
        if not overhead.size:
            raise ValueError('缺少顶部测量')
        ceiling = float(overhead.min())
        rooms.append(box('room'+str(i), [a,b,0.], [c,d,ceiling], 'clear'))
        audit.append(dict(room=i, top_observed_m=float(overhead.min()), samples=int(overhead.size)))
    ceiling = max(room['hi'][2] for room in rooms)
    # 每面使用所有实测库位及拟合线两端最靠通道的一侧，加一次前缘外扩。
    margin = .10
    fronts, tips = [], []
    for i, face in enumerate(data['faces']):
        posts = np.array(face['posts'])
        end = posts[:,1].max()
        tips.append(end)
        values = [slot['v'] for slot in face['slots']]
        if 'lines' in axis:
            slope, intercept = axis['lines'][i]
            values.extend([slope*x+intercept for x in [posts[:,0].min(),end]])
        else:
            values.append(axis['v_peaks_m'][i])
        fronts.append(min(values)-margin if i%2 else max(values)+margin)
    left = survey[0][0]
    right = survey[0][2]
    low, high = fronts[0]-1, fronts[-1]+1

    def vertical(label, a,b,c,d,kind='rack'):
        walls.append(box(label,[a,b,0.],[c,d,ceiling],kind))

    vertical(data['faces'][0]['id'],left,low,tips[0],fronts[0])
    vertical(data['faces'][-1]['id'],left,fronts[-1],tips[-1],high)
    if name == pc.BCLEAR:
        vertical('D1R_D2L',left,fronts[1],max(tips[1:3]),fronts[2])
    vertical('end',left-1,low,left,high,'boundary')
    vertical('K_outer' if name == pc.BCLEAR else 'entrance_limit',right,low,right+1,high,'boundary')
    # 车图仅在制模时使用，按真实像素四角的投影外包络纳入所有占用格。
    grid = track['grid']
    ds = grid['resolution']
    j,i = np.where(np.array(grid['data']).reshape(-1,grid['width'])>0)
    car = pc.calib.se2(**site.ugv['map_from_ugv_map'])
    xy = (np.stack([i,j],1)+.5)*ds+grid['origin']
    uv = (xy@car[:2,:2].T+car[:2,3]-frame.origin)@rot(frame.yaw)+frame.offset
    half = np.abs(car[:2,:2].T @ rot(frame.yaw)).sum(axis=0)*ds/2
    selected = np.zeros(len(uv),bool)
    mask = np.zeros(len(u),bool)
    for a,b,c,d in survey:
        selected |= ((uv+half >= [a,b]) & (uv-half <= [c,d])).all(axis=1)
        mask |= (u>=a)&(u<=c)&(v>=b)&(v<=d)
    pixels = uv[selected]
    for idx,tile in enumerate(np.unique(np.floor(pixels),axis=0)):
        group = pixels[np.all(np.floor(pixels)==tile,axis=1)]
        vertical('grid'+str(idx),*(group.min(axis=0)-half),*(group.max(axis=0)+half),'fixed')
    # 地面层由车图复核。以上残差全部包入固定盒，不按点数过滤。
    base = site.ugv['ugv_base_height'] + car[2,3]
    xyz = np.column_stack((u,v,z))
    residual = xyz[mask & (z>base) & (z<=ceiling)]
    tiles, idx = np.unique(np.floor(residual),axis=0,return_inverse=True)
    counts = {}
    for k in range(len(tiles)):
        part = residual[idx==k]
        ident = 'cloud'+str(k)
        counts[ident] = len(part)
        # 车图没有高度，地面层及完整结构保守投影。纯顶部回波仅占实际高度。
        kind = 'overhead' if part[:,2].min() >= 7.5 else 'fixed'
        walls.append(box(ident,part.min(axis=0)-ds/2,part.max(axis=0)+ds/2,kind))
    model = dict(schema=1,frame='map',site=name,map_id=data['map_id'],map_sha256=data['sha256'],
                 calibration_sha256=geometry_signature(site), map_from_uav_map=data['map_from_uav_map'],
                 map_from_ugv_map=site.ugv['map_from_ugv_map'],front_margin_m=margin,
                 axis={k:axis[k] for k in ('offset_m','uav_rotation_deg')},
                 design_sha256=sha(source),survey_grid_sha256=grid['sha256'],boxes=walls,rooms=rooms)
    report.mkdir(parents=True, exist_ok=True)
    info = dict(ceilings=audit,car_cells=int(selected.sum()),floor_layer_max_m=base,
                floor_returns=int((mask & (z<=base)).sum()), residual_points=len(residual),
                residual_counts=counts, obstacles=walls)
    (report/(name+'.audit.json')).write_text(json.dumps(info,indent=2,allow_nan=False)+'\n')
    return model


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--maps', type=Path, default=Path('maps'))
    parser.add_argument('--design', type=Path, default=Path('dist'))
    parser.add_argument('--out', type=Path, default=Path('dist/virtual-walls'))
    parser.add_argument('--reviewed', action='store_true',help='仅在审核两份残差报告后使用')
    args = parser.parse_args()
    for name in SURVEYS:
        result = build(name,args.maps,args.design,args.out)
        result['audited'] = args.reviewed
        path = args.out/(name+'_walls.json')
        path.write_text(json.dumps(result,allow_nan=False,indent=2)+'\n')
        print(path,sha(path),len(result['boxes']))
