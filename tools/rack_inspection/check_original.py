"""用已有任务源文件逐点复核光轴射向。保留原任务航向，不重编译或签发。"""
from argparse import ArgumentParser
from pathlib import Path
import json

from .optics import Camera, Frame, rot, config
from .layout import clearances
from .report import write


def inspect(source, out):
    cam = Camera()
    result = []
    for name in ('single_aisle', 'double_aisle'):
        data = json.loads((out/name/'data.json').read_text(encoding='utf8'))
        axis = data['axis']
        frame = Frame(axis['offset_m'], axis['uav_rotation_deg'], data['map_from_uav_map'])
        faces = data['faces'][:2]
        for file in sorted(source.glob(f"{faces[0]['id'][0]}0[1-4]_*.yaml")):
            task = config(file)
            expected = 'mn_four_level' if name=='single_aisle' else 'mnpq_bclear_level'
            if task['site'] != expected or task['frame'] != 'map':
                raise ValueError('任务场地不符')
            for station in task['stations']:
                for point in station['targets']:
                    heading = point['yaw_deg']
                    x,y,z = point['xyz']
                    u,v = frame.uv(*(rot(heading)@cam.lever[:2]+[x,y]))
                    du,dv = rot(heading-frame.yaw)[:,0]
                    face = faces[int(dv>0)]
                    bay = min(face['bays'],key=lambda b:max(b['posts'][0][0]-u,0,u-b['posts'][1][1]))
                    t = (bay['v']-v)/dv
                    if not 0<t:
                        raise ValueError('光轴未射向选定架面')
                    p = dict(task=task['id'],face=face['id'],station=station['id'],point=point['id'],
                             x=x,y=y,z=z,yaw=heading,u=u+du*t,h=z+cam.lever[2])
                    clearances([p],face['posts'],face['beams'])
                    p['hit'] = ('立柱' if p['post_gap']==0 else '')+('横梁' if p['beam_gap']==0 else '')
                    result.append(p)
    write(out,'原八任务光轴复核.csv',result,dict(task='原任务',face='架面',station='车站',point='原点名',
          x='X_m',y='Y_m',z='Z_m',yaw='航向_deg',u='架面交点u_m',h='交点Z_m',
          post_gap='光轴距柱_m',beam_gap='光轴距梁_m',hit='光轴落在构件上'))
    for name in sorted(set(p['task'] for p in result)):
        pts = [p for p in result if p['task']==name]
        print(name,len(pts),'点，名义光轴落在梁柱',sum(bool(p['hit']) for p in pts))


if __name__ == '__main__':
    parser = ArgumentParser(description=__doc__)
    parser.add_argument('sources',type=Path)
    parser.add_argument('out',type=Path)
    args = parser.parse_args()
    inspect(args.sources,args.out)
