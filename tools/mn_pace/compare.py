"""离线复算三条路线。输入真实 EGO 探针轨迹和本机 M65 响应模型，禁止用于设备控制。"""
import argparse
import csv
import ctypes as ct
from functools import lru_cache
import json
from math import atan2, cos, sin, dist, hypot, degrees, radians
from pathlib import Path
import subprocess
import sys
from tempfile import TemporaryDirectory
from types import SimpleNamespace as NS

import numpy as np
import yaml

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
sys.path[:0] = [str(ROOT), str(ROOT/'tools/uav')] + [
    str(ROOT/'src'/pkg/'src') for pkg in ('drivers/ugv_bridge', 'localization/map_manager',
                                          'navigation/orange_gates')]
from map_manager.four_stations import POINT_TASKS, load_four
from map_manager.site import load_site
from math_util import Spline, follow_step, wrap
from mn_pace import Pace
from node import Control
from orange_gates import LIMITS
from ugv_bridge.ros_client import Arrival

PNC = yaml.safe_load((ROOT/'tools/ugv/pnc.yaml').read_text())
CFG = yaml.safe_load((ROOT/'tools/uav/uav.yaml').read_text())
UGV = LIMITS['ugv']
DT = .02


def compile_probe(folder):
    so = folder/'probe.so'
    subprocess.run(['g++','-std=c++14','-O2','-shared','-fPIC','-I'+str(ROOT/'tools/ugv'),
                    str(HERE/'pnc_probe.cpp'),'-o',str(so)], check=True)
    pnc = ct.CDLL(str(so))
    vec = ct.POINTER(ct.c_double)
    pnc.reset_car.argtypes = [vec, vec, vec, ct.c_char_p, ct.c_int, ct.c_bool, ct.c_bool]
    pnc.reset_car.restype = ct.c_bool
    pnc.step_car.argtypes = [vec,vec,ct.c_double,ct.c_int,vec]
    pnc.step_car.restype = ct.c_int
    return pnc


def reset_car(pnc, start, goal, pace, home):
    """复用车端选档逻辑。普通两段进站保持普通档，连续进站和专用换列使用本趟档位。"""
    vec = ct.c_double * 3
    limits = (ct.c_double * 2)(PNC['max_v'], PNC['accel_v'])
    if not pnc.reset_car(vec(*start), vec(*goal), limits, pace.car_profile.encode('ascii'),
                         UGV['mn_obstacle_frames'], home and pace.motion, pace.motion):
        raise ValueError(f'车端控制器拒绝离线参数 {pace}')
    return tuple(limits)


def drive_model(pnc, simulator):
    sys.path.insert(0, str(simulator/'src/orange_sim_bringup'))
    from m65_response import DriveResponse, DriveLimits, WheelFeedback

    @lru_cache(None)
    def drive(start, goal, trial, pace, *, home=False, overlap=False):
        """空场差速轮。三组相位差用于对照，轮速 25 Hz、车姿约 15 Hz、激光 10 Hz。"""
        v_max, _ = reset_car(pnc, start, goal, pace, home)
        # 选档改变控制器的命令上限。保留独立标定的底盘响应和制动模型。
        follow = NS(**pace.follow_config(CFG))
        plant = DriveResponse(DriveLimits(max_linear_speed=v_max))
        feedback = WheelFeedback()
        x,y,yaw = start
        vec = ct.c_double*3
        pose, wheel, cmd = vec(*start), vec(), vec()
        a = Arrival(dict(PNC,rest_hold_s=UGV['stopped_s']))
        a.observe_rest(1,PNC['rest_hold_s'],apply=overlap)
        prev,stamp,seq = 0,0.,0
        phase = (0, 17, 43)[trial]
        max_v = peak = 0.
        pos,vel,acc = (np.zeros(3) for _ in range(3))
        for k in range(7000):
            t = k*.005
            v,w = plant.tick(t)
            x += .005*v*cos(yaw+w*.0025)
            y += .005*v*sin(yaw+w*.0025)
            yaw = wrap(yaw+.005*w)
            max_v = max(max_v,abs(v))
            m = feedback.update(t,x,y,yaw)
            if (k+phase)%13 == 0:
                pose[:] = x,y,yaw
            if (k+phase)%8 == 0:
                wheel[0],wheel[1] = m
                stamp=t
                seq+=1
                state='ARRIVED' if prev==2 else 'MOVING'
                a.on_state(state)
                a.window.feed(t,1,round((t+1)*1e9),seq,('MOVING','REST','ARRIVED')[prev])
                a.update(t,state,None,NS(linear=NS(x=wheel[0]),angular=NS(z=wheel[1])))
                if a.done:
                    assert prev==2 and t-a.since+(a.applied_credit or 0.) >= UGV['stopped_s']
                    return dict(seconds=t, rest_s=t-a.since, credit=a.applied_credit or 0.,
                                peak_v=max_v, stop_m=hypot(goal[0]-x,goal[1]-y),
                                stop_deg=abs(degrees(wrap(goal[2]-yaw))),follow_m=peak,
                                end=(x,y,yaw), xy=tuple(pos[:2]))
            if k%4==0:
                prev=pnc.step_car(pose,wheel,stamp,k+1 if k%20==0 else 0,cmd)
                if prev<0 or cmd[0]<0:
                    raise RuntimeError('车段失效或出现倒车指令')
                if pace.motion and not cmd[0] and cmd[1] and abs(wheel[0])>PNC['rest_speed']:
                    raise RuntimeError('行进未停止即原地转向')
                plant.command(t,cmd[0],cmd[1])
                if not home:
                    target=np.array([pose[0],pose[1],0.])
                    feed=wheel[0]*np.array([cos(pose[2]),sin(pose[2]),0.])
                    pos,vel,acc,_ = follow_step(pos,vel,acc,0.,target,feed,0.,DT,follow)
                    peak=max(peak,hypot(pos[0]-x,pos[1]-y))
        raise RuntimeError(('车段未完成', start, goal, x,y,yaw,trial,pace))
    return drive


def aircraft_model(folder):
    traces={}
    displacements = (0.76, -0.76, 1.52, -1.52)
    for label in ('s0','s1','s2','s3','s4','velocity','standard','shadow'):
        data=json.loads((folder/label/'trace.json').read_text())
        expected=Pace(label) if label in ('standard','shadow') else Pace(
            'fast',4 if label=='velocity' else int(label[1]),0,label=='velocity')
        if Pace.parse(data['pace'])!=expected:
            raise ValueError(f'轨迹档位不符 {label}')
        # 第五段是普通航段恢复检查，不能覆盖第一段的同列升降样本。
        rows = data['rows'][:4]
        if tuple(round(row['dz'], 2) for row in rows) != displacements or not all(row['curves'] for row in rows):
            raise ValueError(f'升降轨迹缺失或顺序不符 {label}')
        for row in rows:
            traces[label,round(row['dz'],2)]=[
                (c['start'],Spline(c['points'],c['knots'])) for c in row['curves']]

    @lru_cache(None)
    def fly(kind, displacement, trial, pace, *, source=None):
        # 采用相同源样本时序比较。位置和速度为延迟的指令反馈，非真实 PX4 动力学。
        c=Control(NS(**pace.follow_config(CFG)),pace)
        c.armed=c.connected=c.ready=c.air=True
        c.mode,c.state='OFFBOARD','HOVER'
        c.warn=lambda text: (_ for _ in ()).throw(RuntimeError(text))
        c.send_goal=lambda *a: None
        c.cancel=lambda: None
        c.heading=c.a=0.
        c.p=c.measured=np.array([0.,0.,.50-min(0.,displacement)])
        delta=np.zeros(3)
        delta[2 if kind=='row' else 0]=displacement
        action=kind if pace.motion or (kind=='row' and pace.mode!='standard') else None
        if action=='entry':
            c.entry=('sim',1,())
        target=c.p+delta
        c.command(1.,'goal',(target,radians(92.2) if kind=='first' else 0.),inspection=action)
        assert c.state=='MOVING'
        plans=[]
        if kind=='row':
            key='velocity' if pace.velocity_only else 's'+str(pace.uav_level)
            plans=list(traces[source or key,round(displacement,2)])
        samples=[(c.p,c.v,c.a)]
        diagnostics=[]
        c.progress=lambda **fields:diagnostics.append(fields)
        peak_v=peak_acc=overshoot=0.
        for k in range(1000):
            t=1.+k*DT
            if plans and t>=1.+plans[0][0]:
                offset,c.spline=plans.pop(0)
                c.spline_at=1.+offset
                c.evidence.reset()
            c.status_at=c.ext_at=t
            if (k+trial)%5==0:
                c.measured,c.speed,c.heading=samples[max(0,len(samples)-1-trial)]
                c.lio_at=t-trial*DT
                c.observe_row(t)
            c.move(t,DT)
            peak_v=max(peak_v,np.linalg.norm(c.v))
            if c.acc is not None:
                peak_acc=max(peak_acc,np.linalg.norm(c.acc))
            if kind=='row':
                overshoot=max(overshoot,float((c.p[2]-target[2])*np.sign(displacement)))
            samples.append((c.p,c.v,c.a))
            if c.state=='HOVER':
                assert not plans and np.linalg.norm(c.v)==0 and np.linalg.norm(c.p-target)<1e-6
                return dict(seconds=k*DT, peak_v=peak_v, peak_acc=peak_acc, overshoot=overshoot,
                            error_m=float(np.linalg.norm(c.measured-target)),
                            early_s=next((e['early_s'] for e in diagnostics if e['event']=='row_end'),0.))
        raise RuntimeError(('未到位',kind,displacement,pace))
    # 各次回环的样条时长略有不同。对两组独立采样分别做同轨迹配对，
    # 正式对照表中所有未提速的升降都共用 s0，避免把采样抖动当成节时。
    for source in ('standard', 'shadow'):
        for dz in displacements:
            for trial in range(3):
                normal = fly('row', dz, trial, Pace(), source=source)
                shadow = fly('row', dz, trial, Pace('shadow'), source=source)
                if normal['seconds'] != shadow['seconds']:
                    raise RuntimeError(f'旁路计时改变了升降时长 {source} {dz} {trial}')
    return fly


def scenarios():
    yield 'standard', Pace()
    yield 'shadow', Pace('shadow')
    for k in ('A4','B1','B2','timing'):
        yield k, Pace('timing')
    yield 'motion', Pace('motion')
    for i in range(1,5):
        yield 'S'+str(i), Pace('fast',i)
    yield 'velocity', Pace('fast',4,0,True)
    for i in range(1,5):
        yield 'S4C'+str(i), Pace('fast',4,i)


def replay(points, trial, label, pace, drive, fly):
    route,track,_=load_four(load_site('mn_four_level'),POINT_TASKS[points])
    start,goal=map(tuple,track['points'][:2])
    assert route['initial_hover_s']==3.
    # 各单项消融只影响离线调度，程序入口不允许任意组合线上行为。
    overlap=pace.timing and label not in ('B1','B2')
    vertical=Pace() if label in ('A4','B2') else pace
    dwell=route['point_hover_s'] if label in ('A4','B1') else pace.dwell(route['point_hover_s'])
    home_s=0.
    if not pace.motion:
        turn=start[:2]+(atan2(goal[1]-start[1],goal[0]-start[0]),)
        first=drive(start,turn,trial,pace,home=True)
        home_s+=first['seconds']
        start=first['end']
    home=drive(start,goal,trial,pace,home=True)
    home_s+=home['seconds']
    assert home['stop_m'] <= PNC['goal_xy_tol'] and home['stop_deg'] <= PNC['goal_yaw_tol_deg']
    legs=[]
    times=dict(first=0.,row=0.,entry=0.,drive=0.,dwell=0.)
    stops=track['stations']
    for i,st in enumerate(stops):
        if i:
            dx=round(dist(track['points'][i][:2],track['points'][i+1][:2]),6)
            car=drive((0.,0.,0.),(dx,0.,0.),trial,pace,
                      overlap=overlap and i!=len(stops)-1)
            if car['stop_m']>PNC['goal_xy_tol'] or car['stop_deg']>PNC['goal_yaw_tol_deg']:
                raise RuntimeError(f"{label} 车端误差超出基线 {st['name']}")
            times['drive']+=car['seconds']
        for j,target in enumerate(st['targets']):
            if j:
                kind='row'
                delta=round(target['xyz'][2]-st['targets'][j-1]['xyz'][2],2)
            elif i:
                kind='entry'
                # 固定架面和车顶的对准残差，按历史尺度构造相同试验条件。
                delta=round(hypot(dx-car['xy'][0],(.04,.062,.086)[trial]-car['xy'][1]),6)
            else:
                kind='first'
                delta=.06
            air=fly(kind,delta,trial,vertical if j else pace)
            times[kind]+=air['seconds']
            times['dwell']+=dwell
            transfer=i>0 and j==0
            legs.append(dict(points=points,trial=trial+1,case=label,target=target['name'],action=kind,
                             air_s=air['seconds'],early_s=air['early_s'],dwell_s=dwell,
                             drive_s=car['seconds'] if transfer else 0.,
                             rest_credit_s=car['credit'] if transfer else 0.,
                             peak_v_mps=air['peak_v'],peak_a_mps2=air['peak_acc'],
                             row_overshoot_m=air['overshoot'],end_error_m=air['error_m'],
                             car_peak_mps=car['peak_v'] if transfer else None,
                             follow_m=car['follow_m'] if transfer else None,
                             stop_m=car['stop_m'] if transfer else None,
                             stop_deg=car['stop_deg'] if transfer else None))
    assert len(set(d['target'] for d in legs))==len(legs)==points
    total=sum(times.values())
    assert abs(total-sum(d['air_s']+d['drive_s']+d['dwell_s'] for d in legs))<1e-6
    row=dict(points=points,trial=trial+1,case=label,**pace.as_dict(),home_s=home_s,
             inspection_s=total,**{key+'_s':v for key,v in times.items()})
    for key in ('follow_m','stop_m','stop_deg','end_error_m','row_overshoot_m','peak_v_mps','peak_a_mps2','car_peak_mps'):
        values=[d[key] for d in legs if d[key] is not None]
        for stat,val in [('mean',np.mean(values)),('p95',np.percentile(values,95)),('max',max(values))]:
            row[key+'_'+stat]=float(val)
    return row,legs


def write(folder,name,rows):
    with (folder/name).open('w',encoding='utf-8-sig',newline='') as f:
        writer=csv.DictWriter(f,fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--loops',required=True,type=Path,help='断网 EGO 回环输出目录')
    p.add_argument('--sim',required=True,type=Path,help='本机 Orange-Sim 源码目录')
    p.add_argument('--out',required=True,type=Path)
    args=p.parse_args()
    fly=aircraft_model(args.loops)
    totals,detail=[],[]
    with TemporaryDirectory() as folder:
        drive=drive_model(compile_probe(Path(folder)),args.sim)
        for points in (15,56,42):
            for trial in range(3):
                for label,pace in scenarios():
                    row,legs=replay(points,trial,label,pace,drive,fly)
                    if label=='standard':
                        baseline=row
                    row['saved_s']=baseline['inspection_s']-row['inspection_s']
                    row['saved_home_s']=baseline['home_s']-row['home_s']
                    if label=='shadow':
                        assert row['saved_s']==row['saved_home_s']==0.
                    totals.append(row)
                    detail.extend(legs)
    args.out.mkdir(exist_ok=True,parents=True)
    write(args.out,'runs.csv',totals)
    write(args.out,'points.csv',detail)
    for points in (15,56,42):
        for label,_ in scenarios():
            rows=[r for r in totals if r['points']==points and r['case']==label]
            print(points,label,*(round(float(np.mean([r[k] for r in rows])),3)
                                  for k in ('inspection_s','saved_s','saved_home_s','follow_m_max','stop_m_max')))


if __name__=='__main__':
    main()
