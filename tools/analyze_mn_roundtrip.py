#!/usr/bin/env python3
"""MN 载机地面往返的 X、Z 离线复核。只读归档的单趟主包，不连接 ROS。"""
import argparse
from collections import Counter
import json
import os
from pathlib import Path
import sys

import numpy as np
import pandas as pd
import yaml
from rosbags.highlevel import AnyReader
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT), str(ROOT/'src/localization/map_manager/src')]
from map_manager import calib
from map_manager.roundtrip import ROUNDTRIP, load_roundtrip
from map_manager.site import load_site
from tools.uav.math_util import rotation, xyz
from tools.warehouse_common import fingerprint
from tools.mn_level_evidence import (LevelEvidence, LEVEL_EDGE, GRAVITY_EDGE, OPTIONAL,
                                     paired_ulog, FORMAL)

BASELINE = '20261220_143815_uav_mn_roundtrip_6c19cead'
SITE = {'original': 'mn_four', 'leveled': 'mn_four_level'}
LABELS = {'lio': 'FAST-LIO', 'px4': 'PX4', 'original': '原图', 'leveled': '调平图'}
HOLDS = ('出发前', '掉头前', '掉头后', '返回转向前', '恢复朝向后')
LEGS = ('OUTBOUND', 'TURN', 'INBOUND', 'RESTORE')
NAMES = ('去程', '远端掉头', '回程', '恢复朝向')
POSES = {'/fastlio/odom_world': 'uav_odom', '/mavros/local_position/odom': 'px4_map', '/ugv/pose': 'ugv_map'}
EDGES = (('map','ugv_map'), ('map','uav_map'), ('uav_map','uav_odom'))


def require(ok, message):
    if not ok:
        raise ValueError(message)


def read(path):
    return json.loads(path.read_text(encoding='utf8'))


def transform(q, t):
    mat = np.eye(4)
    mat[:3, :3] = rotation(q)
    mat[:3, 3] = t
    require(np.isfinite(mat).all(), '位姿有非有限值')
    return mat


def load_maps(folder):
    sites = {k: load_site(v, ROOT, validate_routes=False) for k, v in SITE.items()}
    meta = read(folder/'meta.json')
    lev = meta['leveling']
    for k, name, sha in [('leveled', meta['map_id'], meta['map_sha256']),
                         ('original', lev['source_id'], lev['source_sha256']['map_world.pcd'])]:
        require(name == sites[k].uav['map_id'] and sha == sites[k].uav['map_sha256'], '地图来源或指纹与场地不符')
    require(fingerprint(folder/'map_world.pcd') == meta['map_sha256'], '调平点云指纹不符')
    q = np.eye(4)
    q[:3,:3] = lev['rotation']
    require(np.allclose(q[:3,:3], rotation(lev['q_xyzw']), atol=1e-8, rtol=0), '调平矩阵与四元数不一致')
    require(sites['original'].ugv == sites['leveled'].ugv, '两图小车基准不一致')
    return sites, q


def windows(events, flight):
    """按回执配对，从原始 wall 时刻取五停四动。"""
    def selected(name):
        return [e for e in events if e['phase'] == name]
    start, end, arrived, route = map(selected, ('SAMPLE','SAMPLE_DONE','ARRIVED','ROUTE'))
    require(len(start) == len(end) == 5 and len(arrived) == 4 and len(route) == 1
            and len(selected('PARKED')) == 1 and not selected('ABORTED'), '往返阶段不完整')
    require(np.allclose(route[0]['points'], flight['track']['points']), '实测路线与该趟清单不一致')
    holds, legs = [], []
    for i, (a, b) in enumerate(zip(start, end)):
        require(a['index'] == b['index'] == i+1 and b['wall'] > a['wall']
                and b['hold_s'] >= flight['track']['sample_s'], '静止窗口顺序异常或采样不足')
        holds.append((a['wall'], b['wall']))
        if i < 4:
            action = selected(LEGS[i])
            require(len(action) == 1 and b['wall'] <= action[0]['wall'] < arrived[i]['wall']
                    <= start[i+1]['wall'], '行车窗口与回执不匹配')
            legs.append((action[0]['wall'], arrived[i]['wall']))
    require(route[0]['wall'] >= holds[0][1] and route[0]['wall'] <= legs[0][0]
            and selected('PARKED')[0]['wall'] >= holds[-1][1], '锁定起点或停车时间不符')
    return holds, legs


def read_bag(folder, sites):
    bags = sorted(folder.glob(ROUNDTRIP+'_*.bag'))
    require(len(bags) == 1, '请指定含单趟完整地面往返主包的实验目录')
    bag = bags[0]
    cfg, quality = [read(bag.with_suffix(s)) for s in ('.experiment_config.json','.recording_quality.json')]
    flight = read(folder/('flight_'+ROUNDTRIP+'.json'))
    require(cfg['prefix'] == flight['test'] == ROUNDTRIP and flight['end'] == 'SUCCEEDED', '不是已完成的地面往返')
    require(quality['bag_sha256'] == cfg['bag_sha256'] == fingerprint(bag) and quality['state'] != 'bad',
            '主包指纹或质量异常')
    actual = next((k for k, s in sites.items() if s.site_id == flight['site_id']), None)
    require(actual is not None, '非 MN 新旧场地')
    site = sites[actual]
    # 早期调平实验与普通 XZ 共用长路线。仅离线按归档指纹识别旧版。
    track, revision = load_roundtrip(site)
    if flight.get('level_ev') and flight['route_revision'] != revision:
        track, revision = load_roundtrip(site, level_ev=True)
    require(flight['map_id'] == cfg['map_id'] == site.uav['map_id'] and
            flight['site_signature'] == site.signature and flight['track']['sample_s'] == track['sample_s'] and
            flight['map_sha256'] == site.uav['map_sha256'] and revision == flight['route_revision']
            and flight['track']['calibration_sha256'] == site.calibration_sha256
            and np.allclose(track['points'][1][:2], flight['track']['points'][1][:2]), '机图、标定或路线版本不符')
    events = [json.loads(s) for s in (folder/'progress.jsonl').read_text().splitlines() if s.strip()]
    holds, legs = windows(events, flight)
    evidence = LevelEvidence() if flight.get('level_ev') else None
    if evidence:
        require(actual == 'leveled','调平外部定位必须使用调平场地')
    raw = {k: [] for k in POSES}
    formal_ns = []
    tf, counts = {}, Counter()
    states = {'/mavros/state': lambda m: m.connected and not m.armed,
              '/mavros/extended_state': lambda m: m.landed_state == 1,
              '/winch/state': lambda m: m.data == 'OFF', '/winch/duty': lambda m: m.data == 0}
    topics = set(raw) | set(states) | {'/tf','/tf_static','/map/site_config','/uav_reloc/result'}
    with AnyReader([bag]) as reader:
        wanted = topics.union(OPTIONAL) if evidence else topics
        for conn, receipt, blob in reader.messages(connections=[c for c in reader.connections if c.topic in wanted]):
            topic = conn.topic
            counts[topic] += 1
            m = reader.deserialize(blob, conn.msgtype)
            if evidence:
                evidence.add(topic,m,receipt)
                if topic in OPTIONAL:
                    continue
            if topic in states:
                require(states[topic](m), '着地上锁或绞盘状态异常 '+topic)
            elif topic in raw:
                require(m.header.frame_id == POSES[topic], '坐标系异常 '+topic)
                stamp = m.header.stamp
                p = m.pose if topic == '/ugv/pose' else m.pose.pose
                o = p.orientation
                if topic == FORMAL:
                    formal_ns.append(stamp.sec*10**9+stamp.nanosec)
                raw[topic].append([stamp.sec+stamp.nanosec*1e-9, *xyz(p.position), o.x,o.y,o.z,o.w])
            elif topic == '/map/site_config':
                require(m.session_id == flight['session_id'] and m.site_signature == flight['site_signature']
                        and m.uav_map_sha256 == flight['map_sha256'] and m.site_id == site.site_id
                        and m.ugv_map_id == site.ugv['map_id'] and m.ugv_floor_id == site.ugv['floor_id'],
                        '录包场地与任务会话不符')
            elif topic == '/uav_reloc/result':
                rel = json.loads(m.data)
                require(rel['ok'] and rel['confirmed'] and Path(rel['map']).name == flight['map_id'], '重定位未确认或机图不符')
                require(bool(rel.get('level_ev')) == bool(evidence),'主包与任务外部定位模式不符')
                t = rel['transform']
                locked = transform(t['q_xyzw'], t['translation'])
            else:
                for edge in m.transforms:
                    name = (edge.header.frame_id.strip('/'), edge.child_frame_id.strip('/'))
                    if name in EDGES or evidence and name in (LEVEL_EDGE,GRAVITY_EDGE):
                        mat = transform(edge.transform.rotation, xyz(edge.transform.translation))
                        require(np.allclose(tf.setdefault(name, mat), mat, rtol=0, atol=1e-8),
                                '本趟固定变换发生变化 '+str(name))
    for topic in topics:
        require(counts[topic] and counts[topic] == quality['write_counts'].get(topic), '缺少话题或写入计数不符 '+topic)
    require(all(key in tf for key in EDGES), '完整车机 TF 链缺失')
    for key, matrix in zip(EDGES, (calib.se2(**site.ugv['map_from_ugv_map']),
                                  calib.se2(**site.uav['map_from_uav_map']), locked)):
        require(np.allclose(tf[key], matrix, rtol=0, atol=1e-8), '场地或重定位变换不符 '+str(key))
    if evidence:
        evidence.verify(flight['session_id'],rel,tf,counts,quality['write_counts'])
    for key in raw:
        a = np.asarray(raw[key])
        require(np.isfinite(a).all() and np.all(np.diff(a[:,0]) > 0), '无效数据或时间戳倒退 '+key)
        raw[key] = a
    return dict(bag=bag, flight=flight, evidence=evidence, formal_ns=np.asarray(formal_ns), actual=actual, holds=holds, legs=legs, raw=raw, tf=tf,
                sha=cfg['bag_sha256'], quality=quality['state'])


def maps_from_odom(sites, q, actual, lock):
    # q 只在原生机图间作用。每版再独立乘自己的车机外参，不能直接旋转联合图。
    original = lock if actual == 'original' else q.T @ lock
    return {key: calib.se2(**site.uav['map_from_uav_map']) @ (original if key == 'original' else q @ original)
            for key, site in sites.items()}


def summarize(run, sites, q, lever):
    lio, px, car = (run['raw'][k] for k in POSES)
    keep = (lio[:,0] >= max(px[0,0],car[0,0])) & (lio[:,0] <= min(px[-1,0],car[-1,0]))
    lio = lio[keep]
    t = lio[:,0]
    def interp(a):
        return np.column_stack([np.interp(t,a[:,0],v) for v in a[:,1:4].T])
    def mask(w):
        return (t >= w[0]) & (t < w[1])
    h, legs = [[mask(w) for w in run[k]] for k in ('holds','legs')]
    require(all(m.any() for m in h+legs), '阶段缺测，无法计算完整往返')
    tf = run['tf']
    points = np.asarray(run['flight']['track']['points'])
    u = points[1,:2]-points[0,:2]
    length = np.linalg.norm(u)
    require(length > 0, '实测单程无效')
    u /= length
    axis = tf[EDGES[0]][:3,:2] @ u
    s = (interp(car)[:,:2]-points[0,:2]) @ u
    reference = lio[:,1:4]+Rotation.from_quat(lio[:,4:]).apply(lever)
    mats = maps_from_odom(sites, q, run['actual'], tf[EDGES[2]])
    local = (mats[run['actual']][:3,:3].T @ axis)[:2]
    local /= np.linalg.norm(local)
    px4 = interp(px)
    X = {'lio': reference[:,:2] @ local, 'px4': px4[:,:2] @ local}
    Z = {'lio': reference[:,2], 'px4': px4[:,2]}
    for key, mat in mats.items():
        mapped = reference @ mat[:3,:3].T + mat[:3,3]
        X[key], Z[key] = mapped @ axis, mapped[:,2]

    def med(a, i):
        values = a[h[i] & np.isfinite(a)]
        return float(np.median(values)) if len(values) else np.nan
    samples = pd.DataFrame(dict(time_s=t-t[0], car_x_m=s, phase='间隔'))
    for m, name in zip(h+legs, HOLDS+NAMES):
        samples.loc[m,'phase'] = name
    evidence = run.get('evidence')
    labels = LABELS.copy()
    if evidence:
        stamps = run['formal_ns'][keep]
        evidence.details(samples,stamps,reference,px4,px,h[0])
        X['raw'],Z['raw'] = evidence.project_raw(stamps,lever,local)
        labels.update(raw='原始里程计',lio='调平里程计')
    run['labels'] = labels
    holds, straight, bins = [], [], []
    for key in labels:
        x = X[key]-med(X[key],0)
        z = 100*(Z[key]-med(Z[key],0))
        samples[key+'_x_m'], samples[key+'_z_cm'] = x, z
        samples[key+'_dx_cm'] = np.nan
        for j, title in enumerate(HOLDS):
            selected = z[h[j] & np.isfinite(z)]
            holds.append(dict(frame=key, stage=title, n=len(selected), car_x_m=med(s,j), x_m=med(x,j),
                              z_cm=med(z,j), z_iqr_cm=np.ptp(np.percentile(selected,[25,75])) if len(selected) else np.nan))
        for j in (0,2):
            # 转向时机体相对底盘绕转，直行段分别使用本段出发静置窗消除车顶固定偏置。
            diff = 100*((x-med(x,j))-(s-med(s,j)))
            samples.loc[legs[j],key+'_dx_cm'] = diff[legs[j]]
            use = legs[j] & (s>1) & (s<np.floor(length)-1)
            use &= np.isfinite(x) & np.isfinite(z)
            enough = len(np.unique(s[use])) >= 2
            require(enough or key=='raw', '缺少有效直行区间')
            slope = np.polyfit(s[use], z[use], 1)[0] if enough else np.nan
            dx = 100*((med(x,j+1)-med(x,j))-(med(s,j+1)-med(s,j)))
            straight.append(dict(frame=key, leg=NAMES[j], x_m=med(x,j+1)-med(x,j), dx_cm=dx,
                                 dz_cm=med(z,j+1)-med(z,j), slope_cm_m=slope,
                                 moving_abs_dx_p95_cm=np.percentile(abs(diff[use]),95) if enough else np.nan))
        for k in range(1, int(length)-1):
            # 去回共用同一个车图 X 坐标。减去各自的分箱内线性趋势，消除采样位置不重合的影响。
            a, b = [m & (s>=k) & (s<k+1) for m in (legs[0], legs[2])]
            values = []
            for m in (a,b):
                m = m & np.isfinite(z)
                values.append(np.polyval(np.polyfit(s[m]-k-.5, z[m], 1), 0)
                              if m.any() and s[m].min() <= k+.5 <= s[m].max() and np.ptp(s[m])>0 else np.nan)
            bins.append(dict(frame=key,x_m=k+.5,out_cm=values[0],back_cm=values[1],
                             back_minus_out_cm=values[1]-values[0]))
    run.update(samples=samples, stops=pd.DataFrame(holds), segments=pd.DataFrame(straight),
               bins=pd.DataFrame(bins), length=length, lever=lever)
    return run


def source(run, key):
    if key in SITE:
        return LABELS[key]+('实录变换' if run['actual'] == key else '同包换算')
    return run['labels'][key]+' 本地'


def plots(run, baseline, dest):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.font_manager import fontManager
    fonts = ['Microsoft YaHei','Noto Sans CJK SC','Noto Sans CJK JP','WenQuanYi Zen Hei','SimHei']
    font = next((f for f in fonts if f in {entry.name for entry in fontManager.ttflist}), None)
    require(font, '绘图需要中文字体，如 fonts-noto-cjk')
    navy = '#132e45'
    colors = dict(raw='#d58a00',lio='#845daf', px4='#587186', original='#c44d16', leveled='#00786e')
    plt.rcParams.update({'font.family':font, 'font.size':11, 'axes.unicode_minus':False,
                         'axes.spines.top':False,'axes.spines.right':False, 'axes.edgecolor':'#c9d5db',
                         'text.color':navy, 'axes.labelcolor':navy, 'xtick.color':navy,'ytick.color':navy})
    def layout(title, detail):
        fig, ax = plt.subplots(2,2,figsize=(15,9))
        fig.subplots_adjust(left=.068,right=.972,top=.82,bottom=.105,wspace=.235,hspace=.51)
        fig.text(.046,.928,title,fontsize=21,weight='bold')
        fig.text(.046,.874,detail,color='#48647b',fontsize=12)
        for a in ax.flat:
            a.set_axisbelow(True)
            a.grid(axis='y',color='#dbe4e9',linewidth=.8)
            a.axhline(0,color='#9eb5c4',lw=.9)
        return fig, ax.flat
    def heading(ax,title,ylabel,xlabel='沿走廊位置 X（m）'):
        ax.set_title(title,loc='left',pad=10,fontsize=14,weight='bold')
        ax.set_xlabel(xlabel)
        ax.set_ylabel(ylabel)
    def save(fig,name,footer):
        fig.text(.046,.024,footer,color='#48647b',fontsize=10.5)
        fig.savefig(dest/name,dpi=145,facecolor='white')
        plt.close(fig)
    def legend(ax,ncol=2):
        ax.legend(loc='best',fontsize=9.2,ncol=ncol,framealpha=.92,edgecolor='none')
    stops = run['stops']
    seg = run['segments']
    samples = run['samples']
    labels = run['labels']
    label = ('合成测试 · ' if run['flight'].get('synthetic') else '') + run['flight']['request_id'][:8]
    subtitle = f"单程 {run['length']:.2f} m     /     {source(run,'original')}、{source(run,'leveled')}     /     五段静止各取中位数"
    fig,(a,b,c,d) = layout('MN 载机往返    /    高度随走廊位置的变化     ·     '+label, subtitle)
    for ax,leg in [(a,'去程'),(b,'回程')]:
        sub = samples[samples.phase==leg]
        heading(ax,leg+'    各坐标系的相对高度','相对出发前 Z（cm）')
        for k in labels:
            ax.plot(sub.car_x_m,sub[k+'_z_cm'],color=colors[k],label=labels[k],
                    ls='--' if k in ('px4','leveled') else '-',lw=1.5,alpha=.94)
        legend(ax)
    heading(c,'调平图    去回程高度细节','相对出发前 Z（cm）')
    for leg,col in [('去程',colors['leveled']),('回程','#366cb1')]:
        sub = samples[samples.phase==leg]
        c.plot(sub.car_x_m,sub.leveled_z_cm,color=col,lw=1.2,label=leg)
    legend(c)
    heading(d,'直行段    高度对位置的拟合斜率','Z 坡度（cm/m）','正方向固定为点 1 指向折返点')
    for i,leg in enumerate(('去程','回程')):
        data = seg[seg.leg==leg].set_index('frame').loc[list(labels)]
        bars = d.bar(np.arange(len(labels))+.19*(i*2-1),data.slope_cm_m,width=.35,
                     color=['#236396','#42a598'][i],label=leg)
        for bar in bars:
            h = bar.get_height()
            if not np.isfinite(h):
                continue
            d.annotate(f'{h:.3f}',(bar.get_x()+bar.get_width()/2,h),xytext=(0,4 if h>=0 else -5),
                       textcoords='offset points',va='bottom' if h>=0 else 'top',ha='center',fontsize=9)
    d.set_xticks(range(len(labels)),list(labels.values()))
    d.margins(y=.21)
    legend(d)
    save(fig,'xz.png','X 按小车站位投影。原图与调平图共用同一趟定位数据。仅实录地图经过本趟重定位，另一幅图由已知旋转换算。')

    fig,(a,b,c,d) = layout('MN 载机往返    /    沿程位置与重复性     ·     '+label, subtitle)
    for ax,leg in [(a,'去程'),(b,'回程')]:
        heading(ax,leg+'    机体与小车沿程位移之差','机体减小车（cm）')
        sub = samples[samples.phase==leg]
        for key in SITE:
            # 将每米中位数叠加在逐帧差值上，保留真实波动。
            line = sub[key+'_dx_cm']
            group = sub.groupby(np.floor(sub.car_x_m))[['car_x_m',key+'_dx_cm']].median()
            ax.plot(sub.car_x_m,line,color=colors[key],lw=.8,alpha=.24)
            ax.plot(group.car_x_m,group[key+'_dx_cm'],marker='.',lw=1.5,color=colors[key],label=LABELS[key]+' 每米中位数')
        legend(ax)
    heading(c,'同一位置    回程 Z 减去程 Z','高度差（cm）')
    for key in SITE:
        sub = run['bins'].query('frame == @key')
        c.plot(sub.x_m,sub.back_minus_out_cm,marker='.',lw=1.5,color=colors[key],label=LABELS[key])
    legend(c)
    heading(d,'五次停车    相对出发前的高度','Z（cm）','各阶段静止窗口')
    for k in SITE:
        data = stops[stops.frame==k]
        d.plot(np.arange(5),data.z_cm,marker='o',color=colors[k],lw=1.8,label=LABELS[k])
    d.set_xticks(range(5),HOLDS)
    legend(d)
    save(fig,'repeat.png','X 位移差以每段直行开始前的静止窗口为零。浅色为逐帧值。转向单独统计，车顶安装点随车转动。小车定位不代表外部真值。')
    if baseline is None:
        return
    fig,axes = layout('MN 载机往返    /    两次独立采集对照',
                      '实线为本趟 '+label+'，虚线为历史 '+baseline['flight']['request_id'][:8]+'。两趟分别在自己的实录地图下初始化。')
    for ax,(k,leg) in zip(axes,[(k,l) for k in SITE for l in ('去程','回程')]):
        heading(ax,LABELS[k]+'    '+leg,'相对出发前 Z（cm）')
        for item,style,tag,col in [(baseline,'--','历史','#6b7d91'),(run,'-','本趟',colors[k])]:
            sub = item['samples']
            sub = sub[sub.phase==leg]
            ax.plot(sub.car_x_m,sub[k+'_z_cm'],style,color=col,lw=1.5,label=tag+' · '+source(item,k))
        legend(ax)
    save(fig,'history.png','两趟均以各自实测发车位为沿程原点。历史趟次参与过调平方向估计，跨趟结果还受停车位、初始化及安装状态影响。')


def report(run, baseline, dest):
    frames = []
    lines = ['# MN 地面往返 XZ 复核','',
             f"本趟 {run['flight']['request_id'][:8]}，单程 {run['length']:.2f} m。"
             f"实录机图 `{run['flight']['map_id']}`。"]
    original, leveled = (run['stops'].query('frame == @k').z_cm.iloc[1] for k in SITE)
    change = abs(leveled)-abs(original)
    lines += [f'掉头前相对出发前，原图 {original:+.2f} cm，调平图 {leveled:+.2f} cm。'
              f'高差绝对值{"减少" if change <= 0 else "增加"} {abs(change):.2f} cm。','',
              '![两段直行及斜率](xz.png)','', '![沿程位移差与往返重复性](repeat.png)','']
    if run['flight'].get('synthetic'):
        lines.insert(1, '**断网合成运动与模拟飞控数据，仅用于软件验收。**')
    if run.get('evidence'):
        lines += run['evidence'].report(run,dest)
        lines += ['', '## PX4 融合与复位', '', *paired_ulog(run['bag'].parent, run['bag'],run['sha'],dest),'']
    if baseline is not None:
        lines.extend(['![独立趟次对照](history.png)',''])
    for tag, item in [('本趟',run),('历史',baseline)]:
        if item is None:
            continue
        lines += ['## '+tag+' '+item['flight']['request_id'][:8], '',
                  '| 来源 | 去程 X 差 cm | 回程 X 差 cm | 去程 Z 坡度 cm/m | 回程 Z 坡度 cm/m | 同位置 Z 差绝对值中位 cm |',
                  '|---|---:|---:|---:|---:|---:|']
        for k in item['labels']:
            a,b = item['segments'].query('frame == @k').itertuples()
            diff = item['bins'].query('frame == @k').back_minus_out_cm.abs()
            require(k=='raw' or diff.notna().any(), '两段直行没有共同取样位置')
            lines.append(f'| {source(item,k)} | {a.dx_cm:+.2f} | {b.dx_cm:+.2f} | '
                         f'{a.slope_cm_m:+.3f} | {b.slope_cm_m:+.3f} | {diff.median():.2f} |')
        lines += ['', '| 高度变化 cm | '+' | '.join(HOLDS)+' |','|---|---:|---:|---:|---:|---:|']
        for k in item['labels']:
            values = item['stops'].query('frame == @k').z_cm
            lines.append('| '+source(item,k)+' | '+' | '.join(f'{x:+.2f}' for x in values)+' |')
        lines += ['',f"原包 `{item['bag']}`，质量 {item['quality']}，SHA-256 `{item['sha']}`。",
                  f"路线 `{item['flight']['route_revision']}`，实录机图 `{item['flight']['map_id']}`。",
                  f"杆臂 FLU（m）`{item['lever'].tolist()}`，取自 `{item['control']}`。",'']
        frames.append(item['segments'].assign(run=tag, actual_map=item['actual']))
    lines += ['## 口径和局限','',
              '- 使用消息头时间，PX4 和车位在共同时间范围内插值到 FAST-LIO。用机体姿态旋转杆臂，将雷达 IMU 位置换算至机体控制点。按本趟 6DoF 和两套车机外参换算，未重跑另一张图的 ICP。',
              '- X 正向从实测起点指向折返点。直行 X 差为两端静止窗口的机体位移减小车位移。返回方向仍使用这个正向。掉头会移动机体参考点，首尾闭环请比较恢复朝向后与出发前。动态差还受消息时延影响。',
              '- Z 相对出发前。按沿程 1 m 至单程向下取整再减 1 m 的区间拟合直行斜率，两程均沿同一 X 轴。每米内分别用该段样本线性拟合到米格中心，缺少包围中心的样本时留空。',
              '- FAST-LIO 和 PX4 仅按水平投影取沿程方向，保留各自局部 Z。PX4 可能融合外部位姿。历史 6c19cead 参与过调平估计，本次对照不能证明独立物理水准、实飞或降落精度。']
    if run.get('evidence'):
        lines += ['- 原始里程计只取有同戳记录的帧。调平里程计和调平图共用竖直轴，曲线重合符合变换定义。缺测数值留空。']
        lines = [s.replace('nan','缺测') if s.startswith('|') else s for s in lines]
    for key in ('samples','stops','segments','bins'):
        run[key].to_csv(dest/(key+'.csv'),index=False,float_format='%.8f')
    pd.concat(frames).to_csv(dest/'comparison.csv',index=False,float_format='%.8f')
    (dest/'总结.md').write_text('\n'.join(lines)+'\n', encoding='utf8')
    print('\n'.join(lines[:4]))
    print(run['segments'].round(4).to_string(index=False))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('trip', type=Path, help='已归档的完整往返实验目录')
    parser.add_argument('--map-dir', type=Path, help='调平地图目录，含 meta.json 和原始二进制 PCD')
    parser.add_argument('--history', type=Path, help='12 月 20 日基准趟目录')
    parser.add_argument('--control-config', type=Path, help='本趟杆臂配置，默认优先趟内 uav.yaml')
    parser.add_argument('--out', type=Path, required=True, help='新输出目录，拒绝覆盖')
    args = parser.parse_args()
    try:
        folder = args.trip.resolve()
        lib = next((p.parent for p in folder.parents if p.name=='log'),None)
        if lib is None and os.getenv('LOG_ANALYSIS_DIR'):
            lib = Path(os.environ['LOG_ANALYSIS_DIR']).expanduser()
        mp = args.map_dir
        if not lib and mp:
            lib = next((p.parent for p in mp.resolve().parents if p.name == 'outputs'), None)
        if not mp and lib:
            mp = lib/'outputs/2026-12-24/1224MN单走廊调平'/load_site(SITE['leveled']).uav['map_id']
        require(mp is not None, '请用 --map-dir 指定调平机图')
        sites,q = load_maps(mp)
        history = args.history
        if history is None and lib:
            history = lib/'log/2026-12-19至20_仓库实验/01_任务与手飞/nav_test'/BASELINE
        def analyze(path, control=None):
            run = read_bag(path,sites)
            if control is None:
                control = path/'uav.yaml'
                if not control.exists() and lib and run['flight']['request_id'].startswith('6c19cead'):
                    control = lib/'outputs/2026-12-20'/BASELINE/'control-config.yaml'
                if not control.exists():
                    control = ROOT/'tools/uav/uav.yaml'
                    print('地面趟无单独控制快照，采用工作区杆臂，请与本趟安装核对。')
            lever = np.asarray(yaml.safe_load(control.read_text())['lever_body'],float)
            require(lever.shape == (3,) and np.isfinite(lever).all(), '杆臂无效')
            run['control'] = control
            return summarize(run,sites,q,lever)
        require(not args.out.exists(), '输出目录已存在，请指定新目录')
        run = analyze(folder,args.control_config)
        base = None
        if not run['flight']['request_id'].startswith('6c19cead'):
            require(history is not None,'请用 --history 指定 12 月 20 日往返实验目录')
            base = analyze(history)
            require(base['flight']['request_id'].startswith('6c19cead') and base['actual']=='original',
                    '历史对照须为 12 月 20 日 6c19cead')
        args.out.mkdir(parents=True)
        plots(run,base,args.out)
        report(run,base,args.out)
        print('输出目录',args.out)
    except (OSError, ValueError, KeyError, IndexError, TypeError) as exc:
        parser.error(str(exc))


if __name__ == '__main__':
    main()
