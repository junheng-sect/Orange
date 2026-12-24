"""载机实验附加证据。仅由离线复盘程序读取，不参与行车控制。"""
import json
from pathlib import Path

import numpy as np
import pandas as pd
from scipy.spatial.transform import Rotation

from tools.uav.math_util import rotation, xyz
from tools.warehouse_common import fingerprint

RAW = '/fastlio/odom_world_raw'
EV = '/mavros/vision_pose/pose_cov'
FORMAL = '/fastlio/odom_world'
LOCAL = '/mavros/local_position/odom'
VEL = '/fastlio/velocity_world'
START = '/fastlio/level_start'
ESTIMATOR = '/mavros/estimator_status'
OPTIONAL = (RAW, EV, VEL, START, ESTIMATOR)
LEVEL_EDGE = ('uav_odom','uav_odom_raw')
GRAVITY_EDGE = ('uav_odom_raw','camera_init')


def pose_values(m):
    p = m.pose.pose
    q = p.orientation
    return np.r_[xyz(p.position), q.x,q.y,q.z,q.w]


class LevelEvidence:
    def __init__(self):
        self.rows = {topic:{} for topic in (*OPTIONAL, FORMAL, LOCAL)}
        self.notes = []
        self.start = None
        self.gravity = {}

    def add(self, topic, msg, receipt):
        if topic == START:
            self.start = json.loads(msg.data)
        elif topic == '/tf_static':
            for t in msg.transforms:
                key = (t.header.frame_id.strip('/'), t.child_frame_id.strip('/'))
                if key in (LEVEL_EDGE, GRAVITY_EDGE):
                    stamp = t.header.stamp
                    self.gravity[key] = stamp.sec*10**9+stamp.nanosec
        elif topic in self.rows:
            stamp = msg.header.stamp
            key = stamp.sec*10**9+stamp.nanosec
            if topic in (EV, VEL, RAW):
                expected = 'uav_odom_raw' if topic == RAW else 'uav_odom'
                if msg.header.frame_id != expected:
                    raise ValueError('实验观测坐标系错误 '+topic)
            if topic == ESTIMATOR:
                values = {k:bool(getattr(msg,k)) for k in msg.__dataclass_fields__
                          if k.startswith('attitude_status_flag') or k.endswith('_flag')}
            elif topic == VEL:
                values = xyz(msg.vector)
            else:
                values = pose_values(msg)
            self.rows[topic][key] = (receipt, values)

    def verify(self, session, result, tf, counts, written):
        lock = result['level_ev']
        if lock['session_id'] != session:
            raise ValueError('重定位与本趟会话不符')
        self.lock = lock
        self.Q = rotation(lock['q_xyzw'])
        original = result['raw_transform']
        edge = tf[('uav_map','uav_odom')]
        if not (np.allclose(edge[:3,:3] @ self.Q,rotation(original['q_xyzw']),rtol=0,atol=1e-8)
                and np.allclose(edge[:3,3],original['translation'],rtol=0,atol=1e-8)
                and np.allclose(edge[2,:3],[0,0,1],rtol=0,atol=1e-8)):
            raise ValueError('完整重定位与调平分解不一致')
        for key in (LEVEL_EDGE,GRAVITY_EDGE):
            if key not in tf:
                self.notes.append('缺少静态边 '+' ← '.join(key))
            elif (self.gravity[key] != lock['gravity_ns'] or np.any(tf[key][:3,3])
                  or key == LEVEL_EDGE and not np.allclose(self.Q,tf[key][:3,:3],atol=1e-8,rtol=0)):
                raise ValueError('调平静态变换或初始化时间不一致')
        if self.start and (self.start['session_id'] != session or self.start['gravity_ns'] != lock['gravity_ns']):
            raise ValueError('调平首帧来自其他初始化')
        for topic in OPTIONAL:
            if not counts[topic] or counts[topic] != written.get(topic):
                self.notes.append('缺少记录或读回计数不符 '+topic)
            elif topic != START and counts[topic] != len(self.rows[topic]):
                self.notes.append('存在重复时间戳 '+topic)
        formal = self.rows[FORMAL]
        for topic in (RAW,EV,VEL):
            lost = len(formal.keys()-self.rows[topic].keys())
            if lost:
                self.notes.append(f'{topic} 缺 {lost} 个正式位姿对应的时间戳')
        for topic in (RAW,EV):
            common = sorted(formal.keys() & self.rows[topic].keys())
            if not common:
                continue
            a,b = (np.array([self.rows[k][t][1] for t in common]) for k in (topic,FORMAL))
            q = self.Q if topic == RAW else np.eye(3)
            if not (np.allclose(a[:,:3] @ q.T,b[:,:3],rtol=0,atol=1e-8)
                    and np.allclose(q @ Rotation.from_quat(a[:,3:]).as_matrix(),
                                    Rotation.from_quat(b[:,3:]).as_matrix(),rtol=0,atol=1e-8)):
                self.notes.append(f'{topic} 与正式位姿不一致，请核查本趟输入')
        if self.start and not (self.start['gravity_ns'] <= self.start['first_raw_ns']
                <= self.start['first_level_ns'] <= min(formal)
                and self.start['lock_received_ns'] <= self.start['published_ns']):
            self.notes.append('首帧记录顺序异常')

    def project_raw(self, stamps, lever, local_axis):
        # 仅按精确同戳配对，不用逆变换伪造未录到的原始位置。
        rows = self.rows[RAW]
        present = np.array([t in rows for t in stamps])
        out = np.full((len(stamps),3),np.nan)
        if present.any():
            a = np.array([rows[t][1] for t in stamps if t in rows])
            out[present] = a[:,:3]+Rotation.from_quat(a[:,3:]).apply(lever)
        axis = (self.Q.T @ np.r_[local_axis,0.])[:2]
        axis /= np.linalg.norm(axis)
        return out[:,:2] @ axis, out[:,2]

    def details(self, samples, stamps, reference, px, local, origin):
        delta = px-reference
        delta -= np.median(delta[origin],axis=0)
        for i,axis in enumerate('xyz'):
            samples['px4_minus_level_'+axis+'_cm'] = delta[:,i]*100
        samples['px4_minus_level_xy_cm'] = np.linalg.norm(delta[:,:2],axis=1)*100
        samples['stamp_ns'] = stamps
        for k,name in ((FORMAL,'level'),(RAW,'raw'),(EV,'ev'),(LOCAL,'px4')):
            rows = self.rows[k]
            recorded = np.array(sorted(rows))
            lag = [(rows[t][0]-int(t))*1e-6 for t in recorded]
            if k == LOCAL:
                samples['px4_bag_age_ms'] = np.interp(stamps,recorded,lag)
                # 机头角用最短角差，原始和正式里程计的姿态均已包含安装外参。
                y = Rotation.from_quat(local[:,4:]).as_euler('ZYX')[:,0]
                samples['px4_yaw_deg'] = np.rad2deg(np.interp(stamps,recorded,np.unwrap(y)))
            else:
                samples[name+'_bag_age_ms'] = [(rows[t][0]-int(t))*1e-6 if t in rows else np.nan for t in stamps]
                if recorded.size:
                    y = Rotation.from_quat([rows[t][1][3:] for t in recorded]).as_euler('ZYX',degrees=True)[:,0]
                    yaw = dict(zip(recorded,y))
                    samples[name+'_yaw_deg'] = [yaw.get(t,np.nan) for t in stamps]
        samples['yaw_difference_deg'] = (samples.px4_yaw_deg-samples.level_yaw_deg+180)%360-180

    def report(self, run, dest):
        rows = run['samples']
        (dest/'level_start.json').write_text(json.dumps(dict(start=self.start,lock=self.lock,notes=self.notes),
                                                         ensure_ascii=False,indent=2)+'\n')
        lines = ['', '## 调平外部定位', '', f"本次倾角 {self.lock['tilt_deg']:.5f}°。"]
        if self.start:
            elapsed = (self.start['published_ns']-self.start['gravity_ns'])*1e-9
            lines.append(f'重力初始化时间戳至调平首帧发布相差 {elapsed:.3f} s。时间明细见 level_start.json。')
        if self.notes:
            lines += ['','**观测不完整或不一致，以下统计仅使用有效样本。**',*('- '+n for n in self.notes)]
        else:
            lines += ['原始、正式、MAVROS 三路同戳位姿和调平变换一致。']
        lines += ['', '以出发窗口的 PX4 减调平控制点位置差为原点补偿。下表为绝对差的第 95 百分位。','',
                  '| 阶段 | 水平 cm | 高度 cm | 航向 ° |','|---|---:|---:|---:|']
        for phase, part in rows.groupby('phase',sort=False):
            if phase == '间隔':
                continue
            values = part[['px4_minus_level_xy_cm','px4_minus_level_z_cm','yaw_difference_deg']].abs().quantile(.95)
            lines.append('| '+phase+' | '+' | '.join(f'{v:.3f}' for v in values)+' |')
        lines += ['', '两次转向按各自运动窗口统计高度峰峰值，包含参考点绕车体旋转及制动。']
        for phase in ('远端掉头','恢复朝向'):
            part = rows[rows.phase==phase]
            values = []
            for key,name in (('raw','原始'),('lio','调平'),('px4','PX4')):
                data = part[key+'_z_cm'].dropna()
                if len(data)>1:
                    values.append(f'{name} {np.ptp(data.to_numpy()):.2f} cm')
            lines.append('- '+phase+'，'+'，'.join(values))
        lines += ['', '下列时差为 bag 接收时间减消息头时间，包含链路、时钟和记录延迟，不能单独代表 EKF2 融合延迟。']
        for k in ('raw','level','ev','px4'):
            lag = rows[k+'_bag_age_ms'].dropna()
            if len(lag):
                lines.append(f'- {k} 中位 {lag.median():.2f} ms，P95 {lag.quantile(.95):.2f} ms')
        if self.rows[ESTIMATOR]:
            pd.DataFrame([dict(stamp_ns=t,**row) for t,(_,row) in self.rows[ESTIMATOR].items()]).to_csv(
                dest/'estimator_status.csv',index=False)
        return lines


def paired_ulog(folder, bag, digest, dest):
    """只分析归档工具已配对、双文件指纹正确且有时间交集的 ULog。"""
    manifest = folder/'manifest.json'
    unavailable = ['无已核验的配对 ULog，无法确认 EV 实际融合、创新量和 EKF2 复位。']
    if not manifest.is_file():
        return unavailable
    meta = json.loads(manifest.read_text())
    pair = meta.get('pairing') or {}
    name = pair.get('ulog')
    if (meta.get('status')!='paired' or pair.get('matches') is not True or not name
            or Path(name).name != name or not name.endswith('.ulg')):
        return unavailable
    hashes = {f['name']:f['sha256'] for f in meta['files']}
    if (hashes.get(bag.name)!=digest or not (folder/name).is_file()
            or hashes.get(name)!=fingerprint(folder/name)):
        return ['配对文件指纹不符，跳过 ULog。']
    try:
        from pyulog import ULog
    except ImportError:
        return ['已配对 ULog，缺少 pyulog，未检查实际融合与复位。']
    fields = {
        'estimator_status_flags': ('cs_ev_pos','cs_ev_hgt','cs_ev_yaw','cs_ev_vel'),
        'estimator_innovations': ('ev_hpos[0]','ev_hpos[1]','ev_vpos'),
        'estimator_aid_src_ev_hgt': ('fused','innovation','innovation_rejected','test_ratio'),
        'vehicle_local_position': ('xy_reset_counter','z_reset_counter','heading_reset_counter'),
        'vehicle_visual_odometry': ('reset_counter','timestamp_sample'),
        'estimator_selector_status': ('primary_instance',)}
    window = meta.get('window') or {}
    if not all(k in window for k in ('start_ns','end_ns','offset_ns')):
        return unavailable
    log = ULog(str(folder/name),message_name_filter_list=list(fields))
    lines = []
    for stream in log.data_list:
        a = stream.data
        ns = a['timestamp'].astype(np.int64)*1000+window['offset_ns']
        use = (ns>=window['start_ns']) & (ns<=window['end_ns'])
        if not use.any():
            continue
        values = []
        data = dict(stamp_ns=ns[use])
        for k in fields[stream.name]:
            if k not in a:
                continue
            data[k] = a[k][use]
            x = data[k][np.isfinite(data[k])].astype(float)
            if not len(x):
                continue
            if k.startswith('cs_') or k in ('fused','innovation_rejected'):
                values.append(f'{k} 置位比例 {np.mean(x!=0)*100:.1f}%')
            elif k.endswith('counter'):
                values.append(f'{k} 变化 {np.count_nonzero(np.diff(x))} 次')
            elif k=='timestamp_sample':
                valid = data[k]>0
                if valid.any():
                    age = a['timestamp'][use][valid].astype(float)-data[k][valid]
                    values.append(f'外部观测时间差中位 {np.median(age)/1000:.2f} ms')
            elif k=='primary_instance':
                values.append('主实例 '+str(np.unique(x).astype(int).tolist()))
            else:
                unit = '' if k=='test_ratio' else ' m'
                values.append(f'{k} 绝对值 P95 {np.percentile(abs(x),95):.4f}{unit}')
        if values:
            tag = f'{stream.name}_{stream.multi_id}'
            pd.DataFrame(data).to_csv(dest/(tag+'.csv'),index=False)
            lines.append('- '+tag+'，'+'，'.join(values))
    if not lines:
        return unavailable
    return [f'配对文件 {name}，按 TIMESYNC 截取主包时间窗。各实例分开统计，未列出的字段无有效数据。',*lines]
