"""停稳站位监护。一个实例只绑定一个车段，计数只在车姿回调内更新。"""
import math
from pathlib import Path
from collections import deque

import yaml
from orange_gates import DIGEST, LIMITS


def station_policy(track, pnc=None):
    if pnc is None:
        pnc = yaml.safe_load((Path(__file__).resolve().parents[1]/'ugv/pnc.yaml').read_text())
    profile = track['station_profile']
    edge, yaw = pnc['goal_xy_tol'], pnc['goal_yaw_tol_deg']
    if profile not in ('pnc', 'scan') or not all(
            type(v) in (int, float) and math.isfinite(v) and v > 0 for v in (edge, yaw)):
        raise ValueError('无效的站位策略或 PNC 到位容差')
    middle = edge if profile == 'pnc' else LIMITS['ugv']['scan_station_xy_m']
    return dict(end_xy_m=edge, middle_xy_m=middle, yaw_deg=yaw,
                frames=LIMITS['ugv']['station_exceed_frames'], thresholds_sha256=DIGEST,
                obstacle_frames=LIMITS['ugv']['mn_obstacle_frames'], winch='base-v1')


def station_limit(policy, index, count):
    if not 0 <= index < count:
        raise ValueError('无效站序')
    return policy['end_xy_m' if index in (0, count-1) else 'middle_xy_m']


def within(value, limit):
    # 仅容纳坐标相减和角度转换的浮点舍入误差。
    return value <= limit or math.isclose(value, limit, rel_tol=0., abs_tol=1e-12)


def deviation(pose, goal):
    dx, dy, da = (x-y for x, y in zip(pose, goal))
    return math.hypot(dx, dy), abs(math.degrees(math.atan2(math.sin(da), math.cos(da))))


class StationFault(RuntimeError):
    """第一条持续超限或无效车姿证据，保留至任务收尾。"""


class StationGate:
    def __init__(self, track, policy, index, token, *, command=None):
        self.token = token
        self.name = track['stations'][index]['name']
        nominal = track['points'][index+1]
        self.goal = tuple(nominal if command is None else command)
        # 原地转向按实测位置发车，但仍以固定站位检查 XY，不能逐段累积停靠误差。
        self.reference = (*nominal[:2], self.goal[2])
        self.xy_m = station_limit(policy, index, len(track['stations']))
        self.yaw_deg, self.frames = policy['yaw_deg'], policy['frames']
        self.last_ns = token
        self.ready = False
        self.counts = [0, 0]
        self.first = [None, None]
        self.fault = None
        self.warnings = deque()

    def reject(self, reason):
        if self.fault is None:
            self.fault = f'{self.name} 车段 {self.token} 站位监护失效，{reason}，中止任务'

    def observe(self, stamp_ns, pose):
        if self.fault or stamp_ns <= self.last_ns:
            return
        self.last_ns = stamp_ns
        if not all(map(math.isfinite, pose)):
            self.reject('车姿无效')
            return
        xy, yaw = deviation(pose, self.reference)
        exceeded = []
        for i, (name, value, limit) in enumerate((('XY', xy, self.xy_m), ('航向', yaw, self.yaw_deg))):
            if within(value, limit):
                self.counts[i], self.first[i] = 0, None
                continue
            if not self.counts[i]:
                self.first[i] = stamp_ns
            self.counts[i] += 1
            exceeded.append(f'{name} {self.counts[i]}/{self.frames} 帧，首帧 {self.first[i]} ns')
        self.ready = not exceeded
        if exceeded:
            detail = (f'{self.name} 车段 {self.token} 站位偏差 XY {xy:.4f}/{self.xy_m:g} m，'
                      f'航向 {yaw:.3f}/{self.yaw_deg:g}°，' + '，'.join(exceeded)
                      + f'，末帧 {stamp_ns} ns')
            if max(self.counts) >= self.frames:
                self.fault = detail + '，请求停车和停止飞行任务'
            else:
                self.warnings.append((detail + '，等待新车姿，暂停派发', tuple(self.counts), xy, yaw))

    def check(self, warn):
        while self.warnings:
            warn(*self.warnings.popleft())
        if self.fault:
            raise StationFault(self.fault)
        return self.ready
