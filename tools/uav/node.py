#!/usr/bin/env python3
"""单机控制。uav_odom 与 PX4 共享 ENU 轴，只补偿位置原点差。"""
import argparse
import json
import os
import queue
import threading
from collections import deque
from math import radians
from pathlib import Path
from types import SimpleNamespace
import numpy as np
import yaml
from math_util import (Alignment, Spline, brake_step, cloud_xyz, follow_step, line_step,
                       reference, rotation, rz, turn, wrap, xyz, yaw, validate)
from p2_landing import RoofAlignment
from inspection_pace import RowEvidence, inspection_actions, pace_profile
from mn_pace import ENV, Pace, current
from roof_feed import RoofFeed
from orange_gates import LIMITS

Z = np.array([0., 0., 1.])
ZERO = np.zeros(3)
ROW_ACTIONS = ('row', 'row_timed')
norm = np.linalg.norm


def held_since(start, condition, now):
    if not condition:
        return None
    return now if start is None else start


REASONS = {
    'START_OCCUPIED': '起点或悬停交接区域被占用',
    'GOAL_OCCUPIED': '目标被占用',
    'PATH_BLOCKED': '航段碰撞检查未通过',
    'MAP_UNKNOWN': '航段空间证据不足',
    'OUT_OF_BOUNDS': '目标或航段越界',
    'MAP_STALE': '地图或定位未就绪',
    'OPTIMIZATION_FAILED': '轨迹优化失败',
    'PLANNING_TIMEOUT': '未收到可用轨迹',
}


class Control:
    def __init__(self, cfg, pace=None):
        self.pending_segment = self.goal_stamp = None
        self.on_reject = lambda data: None
        self.pace = pace or Pace()
        self.inspection = self.trajectory_end = self.entry = None
        self.evidence = RowEvidence()
        self.progress = lambda **fields: None
        self.c, self.align = validate(cfg), Alignment(cfg)
        self.state, self.mode, self.phase = 'IDLE', '', ''
        self.armed = self.connected = self.ready = self.released = False
        self.fcu_at = self.px_at = self.lio_at = self.ext_at = self.status_at = 0.
        self.ground = self.air = False
        self.pre = self.touch = self.map_tf = self.ground_z = None
        self.p = self.v = self.measured = self.speed = self.follow_acc = ZERO
        self.rel_feed = RoofFeed(lambda text: self.warn(text))
        self.follow_lease, self.follow_why = '', ''
        self.revoked_leases = set()
        self.rel_tf = self.follow_pose = None
        self.follow_cutoff = 0.
        self.alignment = None
        self.settled_at = None
        self.a = self.heading = 0.

    def fresh(self, now, stamp, timeout=None):
        return stamp > 0 and -self.c.future_tolerance_s <= now-stamp <= (timeout or self.c.odom_timeout_s)

    def inside(self, p):
        if not (np.all(p >= self.c.bounds_min) and np.all(p <= self.c.bounds_max)):
            return False
        if self.map_tf is None:
            return not hasattr(self.c, 'warehouse_min_m')
        point = self.map_tf[0] @ p + self.map_tf[1]
        if hasattr(self.c, 'warehouse_min_m'):
            return np.all(point >= self.c.warehouse_min_m) and np.all(point <= self.c.warehouse_max_m)
        return point[2] <= self.c.max_map_z

    def heartbeat(self, now, mode, armed, connected):
        if armed and not self.armed:
            self.arm_at = now
        if (self.mode == 'OFFBOARD' and mode != 'OFFBOARD') or (self.phase == 'prepare'
                and (not armed or mode not in ('POSCTL', 'OFFBOARD'))):
            self.stop(True)
        self.fcu_at, self.mode, self.armed, self.connected = now, mode, armed, connected
        if not armed:
            self.released = False

    def segment_result(self, data):
        if (self.phase != 'ego' or self.pending_segment is None or not isinstance(data, dict)
                or any(type(data.get(k)) is not int for k in ('sec','nsec'))
                or (data['sec'],data['nsec']) != self.pending_segment
                or data.get('row') is not (self.inspection in ROW_ACTIONS)
                or not isinstance(data.get('code'), str) or data['code'] not in REASONS):
            return
        self.reject(data)

    def reject(self, data):
        reason = REASONS[data['code']] + '，取消目标并刹停悬停'
        event = dict(data, detail=reason, goal_stamp=self.goal_stamp,
                     task=os.environ.get('ORANGE_EGO_TASK'), inspection=self.inspection)
        self.stop(warning=reason)
        self.on_reject(event)

    def stop(self, release=False, *, warning=None):
        self.pending_segment = None
        self.inspection = self.trajectory_end = self.entry = None
        self.evidence.reset()
        if warning:
            self.warn(warning)
        if self.follow_lease:
            self.revoked_leases.add(self.follow_lease)
            self.follow_lease, self.follow_why = '', warning or '随动已停止'
            self.rel_tf = self.follow_pose = None
            self.rel_feed.reset()
        self.alignment = None
        self.cancel()
        if release or self.state == 'IDLE' or self.phase == 'prepare' or self.touch is not None:
            self.state, self.phase, self.released = 'IDLE', '', True
            self.touch = self.pre = self.ground_z = None
        elif self.phase != 'brake':
            self.p, v, self.a = self.actual
            # 退出下压立即定高，重复 stop 也不能把实测下降速度重新送回飞控。
            self.v = ZERO if self.phase == 'press' else v
            self.state, self.phase, self.press = 'HOVER', 'brake', None
        self.acc, self.follow_acc, self.settled_at = None, ZERO, None

    def release_entry(self, now, lease_id, token, at, goal):
        """正常交接先收回当前随动许可，制动延续上一帧位置速度指令。"""
        if ('entry' not in inspection_actions(self.pace) or not self.follow_lease or self.follow_lease != lease_id
                or (self.pace.d05s2c3t and self.rel_yaw_mode != 1)  # YAW_MAP_FIXED，端墙不交接
                or type(token) is not int or token <= 0 or not self.fresh(now, at, self.c.follow_timeout_s)
                or self.state != 'FOLLOWING' or not self.fresh(now, self.begin, self.c.follow_timeout_s)
                or not self.ready or not self.armed or self.mode != 'OFFBOARD'
                or not self.rel_feed.ready(now)):
            return False
        if not isinstance(goal, list) or len(goal) != 4 or any(
                type(x) not in (int, float) or not np.isfinite(x) for x in goal):
            return False
        self.revoked_leases.add(lease_id)
        self.follow_lease, self.follow_why = '', '换列后正常交接'
        self.rel_tf = self.follow_pose = None
        self.rel_feed.reset()
        self.follow_cutoff = now
        self.state, self.phase = 'HOVER', 'brake'
        self.acc, self.follow_acc, self.settled_at = None, ZERO, None
        self.entry = (lease_id, token, goal)
        self.entry_after = max(now, self.lio_at)
        if not self.pace.d05s2c3t:
            self.progress(event='released', lease_id=lease_id, roof_token=token)
        return True

    def command(self, now, cmd, value=None, *, align=False, inspection=None):
        if cmd == 'stop':
            self.follow_cutoff = now
            return self.stop()
        if not self.ready or not self.armed or not self.connected:
            return
        c = self.c
        if cmd == 'takeoff':
            if (self.state != 'IDLE' or self.mode not in ('POSCTL', 'OFFBOARD') or not self.on_ground(now)
                    or not np.isfinite(value) or value <= 0 or not self.inside(self.measured+Z*value)):
                return
            self.inspection = self.entry = None
            self.state, self.phase, self.height = 'MOVING', 'prepare', value
            self.attempts, self.next_try, self.released = 0, now, False
            return
        if self.mode != 'OFFBOARD' or self.state not in ('HOVER', 'FOLLOWING'):
            return
        if cmd == 'land' and self.state == 'HOVER' and self.air and np.isfinite(value):
            if self.ground_z is None:
                return self.warn('未记录本次起飞参考高度，拒绝降落')
            if not self.fresh(now, self.ext_at, c.fcu_timeout_s):
                return
            # 精准降落只允许从本次对准完成的悬停交接，禁止失配时走普通降落。
            if align != (self.alignment is not None):
                return
            if align and (self.phase != 'align_ready' or not self.alignment.aligned()
                          or self.alignment.last != self.lio_at or not self.fresh(now, self.lio_at)):
                return
            self.state, self.phase, self.saw_descent = 'LANDING', 'down', False
            self.fast_low = self.slow_low = self.depth_low = self.press = None
            self.descent = min(value, c.max_vel_z) if value > 0 else c.land_vel
            if align:
                self.p = self.alignment.target.copy()
                self.p[2] = self.measured[2]
                self.v, self.a = ZERO, self.heading
                self.alignment = None
            else:
                self.p, self.v, self.a = self.measured, ZERO, self.heading
        elif cmd == 'goal' and self.state == 'HOVER' and self.inside(value[0]):
            if inspection is not None and (align or self.pace.mode == 'standard'
                                            or inspection not in ('row', 'row_timed', 'first', 'entry')):
                return
            if inspection == 'row_timed' and not self.pace.d05s2c3t:
                return
            if inspection == 'entry' and (not self.entry or 'entry' not in inspection_actions(self.pace)
                                          or (self.pace.d05s2c3t and self.phase == 'brake')):
                return
            self.inspection = inspection
            self.trajectory_end = self.entry = None
            self.evidence.reset()
            self.target, self.yaw_target = value
            self.alignment = RoofAlignment(self.target, self.yaw_target, c.odom_timeout_s) if align else None
            self.state = 'MOVING'
            # 随动退出时已回报 HOVER。短段和 EGO 都等原制动指令走完再接续。
            if norm(self.v):
                self.phase = 'goal_brake'
            else:
                self.start_goal(now)

    def start_goal(self, now):
        # 接续上一帧位置指令。实测点和指令点到目标都足够近才允许直飞。
        self.begin, self.start, self.spline = now, self.p.copy(), None
        if max(norm(self.target-self.measured), norm(self.target-self.start)) >= self.c.short_leg_m:
            self.phase = 'ego'
            self.send_goal(self.target, self.yaw_target)
        else:
            self.phase = 'line'

    def on_ground(self, now):
        return self.ground and self.fresh(now, self.ext_at, self.c.fcu_timeout_s)

    def prepare(self, now):
        c = self.c
        if (not self.ready or not self.on_ground(now) or not self.armed
                or self.mode not in ('POSCTL', 'OFFBOARD')):
            self.stop(True)
        elif self.mode == 'OFFBOARD':
            self.start, self.ground_z, self.begin = self.measured, self.actual[0][2], now
            self.target, self.yaw_target = self.start+Z*self.height, self.heading
            self.phase, self.p, self.v, self.a = 'line', self.start, ZERO, self.heading
        elif now >= max(self.arm_at+c.takeoff_delay_s, self.pre+1, self.next_try):
            if self.attempts >= c.mode_attempts:
                return self.stop(True)
            self.attempts += 1
            self.next_try = now + c.mode_retry_s
            self.request('OFFBOARD')

    def planner_status(self, now, status):
        self.status_at = now
        # 该规划器把 EMERGENCY_STOP 编为 5，输入超时时还会发非数字状态。
        if self.phase == 'ego' and status not in ('0', '1', '2', '3', '4', '6'):
            self.stop(warning='规划器停止，取消目标')

    def arrival_sample(self, now):
        c = self.c
        stable = norm(self.target-self.measured) <= c.arrival_m and norm(self.speed) <= c.settled_mps
        return (stable and self.air and self.fresh(now, self.ext_at, c.fcu_timeout_s)
                and abs(wrap(self.heading-self.yaw_target)) <= radians(c.arrival_deg)
                and abs(wrap(self.a-self.yaw_target)) < 1e-6)

    def observe_row(self, now):
        if self.state != 'MOVING' or self.phase not in ('line', 'ego', 'turn'):
            return
        if self.inspection in ROW_ACTIONS and self.spline is not None:
            start = self.spline_at
        elif (self.pace.d05s2c3t and self.inspection in ('entry', 'row_timed')
              and self.phase != 'ego' and self.spline is None):
            # 仅实际短线可用。大偏差进点走普通 EGO，并从轨迹结束重新确认。
            start = self.begin
        else:
            return
        valid = (self.lio_at >= start and self.ready and self.armed and self.mode == 'OFFBOARD'
                 and self.fresh(now, self.lio_at) and self.inside(self.measured) and self.arrival_sample(now))
        self.evidence.update(self.lio_at, valid, self.c.odom_timeout_s)

    def move(self, now, dt):
        c = self.c
        if self.phase == 'goal_brake':
            self.p, self.v = brake_step(self.p, self.v, dt, c)
            if not norm(self.v):
                self.start_goal(now)
            return
        elapsed = now-self.begin
        if self.phase == 'align_wait':
            # 保持返顶的完整目标，继续闭环纠偏。只有新的定位帧可以推进对准。
            if self.alignment.aligned() and self.fresh(now, self.alignment.last):
                self.state, self.phase = 'HOVER', 'align_ready'
            return
        turning = self.inspection == 'first' and self.pace.motion
        if self.phase == 'ego':
            if not self.fresh(now, self.status_at, c.planner_timeout_s):
                return self.stop(warning='规划器状态过期，刹停悬停')
            if self.spline is None:
                if elapsed > c.candidate_timeout_s:
                    req = self.pending_segment or (None,None)
                    self.reject(dict(code='PLANNING_TIMEOUT', sec=req[0], nsec=req[1],
                                     elapsed_s=elapsed, limit_s=c.candidate_timeout_s))
                return
            t = now-self.spline_at
            self.p, self.v, self.acc = self.spline(t)
            if t < self.spline.duration:
                if turning:
                    self.a = turn(self.a, self.yaw_target, dt, c)
                return
            if t-self.spline.duration > c.planner_timeout_s or norm(self.p-self.target) > c.arrival_m:
                return self.stop(warning='轨迹已结束但未到目标，取消目标')
        elif self.phase == 'line':
            self.p, self.v, acc = line_step(elapsed, self.start, self.target, c,
                                            trim=self.inspection == 'entry')
            # 短段仅发平滑位置与速度引导，禁发加速度前馈，避免近距微调激发飞控姿态突变。
            self.acc = None if norm(self.target-self.start) < c.short_leg_m else acc
            # 五次曲线在起点和终点的速度、加速度都为零。
            if elapsed <= 0 or norm(self.v) or norm(acc):
                if turning:
                    self.a = turn(self.a, self.yaw_target, dt, c)
                return
        if ((self.phase == 'ego' and self.inspection in ROW_ACTIONS) or
                (self.phase == 'line' and self.pace.d05s2c3t and self.inspection in ('entry', 'row_timed'))):
            self.trajectory_end = now
            # 时钟容差内的略超前帧也不能算成结束后的新回执。
            self.evidence_after = max(now, self.lio_at)
            self.progress(event='entry_end' if self.inspection == 'entry' else 'row_end',
                          stamp=now, early_s=min(c.settle_s, self.evidence.elapsed))
        self.phase, self.p, self.v, self.acc = 'turn', self.target, ZERO, None
        stable = norm(self.target-self.measured) <= c.arrival_m and norm(self.speed) <= c.settled_mps
        if stable:
            self.a = turn(self.a, self.yaw_target, dt, c)
        arrived = self.arrival_sample(now)
        self.settled_at = held_since(self.settled_at, arrived, now)
        settled = self.settled_at is not None and now >= self.settled_at+c.settle_s
        if self.trajectory_end is not None:
            if not arrived:
                self.evidence.reset()
            if self.pace.timing or self.inspection in ('entry', 'row_timed'):
                # 已发布零速度指令之后，仍需新的连续合格定位帧。
                settled = (arrived and self.evidence.elapsed >= c.settle_s
                           and self.evidence.last == self.lio_at and self.lio_at > self.evidence_after
                           and self.fresh(now, self.lio_at))
            if settled:
                self.progress(event='entry_arrived' if self.inspection == 'entry' else 'row_arrived',
                              stamp=now, after_s=now-self.trajectory_end,
                              observed_s=self.evidence.elapsed, goal_stamp=self.goal_stamp)
        if settled:
            if self.pace.d05s2c3t and self.inspection == 'entry' and self.trajectory_end is None:
                self.progress(event='entry_arrived', stamp=now, goal_stamp=self.goal_stamp)
            self.inspection = self.trajectory_end = None
            self.evidence.reset()
            self.settled_at = None
            if self.alignment is not None:
                self.phase = 'align_wait'
            else:
                self.state, self.phase = 'HOVER', ''

    def observe_alignment(self, now):
        if self.phase not in ('align_wait', 'align_ready'):
            return
        if not self.air or not self.fresh(now, self.ext_at, self.c.fcu_timeout_s):
            self.alignment.since = None
            return
        self.alignment.observe(self.lio_at, self.measured, self.speed, self.heading)

    def land(self, now, dt):
        c = self.c
        p, v, _ = self.actual
        depth_z = self.ground_z - c.press_depth_m
        if self.press is None:
            h, vxy = p[2]-self.ground_z, norm(v[:2])
            if h > c.press_fast_height_m and v[2] < -c.press_fast_vz_mps:
                self.saw_descent = True
            fast = (self.saw_descent and h <= c.press_fast_height_m and
                    abs(v[2]) <= c.press_fast_vz_mps and vxy <= c.press_xy_mps)
            slow = (c.press_policy == 'standard' and h <= c.press_slow_height_m
                    and abs(v[2]) <= c.press_slow_vz_mps and vxy <= c.press_xy_mps)
            self.fast_low = held_since(self.fast_low, fast, now)
            self.slow_low = held_since(self.slow_low, slow, now)
            self.v = -Z*self.descent
            self.p = self.p + self.v*dt
            # 深度兜底独立计时。到达深度前的低速不累计，同一帧反馈不能撑满等待时间。
            depth = self.p[2] <= depth_z and abs(v[2]) < c.press_fast_vz_mps
            self.depth_low = held_since(self.depth_low, depth, now)
            # 双判据任务的两路都需要新反馈。原任务保持原有快速、慢速计时方式。
            sample_at = min(now, self.px_at)
            fast_at = sample_at if c.press_policy == 'fast_depth' else now
            hits = [(name, end-since) for name, since, end, hold in (
                ('快速', self.fast_low, fast_at, c.press_fast_hold_s),
                ('慢速', self.slow_low, now, c.press_slow_hold_s),
                ('深度兜底', self.depth_low, sample_at, c.press_fast_hold_s))
                if since is not None and end >= since+hold]
            if hits:
                self.press, self.phase = now, 'press'
                reason = '、'.join(f'{name}持续 {duration:.3f} s' for name, duration in hits)
                print(f'降落下压判据满足 t={now:.3f} s，策略={c.press_policy}，{reason}，'
                      f'相对起飞面指令高度={self.p[2]-self.ground_z:+.3f} m，实测高度={h:+.3f} m，'
                      f'垂速={v[2]:+.3f} m/s，水平速度={vxy:.3f} m/s', flush=True)
        # 保留原先到达指令深度即生效的超速停降保护，等待时也要立即定高。
        if (self.press is not None or self.p[2] <= depth_z) and abs(v[2]) > c.press_max_vz_mps:
            self.stop(warning=f'下压实测 vz={v[2]:+.3f} m/s，绝对值超过 {c.press_max_vz_mps:.2f} m/s，已停降，请接管')
            self.v = ZERO
            return
        if self.press is not None:
            if now-self.press >= c.press_timeout_s:
                return self.stop(warning='下压超时，已停降，请飞手接管')
            self.v = -Z*c.press_vel

    def touchdown(self, now):
        if self.touch is None:
            self.touch = self.next_try = now
        if not self.armed:
            self.request('POSCTL')
            self.stop(True)
        elif not self.on_ground(now) or now-self.touch >= self.c.disarm_timeout_s:
            self.warn('无法确认上锁，请飞手接管')
            self.stop(True)
        elif now >= self.next_try:
            self.next_try = now+1.
            self.request('disarm')

    def relative_command(self, now, msg, odom_from_map):
        lease, at = msg.lease_id, stamp(msg)
        if (not lease.strip() or lease in self.revoked_leases or at <= self.follow_cutoff
                or msg.header.frame_id != 'ugv_base' or not self.fresh(now, at, self.c.follow_timeout_s)
                or msg.yaw_mode not in (0, 1) or not np.isfinite(msg.yaw_rad) or not np.isfinite(msg.roof_z_m)
                or not (self.ready and self.armed and self.connected and self.mode == 'OFFBOARD')
                or odom_from_map is None):
            return
        try:
            offset = xyz(msg.offset)
        except ValueError:
            return
        if self.follow_lease:
            if now-self.begin > self.c.follow_timeout_s:
                return self.stop(warning='相对随动保活超时，已制动')
            if lease != self.follow_lease or at <= self.rel_stamp:
                return
        elif self.state != 'HOVER':
            return
        if not self.rel_feed.ready(now):
            return
        # 在发布激活回执前校验未经滤波的目标，不能用小步滤波掩盖越界指令。
        _, xy, _, _ = self.rel_feed.predict(now, offset[:2])
        try:
            target, _ = self.rel_feed.project(xy, offset[2], msg.roof_z_m, odom_from_map)
        except ValueError as exc:
            self.follow_why = f'相对随动投影失效：{exc}'
            if self.follow_lease:
                self.stop(warning=self.follow_why+'，已制动')
            return
        if not self.inside(target):
            self.revoked_leases.add(lease)
            self.follow_why = '相对随动目标越界'
            if self.follow_lease:
                self.stop(warning=self.follow_why)
            return
        if not self.follow_lease:
            self.entry = None
            self.follow_acc, self.roof_at, self.yaw_target = ZERO, now, self.a
            self.alignment = None
            self.rel_feed.reset()
        elif not np.array_equal(self.rel_offset[:2], offset[:2]):
            self.rel_feed.reset()
        self.follow_lease, self.follow_why = lease, ''
        self.rel_offset, self.rel_tf, self.rel_stamp = offset, odom_from_map, at
        self.rel_roof_z = msg.roof_z_m
        self.rel_yaw_mode, self.rel_yaw = msg.yaw_mode, msg.yaw_rad
        self.state, self.phase, self.begin = 'FOLLOWING', 'follow_rel', min(at, now)

    def relative_inputs(self, connected, odom_from_map):
        if not connected:
            self.stop(warning='相对随动发布者已断开，已制动')
        elif odom_from_map is None:
            self.stop(warning='相对随动坐标变换失效，已制动')
        else:
            self.rel_tf = odom_from_map

    def relative_sample(self, now, dt, active):
        self.follow_pose = None
        try:
            live = (self.rel_feed.sample_relative(now, dt, self.rel_offset, self.rel_roof_z, self.rel_tf)
                    if active else None)
        except ValueError as exc:
            self.stop(warning=f'相对随动投影失效，已制动：{exc}')
            return None
        if live is None:
            self.rel_feed.reset()
            if now-self.roof_at > self.c.follow_timeout_s:
                self.stop(warning='相对随动车姿或轮速不可用，已制动')
                return None
            return self.p, ZERO
        target, feed, target_map, heading = live
        if not self.inside(target):
            self.stop(warning='相对随动目标越界，已制动')
            return None
        yaw_map = wrap(heading+self.rel_yaw) if self.rel_yaw_mode == 0 else self.rel_yaw
        self.yaw_target = yaw(self.rel_tf[0] @ rz(yaw_map))
        self.follow_pose = target_map, yaw_map
        self.roof_at = now
        return target, feed

    def follow(self, now, dt):
        c = self.c
        if now-self.begin > c.follow_timeout_s:
            return self.stop(warning='相对随动保活超时，已制动' if self.follow_lease else None)
        active = now <= self.begin + c.follow_feed_gap_s
        if self.follow_lease:
            sample = self.relative_sample(now, dt, active)
            if sample is None:
                return
            target, feed = sample
        else:
            return self.stop()
        self.p, self.v, self.follow_acc, self.a = follow_step(
            self.p, self.v, self.follow_acc, self.a, target, feed, self.yaw_target, dt, c)
        self.acc = self.follow_acc

    def tick(self, now, dt):
        c, offset = self.c, self.align.t
        px_ok = self.connected and self.fresh(now, self.fcu_at, c.fcu_timeout_s) and self.fresh(now, self.px_at)
        self.ready = bool(px_ok and offset is not None and self.fresh(now, self.lio_at) and self.inside(self.measured))
        if not px_ok or offset is None:
            if self.state != 'IDLE':
                self.stop(True)
            self.pre = None
            return
        self.actual = self.px-offset, self.pv, self.pa
        self.acc = None
        if self.state == 'LANDING' and (self.touch is not None or self.on_ground(now)):
            return self.touchdown(now)
        if self.phase == 'prepare':
            self.pre = self.pre or now
            self.prepare(now)
        if self.state == 'IDLE' or self.phase == 'prepare':
            if self.released or not self.ready or not self.on_ground(now) or self.mode != 'POSCTL':
                self.pre = None
                return
            self.pre = self.pre or now
            self.p, self.v, self.a = self.actual[0]-Z*c.ground_drop_m, ZERO, self.actual[2]
        elif not self.armed or self.mode != 'OFFBOARD':
            return self.stop(True)
        elif not self.ready and self.phase != 'brake':
            self.stop()
        elif self.state == 'MOVING':
            self.move(now, dt)
        elif self.state == 'LANDING':
            self.land(now, dt)
        elif self.state == 'FOLLOWING':
            self.follow(now, dt)
        elif self.phase == 'brake':
            self.p, self.v = brake_step(self.p, self.v, dt, c)
            # 正常交接时 HOVER 可能仍在减速。T 档等指令归零和交接后的低速新帧再应答。
            if (self.pace.d05s2c3t and self.entry and self.ready and self.air
                    and self.fresh(now, self.ext_at, c.fcu_timeout_s)
                    and not norm(self.v) and self.lio_at > self.entry_after
                    and norm(self.speed) <= c.settled_mps and self.rel_feed.ready(now)):
                self.phase = ''
                self.progress(event='released', lease_id=self.entry[0], roof_token=self.entry[1])
        if self.state in ('MOVING', 'FOLLOWING') and self.phase != 'prepare' and not self.inside(self.p):
            self.stop()
        return self.p+offset, self.v, wrap(self.a), self.acc, self.phase == 'press'


def stamp(m):
    return m.header.stamp.to_sec()


class Node(Control):
    def __init__(self, args):
        bound = current()
        pace = Pace(mode=rospy.get_param('~mn_pace', 'standard'), ugv_level=bound.ugv_level,
                    uav_level=rospy.get_param('~uav_speed_level', 0),
                    velocity_only=rospy.get_param('~velocity_only', False))
        if ENV in os.environ and pace_profile(current()) != pace_profile(pace):
            raise ValueError('任务和无人机启动档位不符')
        if args.enable_output and pace.mode != 'standard':
            if ENV not in os.environ or not args.relative_follow:
                raise ValueError('提速输出须由绑定本趟配置的车载底座启动')
            pace.check_scope(os.environ.get('ORANGE_MN_TASK'), os.environ.get('ORANGE_SITE'),
                             os.environ.get('ORANGE_LEVEL_EV') == '1', False,
                             import_digest=os.environ.get('ORANGE_IMPORT_DIGEST'))
        super().__init__(SimpleNamespace(**yaml.safe_load(args.config.read_text())), pace)
        rospy.set_param('~pace_profile', pace_profile(pace, self.c))
        rospy.set_param('~loaded_config', dict(path=str(args.config), press_policy=self.c.press_policy,
                                               bounds_min=self.c.bounds_min, bounds_max=self.c.bounds_max))
        self.lock, self.samples = threading.RLock(), deque(maxlen=40)
        self.buf = tf2_ros.Buffer(debug=False)
        self.listener = tf2_ros.TransformListener(self.buf)
        self.pub = {k: rospy.Publisher('/uav/'+k, typ, queue_size=2) for k, typ in (
            ('pose', PoseStamped), ('odom', Odometry), ('state', String), ('ready', Bool),
            ('_ego/cloud', PointCloud2), ('_ego/sensor_odom', Odometry), ('_ego/segment', PoseArray),
            ('_ego/cancel', Empty), ('setpoint_preview', PositionTarget))}
        self.busy = {k: threading.Lock() for k in ('disarm', 'OFFBOARD', 'POSCTL')}
        self.out = rospy.Publisher('/mavros/setpoint_raw/local', PositionTarget, queue_size=1) if args.enable_output else None
        self.warn = rospy.logwarn
        self.reject_pub = rospy.Publisher('/uav/_ego/rejected', String, queue_size=8)
        self.records = queue.Queue(maxsize=16)
        self.on_reject = self.archive_rejection
        threading.Thread(target=self.record_rejections, daemon=True).start()
        self.cancel = lambda: self.pub['_ego/cancel'].publish(Empty())
        self.relative = args.relative_follow
        if pace.mode != 'standard':
            self.pub['_ego/row_segment'] = rospy.Publisher('/uav/_ego/row_segment', PoseArray, queue_size=1)
            self.pub['pace_status'] = rospy.Publisher('/uav/pace_status', String, queue_size=10)
            self.progress = lambda **fields: self.pub['pace_status'].publish(json.dumps(fields, allow_nan=False))
            for action in inspection_actions(pace):
                key = action + '_goal'
                rospy.Subscriber('/uav/'+key, PoseStamped, self.recv, key, queue_size=1)
            if self.relative and 'entry' in inspection_actions(pace):
                rospy.Subscriber('/uav/entry_release', String, self.recv, 'entry_release', queue_size=1)
        if self.relative:
            from uav_msgs.msg import FollowCommand, FollowStatus
            from map_manager.msg import FrameStatus
            if not hasattr(FollowCommand, 'roof_z_m'):
                raise RuntimeError('随动消息缺少车顶高度，请重新编译 uav_msgs 并加载工作区环境')
            self.frame_binding = None
            self.frame_stamp = None
            self.frame_status = rospy.Subscriber('/map/frame_status', FrameStatus,
                                                 self.frame_health, queue_size=8)
            self.pub['follow_status'] = rospy.Publisher('/uav/follow_status', FollowStatus, queue_size=1)
            self.pub['follow_pose'] = rospy.Publisher('/uav/follow_pose', PoseStamped, queue_size=2)
            self.follow_request = rospy.Subscriber('/uav/follow', FollowCommand, self.recv, 'follow',
                                                   queue_size=1, tcp_nodelay=True)
            for topic, typ in (('/ugv/pose_map', PoseStamped), ('/ugv/twist_map', TwistStamped)):
                rospy.Subscriber(topic, typ, self.roof_input, topic, queue_size=10, tcp_nodelay=True)
        for key, typ in [('takeoff', Float32), ('goal', PoseStamped), ('align_goal', PoseStamped),
                         ('align_land', Float32),
                         ('land', Float32), ('stop', Empty), ('_ego/status', String), ('_ego/segment_result', String), ('_ego/bspline', Bspline)]:
            rospy.Subscriber('/uav/'+key, typ, self.recv, key, queue_size=8 if key == '_ego/segment_result' else 1)
        for key, typ in [('state', State), ('extended_state', ExtendedState), ('local_position/odom', Odometry)]:
            rospy.Subscriber('/mavros/'+key, typ, self.recv, key, queue_size=5)
        od = message_filters.Subscriber('/fastlio/odom_world', Odometry)
        vel = message_filters.Subscriber('/fastlio/velocity', Vector3Stamped)
        cloud = message_filters.Subscriber('/cloud_registered', PointCloud2, queue_size=1, buff_size=16777216)
        message_filters.TimeSynchronizer([od, vel], 20).registerCallback(self.lio)
        message_filters.TimeSynchronizer([od, cloud], 10).registerCallback(self.cloud)

    def frame_health(self, msg):
        with self.lock:
            key = (msg.session_id, msg.site_signature, msg.connection_gen)
            valid = msg.configured and msg.ugv_pose_valid and msg.ugv_twist_valid
            if self.frame_binding != key:
                self.rel_feed.clear()
                self.frame_binding = key
            self.frame_stamp = stamp(msg) if valid else 0.
            self.frames_current(rospy.get_time())

    def frames_current(self, now):
        if self.frame_stamp is None:
            return False
        if not (self.frame_stamp > 0 and -LIMITS['localization']['future_s']
                <= now-self.frame_stamp <= LIMITS['bridge']['stale_s']):
            self.frame_stamp = None
            self.rel_feed.clear()
            return False
        return True

    def roof_input(self, msg, topic):
        with self.lock:
            now = rospy.get_time()
            if self.frames_current(now):
                self.rel_feed.receive(msg, topic, now)

    def tf(self, parent, child):
        tf = self.buf.lookup_transform(parent, child, rospy.Time()).transform
        return rotation(tf.rotation), xyz(tf.translation)

    def lio(self, o, vel):
        valid = False
        try:
            s = stamp(o)
            if (o.header.frame_id, o.child_frame_id, vel.header.frame_id) != ('uav_odom', 'uav_base', 'camera_init'):
                return
            if not self.fresh(rospy.get_time(), s) or s <= self.lio_at:
                return
            with self.lock:
                px = min(self.samples, key=lambda x: abs(x[0]-s), default=None)
            if px is None or abs(px[0]-s) > self.c.pairing_s:
                return
            _, pos, speed, angle, omega = px
            r = rotation(o.pose.pose.orientation)
            p, v = reference(xyz(o.pose.pose.position), self.tf('uav_odom','camera_init')[0] @ xyz(vel.vector),
                             r, omega, self.c.lever_body)
            nav = Odometry(header=o.header, child_frame_id='uav_control')
            nav.pose.pose = Pose(Point(*p), o.pose.pose.orientation)
            nav.twist.twist = Twist(Vector3(*(r.T @ v)), Vector3(*omega))
            pose, transform = PoseStamped(o.header, nav.pose.pose), None
            try:
                tf = self.buf.lookup_transform('uav_map', 'uav_odom', rospy.Time())
                transform = rotation(tf.transform.rotation), xyz(tf.transform.translation)
                pose = do_transform_pose(pose, tf)
                pose.header.stamp = o.header.stamp
                if hasattr(self.c, 'warehouse_min_m'):
                    # 发布位姿仍是 uav_map；仓库边界在联合 map 下判定。
                    transform = self.tf('map', 'uav_odom')
            except tf2_ros.TransformException:
                transform = None
            with self.lock:
                stationary = (self.connected and self.fresh(rospy.get_time(), self.fcu_at, self.c.fcu_timeout_s)
                              and self.on_ground(rospy.get_time()) and max(norm(v), norm(speed)) <= self.c.settled_mps)
                self.align.add(s, p, yaw(r), pos, angle, stationary)
                self.lio_at, self.measured, self.speed, self.heading, self.map_tf = s, p, v, yaw(r), transform
                if self.inspection in ROW_ACTIONS or self.inspection == 'entry':
                    self.observe_row(rospy.get_time())
                valid = True
                if self.alignment is not None:
                    self.observe_alignment(rospy.get_time())
            self.pub['odom'].publish(nav)
            self.pub['pose'].publish(pose)
        except (ValueError, tf2_ros.TransformException) as e:
            rospy.logwarn_throttle(2., str(e))
        finally:
            if not valid:
                with self.lock:
                    self.evidence.reset()

    def cloud(self, o, m):
        try:
            if ((m.header.frame_id, o.header.frame_id, o.child_frame_id) != ('camera_init', 'uav_odom', 'uav_base')
                    or not self.fresh(rospy.get_time(), stamp(m))):
                return
            a, t = self.tf('uav_odom', 'camera_init')
            imu, r = xyz(o.pose.pose.position), rotation(o.pose.pose.orientation)
            points = cloud_xyz(m, a, t, imu+r @ self.c.lever_body, r, self.c.body_half_extent)
            if not len(points):
                return
            origin = imu + r @ self.tf('uav_base', 'body')[0] @ self.c.sensor_offset_imu
            sensor = Odometry(header=o.header, child_frame_id='lidar')
            sensor.pose.pose = Pose(Point(*origin), o.pose.pose.orientation)
            fields = [PointField(k, i*4, PointField.FLOAT32, 1) for i, k in enumerate('xyz')]
            cloud = PointCloud2(o.header, 1, len(points), fields, False, 12, 12*len(points), points.tobytes(), True)
            self.pub['_ego/sensor_odom'].publish(sensor)
            self.pub['_ego/cloud'].publish(cloud)
        except (KeyError, ValueError, tf2_ros.TransformException) as e:
            rospy.logwarn_throttle(2., str(e))

    def archive_rejection(self, event):
        try:
            raw = json.dumps(event, ensure_ascii=False, allow_nan=False)
            self.reject_pub.publish(raw)
            self.records.put_nowait(raw)
        except (ValueError, queue.Full) as exc:
            rospy.logerr('EGO 拒绝记录未归档 %s', exc)

    def record_rejections(self):
        folder = os.environ.get('ORANGE_TRIP_FOLDER')
        while True:
            raw = self.records.get()
            try:
                if folder:
                    with (Path(folder)/'ego_rejections.jsonl').open('a',encoding='utf-8') as stream:
                        print(raw, file=stream)
                else:
                    rospy.logwarn('EGO 航段拒绝 %s', raw)
            except OSError as exc:
                rospy.logerr('EGO 拒绝记录写入失败 %s', exc)

    def send_goal(self, p, a):
        # 起终点同一帧交付，真实 /uav/odom 保持独立。航向仍由执行器控制。
        def pose(position, angle):
            return Pose(Point(*position), Quaternion(0, 0, np.sin(angle/2), np.cos(angle/2)))
        key = '_ego/row_segment' if self.inspection in ROW_ACTIONS else '_ego/segment'
        request = rospy.Time.now()
        self.pending_segment = request.secs, request.nsecs
        self.pub[key].publish(PoseArray(
            Header(stamp=request, frame_id='uav_odom'),
            [pose(self.start, self.a), pose(p, a)]))

    def recv(self, m, key):
        with self.lock:
            now = rospy.get_time()
            try:
                if key == 'state':
                    self.heartbeat(now, m.mode, m.armed, m.connected)
                elif key == 'extended_state':
                    self.ext_at, self.ground, self.air = now, m.landed_state == 1, m.landed_state == 2
                elif key == 'local_position/odom':
                    if ((m.header.frame_id, m.child_frame_id) != ('px4_map', 'uav_base')
                            or not self.fresh(now, stamp(m)) or stamp(m) <= self.px_at):
                        return
                    r = rotation(m.pose.pose.orientation)
                    sample = stamp(m), xyz(m.pose.pose.position), r @ xyz(m.twist.twist.linear), yaw(r), xyz(m.twist.twist.angular)
                    self.samples.append(sample)
                    self.px_at, self.px, self.pv, self.pa, _ = sample
                elif key == '_ego/segment_result':
                    self.segment_result(json.loads(m.data))
                elif key == '_ego/status':
                    self.planner_status(now, m.data)
                elif key == '_ego/bspline':
                    start = m.start_time.to_sec()
                    if (self.phase == 'ego' and start >= self.begin
                            and (self.spline is None or start > self.spline_at)):
                        if m.order != 3 or not self.fresh(now, start):
                            return self.stop()
                        self.spline = Spline([xyz(p) for p in m.pos_pts], m.knots)
                        self.spline_at = start
                        self.evidence.reset()
                elif key == 'entry_release':
                    data = json.loads(m.data)
                    if (isinstance(data, dict) and type(data.get('stamp')) in (int, float)
                            and self.frames_current(now)):
                        self.release_entry(now, data.get('lease_id'), data.get('roof_token'), data['stamp'], data.get('goal'))
                elif key in ('goal', 'align_goal', 'row_goal', 'row_timed_goal', 'first_goal', 'entry_goal'):
                    action = None if key in ('goal', 'align_goal') else key[:-5]
                    if action and not self.fresh(now, stamp(m)):
                        return
                    if m.header.frame_id not in ('uav_odom', 'uav_map', 'map'):
                        return
                    if action == 'entry':
                        if (self.entry is None or m.header.frame_id != 'map'
                                or (self.pace.d05s2c3t and stamp(m) <= self.follow_cutoff)):
                            return
                        goal = self.entry[2]
                        if (not np.array_equal(xyz(m.pose.position), goal[:3])
                                or abs(wrap(yaw(rotation(m.pose.orientation))-radians(goal[3]))) >= 1e-6):
                            return
                    r, t = self.tf('uav_odom', m.header.frame_id)
                    value = r @ xyz(m.pose.position)+t, yaw(r @ rotation(m.pose.orientation))
                    if self.state == 'HOVER':
                        self.goal_stamp = (m.header.stamp.secs, m.header.stamp.nsecs)
                    self.command(now, 'goal', value, align=key == 'align_goal', inspection=action)
                elif key == 'follow':
                    if self.frames_current(now):
                        self.relative_command(now, m, self.tf('uav_odom', 'map'))
                else:
                    self.command(now, 'land' if key == 'align_land' else key, getattr(m, 'data', None),
                                 align=key == 'align_land')
            except (ValueError, tf2_ros.TransformException) as e:
                rospy.logwarn_throttle(1., str(e))
                if key == '_ego/bspline':
                    self.stop()

    def request(self, action):
        def call():
            try:
                with self.lock:
                    if action == 'OFFBOARD' and (self.phase != 'prepare' or self.mode != 'POSCTL' or not self.armed):
                        return
                    if action == 'disarm' and (self.touch is None or not self.on_ground(rospy.get_time())):
                        return
                    if action == 'POSCTL' and (self.armed or self.mode != 'OFFBOARD'):
                        return
                if action == 'disarm':
                    rospy.ServiceProxy('/mavros/cmd/arming', CommandBool)(False)
                else:
                    rospy.ServiceProxy('/mavros/set_mode', SetMode)(0, action)
            except rospy.ServiceException as e:
                rospy.logwarn(str(e))
            finally:
                self.busy[action].release()
        if self.out is not None and self.busy[action].acquire(False):
            threading.Thread(target=call, daemon=True).start()

    def publish(self, p, v, a, acc, press):
        m = PositionTarget(header=Header(frame_id='px4_map', stamp=rospy.Time.now()))
        m.coordinate_frame, m.type_mask = m.FRAME_LOCAL_NED, m.IGNORE_YAW_RATE
        m.position, m.velocity, m.yaw = Point(*p), Vector3(*v), a
        if acc is None:
            m.type_mask |= m.IGNORE_AFX | m.IGNORE_AFY | m.IGNORE_AFZ
        else:
            m.acceleration_or_force = Vector3(*acc)
        if press:
            m.type_mask |= m.IGNORE_PZ
        self.pub['setpoint_preview'].publish(m)
        if self.out is not None:
            self.out.publish(m)

    def refresh_relative(self):
        connected = self.follow_request.get_num_connections() > 0
        try:
            transform = self.tf('uav_odom', 'map')
        except (ValueError, tf2_ros.TransformException):
            transform = None
        self.relative_inputs(connected, transform)

    def publish_relative(self, now):
        ready = self.rel_feed.ready(now)
        why = self.follow_why if ready else '等待新鲜且可配对的车姿与轮速'
        self.pub['follow_status'].publish(header=Header(stamp=rospy.Time.from_sec(now)),
                                          feed_ready=ready, active=bool(self.follow_lease),
                                          lease_id=self.follow_lease, why=why)
        if self.follow_pose is not None:
            p, a = self.follow_pose
            self.pub['follow_pose'].publish(Header(stamp=rospy.Time.from_sec(now), frame_id='map'),
                                            Pose(Point(*p), Quaternion(0, 0, np.sin(a/2), np.cos(a/2))))

    def run(self):
        rate, last, i = rospy.Rate(50), rospy.get_time(), 0
        while not rospy.is_shutdown():
            with self.lock:
                now = rospy.get_time()
                if self.relative:
                    self.frames_current(now)
                if self.follow_lease:
                    self.refresh_relative()
                # 未重编的旧规划器只收单点目标，不能在这种组合下就绪或累计起飞预发时间。
                linked = (self.pub['_ego/segment'].get_num_connections()
                          and (self.pace.mode == 'standard' or self.pub['_ego/row_segment'].get_num_connections()))
                if (self.state == 'IDLE' or self.phase == 'prepare') and not linked:
                    if self.phase == 'prepare':
                        self.stop(True, warning='EGO 悬停段接口未连接，已取消起飞')
                    self.ready, self.pre, target = False, None, None
                else:
                    target = self.tick(now, max(1e-6, min(now-last, .05)))
                if target:
                    self.publish(*target)
                if i % 5 == 0:
                    self.pub['state'].publish(self.state)
                    self.pub['ready'].publish(self.ready)
                    if self.relative:
                        self.publish_relative(now)
                last, i = now, i+1
            rate.sleep()


if __name__ == '__main__':
    import rospy, tf2_ros, message_filters
    from geometry_msgs.msg import PoseArray, PoseStamped, Pose, Point, Quaternion, Vector3, Vector3Stamped, Twist, TwistStamped
    from mavros_msgs.msg import State, ExtendedState, PositionTarget
    from mavros_msgs.srv import SetMode, CommandBool
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import PointCloud2, PointField
    from std_msgs.msg import Bool, Float32, String, Empty, Header
    from tf2_geometry_msgs import do_transform_pose
    from traj_utils.msg import Bspline
    parser = argparse.ArgumentParser()
    parser.add_argument('--config', type=Path, default=Path(__file__).with_name('uav.yaml'))
    parser.add_argument('--enable-output', action='store_true')
    parser.add_argument('--relative-follow', action='store_true')
    rospy.init_node('uav')
    Node(parser.parse_args(rospy.myargv()[1:])).run()
