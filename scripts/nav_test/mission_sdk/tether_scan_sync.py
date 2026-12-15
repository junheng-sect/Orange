"""Two parked shelf scans with one interlocked, shelf-facing roof transfer."""
from orange_gates import LIMITS, snapshot
from orange_gates.policy import ERROR_POLICY_VERSION
from orange_gates.events import (WarnTracker, record_state, ClearanceStop, build_fault_summary,
                                 clearance_event, format_error, format_warning)
from argparse import Namespace
from functools import partial
import json
import math
import shutil
from pathlib import Path
import time

import numpy as np
import rospy
from std_msgs.msg import String

from car_bridge.calib import signature
from car_motion import scan_track as route
from drone_navigation.core import wrap
from nav_forward import path_of
from tether_m65 import TripError
from nav_indoor_takeoff_land import verify_vertical_profile
from nav_tether_test3 import ROUTE_MIN_ABOVE_ROOF, SHELF_YAW_DEG, UPPER_Z
from nav_tether_test4 import TetherScanMission
from vertical_profile import MAX_MAP_Z, TETHER_SCAN_SYNC, validate_web
from .roof_follow import RoofFollow, TRACK_SAMPLE_COLUMNS, odom_heading
from .car import TrackNotReady
from .runtime import CarControlFault, MissionAbort, say
from .tether_sync import FollowSupport
from .tether_track import FixedRouteSupport, prepare_track, start_error
from .trip_grid import TripGrid


def prepare_transfer(car, call, *, preview, guard=None):
    # The last vendor velocity frame can outlive its arrival. Keep supervising
    # the P1 lease while OrangePNC waits for the vendor to relinquish control.
    if preview and car.sent and guard is not None:
        deadline = time.monotonic() + LIMITS['readiness']['service_wait_s']
        while (car.backend._fresh_status().get('pnc') or {}).get('reason') == 'other_activity':
            guard()
            if time.monotonic() >= deadline:
                if not getattr(car.backend, 'on_track_warning', None):
                    raise TrackNotReady('原厂归位后 OrangePNC 尚未取得控制权')
                car.backend.on_track_warning('0425', '原厂归位后等待 OrangePNC 控制权', source='M27', metric='pnc_owner',
                                             actual='other_activity')
            time.sleep(.04)
    start, report = prepare_track(car, 'scan_transfer', call, route=route)
    if report.get('preview_only') is not preview:
        raise TrackNotReady('转场预检与本趟执行阶段不一致')
    return start, report


def release_scan(car, call):
    reply = call('release_scan', car.backend.prepare_motion, mode='scan_release',
                 distance=route.LENGTH, lease_id=car.backend.lease_id)
    if not reply.success:
        raise TrackNotReady(reply.message)


class TetherScanSyncMission(FixedRouteSupport, FollowSupport, TetherScanMission):
    task_name = task = TETHER_SCAN_SYNC
    task_label = '系留 test7'
    route_spec = route
    start_mode, drive_mode, start_label = 'scan_start', 'scan_transfer', 'P1'
    extra_columns = ['car_yaw_odom_rad', 'drone_yaw_odom_rad', 'yaw_reference_rad',
                     'shelf_yaw_error_rad', *TRACK_SAMPLE_COLUMNS[4:]]

    def _register_inputs(self):
        # The wait-arm guard below can withdraw readiness without terminating
        # the trip. During flight these checks remain mandatory.
        self.winch.supervised_arm_wait = True
        self.ctx.add_input_check(self._car_input)
        self.ctx.add_input_check(self._winch_input)

    def _winch_input(self):
        why = self.winch.problem()
        if not why or not self.drone.s.monitor:
            return why
        if self.drone.s.phase == 'WAIT_ARM':
            return ''
        # Never continue an outstanding arming sequence on a late winch reply.
        self.winch.report_problem(why)
        if self.carry is not None:
            raise TrackNotReady(why)
        self._operator_hold(why)

    def _car_input(self):
        why = self.car.problem()
        if why and self.drone.s.phase == 'WAIT_ARM':
            return ''
        if why and self.drone.s.monitor and not self.drone.s.land_requested and not self.ctx.recovering:
            raise TrackNotReady(why)
        return why

    def _guard_parked(self):
        # This displacement is relative to the actual parked vehicle, never P1/P2 nominal.
        if self.drone.s.phase == 'WAIT_ARM':
            return
        try:
            super()._guard_parked()
        except MissionAbort as exc:
            if (isinstance(exc, (CarControlFault, ClearanceStop)) or self.drone.s.land_requested
                    or self.ctx.recovering):
                raise
            raise TrackNotReady(str(exc)) from exc

    def _parameters(self, params, hover_s, delay_s):
        return validate_web(self.task, dict(params, hover=hover_s, delay=delay_s))

    def __init__(self, *, pnc_mode=None, **kwargs):
        super().__init__(**kwargs)
        self.pnc_mode = self.car.backend.expected_pnc_mode = pnc_mode
        self.grid = TripGrid(self.drone.cfg['map_id'], self.out_dir, self.task)
        self.follow = RoofFollow(self.drone, self.car, self.params['height'], check_service=self.grid.check_name)
        self.follow.track_heading = True
        self.follow.shelf_map_z = UPPER_Z
        self.drone.on_gateway_stop = self.follow.guard_cancel
        self.status = rospy.Publisher('/tether_test7/status', String, queue_size=1)
        for close in (self.follow.close, self.grid.close, self.status.unregister):
            self.ctx.add_cleanup_hook(close)
        self.run_seq = self.carry = self.pending = self.entry_path = None
        self.stage = ''
        self.published_at = self.checked_at = 0.
        self.clearance_at = -math.inf
        self.prepared = self.at_start = self.reserved = self.transferring = self.right = False
        self.camera_ready = False
        self.scan_problem = ''
        self.scanner.optional_after_start = True
        self.journal.best_effort = True
        self.car.backend.on_track_warning = self.ctx.warn

    def activate_scanner(self, setup):
        if self.save_frames != 'off':
            try:
                free = shutil.disk_usage(self.out_dir).free / 1024**3
            except OSError:
                free = None
            limit = LIMITS['inspection']['min_disk_gib']
            if free is None or free < limit:
                self.ctx.warn('1010', '存储空间不足或无法读取，关闭本趟存图', source='S22', metric='disk_free',
                              actual=free, limit=limit, unit='GiB')
                self.save_frames = 'off'
        super().activate_scanner(setup)
        self.drone.on_request_blocked = self._operator_hold

    def _check_scan_stream(self):
        if self.camera_ready:
            problem = self.scanner._stream_problem()
            if problem and problem != self.scan_problem:
                self.ctx.warn(getattr(problem, 'code', '1020'), problem, source='S22', metric='camera_stream')
            self.scan_problem = problem

    def _operator_hold(self, reason):
        # Keep the independent guards running. Never call the failed operation
        # again, or use its missing authorization as the guard for this wait.
        if self.transferring:
            self.follow.emergency_hold.set()
        if self.drone.active:
            self.drone.cancel_active_goal()

        def supervise():
            self._publish('HOLD')
            self.drone.guard(stopped=True, preparing=True)
            self.grid.guard()
            self.follow.guard()
            # A lost land RPC response is not proof that descent never began.
            # Keep verifying the immutable target even during operator hold.
            if self.drone.s.phase in ('LAND_REQUEST', 'LANDING') and self.drone.s.fcu.armed:
                self.car.landing_allowed()
            if not self.winch.problem():
                self.winch.guard()
            if self.carry is not None:
                self.carry.check()
            why = self.car.problem(require_stopped_before_start=False)
            if why:
                self.ctx.warn(getattr(why, 'code', '0176'), why, source='M26', metric='car_status')
            elif not self.car.stopped():
                self.ctx.warn('0882', '小车停车尚未确认', source='M28', metric='stop_confirmed')

        self.ctx.wait_for_operator(reason, guard=supervise)

    def _create_records(self):
        super()._create_records()
        identity = dict(track_id=route.TRACK_ID, car_map_id=route.MAP_ID, grid_sha256=route.GRID['sha256'],
                        calibration_sha256=route.TRACK['calibration_sha256'], start_xyyaw=route.START.tolist(),
                        end_xyyaw=route.END.tolist(), length_m=route.LENGTH, transfer_map_z=UPPER_Z,
                        shelf_edge_xy=route.SHELF_EDGE.tolist(), center_standoff_m=route.CENTER_STANDOFF)
        self.journal.flight.update(track=identity, stages=[], grid_namespace=self.grid.name,
                                   follow_profile=self.follow.profile, car_mode=self.drive_mode)
        self.journal.record.update(track=identity, car_path_xyyaw=route.POINTS.tolist())
        self.journal.save()

    def _publish(self, stage):
        now = time.monotonic()
        flight = self.journal.flight
        if stage != self.stage:
            self.stage = stage
            flight['stages'].append(dict(stage=stage, wall=time.time()))
        elif now - self.published_at < .18:
            return
        self.published_at = now
        scans = self.journal.record.get('scans', [])
        # Publishing status must never call a control guard or wait on a service.
        odom = self.drone.s.odom
        relative_z = xy = None
        if self.home is not None and stage != 'ABORTED' and odom is not None:
            relative_z = float(odom.pose.pose.position.z - self.home[2])
            cached = self.follow.xy_error_m
            if isinstance(cached, (float, int)) and math.isfinite(cached):
                xy = float(cached)
            if not math.isfinite(relative_z):
                relative_z = None
        payload = dict(track_id=route.TRACK_ID, pnc_mode=self.pnc_mode, run_seq=self.run_seq, stage=stage, ready=stage == 'WAIT_ARM',
                       lease_id=self.car.backend.lease_id if self.reserved else None,
                       xy_error_m=xy, relative_z_m=relative_z, landing_attempt=len(flight.get('landing_attempts', [])),
                       hold_reason=self.ctx.waiting_for_operator,
                       scan_problem=getattr(self, 'scan_problem', ''),
                       scan_missing=sum(b.get('status') == 'failed' for b in self.journal.record.get('batches', [])),
                       scan_ok=sum(s['status'] == 'success' for s in scans),
                       scan_failed=sum(s['status'] == 'failed' for s in scans))
        try:
            self.status.publish(String(data=json.dumps(payload, allow_nan=False)))
        except (ValueError, TypeError, rospy.ROSException):
            pass  # best-effort status only

    def _on_abort(self, reason):
        if self.transferring and self.car.report and self.journal.flight is not None:
            self.journal.flight['m65'] = self.car.report
        try:
            self._publish('INTERRUPTED' if self.journal.flight.get('end') == 'INTERRUPTED' else 'ABORTED')
        finally:
            if (self.prepared and not self.car.sent and self.drone.s.phase in ('PREFLIGHT', 'WAIT_ARM')
                    and self.drone.fc.on_ground() and not self.drone.s.fcu.armed):
                self.journal.flight['car_abort_stop'] = self.car.stop_and_verify()
            self._abort(reason)

    def _guard(self):
        self.grid.guard()
        self.follow.guard()
        phase = self.drone.s.phase
        if phase == 'WAIT_ARM':
            car_problem = self.car.problem()
            problem = car_problem or self.winch.problem()
            if problem:
                self.ctx.record_state('M20' if car_problem else 'F08', problem)
                self._waiting_clearance(False)
                self._publish('VERIFY')
                return
        if phase in ('COUNTDOWN', 'OFFBOARD_ENTRY') and self._ground_check() is None:
            self._operator_hold('起飞条件失效，本次解锁不再触发起飞')
        # The inherited guards bind the aircraft to the currently parked
        # vehicle. Only the dispatched P1→P2 action suspends that station lock.
        if self.transferring and self.car.sent:
            self._check_scan_stream()
            self.winch.guard()
            self.car.check()
            if phase != 'ROUTE':
                raise MissionAbort('同步转场期间飞行阶段异常')
        else:
            super()._guard()
        if self.run_seq is None:
            return
        if self.drone.s.get('gateway_status', 'run_seq') != self.run_seq:
            raise MissionAbort('网关任务编号已改变')
        self.car.require_drive_mode()
        if self.carry is not None:
            self.follow.check_carried(self.carry_z)
            self.carry.check()
        if self.at_start and not (self.transferring and self.car.sent):
            if not self.car.stopped() and phase != 'WAIT_ARM':
                if getattr(self.drone.s, 'land_requested', False) or self.ctx.recovering:
                    raise MissionAbort('下降期间小车停车失效')
                raise TrackNotReady('小车停车失效')
            if self.home is None:
                self.follow.check_carried(self.carry_z)
        if self.reserved:
            status = self.car.backend._fresh_status()
            if (not status.get('lease_active') or status.get('lease_id') != self.car.backend.lease_id
                    or status.get('track_id') != route.TRACK_ID or status.get('track_phase') != self.drive_mode):
                raise TrackNotReady('本趟扫码车位租约已失效')
            if self.right:
                if self.ctx.recovering:
                    self.car.landing_allowed()
                else:
                    self.car.backend.landing_allowed()
            elif not self.car.sent:
                if status.get('state') != 'READY' or status.get('path_backend') != 'orange':
                    raise TrackNotReady('P1 转场准备状态已失效')
                if phase != 'WAIT_ARM' and not self._lease_confirmed():
                    raise TrackNotReady('OrangePNC 转场就绪或本趟模式已失效')
        stage = self.stage
        if phase == 'WAIT_ARM':
            ground_ready = self._ground_check() is not None
            carried = self.follow.check_carried(self.home[2])
            if self._waiting_clearance(ground_ready and self.car.stopped() and carried is not False
                                       and self.reserved and self._lease_confirmed()):
                stage = 'TAKEOFF' if self.drone.s.fcu.armed else 'WAIT_ARM'
            else:
                stage = 'VERIFY'
        elif phase in ('COUNTDOWN', 'OFFBOARD_ENTRY', 'TAKEOFF', 'HOVER'):
            stage = 'TAKEOFF'
        elif phase in ('LAND_REQUEST', 'LANDING'):
            stage = 'LANDING'
        self._publish(stage)

    def _above(self, pose):
        r, t = self.drone.reference
        return r.T @ (self._roof_map(pose, UPPER_Z) - t)

    def _reserve(self, *, preview):
        self.reserved = False
        start, report = prepare_transfer(self.car, partial(self.drone.service_call, guard=self.ctx.guard),
                                         preview=preview, guard=self.ctx.guard)
        self.pnc_mode = report['pnc_mode']
        self.journal.flight.update(pnc_mode=self.pnc_mode, pnc_version=report['pnc_version'])
        self._wait(self._lease_confirmed, LIMITS['car']['action_sync_s'], '未确认本趟 P1 转场租约', source='M27', code='0424')
        self.reserved = True
        distance = float(np.linalg.norm(start[:2] - self.car0[:2]))
        angle = math.degrees(abs(wrap(start[2] - self.car0[2])))
        for metric, actual, unit in (('departure_m', distance, 'm'), ('departure_deg', angle, 'deg')):
            if actual > LIMITS['follow'][metric]:
                self.ctx.warn('0848' if metric == 'departure_m' else '0849', '小车偏离起飞位置，按实时测量复核', source='F19', metric=metric,
                              actual=actual, limit=LIMITS['follow'][metric], unit=unit)
        path = [self._above(start)] + [self._above(p) for p in route.POINTS]
        self.drone.check_targets_bounds(path, ['上排转场'] * len(path))
        if preview:
            self.entry_path = [self.home + [0., 0., self.params['height']]] + path
            self.grid.check_entry(self.entry_path, self.drone, self.ctx.guard, warmup=True)
        else:
            path.insert(0, self.drone.pose()[0])
            reply = self.drone.service_call('check_trajectory', self.grid.path, path_of(path), guard=self.ctx.guard)
            if not reply.valid:
                reason = '左站扫码后转场净空复核拒绝，' + reply.reason
                self.ctx.warn('0771', reason, source='F18', metric='transfer_clearance', actual='拒绝')
                self._operator_hold(reason)
        self.journal.flight.setdefault('routes', []).append(
            dict(car=report, preview=preview, corridor_odom=[p.tolist() for p in path]))
        self.journal.save()

    def _before_approach(self):
        self.scanner.verify_ground_ready(self.ctx.guard, self.out_dir)
        self.camera_ready = True

    def _preflight(self):
        self.ctx.phase('PREFLIGHT')
        verify_vertical_profile(self.drone, Namespace(**self.params), self.journal)
        self.drone.require_disarmed_ground_start()
        if signature(self.car.site) != route.TRACK['calibration_sha256']:
            raise MissionAbort('双车位路线与当前车机标定不匹配')
        self._before_capture()
        self.journal.record.update(start_error=self.journal.flight['start_error'],
                                   start_remaining_m=self.journal.flight['approach'].get('remaining_m'))
        self.grid.start(self.ctx.guard)
        r, t = self.drone.freeze_reference()
        if r[2, 2] <= 0:
            raise MissionAbort('地图坐标系与飞控竖直方向不一致')
        self.car.bind_drone_frame(self.drone.reference)
        self.car.capture(route.LENGTH)
        self.home, self.home_yaw, self.car0 = self._capture_when_ready(before_approach=True)
        self.home_map = r @ self.home + t
        self.follow.setup()
        self.shelf_yaw = odom_heading(r, math.radians(SHELF_YAW_DEG))
        if self.params['low_z'] < self.home_map[2] + LIMITS['inspection']['min_roof_height_m']:
            raise MissionAbort('下排航点和返航高度须高于车顶至少 0.25 m')
        self.journal.flight.update(home_map=self.home_map.tolist(), car0=self.car0.tolist(),
                                   roof_offset=self.car.roof_offset.tolist(),
                                   roof_yaw_offset_deg=math.degrees(self.car.roof_yaw_offset))
        self._reserve(preview=True)
        takeoff = self.entry_path[0]
        targets = [takeoff, *(r.T @ (xyz - t) for _, xyz in self.route),
                   r.T @ (self._roof_map(route.END) - t)]
        if any((r @ p + t)[2] > MAX_MAP_Z for p in targets):
            raise MissionAbort('预计航点超过室内地图限高')
        names = ['起飞终点', *(name for name, _ in self.route), 'P2 车顶返航']
        self.drone.check_targets_bounds(targets, names)
        self.drone.check_ground_map(targets, names, self.home, guard=self.ctx.guard,
                                    ground_check=self._ground_check, skip_if_no_planner=False,
                                    defer_unknown_targets=False)
        self.ctx.guard()
        return (r @ takeoff + t)[2]

    def _scan_pair(self, first):
        self._publish('SCAN_RIGHT' if self.right else 'SCAN_LEFT')
        for index in (first, first + 1):
            name, xyz = self.route[index]
            # Both takeoff hold and a finished roof follow are already READY.
            if index != first:
                self.drone.reprepare(guard=self.ctx.guard)
            self.drone.fly_to_map(xyz, SHELF_YAW_DEG, name=name, guard=self.ctx.guard, max_map_z=MAX_MAP_Z)
            if index == first:
                finish = self.route[index + 1][1]
            else:
                finish = xyz if self.right else self._roof_map(self.car.check(), UPPER_Z)
            moved = self.scanner.scan_waypoint(
                index, name, xyz, finish, hold_s=self.params['hold'], retry_failed=True,
                min_map_z=self.home_map[2] + ROUTE_MIN_ABOVE_ROOF, max_map_z=MAX_MAP_Z,
                ctx=self.ctx, journal=self.journal,
            )
            if index == 3 and moved:
                self.drone.reprepare(guard=self.ctx.guard)
                self.drone.fly_to_map(xyz, SHELF_YAW_DEG, name='返回右下观察点', guard=self.ctx.guard,
                                      max_map_z=MAX_MAP_Z)

    def _settle_above(self, *, stopped, duration):
        target = self._above(self.car.check())
        self.drone.wait_settled(lambda: self._above(self.car.check()), .05, height_ref_z=target[2],
                                target_height=0., yaw_ref=self.shelf_yaw, seconds=duration, speed_limit=.05,
                                guard=self.ctx.guard, stopped=stopped)

    def _transfer(self):
        self._publish('TRANSFER_PREP')
        # scan_waypoint's finish argument only affects sequencing. Explicitly
        # leave the last close-up, rejoin the measured roof and relinquish EGO.
        self.drone.reprepare(guard=self.ctx.guard)
        self.drone.fly_to(self._above(self.car.check()), self.shelf_yaw, name='P1 上排转场交接点',
                          guard=self.ctx.guard, max_map_z=MAX_MAP_Z)
        self._settle_above(stopped=True, duration=.5)
        self.drone.reprepare(guard=self.ctx.guard)
        self._reserve(preview=False)
        axis_yaw = odom_heading(self.car.car_from_odom, route.START[2])
        self.follow.start(self.home[2], self.shelf_yaw, np.array([math.cos(axis_yaw), math.sin(axis_yaw)]),
                          self.ctx.guard)
        self._wait(lambda: self.follow.clearance_ready.is_set()
                   and self.drone.s.get('gateway_status', 'roof_follow_streaming') is True
                   and self.drone.s.get('gateway_status', 'follow_profile') == self.follow.profile,
                   LIMITS['follow']['handoff_timeout_s'], '未确认本趟随动指令流及净空，禁止发车', code='0815')
        self._settle_above(stopped=False, duration=.2)
        self._publish('TRANSFER')
        self.transferring = True
        parked = self.ctx.move_car(self.car, self.winch, follow=self.follow, grid=self.grid, distance=route.LENGTH)
        self.car0 = parked.copy()
        self.right, self.transferring = True, False
        self.ctx.guard()
        self.journal.flight.update(stop_error=start_error(parked, route.END), m65=self.car.report,
                                   parked_xyyaw=parked.tolist())
        self.journal.record.update(stop_error=self.journal.flight['stop_error'],
                                   stop_remaining_m=self.car.report.get('remaining_m'))
        self.follow.parked = self._above(parked)
        self._wait(lambda: np.linalg.norm(self.follow.reference[1]) <= LIMITS['follow']['park_speed_mps']
                   and np.linalg.norm(self.follow.reference[0] - self.follow.parked[:2]) <= LIMITS['follow']['park_error_m'],
                   LIMITS['follow']['park_timeout_s'], 'P2 停车后随动参考未对准')
        self._settle_above(stopped=False, duration=1.)
        self.follow.finish(self.ctx.guard)
        self._wait(lambda: self.drone.s.get('gateway_status', 'roof_follow') is False
                   and self.drone.s.get('gateway_status') == 'READY', LIMITS['follow']['handoff_timeout_s'], 'P2 未确认退出随动', code='0887')
        self._record_follow()
        self.journal.save()

    def _roof_odom(self):
        # P2 was measured once at the end of the transfer. Keep the landing
        # target fixed while live pose and lease checks supervise the station.
        if self.right:
            r, t = self.drone.reference
            return r.T @ (self._roof_map(self.car0) - t)
        return super()._roof_odom()

    def _pre_land_check(self):
        if not self.right or not self.reserved:
            raise MissionAbort('未确认本趟 P2，禁止降落')
        super()._pre_land_check()

    def _execute(self):
        try:
            self._run_scan()
        except (TrackNotReady, TripError) as exc:
            if self.ctx.recovering or (self.drone.s.phase in ('LAND_REQUEST', 'LANDING') and self.drone.s.fcu.armed):
                # A descent with an invalidated target must never be allowed to
                # continue under an operator-wait heartbeat.
                raise MissionAbort(str(exc)) from exc
            self.ctx.warn(getattr(exc, 'code', '0880'), str(exc), source='M27', metric='track_authorization', actual='未确认')
            self._operator_hold(str(exc))

    def _run_scan(self):
        takeoff_map_z = self._preflight()
        self.drone.wait_arm('P1 已就位，等待本趟复核，请以网页实时就绪提示为准',
                            test_name=self.task, guard=self.ctx.guard, ground_check=self._ground_check)
        self.drone.takeoff(self.params['height'], takeoff_map_z, delay_s=self.delay_s,
                           min_odom_z=self.home[2] + LIMITS['takeoff']['min_height_m'], test_name=self.task, guard=self.ctx.guard,
                           pre_takeoff_check=self.winch.require_ready,
                           clearance_check=lambda: self.grid.check_entry(self.entry_path, self.drone, self.ctx.guard))
        self.drone.hover(self.hover_s, test_name=self.task, guard=self.ctx.guard)
        self.ctx.phase('ROUTE')
        self._scan_pair(0)
        self._transfer()
        self._scan_pair(2)
        self.camera_ready = False
        self._publish('RETURN')
        pose = self.car0
        landing_yaw = odom_heading(self.car.car_from_odom, pose[2] + self.car.roof_yaw_offset)
        self.journal.flight.update(return_goal_map=self._roof_map(pose).tolist(), landing_yaw_odom=landing_yaw)
        self._return_and_land(self._roof_odom(), landing_yaw)
        self.ctx.guard()
        if self.drone.s.fcu.mode != 'POSCTL':
            self._operator_hold('着地上锁后未确认 POSCTL，保留停车锚点')
        # No further flight command may use this lease. Release changes the
        # status stream during the RPC, so stop matching it only after POSCTL.
        self.reserved = False
        release_scan(self.car, partial(self.drone.service_call, guard=self.ctx.guard))
        self.journal.record.update(end='SUCCEEDED', end_wall=self._clock.time())
        self._publish('DONE')
        self.journal.save()


def run_car_only(args):
    """Explicit empty-vehicle test. No camera, winch, FCU or UAV connections."""
    from .car import CarSkill
    from .entry import mission_signals, trip_directory, trip_lock

    with trip_lock(), mission_signals():
        rospy.init_node('tether_test7_car', anonymous=True, disable_signals=True)
        out = Path(trip_directory(args.out, 'tether_test7_car'))
        car = CarSkill.from_base(args.frames, task_id='tether_test7_car', prepared_motion=True)
        log = dict(track_id=route.TRACK_ID, grid_sha256=route.GRID['sha256'], start_wall=time.time(),
                   stages=[], end='ABORTED', thresholds=snapshot(), pnc_mode=None,
                   error_policy_version=ERROR_POLICY_VERSION)

        warnings = WarnTracker()

        def warn(code, message, **kwargs):
            if warnings.record(code, message, car.report.get('mode', 'preflight'), **kwargs):
                say(format_warning(code, message, **kwargs))

        car.backend.on_track_warning = warn

        def guard():
            if rospy.is_shutdown():
                raise MissionAbort('ROS 已退出')
            car.backend.check()
            car.backend.require_drive_mode()

        def call(_name, service, **kwargs):
            guard()
            try:
                return service(**kwargs)
            except rospy.ServiceException as error:
                raise TrackNotReady(str(error)) from error

        preparing = False
        try:
            while True:
                if rospy.is_shutdown():
                    raise MissionAbort('ROS 已退出')
                problem = car.problem()
                if not problem:
                    break
                record_state(log, 'M01', problem, 'preflight', time.time())
                time.sleep(.05)
            car.capture(route.LENGTH)
            preparing = True
            start, report = prepare_track(car, 'scan_start', call, route=route)
            log['pnc_mode'] = report['pnc_mode']
            log['stages'].append(report)
            if not report['already_at_start']:
                start = car.backend.navigate(guard, distance=route.LENGTH, approach=True)
                report.update(car.report)
            log['start_error'] = start_error(start, route.START)
            for preview in (True, False):
                _, report = prepare_transfer(car, call, preview=preview, guard=guard)
                log['pnc_version'] = report['pnc_version']
                log['stages'].append(report)
            parked = car.go_to(guard, distance=route.LENGTH)
            report.update(car.report)
            log['stop_error'] = start_error(parked, route.END)
            car.landing_allowed()
            release_scan(car, call)
            log['end'] = 'SUCCEEDED'
            say('空车 P1 → P2 完成，已在 P2 复核停车')
            return 0
        except BaseException as exc:
            log['reason'] = str(exc)
            if preparing:
                log['stop'] = car.stop_and_verify()
                say(log['stop'])
            if car.sent and log['stages']:
                log['stages'][-1].update(car.report)
            if isinstance(exc, CarControlFault):
                log['errors'] = [dict(exc.event, phase='scan_transfer')]
                say(format_error(exc.event))
            if isinstance(exc, ClearanceStop):
                log['car_clearance_stop'] = clearance_event(exc, 'scan_transfer' if log['stages'] else 'scan_start')
                event = log['car_clearance_stop']
                say(format_error(event) if event['level'] == 'ERROR' else
                    format_warning(event['code'], event['reason'], source=event['source']))
            if isinstance(exc, (TrackNotReady, TripError)):
                warn(getattr(exc, 'code', '0880'), str(exc) + '，保持停车，等待人工取消，不重发动作', source='M27',
                     metric='track_authorization', actual='拒绝')
                log['end'] = 'INTERRUPTED'
                while not rospy.is_shutdown():
                    problem = car.problem()
                    if problem:
                        warn(getattr(problem, 'code', '0176'), problem, source='M26', metric='car_status')
                    elif not car.stopped():
                        warn('0882', '停车尚未确认', source='M28', metric='stop_confirmed')
                    time.sleep(.05)
            if isinstance(exc, KeyboardInterrupt):
                log['end'] = 'INTERRUPTED'
                record_state(log, 'D14', '用户主动取消任务', 'car', time.time())
            raise
        finally:
            car.close()
            log['end_wall'] = time.time()
            log['warnings'] = warnings.summary() + [item for stage in log['stages'] for item in stage.get('warnings', [])]
            log['fault_summary'] = build_fault_summary(log)
            try:
                (out / 'car_track.json').write_text(json.dumps(log, ensure_ascii=False, allow_nan=False))
            except (OSError, TypeError, ValueError) as exc:
                warn('1006', '空车记录保存失败，' + str(exc), source='O07', metric='car_track_save')
