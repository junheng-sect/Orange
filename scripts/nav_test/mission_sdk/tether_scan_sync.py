"""Two parked shelf scans with one interlocked, shelf-facing roof transfer."""
from orange_gates import LIMITS, snapshot
from orange_gates.policy import ERROR_POLICY_VERSION
from orange_gates.events import ClearanceStop, build_fault_summary, clearance_event, format_error, format_warning
from argparse import Namespace
from functools import partial
import json
import math
from pathlib import Path
import time

import numpy as np
import rospy
from std_msgs.msg import String

from car_bridge.calib import signature
from car_motion import scan_track as route
from drone_navigation.core import wrap
from nav_forward import path_of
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
                raise TrackNotReady('原厂归位后 OrangePNC 尚未取得控制权')
            time.sleep(.04)
    start, report = prepare_track(car, 'scan_transfer', call, route=route)
    if report.get('preview_only') is not preview:
        raise MissionAbort('转场预检与本趟执行阶段不一致')
    return start, report


def release_scan(car, call):
    reply = call('release_scan', car.backend.prepare_motion, mode='scan_release',
                 distance=route.LENGTH, lease_id=car.backend.lease_id)
    if not reply.success:
        raise MissionAbort(reply.message)


class TetherScanSyncMission(FixedRouteSupport, FollowSupport, TetherScanMission):
    task_name = task = TETHER_SCAN_SYNC
    task_label = '系留 test7'
    route_spec = route
    start_mode, drive_mode, start_label = 'scan_start', 'scan_transfer', 'P1'
    extra_columns = ['car_yaw_odom_rad', 'drone_yaw_odom_rad', 'yaw_reference_rad',
                     'shelf_yaw_error_rad', *TRACK_SAMPLE_COLUMNS[4:]]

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
            self._publish('ABORTED')
        finally:
            if (self.prepared and not self.car.sent and self.drone.s.phase in ('PREFLIGHT', 'WAIT_ARM')
                    and self.drone.fc.on_ground() and not self.drone.s.fcu.armed):
                self.journal.flight['car_abort_stop'] = self.car.stop_and_verify()
            self._abort(reason)

    def _guard(self):
        self.grid.guard()
        self.follow.guard()
        phase = self.drone.s.phase
        # The inherited guards bind the aircraft to the currently parked
        # vehicle. Only the dispatched P1→P2 action suspends that station lock.
        if self.transferring and self.car.sent:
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
            at_station = route.at_end if self.right else route.at_start
            if not self.car.stopped() or not at_station(self.car.check()):
                raise MissionAbort('小车偏离当前扫码车位或停车失效')
            if self.home is None:
                self.follow.check_carried(self.carry_z)
        if self.reserved:
            status = self.car.backend._fresh_status()
            if (not status.get('lease_active') or status.get('lease_id') != self.car.backend.lease_id
                    or status.get('track_id') != route.TRACK_ID or status.get('track_phase') != self.drive_mode):
                raise MissionAbort('本趟扫码车位租约已失效')
            if self.right:
                self.car.landing_allowed()
            elif not self.car.sent:
                if status.get('state') != 'READY' or status.get('path_backend') != 'orange':
                    raise MissionAbort('P1 转场准备状态已失效')
                if phase != 'WAIT_ARM' and not self._lease_confirmed():
                    raise MissionAbort('OrangePNC 转场就绪或本趟模式已失效')
        stage = self.stage
        if phase == 'WAIT_ARM':
            self._ground_check()
            carried = self.follow.check_carried(self.home[2])
            if self._waiting_clearance(carried is not False and self.reserved and self._lease_confirmed()):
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
        self._wait(self._lease_confirmed, LIMITS['car']['action_sync_s'], '未确认本趟 P1 转场租约', source='M27')
        self.reserved = True
        distance = float(np.linalg.norm(start[:2] - self.car0[:2]))
        angle = math.degrees(abs(wrap(start[2] - self.car0[2])))
        for metric, actual, unit in (('departure_m', distance, 'm'), ('departure_deg', angle, 'deg')):
            if actual > LIMITS['follow'][metric]:
                self.ctx.warn('F19', '小车偏离起飞位置，按实时测量复核', metric=metric,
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
                raise MissionAbort('左站扫码后转场净空复核失败：' + reply.reason)
        self.journal.flight.setdefault('routes', []).append(
            dict(car=report, preview=preview, corridor_odom=[p.tolist() for p in path]))
        self.journal.save()

    def _preflight(self):
        self.ctx.phase('PREFLIGHT')
        verify_vertical_profile(self.drone, Namespace(**self.params), self.journal)
        self.drone.require_disarmed_ground_start()
        if signature(self.car.site) != route.TRACK['calibration_sha256']:
            raise MissionAbort('双车位路线与当前车机标定不匹配')
        self.scanner.verify_ground_ready(self.ctx.guard, self.out_dir)
        self.camera_ready = True
        self._before_capture()
        self.grid.start(self.ctx.guard)
        r, t = self.drone.freeze_reference()
        if r[2, 2] <= 0:
            raise MissionAbort('地图坐标系与飞控竖直方向不一致')
        self.car.bind_drone_frame(self.drone.reference)
        self.car0 = self.car.capture(route.LENGTH)
        self.home, self.home_yaw, _ = self.drone.pose()
        self.home_map = r @ self.home + t
        self.car.capture_roof_offset(self.home, self.home_yaw, self.car0)
        if np.any(np.abs(self.car.roof_offset) > [.325, .275]):
            raise MissionAbort('P1 实测机位超出车顶投影')
        self.follow.setup()
        self.shelf_yaw = odom_heading(r, math.radians(SHELF_YAW_DEG))
        self._ground_check()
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
                   LIMITS['follow']['handoff_timeout_s'], '未确认本趟随动指令流及净空，禁止发车')
        self._settle_above(stopped=False, duration=.2)
        self._publish('TRANSFER')
        self.transferring = True
        parked = self.ctx.move_car(self.car, self.winch, follow=self.follow, grid=self.grid, distance=route.LENGTH)
        if not route.at_end(parked):
            raise MissionAbort('未在固定 P2 车位停稳')
        self.car0 = parked.copy()
        self.right, self.transferring = True, False
        self.ctx.guard()
        self.journal.flight.update(stop_error=start_error(parked, route.END), m65=self.car.report,
                                   parked_xyyaw=parked.tolist())
        self.follow.parked = self._above(parked)
        self._wait(lambda: np.linalg.norm(self.follow.reference[1]) <= LIMITS['follow']['park_speed_mps']
                   and np.linalg.norm(self.follow.reference[0] - self.follow.parked[:2]) <= LIMITS['follow']['park_error_m'],
                   LIMITS['follow']['park_timeout_s'], 'P2 停车后随动参考未对准')
        self._settle_above(stopped=False, duration=1.)
        self.follow.finish(self.ctx.guard)
        self._wait(lambda: self.drone.s.get('gateway_status', 'roof_follow') is False
                   and self.drone.s.get('gateway_status') == 'READY', LIMITS['follow']['handoff_timeout_s'], 'P2 未确认退出随动')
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
        if not self.right or not self.reserved or not route.at_end(self.car.check()):
            raise MissionAbort('未确认本趟 P2，禁止降落')
        super()._pre_land_check()

    def _execute(self):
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
                   stages=[], end='ABORTED', thresholds=snapshot(), pnc_mode='car',
                   error_policy_version=ERROR_POLICY_VERSION)

        def guard():
            if rospy.is_shutdown():
                raise MissionAbort('ROS 已退出')
            car.check()
            car.require_drive_mode()

        def call(_name, service, **kwargs):
            guard()
            return service(**kwargs)

        preparing = False
        try:
            deadline = time.monotonic() + 6.
            while car.problem():
                if rospy.is_shutdown() or time.monotonic() >= deadline:
                    raise MissionAbort('单车预检未就绪：' + car.problem())
                time.sleep(.05)
            car.capture(route.LENGTH)
            preparing = True
            start, report = prepare_track(car, 'scan_start', call, route=route)
            log['stages'].append(report)
            if not report['already_at_start']:
                start = car.backend.navigate(guard, distance=route.LENGTH, approach=True)
                report.update(car.report)
            if not route.at_start(start):
                raise MissionAbort('空车未到达 P1')
            log['start_error'] = start_error(start, route.START)
            for preview in (True, False):
                _, report = prepare_transfer(car, call, preview=preview, guard=guard)
                log['pnc_version'] = report['pnc_version']
                log['stages'].append(report)
            parked = car.go_to(guard, distance=route.LENGTH)
            report.update(car.report)
            if not route.at_end(parked):
                raise MissionAbort('空车未到达 P2')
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
                say(format_error(log['car_clearance_stop']))
            if isinstance(exc, TrackNotReady):
                say(format_warning('M27', str(exc), actual='拒绝'))
            raise
        finally:
            car.close()
            log['end_wall'] = time.time()
            log['warnings'] = [item for stage in log['stages'] for item in stage.get('warnings', [])]
            log['fault_summary'] = build_fault_summary(log)
            (out / 'car_track.json').write_text(json.dumps(log, ensure_ascii=False, allow_nan=False))
