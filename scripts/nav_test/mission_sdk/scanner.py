"""Fixed-orientation shelf scanning with a guarded stop at each decode."""
import hashlib
import json
import math
from pathlib import Path
import shutil
import subprocess
import threading
import time

import numpy as np
import rospy

from .runtime import MissionAbort, say
from drone_navigation.core import heading
from vertical_profile import validate_scan_save_frames


from orange_gates import LIMITS
SCAN = LIMITS['inspection']


class ScanUnavailable(ValueError):
    """An observation failed independently of the motion guard."""

    def __init__(self, message, code='1012'):
        super().__init__(message)
        self.code = code


class CalibrationProblem(str):
    code = '1008'


class ShelfScannerSkill:
    optional_after_start = False

    def __init__(self, drone, *, clock=time, say_fn=say):
        from barcode_reader_camera.srv import SetSession
        from camera_scan_health import SERVICES
        from drone_inspection.shelf import ShelfScanTracker

        self.drone = drone
        self.tracker = ShelfScanTracker(drone, target_topic='/tether_test4/target_tag_pose', frames_limit=400)
        self._set_session = rospy.ServiceProxy(SERVICES[2], SetSession)
        self._clock, self._say = clock, say_fn
        self.attempted = set()
        self.session_dir = ''
        self.save_frames = 'off'
        self._decode_done = None

    def record_setup(self, yaw_deg, max_map_z):
        from drone_inspection.geometry import STANDOFF, paper_axes

        self.tracker.yaw = math.radians(yaw_deg)
        self.tracker.axes = paper_axes(self.tracker.yaw)
        configuration = {}
        for path in self.tracker.config_paths:
            data = path.read_bytes()
            configuration[path.name] = dict(sha256=hashlib.sha256(data).hexdigest(),
                                            yaml=data.decode('utf-8'))
        workspace = Path(__file__).resolve().parents[3]
        try:
            commit = subprocess.check_output(['git', 'rev-parse', 'HEAD'], cwd=workspace,
                                             text=True, stderr=subprocess.DEVNULL, timeout=1.).strip()
            status = subprocess.check_output(['git', 'status', '--short'], cwd=workspace,
                                             text=True, stderr=subprocess.DEVNULL, timeout=1.).strip()
        except (OSError, subprocess.SubprocessError):
            commit, status = None, None
        return dict(
            batches=[], scans=[], tag_counts=dict(discovered=0, passed_precheck=0, arrived=0, read_ok=0),
            label_geometry=dict(model='fixed_upright_position_only', frame='drone_map',
                                axes=self.tracker.axes.tolist(), standoff_m=STANDOFF, max_control_z=max_map_z),
            configuration=configuration, versions={workspace.name: dict(commit=commit, status=status)},
        )

    def activate_session(self, out_dir, save_frames='off'):
        mode = validate_scan_save_frames(save_frames)
        root = Path(out_dir).resolve() / 'barcode'
        if root.is_symlink() or (root.exists() and not root.is_dir()):
            raise MissionAbort('扫码记录路径必须是本趟目录下的普通目录')

        def ground_guard(**_):
            fcu = self.drone.s.fcu
            if (rospy.is_shutdown() or self.drone.s.startup_armed
                    or (fcu is not None and fcu.armed)
                    or (self.drone.fc.ext_fresh() and not self.drone.fc.on_ground())):
                raise MissionAbort('切换扫码会话期间必须保持地面上锁')

        response = self.drone.service_call(
            'barcode.set_session', self._set_session, save_dir=str(root),
            save_frames=mode, log_attempts=True, guard=ground_guard,
        )
        if not response.success:
            raise MissionAbort('切换扫码会话失败：' + response.message)
        session = Path(response.session_dir)
        if not session.is_absolute() or session.resolve().parent != root:
            raise MissionAbort('读码节点返回的会话目录与本趟目录不匹配')
        self.save_frames = mode
        self.session_dir = str(session)
        self._say('[ OK ] 扫码会话切换成功：%s（存图=%s）' % (self.session_dir, mode))
        return self.session_dir

    def _stream_problem(self):
        from camera_scan_health import FULL_SIZE, SMALL_SIZE, fresh_message, valid_camera_info

        vision = self.tracker.vision
        now = rospy.Time.now()
        if not fresh_message(vision.latest, now):
            return 'AprilTag 相机角点流未就绪或已断流'
        for info, size in ((vision.small_info, SMALL_SIZE), (vision.info, FULL_SIZE)):
            if not valid_camera_info(info, size) or not fresh_message(info, now, max_age=1.):
                return CalibrationProblem('OV13855 %d×%d 标定未就绪或已断流' % size)
        return ''

    def verify_ground_ready(self, guard, out_dir):
        import rosservice
        from camera_scan_health import SERVICES

        if not self.session_dir:
            raise MissionAbort('本趟扫码会话尚未切换')
        if not self.optional_after_start and self.save_frames != 'off' and shutil.disk_usage(out_dir).free < SCAN['min_disk_gib'] * 1024 ** 3:
            raise MissionAbort('可用空间不足 1 GiB，无法开始扫码')
        label = self.tracker.layout['label']
        width, height, size, offset_x, offset_y = (
            label['width_meters'], label['height_meters'], self.tracker.layout['target_marker_size_m'],
            label['tag_offset_x_meters'], label['tag_offset_y_meters'],
        )
        if (not all(math.isfinite(value) for value in (width, height, size, offset_x, offset_y))
                or size <= 0 or abs(offset_x) + size / 2 > width / 2
                or abs(offset_y) + size / 2 >= height / 2):
            raise MissionAbort('扫码版式尺寸或 AprilTag 外框无效')

        # Bound the master lookup as well as the wait for new camera samples.
        online = self.drone.service_call('barcode.services', rosservice.get_service_list, guard=guard)
        missing = set(SERVICES) - set(online)
        if missing:
            raise MissionAbort('扫码服务未就绪：' + '、'.join(sorted(missing)))
        deadline = self._clock.monotonic() + SCAN['camera_ready_s']
        while True:
            guard()
            problem = self._stream_problem()
            if not problem:
                return
            if self._clock.monotonic() >= deadline:
                raise MissionAbort(problem)
            self._clock.sleep(.05)

    def preflight_stream_problem(self, phase):
        if phase in ('WAIT_ARM', 'COUNTDOWN', 'OFFBOARD_ENTRY'):
            return self._stream_problem()
        return ''

    def _require_stream(self):
        problem = self._stream_problem()
        if problem:
            raise ScanUnavailable(problem, getattr(problem, 'code', '1007'))

    def _precheck(self, goal_map, goal_odom, current, min_map_z, max_map_z, ctx):
        ctx.guard(stopped=True)
        self._require_stream()
        if not np.isfinite(goal_map).all():
            raise ValueError('读码点含无效坐标')
        if goal_map[2] > max_map_z:
            raise ValueError('读码点超过室内地图限高 %.2f m' % max_map_z)
        if goal_map[2] < min_map_z:
            raise ValueError('读码点低于本趟车顶最小净空（地图 Z %.3f m）' % min_map_z)
        self.drone.check_targets_bounds([goal_odom], ['读码点'])
        short = np.linalg.norm(current - goal_odom) < .20
        points = [current, goal_odom] if short else [goal_odom]
        reply = self.drone.check_trajectory(points, guard=ctx.guard, stopped=True)
        if not reply.valid:
            raise ValueError(reply.reason)
        return short

    def _save(self, journal):
        record = journal.record
        passed = {(c['family'], c['id']) for batch in record['batches'] for c in batch['candidates']
                  if c['status'] == 'planned'}
        record['tag_counts'].update(
            discovered=len(self.tracker.discovered), passed_precheck=len(passed), arrived=len(self.attempted),
            read_ok=sum(scan['status'] == 'success' for scan in record['scans']),
        )
        journal.save()

    def _event(self, batch, action, **fields):
        self._say('TETHER_SCAN_EVENT ' + json.dumps(
            dict(observation=batch['observation'], name=batch['name'], action=action, **fields),
            ensure_ascii=False, allow_nan=False, separators=(',', ':')))

    def scan_waypoint(self, index, name, xyz_map, next_xyz_map, *, hold_s, min_map_z, max_map_z,
                      ctx, journal, retry_failed=False):
        from drone_inspection.geometry import shortest_order

        vision = self.tracker.vision
        vision.select(None)
        with vision.lock:
            vision.frames.clear()
        batch = dict(observation=index + 1, name=name, goal_map=list(xyz_map),
                     yaw_deg=math.degrees(self.tracker.yaw), observations=[], candidates=[], order=[])
        journal.record['batches'].append(batch)
        if self.optional_after_start:
            problem = self._stream_problem()
            if problem:
                batch.update(status='failed', reason=problem, frames=0)
                self._event(batch, '跳过观察', reason=problem)
                ctx.warn(getattr(problem, 'code', '1007'), problem, source='S22', metric='observation', detail=dict(observation=index+1))
                self._save(journal)
                return False
        self._event(batch, '识别标签')
        self._save(journal)
        self.drone.pause(1., guard=ctx.guard, stopped=True)
        start = rospy.Time.now()
        seconds = max(SCAN['min_window_s'], hold_s - 1.)
        self.drone.pause(seconds + SCAN['frame_slack_s'], guard=ctx.guard, stopped=True)
        frames = vision.window(start, start + rospy.Duration(seconds))
        batch['frames'] = len({frame.header.stamp.to_nsec() for frame in frames})
        problem = self._stream_problem()
        if batch['frames'] < SCAN['min_frames'] or problem:
            batch.update(status='failed', reason=problem or '观察窗口内 AprilTag 相机数据断流')
            if self.optional_after_start:
                ctx.warn(getattr(problem, 'code', '1007') if problem else '1009', batch['reason'], source='S22', metric='observation', detail=dict(observation=index+1))
            self._save(journal)
            return False
        samples = self.tracker.observe(frames, batch['observations'], guard=lambda: ctx.guard(stopped=True))
        targets = {}
        for key in sorted({(item['family'], item['id']) for item in batch['observations']}):
            entry = dict(family=key[0], id=key[1], status='unattempted')
            batch['candidates'].append(entry)
            if key in self.attempted:
                entry['status'] = 'already_attempted'
                continue
            try:
                goal, odom, angle, details = self.tracker.target(samples.get(key, {}))
                entry.update(details)
                self._precheck(goal, odom, self.drone.pose()[0], min_map_z, max_map_z, ctx)
            except ValueError as error:
                entry.update(status='skipped', reason=str(error))
                continue
            entry['status'] = 'planned'
            targets[key] = goal, odom, angle, entry

        r, t = self.drone.reference
        start_map = r @ self.drone.pose()[0] + t
        finish = np.asarray(next_xyz_map)
        if len(targets) > SCAN['max_tags']:
            for key in sorted(targets)[SCAN['max_tags']:]:
                targets.pop(key)[3].update(status='skipped', reason='tag_count_limit')
        order, distance = shortest_order(start_map, {key: target[0] for key, target in targets.items()}, finish)
        ctx.guard(stopped=True)
        batch.update(order=[key[1] for key in order], distance_m=distance,
                     start_map=start_map.tolist(), finish_map=finish.tolist())
        self._save(journal)
        self._event(batch, '扫描规划完成', order=batch['order'], frames=batch['frames'])

        moved = False
        for key in order:
            goal, odom, angle, entry = targets[key]
            try:
                short = self._precheck(goal, odom, self.drone.pose()[0], min_map_z, max_map_z, ctx)
            except ValueError as error:
                entry.update(status='skipped', reason=str(error))
                self._save(journal)
                continue
            self.drone.reprepare(guard=ctx.guard)
            self.drone.fly_to(odom, heading(r.T, angle), name='Tag %d 读码点' % key[1],
                              guard=ctx.guard, check_segment=short, max_map_z=max_map_z)
            moved = True
            self.attempted.add(key)
            scan = dict(family=key[0], id=key[1], observation=index + 1, goal_map=goal.tolist(),
                        started_ns=rospy.Time.now().to_nsec(), status='running')
            journal.record['scans'].append(scan)
            self._read_tag(key, scan, batch, ctx, journal, retry_failed)
        return moved

    def _read_tag(self, key, scan, batch, ctx, journal, retry_failed):
        """Stay at one settled read pose. Count a tag once, regardless of the number of attempts."""
        if retry_failed:
            scan['attempts'] = []
        for number in range(1, 3 if retry_failed else 2):
            attempt = dict(attempt=number, started_ns=rospy.Time.now().to_nsec(), status='running')
            if retry_failed:
                scan['attempts'].append(attempt)
            self._event(batch, '读取 QR', tagId=key[1], attempt=number)
            self._save(journal)
            started = self._clock.monotonic()
            try:
                # Each call resets the selected tag's pose buffer and requires
                # a full-resolution QR frame captured after its own start.
                result = self._decode_once(key, ctx)
                if retry_failed and result.get('reason') in ('busy', 'cancelled', 'disabled', 'no_formats'):
                    raise ScanUnavailable('读码服务不可用：' + result['reason'])
                attempt.update(result)
                retry = retry_failed and number == 1 and result['status'] == 'failed'
                if not retry:
                    scan.update(result)
            except ScanUnavailable as error:
                result = dict(status='failed', reason=str(error))
                attempt.update(result)
                scan.update(result)
                ctx.warn(error.code, '标签 #%s 第 %d 次读码，%s' % (key[1], number, error), source='S20',
                         metric='decode_elapsed', actual=self._clock.monotonic()-started,
                         limit=SCAN['decode_timeout_s'], unit='s')
                retry = False
            except BaseException as error:
                attempt.update(status='aborted', reason=str(error))
                scan.update(status='aborted', reason=str(error))
                raise
            finally:
                self._save(journal)
            self._event(batch, '读码结束', tagId=key[1], status=result['status'], attempt=number, willRetry=retry)
            if not retry:
                break

    def _decode_once(self, key, ctx):
        vision = self.tracker.vision
        done, result = threading.Event(), {}

        def decode():
            try:
                result['response'] = vision.decode()
            except Exception as error:
                result['error'] = error
            finally:
                done.set()

        def check():
            ctx.guard(stopped=True)
            self._require_stream()

        vision.select(key)
        try:
            self.drone.pause(SCAN['settle_s'], guard=ctx.guard, stopped=True)
            check()
            start = rospy.Time.now()
            deadline = self._clock.monotonic() + SCAN['decode_timeout_s']
            self._decode_done = done
            threading.Thread(target=decode, daemon=True).start()
            while not done.is_set():
                check()
                remaining = deadline - self._clock.monotonic()
                if remaining <= 0:
                    raise ScanUnavailable('读码服务超时', '1011')
                self._clock.sleep(min(.025, remaining))
            check()
            if self._clock.monotonic() >= deadline:
                raise ScanUnavailable('读码服务超时', '1011')
            if 'error' in result:
                raise ScanUnavailable('读码服务断开：' + str(result['error']))
            response = result['response']
            if response.error in ('no_image', 'no_camera_info'):
                raise ScanUnavailable('全分辨率读码链路断流：' + response.error, '1013')
            if response.session_dir != self.session_dir:
                raise ScanUnavailable('读码返回的会话与本趟扫码会话不一致：' + response.error, '1014')
            import cv2
            try:
                return self.tracker.decode_result(response, start)
            except (ValueError, ArithmeticError, IndexError, TypeError, AttributeError, cv2.error) as exc:
                if not self.optional_after_start:
                    raise
                raise ScanUnavailable('读码结果无效，' + str(exc), '1015') from exc
        finally:
            vision.select(None)
            self.cancel_active_decode()

    def cancel_active_decode(self, _reason=None):
        done, self._decode_done = self._decode_done, None
        if done is None or done.is_set():
            return

        def cancel():
            try:
                self.tracker.vision.cancel()
            except rospy.ServiceException as error:
                self._say('读码取消服务异常：' + str(error))

        threading.Thread(target=cancel, daemon=True).start()

    def close(self):
        self.cancel_active_decode()
        self.tracker.close()
