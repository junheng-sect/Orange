"""One board-owned base per session. A browser never owns ROS processes."""
import fcntl
import json
import os
from pathlib import Path
import signal
import socket
import socketserver
import struct
import sys
import time
import traceback
import yaml

from console_protocol import ROOT, PROTOCOL, ID, PREWIND, ROUNDTRIP, ROOF_TASKS, FOUR_TASKS, binding, captures_photos, catalog, validate
from console_rpc import SOCKET, STATE, read, terminal, write
from console_events import BaseEvents
from console_protocol import binding_pace, expected_flight

sys.path[:0] = [str(ROOT), str(ROOT/'tools/uav'), str(ROOT/'tools/uav/missions')]
from scripts.flight_profile import LIMITS
from orange_gates import DIGEST, SOURCE
from map_manager.validator import ResourceChanged, check_versions, track_file, validation_reads
from base_inputs import FeedbackUnavailable, PILOT_TAKEOVER_EXIT
from winch_custody import WinchCustody, describe_winch

MANUAL_TIMEOUT = yaml.safe_load((ROOT/'tools/winch/winch.yaml').read_text())['manual_timeout_s']
TRIPS = Path.home()/'test_data/nav_test'


def tail(path):
    try:
        with path.open('rb') as stream:
            stream.seek(max(0, os.fstat(stream.fileno()).st_size - 8192))
            return stream.read().decode(errors='replace').splitlines()[-60:]
    except OSError:
        return []


class Session:
    def __init__(self, hw, profile, session, *, level_ev=False, level_flight=None, simulated=False, terminal_task=None):
        self.level_ev = level_ev
        self.level_flight = level_flight
        self.pace = binding_pace(level_flight, simulated=simulated)
        self.level_task = level_flight['taskId'] if level_flight else ROUNDTRIP
        self.hw, self.profile, self.session = hw, profile, session
        self.import_task = None
        self.import_transform = None
        if level_flight and 'importDigest' in level_flight:
            from import_route import frozen
            from tools.orange_task.plan import task_site
            self.data, self.import_task = frozen(STATE, level_flight)
            site = task_site(self.import_task)
            if (not level_ev or profile != 'ugv' or os.getenv('ORANGE_SITE') != site.site_id
                    or site.signature != self.data['siteSignature']):
                raise ValueError('导入巡检须使用与本趟场地一致的调平车载底座')
            self.import_transform = site.uav['map_from_uav_map']
        else:
            self.data = catalog(fixed_only=profile=='fixed', site_id=None if profile=='fixed' else os.getenv('ORANGE_SITE'),
                                include_terminal=True, level_ev=level_ev, level_task=self.level_task, pace=self.pace,
                                only_task=self.level_task if level_ev else terminal_task)
        self.state = 'ready'
        self.message = '等待底座反馈'
        self.active = self.child = self.manual = None
        self.last_seq = -1
        self.retired = set()
        self.recent = read(STATE/'recent', [])
        self.stop = False
        self.safe = self.available = self.holding = False
        self.window = 0.
        self.finishing = None
        self.photos = None
        self.custody = None
        self.seen = set()
        self.release_requested = False

    def status(self):
        arm = bool(self.active and self.active.get('phase') == 'WAIT_ARM' and self.safe
                   and self.child and self.child.poll() is None and self.hw.arm_ready()
                   and (not self.custody or self.custody.phase == 'auto'
                        and self.hw.confirmed('AUTO', self.window)))
        extra = {}
        active = self.active
        if self.import_task is not None:
            from tools.orange_task.telemetry import sample
            extra['monitor'] = sample(self.hw, self.import_transform)
            extra['monitor']['ground'] = self.hw.ground()
            if active and not extra['monitor']['ground']:
                active = dict(active, canCancel=False)
        return dict(**extra, **binding(self.data), levelEv=self.level_ev, protocol=PROTOCOL, state=self.state, session=self.session, profile=self.profile,
                    levelFlight=self.level_flight, available=self.available and not self.manual, armPrompt=arm,
                    armFreshMs=int(LIMITS['readiness']['track_age_s']*1000) if arm else 0,
                    message=self.message, recent=self.recent, active=active,
                    logs=terminal(STATE, self.session).get('logs', []),
                    manualAllowed=self.safe and not self.active and self.state == 'ready',
                    driveAllowed=(not (self.data.get('site') or {}).get('parkedOnly')
                                  and not (self.data.get('site') or {}).get('roofOnly')
                                  and self.hw.ground() and not self.active and self.state == 'ready' and not self.manual),
                    ugv=dict(state=self.hw.ugv_state, pose=self.hw.ugv_pose, mapId=getattr(self.hw,'ugv_map',None),
                             floorId=getattr(self.hw,'ugv_floor',None)))

    def phase(self, phase, message):
        self.active.update(phase=phase, message=message)
        self.flight['phases'].append(dict(phase=phase, message=message, wall=time.time()))
        self.save()

    def save(self):
        write(self.folder/('flight_'+self.task['id']+'.json'), self.flight)
        write(STATE/(self.active['id']+'.json'), self.active)

    def prepare(self, task, key, versions=None):
        if self.level_ev:
            if self.level_flight:
                if not task.get('levelEv') or self.level_flight != expected_flight(task, key):
                    raise ValueError('调平巡检与底座绑定的趟次或任务不符')
            elif task['id'] != ROUNDTRIP or self.seen and key not in self.seen:
                raise ValueError('调平实验底座仅允许本次地面往返，请结束底座后重新初始化')
        if self.active and key == self.active['id'] and self.task == task:
            return
        if (key in self.seen or (STATE/(key+'.json')).exists() or self.active or self.manual or self.release_requested
                or self.state != 'ready' or task['attachProfile'] != self.profile):
            raise ValueError('底座不匹配、请求已用或设备正在使用')
        self.hw.ready()
        self.trip_generation = getattr(self.hw, 'ugv_gen', None)
        self.resource_versions = versions or {}
        self.recovering = False
        self.seen.add(key)
        self.folder = TRIPS/(time.strftime('%Y%m%d_%H%M%S_')+task['id']+'_'+key[:8])
        self.folder.mkdir(parents=True)
        if self.import_task is not None:
            write(self.folder/'import_task.json', self.import_task)
        self.task = task
        self.progress = 0
        self.active = dict(id=key, taskId=task['id'], siteId=task.get('siteId'),
                           siteSignature=task.get('siteSignature'), revision=task['revision'], mapKey=task['mapKey'], outDir=str(self.folder),
                           bagPrefix=task['id'], expectUgvBag=False, state='preparing', canCancel=True,
                           canStop=False, logs=[], checks={})
        self.flight = dict(test=task['id'], thresholds_sha256=DIGEST, site_id=task.get('siteId'), site_signature=task.get('siteSignature'),
                           session_id=self.session, revision=task['revision'], route_revision=task.get('routeRevision'), request_id=key, start_wall=time.time(), phases=[], end='RUNNING',
                           map_id=task['mapId'], map_sha256=self.data['maps'].get(task['mapId'], {}).get('sha256'),
                           dll_observer=task['dllObserver'],
                           parameters={k: task[k] for k in ('height','hover','landVel','delay','rows','rowsByFace','dwell','heightFrame') if k in task})
        if self.level_ev:
            self.active['levelEv'] = self.flight['level_ev'] = True
        if self.import_task is not None:
            self.active['importDigest'] = self.flight['import_digest'] = task['importDigest']
            self.flight['import_task'] = {k: self.import_task[k] for k in ('id', 'version', 'name', 'profile')}
            self.flight['import_preset'] = task['importPreset']
        if 'pace' in task:
            self.active['pace'] = self.flight['pace'] = self.pace.as_dict()
        if task['id'] in FOUR_TASKS:
            self.custody = WinchCustody(self.hw, self.session, key, task)
            self.flight['stationPolicy'] = task['stationPolicy']
            self.active['capturePhotos'] = self.flight['parameters']['capturePhotos'] = captures_photos(task)
        if task.get('ugvTrack'):
            track = task['ugvTrack']
            self.flight['track'] = dict(track_id=track['track_id'], ugv_map_id=track['map_id'],
                                        floor_id=track['floor_id'],
                                        calibration_sha256=track['calibration_sha256'])
            if 'virtual_walls' in track.get('planning', {}):
                self.flight['track']['virtual_walls_sha256'] = track['planning']['virtual_walls']['sha256']
            else:
                self.flight['track']['grid_sha256'] = track['grid']['sha256']
            if task['id'] == ROUNDTRIP:
                self.flight['track'].update(points=track['points'], labels=track['labels'],
                                            length_m=track['length_m'], sample_s=track['sample_s'])
            if 'stations' in track:
                self.flight['track'].update(stations=track['stations'], points=track['points'],
                                            labels=track['labels'], yaw_deg=track['yaw_deg'])
                for field in ('planning', 'crossover', 'return_via', 'terminal_aisle', 'home_profile'):
                    if field in track:
                        self.flight['track'][field] = track[field]
        self.phase('PREPARE', '准备本趟资源，保持上锁')
        try:
            if task['id'] == ROUNDTRIP:
                self.window = self.hw.switch('OFF')
                self.phase('WINCH_OFF', '准备地面往返，等待绞盘 OFF 和零输出')
            with validation_reads() as files:
                self.hw.prepare(task, self.folder)
            check_versions(self.resource_versions)
            self.resource_versions.update(files)
            if 'virtual_walls' in task.get('ugvTrack', {}).get('planning', {}):
                self.phase('PREPARE', '几何预检通过，等待 EGO 虚拟墙与设备就绪')
            self.photos = getattr(self.hw, 'photos', None)
            self.deadline = time.monotonic()+LIMITS['readiness']['startup_s']
        except Exception as exc:
            self.finish('failed', str(exc))

    def command(self, verb, body):
        if verb == 'status':
            return self.status()
        if body.get('session') != self.session:
            raise ValueError('底座会话已变化')
        if verb == 'winch':
            return self.winch(body)
        if verb in ('prepare', 'submit') and body.get('levelEv', False) is not self.level_ev:
            raise ValueError('外部定位模式与本次底座不符')
        with validation_reads() as versions:
            if verb in ('prepare', 'submit') and body.get('taskId') in FOUR_TASKS | {ROUNDTRIP}:
                track_file(SOURCE)
                track_file(ROOT/'tools/ugv/pnc.yaml')
            task = validate(self.data, verb, body)
            if task and task.get('siteId'):
                if self.import_task is not None:
                    from import_route import frozen
                    current, snapshot = frozen(STATE, self.level_flight)
                    if snapshot != self.import_task or (verb == 'submit' and (
                            not self.active or read(self.folder/'import_task.json') != self.import_task)):
                        raise ValueError('导入任务快照不符，拒绝派发')
                else:
                    current = catalog(site_id=self.data['siteId'], include_terminal=True,
                                      level_ev=self.level_ev, level_task=self.level_task, pace=self.pace,
                                      only_task=task['id'])
                if current['site']['revision'] != self.data['site']['revision'] or validate(current,verb,body) != task:
                    raise ValueError('任务或场地已变化，需重新准备')
        key = body['id']
        if verb == 'down':
            if self.active or body['profile'] != self.profile or self.manual or self.release_requested:
                raise ValueError('须先结束当前任务或手动控线')
            if not self.safe or not self.hw.ground() or not self.hw.parked() or not self.hw.idle_recorder():
                raise ValueError('等待着地上锁、停车与关包确认')
            self.state = 'stopping'
            self.window = self.hw.switch('OFF')
        elif verb == 'prepare':
            self.prepare(task, key, versions)
        elif not self.active or self.active['id'] != key:
            raise ValueError('趟次不匹配')
        elif verb == 'submit':
            if task != self.task or self.active['state'] != 'prepared':
                raise ValueError('本趟未经准备或已经派发')
            # 此次请求已送达。复核失败不能等反馈恢复后代为派发。
            try:
                self._trip_ready()
            except (ValueError, RuntimeError) as exc:
                self.finish('failed', str(exc))
                raise
            if task['id'] == ROUNDTRIP and not self.hw.confirmed('OFF', self.window):
                raise ValueError('绞盘 OFF 或零输出未确认')
            try:
                self.active.update(state='starting')
                self.phase('STARTING', '复核本趟设备状态')
                self.window = self.hw.switch('OFF' if task['id'] in PREWIND or task['id'] == ROUNDTRIP else 'AUTO')
            except Exception as exc:
                self.finish('failed', str(exc))
                raise
            self.deadline = self.window + LIMITS['readiness']['connect_s']
        elif verb in ('cancel','cancel_ground','stop'):
            # 导入任务的旧网页取消入口也只能在请求当下确认着地上锁后执行，不排队。
            if (verb == 'cancel_ground' or self.import_task is not None) and (
                    self.task['id'] not in FOUR_TASKS or not self.hw.ground()):
                if verb == 'cancel_ground':
                    return dict(self.status(), cancelDenied=True)
                raise ValueError('未确认着地上锁，导入巡检未取消，请现场核实飞手接管')
            if verb == 'stop' and not self.active['canStop']:
                raise ValueError('当前无法结束本趟')
            if self.finishing is None:
                if self.child and self.child.poll() is None:
                    self.child.send_signal(signal.SIGINT)
                self.finish('done' if verb == 'stop' else 'cancelled',
                            '手飞结束' if verb == 'stop' else '已请求取消，请核对停车并接管')
        else:
            raise ValueError('操作不可用')
        return self.status()

    def trip_winch(self, body, pid):
        if (not self.custody or not self.active or self.active['state'] != 'running'
                or not self.child or self.child.pid != pid or self.child.poll() is not None):
            raise ValueError('控线请求未绑定到当前任务子进程')
        return self.custody.request(body)

    def winch(self, body):
        key, seq, action = body.get('id'), body.get('seq'), body.get('action')
        if (not isinstance(key, str) or not ID.fullmatch(key) or type(seq) is not int
                or action not in ('off','auto','hold','zero') or self.active or self.state != 'ready'):
            raise ValueError('手动控线不可用')
        if key in self.retired or (self.manual and (self.manual != key or seq <= self.last_seq)):
            raise ValueError('旧请求或其他页面占用')
        if action != 'zero' and not (self.safe and self.hw.ground() and self.hw.parked()):
            raise ValueError('请先确认着地上锁和停车')
        if self.release_requested and action != 'zero':
            raise ValueError('等待上次点动回零确认')
        if action == 'off':
            self.manual, self.last_seq = key, seq
            self.window = self.hw.switch('OFF')
        elif action == 'hold':
            duty = body.get('duty')
            if (self.manual != key or type(duty) is not int or not 0 <= duty <= 500
                    or (not self.holding and not self.hw.confirmed('OFF', self.window))):
                raise ValueError('请等待 OFF 和写零确认')
            self.last_seq = seq
            self.hw.hold(duty)
        elif action == 'auto':
            if self.manual:
                raise ValueError('请先释放手动控制')
            self.hw.ready()
            self.hw.switch('AUTO')
            self.retired.add(key)
        else:
            self.retired.add(key)
            if self.manual:
                self.release_manual()
        self.holding = action == 'hold'
        self.expires = time.monotonic() + (MANUAL_TIMEOUT if self.holding else LIMITS['readiness']['connect_s'])
        return dict(accepted=True)

    def release_manual(self):
        self.retired.add(self.manual)
        self.window = self.hw.switch('OFF')
        self.release_requested = True
        self.manual = None

    def finish(self, outcome, reason):
        if self.finishing:
            return
        if self.custody and self.child and outcome != 'done':
            try:
                self.custody.interrupt()
            except Exception as exc:
                reason += '，停止请求异常，须现场核对 ' + str(exc)
        self.finishing = (outcome, reason)
        self.after = time.monotonic()
        self.off_at = None
        self.active.update(state='finishing', canStop=False, canCancel=False)
        if self.photos:
            self.photos.stop_capture()
        self.phase('FINISH', reason)

    def events(self):
        path = self.folder/'progress.jsonl'
        if path.is_file():
            with path.open('rb') as stream:
                stream.seek(self.progress)
                for raw in stream:
                    if not raw.endswith(b'\n'):
                        break
                    self.progress += len(raw)
                    event = json.loads(raw)
                    if self.import_task is not None and event['phase'] == 'POINT_DONE':
                        self.active['completed'] = event.get('index', self.active.get('completed', 0)+1)
                    if self.photos:
                        self.photos.observe(event)
                    if event['phase'] == 'ROUTE' and self.task['id'] == ROUNDTRIP:
                        track = self.flight['track']
                        track['nominal_points'] = track['points']
                        track['points'] = self.active['groundPoints'] = event['points']
                        track['length_m'] = event['length_m']
                    if 'scanId' in event:
                        self.flight['scanId'] = self.active['scanId'] = event['scanId']
                    self.phase(event['phase'], event['message'])

    def complete(self):
        outcome, reason = self.finishing
        if self.photos:
            summary = self.photos.finish()
            if summary is None:
                self.active['message'] = '已落地上锁，正在保存照片，请勿断电'
                return
            self.photos = None
            self.flight['photos'] = self.active['photos'] = summary
            if 'saved' in summary:
                reason += f" · 照片已保存 {summary['saved']}/{summary['total']}"
                for key, label in [('missed','缺拍'), ('write_failed','写盘失败'), ('not_reached','未到达')]:
                    if summary[key]:
                        reason += ' · ' + label + ' ' + '、'.join(summary[key])
            if summary.get('error'):
                reason += ' · ' + summary['error']
        self.hw.release()
        self.available = False
        self.active.update(state=outcome, endedAt=time.time(), message=reason)
        self.flight.update(end='SUCCEEDED' if outcome == 'done' else 'ABORTED',
                           end_wall=time.time(), reason=reason)
        if self.flight.get('scanId'):
            scan = Path.home()/'test_data/uav_scan'/self.flight['scanId']/'scan_result.json'
            try:
                self.flight['scan_results'] = read(scan, [])
            except (OSError, ValueError):
                self.flight['scan_results'] = None
        self.phase('DONE' if outcome == 'done' else 'ABORTED', reason)
        self.recent = [self.active, *self.recent][:12]
        write(STATE/'recent', self.recent)
        self.active = self.child = self.finishing = self.custody = None
        self.message = '等待新一趟底座反馈'

    def _trip_ready(self):
        check_versions(self.resource_versions)
        if self.trip_generation is not None and self.hw.ugv_gen != self.trip_generation:
            raise RuntimeError('准备期间车桥连接已变化')
        self.hw.ready(self.task)

    def _wait_feedback(self, exc):
        # 只恢复本趟已订阅话题的缺帧。绝不重新调用 prepare 或延长准备截止时间。
        if exc.topic not in self.hw.inputs.ttl or time.monotonic() >= self.deadline:
            self.finish('failed', str(exc))
        elif not self.recovering:
            self.recovering = True
            self.active.update(state='preparing')
            self.phase('PREPARE', f'{exc}，等待反馈恢复，暂停派发')
        else:
            self.active['message'] = str(exc)

    def tick(self):
        self.safe = self.hw.parked() and self.hw.ground()
        if self.manual and (not self.safe or time.monotonic() >= self.expires):
            self.release_manual()
        if self.release_requested:
            if not self.hw.confirmed('OFF', self.window):
                self.available = False
                self.message = '等待手动控线 OFF 和写零确认'
                return
            self.release_requested = False
        if self.state == 'stopping':
            self.message = '等待 OFF、写零和地面确认'
            self.stop = self.safe and self.hw.idle_recorder() and self.hw.confirmed('OFF', self.window)
            return
        a = self.active
        if not a:
            try:
                self.hw.ready()
                self.available = True
                self.message = '底座就绪'
            except (ValueError, RuntimeError) as exc:
                self.available = False
                self.message = str(exc)
            return
        if self.custody:
            if self.child and self.child.poll() is None and not self.finishing:
                self.custody.tick()
            a['winchStatus'] = describe_winch(self.hw)
        a['checks']['recording'] = self.hw.evidence(self.folder, self.task)
        a['logs'] = tail(self.folder/'nav_test.log')
        state = a['state']
        if state in ('preparing','prepared','starting'):
            try:
                self._trip_ready()
            except (ValueError, RuntimeError) as exc:
                a['message'] = str(exc)
                if (state == 'prepared' or self.recovering) and isinstance(exc, FeedbackUnavailable):
                    self._wait_feedback(exc)
                elif (isinstance(exc, ResourceChanged) or state != 'preparing' or self.recovering
                      or time.monotonic() >= self.deadline
                      or (self.trip_generation is not None and self.hw.ugv_gen != self.trip_generation)):
                    self.finish('failed', str(exc))
                return
            if self.recovering and time.monotonic() >= self.deadline:
                self.finish('failed', '反馈恢复已超过本趟准备截止时间')
                return
            if self.task['id'] == ROUNDTRIP or state == 'starting':
                mode = 'OFF' if self.task['id'] in PREWIND or self.task['id'] == ROUNDTRIP else 'AUTO'
                if not self.hw.confirmed(mode, self.window):
                    a['message'] = '等待绞盘 OFF 和零输出回执' if mode == 'OFF' else '等待收线模式确认'
                    if state == 'prepared' or self.recovering or time.monotonic() >= self.deadline:
                        self.finish('failed', a['message'])
                    return
            if state == 'preparing':
                self.recovering = False
                a.update(state='prepared')
                virtual = 'virtual_walls' in self.task.get('ugvTrack', {}).get('planning', {})
                self.phase('PREPARED', 'EGO 虚拟墙和设备就绪，等待人工确认派发' if virtual
                           else '准备完成，等待人工确认派发')
            elif state == 'starting':
                kwargs = dict(request_id=a['id']) if self.custody else {}
                self.child = self.hw.execute(self.task, self.folder, **kwargs)
                a.update(state='running', canStop=self.child is None)
                self.phase('RUNNING', '执行本趟任务' if self.child else '手飞中，CH6 拨高录包')
        elif state == 'running' and self.child:
            self.events()
            rc = self.child.poll()
            if rc is not None:
                self.events()
                if self.custody and rc == 0 and not self.hw.ground():
                    self.finish('failed', '任务退出时着地上锁未确认，已请求车机停止，请核实并接管')
                elif self.task['id'] in FOUR_TASKS and rc == PILOT_TAKEOVER_EXIT:
                    a['takeover'] = True
                    self.phase('TAKEOVER', '空中切回 POSCTL，已请求停车，底座监护绞盘 AUTO')
                    self.finish('failed', '飞手接管，自动任务已中止')
                elif self.custody and a.get('phase') == 'STATION_FAULT':
                    self.finish('failed', a['message'])
                elif self.task['id'] in ROOF_TASKS and a.get('phase') == 'OBSTACLE':
                    a['obstacle'] = True
                    self.finish('failed', '遇障中止，路线已取消，等待飞手接管')
                else:
                    failed = '地面往返中止，请核实停车' if self.task['id'] == ROUNDTRIP else '任务异常，请核对停车和飞手接管'
                    self.finish('failed' if rc else 'done', failed if rc else '任务完成')
        if self.finishing:
            if self.custody and self.off_at is None:
                if not self.hw.ground(self.after):
                    parked = '车已停稳' if self.hw.parked() else '停车待核实'
                    a['message'] = (self.finishing[1] + ' · ' + parked + ' · ' + a['winchStatus']
                                    + ' · 等待着地上锁，飞控状态不明时请现场核实')
                    return
                self.off_at = self.hw.switch('OFF')
                return
            if not self.custody and a.get('obstacle'):
                parked = self.hw.parked()
                if not self.hw.ground(self.after):
                    a['message'] = ('遇障中止，等待飞手接管 · ' + ('车已停稳' if parked else '停车待核实')
                                    + ' · ' + self.hw.takeover_status())
                    return
                if self.off_at is None:
                    self.off_at = self.hw.switch('OFF')
                    return
            if self.child and self.child.poll() is None:
                a['message'] = '等待任务退出，请核对停车、着地上锁和 CH6 关包'
            elif not self.hw.ground(self.after) or not self.hw.parked():
                a['message'] = '着地上锁或停车未确认，保持定位，请现场核查'
            elif self.off_at is None:
                self.off_at = self.hw.switch('OFF')
            elif not self.hw.confirmed('OFF', self.off_at):
                a['message'] = '等待绕线器 OFF 和写零确认'
            elif not self.hw.idle_recorder():
                a['message'] = '等待 CH6 拨低关包'
            else:
                self.complete()


class Handler(socketserver.StreamRequestHandler):
    def handle(self):
        self.request.settimeout(2)
        try:
            verb, body = json.loads(self.rfile.readline(8192))
            if verb == 'trip_winch':
                # 仅限板端派生的本趟进程，拒绝来自页面、命令行或旧进程的请求。
                pid, _, _ = struct.unpack('3i', self.request.getsockopt(
                    socket.SOL_SOCKET, socket.SO_PEERCRED, struct.calcsize('3i')))
                reply = self.server.session.trip_winch(body, pid)
            else:
                reply = self.server.session.command(verb, body)
        except Exception as exc:
            reply = dict(error=str(exc))
        self.wfile.write(json.dumps(reply, allow_nan=False).encode()+b'\n')


def run(profile, session, events, request):
    events.report('phase', '正在连接 ROS，加载底座配置')
    import rospy
    from console_hardware import Hardware
    rospy.init_node('warehouse_base', disable_signals=True)
    # A terminal closing must not tear down localization or a flying controller.
    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(sig, lambda *_: print("请通过控制台在着地上锁后收尾", flush=True))
    hw = Hardware(profile, session)
    app = Session(hw, profile, session, level_ev=request.get('levelEv', False), level_flight=request.get('levelFlight'),
                  terminal_task=request.get('terminalTask'))
    rospy.set_param('~anchor_mode', profile)
    try:
        validate(app.data, 'up', request)
        if request['profile'] != profile:
            raise ValueError('底座类型已变化')
        hw.start(app.data, events.report, request.get('observedMap'), request.get('switchMap', False),
                 level_ev=app.level_ev)
    except BaseException as exc:
        events.report('error', '启动失败，等待地面确认并收尾 · ' + str(exc))
        from tools.uav.missions import base_session
        if '手飞定位' in base_session.children:
            while not hw.ground():
                time.sleep(.2)
        hw.close()
        rospy.delete_param('~anchor_mode')
        raise
    Path(SOCKET).unlink(missing_ok=True)
    with socketserver.UnixStreamServer(SOCKET, Handler) as server:
        server.session = app
        server.timeout = .05
        events.report('ok', '底座启动完成')
        while not app.stop:
            server.handle_request()
            try:
                app.tick()
                if app.state == 'ready' and events.observe is None:
                    events.observe = hw.module_states
                elif app.state == 'stopping' and events.observe is not None:
                    events.observe = None
                    events.report('phase', '正在停止底座，等待绞盘 OFF、写零和地面确认')
            except Exception as exc:
                traceback.print_exc()
                events.report('error', '底座状态检查异常 · ' + str(exc))
                if app.active:
                    app.active['message'] = str(exc)
                    if not app.child or app.child.poll() is not None:
                        app.finish('failed', str(exc))
                else:
                    app.message = str(exc)
                time.sleep(.2)
    events.view['stopping'] = True
    events.report('phase', '正在回收本次启动的底座进程')
    rospy.delete_param('~anchor_mode')
    closed = hw.close()
    message = '已关闭底座' if closed else '收尾未确认，请核对进程'
    write(STATE/'last', message)
    events.report('ok' if closed else 'error', message)


if __name__ == '__main__':
    with Path('/tmp/mid360s-nav-test-%d.lock' % os.getuid()).open('a') as lease:
        try:
            base_lease = Path('/tmp/orange-uav-base-%d.lock' % os.getuid()).open('a')
            fcntl.flock(base_lease, fcntl.LOCK_EX | fcntl.LOCK_NB)
            fcntl.flock(lease, fcntl.LOCK_EX | fcntl.LOCK_NB)
            profile, session, payload = sys.argv[1:]
            with BaseEvents(STATE, session, profile, LIMITS['warnings']['print_interval_s']) as events:
                run(profile, session, events, json.loads(payload))
        except Exception as error:
            write(STATE/'last', '启动失败 · '+str(error))
            raise
