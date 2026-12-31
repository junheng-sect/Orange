"""真实底座状态机和模拟硬件。仅在临时目录生成任务进度和模拟照片，不调用板端 RPC 或 ROS。"""
from contextlib import contextmanager
import json
import os
from pathlib import Path
from tempfile import TemporaryDirectory
from threading import Event
import time
from types import SimpleNamespace
import uuid
from unittest.mock import patch

import console_session as cs
from console_protocol import PROTOCOL, ROUNDTRIP, captures_photos, start_catalog, validate
from map_manager.four_stations import CROSSING
from test_console_session import Simulator


class PhotoSimulator(Simulator):
    """虚拟相机通过真实进程、共享槽、写盘和对账链路。"""
    photos = trigger = None

    def prepare(self, task, folder):
        from photo_stream import PhotoStream
        from tools.uav.photo_trigger import PhotoTrigger
        super().prepare(task, folder)
        self.sent = 0
        self.photos = PhotoStream(folder, task['stops'])
        with (folder/'modules.log').open('ab') as log:
            self.photos.start(log, virtual=True)
        self.trigger = PhotoTrigger(os.dup(self.photos.fileno()))

    def close(self):
        if self.trigger:
            self.trigger.close()
        if self.photos:
            self.photos.close()

    def check_departure(self):
        if not self.ground() or not self.parked() or self.idle_recorder() or self.mode != 'OFF':
            raise RuntimeError('模拟开包后未保持地面停车和绞盘 OFF')

    def visit(self, index, total, target):
        from station_inspection import hover_point
        events, holds = [], []
        # 只替换移动和计时。真实到位函数负责发请求、上报 POINT 和 POINT_DONE。
        uav = SimpleNamespace(goto=lambda *a, **kw: None, hover=holds.append,
                              pose=lambda frame: (*target['xyz'], target['yaw_deg']),
                              c=SimpleNamespace(arrival_m=0., arrival_deg=0.))
        ctx = SimpleNamespace(uav=uav, permit=lambda: None,
                              feedback=lambda phase, msg, **fields: events.append((phase, msg, fields)))
        hover_point(ctx, index, total, target, target['yaw_deg'], target['hover_s'], photo=self.trigger)
        if holds != [target['hover_s']] or [e[0] for e in events] != ['POINT', 'POINT_DONE']:
            raise AssertionError('模拟到点事件或悬停时长与签名任务不符')
        yield from events
        if events[0][2].get('photo_error'):
            return
        self.sent += 1
        # 代替实际数秒的点间飞行。只在模拟器里给后台进程时间，悬停不等待图像。
        deadline = time.monotonic() + cs.LIMITS['readiness']['startup_s']
        while True:
            state = self.photos.progress()
            if state['error'] or state['saved'] + state['missed'] + state['write_failed'] >= self.sent:
                return
            if time.monotonic() >= deadline:
                raise ValueError(f'第 {index} 点模拟照片未结算 · {state}')
            Event().wait(.01)


class Simulation:
    def __init__(self, folder, *, photos=False):
        self.STATE = folder
        self.session = uuid.uuid4().hex
        self.app = self.steps = None
        self.hw = PhotoSimulator() if photos else Simulator()

    def verify_photos(self):
        """在临时目录清理前检查每个序号对应的灰度原图，失败不报告拍照通过。"""
        import cv2
        from point_photos import WIDTH, HEIGHT
        root = self.app.folder/'photos'
        doc = json.loads((root/'manifest.json').read_text(encoding='utf-8'))
        summary = self.app.flight['photos']
        stops = self.app.task['stops']
        if (doc['summary'] != summary or summary.get('error') or summary['saved'] != len(stops)
                or len(doc['points']) != len(stops) or len(list(root.glob('*.png'))) != len(stops)):
            raise ValueError(f'模拟拍照清单不符 · {summary}')
        for i, (stop, row) in enumerate(zip(stops, doc['points']), 1):
            name = f"{i:03d}_{stop['name']}.png"
            if (row['index'], row['point'], row['file'], row['status']) != (i, stop['name'], name, 'saved'):
                raise ValueError(f'模拟照片点位错配 · {name}')
            image = cv2.imread(str(root/name), cv2.IMREAD_UNCHANGED)
            if (image is None or image.shape != (HEIGHT, WIDTH) or image.dtype != 'uint8'
                    or cv2.minMaxLoc(image)[:2] != (i, i)):
                raise ValueError(f'模拟照片尺寸、编码或图像序号错误 · {name}')
        return summary

    def observed_map(self, site):
        return dict(mapId=site['ugvMapId'], floorId=site['floorId'], generation=1)

    def start(self, body, *, on_session, import_task=None):
        validate(start_catalog(body, simulated=True, state=self.STATE, import_task=import_task), 'up', body)
        if body['siteId'] != cs.os.environ['ORANGE_SITE'] or body['session'] != self.session or self.app or body['switchMap']:
            raise ValueError('模拟会话或地图不符')
        self.session = uuid.uuid4().hex
        on_session(self.session)
        self.app = cs.Session(self.hw, 'ugv', self.session, level_ev=body.get('levelEv', False),
                              level_flight=body.get('levelFlight'), simulated=True)
        return self.app.status()

    def progress(self):
        app = self.app
        if app.task['id'] == ROUNDTRIP:
            yield from self.roundtrip()
            return
        yield 'PREWIND', '预紧，CH6 低位'
        yield 'WAIT_RECORD', '等待本趟 CH6 开包'
        track = app.task['ugvTrack']
        first = track['stations'][0]['name']
        self.hw.closed = False
        if app.photos:
            yield 'PHOTO_PRECHECK', '已开包，发车前复核模拟拍照'
            try:
                self.hw.trigger.probe(self.hw.check_departure, min(s['seconds'] for s in app.task['stops']))
            except RuntimeError as exc:
                app.child.poll.return_value = 1
                yield 'PHOTO_PRECHECK_FAILED', f'拍照自检失败，未发车 · {exc}'
                return
        self.hw.still = False
        yield 'HOME', '录包已确认，载机驶至 ' + first
        self.hw.still, self.hw.mode = True, 'AUTO'
        app.custody.phase = 'auto'
        yield 'WAIT_ARM', first + ' 停稳，模拟等待解锁'
        self.hw.landed = False
        yield 'TAKEOFF', '模拟起飞'
        completed = 0
        for i, station in enumerate(track['stations']):
            for target in station['targets']:
                completed += 1
                if app.photos:
                    yield from self.hw.visit(completed, len(app.task['stops']), target)
                else:
                    yield 'POINT_DONE', f"{completed}/{len(app.task['stops'])} · {target['name']} 完成"
            for target in station.get('exit_via', ()):
                yield 'RETURN_ROW', '沿本站原列下降至 ' + target['name'] + '（不计点）'
            if i == track.get('crossover', {}).get('after') or station.get('turns'):
                actions = CROSSING
                if station.get('turns'):
                    from tools.uav.missions.four_route import TURN_STEPS
                    actions = TURN_STEPS
                label = station['name'] + ' → ' + track['stations'][i+1]['name']
                for n, action in enumerate(actions, 1):
                    step = f'{label} · {n}/{len(actions)} {action}'
                    self.hw.still = False
                    yield 'CROSSOVER', step
                    self.hw.still = True
                    event = 'STATION' if n == len(actions) else 'CROSSOVER_DONE'
                    yield event, step + ' 已停稳'
            elif (track.get('imported') or track.get('return_via')) and i+1 < len(track['stations']):
                label = station['name'] + ' → ' + track['stations'][i+1]['name']
                self.hw.still = False
                yield 'FOLLOWING', label + (' · 原地转向' if station.get('pivot') else ' · 随车转场')
                self.hw.still = True
                yield 'STATION', label+' 已停稳'
        for target in track.get('return_via', ()):
            yield 'RETURN_ROW', '末站回收，沿原列下降至 ' + target['name'] + '（不计点）'
        yield 'ROOF_ALIGN', track['stations'][-1]['name'] + ' 末站精准返顶'
        self.hw.landed = True
        app.child.poll.return_value = 0

    def roundtrip(self):
        track = self.app.task['ugvTrack']
        yield 'WAIT_RECORD', '全程上锁，等待本趟 CH6 开包'
        self.hw.closed = False
        yield 'CHECK_RECORD', '核对本趟关键话题写入'
        legs = [('OUTBOUND', '去程'), ('TURN', '折返点原地掉头'),
                ('INBOUND', '回程'), ('RESTORE', '恢复出发朝向')]
        for i, label in enumerate(track['labels']):
            yield 'SAMPLE', f"{i+1}/5 · {label}，静止记录 {track['sample_s']:g} 秒"
            yield 'SAMPLE_DONE', label+'采样完成'
            if i == 0:
                yield 'ROUTE', f"模拟锁定起点，单程 {track['length_m']/2:.2f} m"
            if i < len(legs):
                self.hw.still = False
                yield legs[i]
                self.hw.still = True
                yield 'ARRIVED', '已停稳'
        yield 'PARKED', '已恢复出发朝向，确认停车后拨低 CH6 关包'
        self.app.child.poll.return_value = 0

    def rpc(self, verb, body):
        app = self.app
        if not app or app.stop:
            if verb != 'status':
                raise ValueError('模拟底座未运行')
            return dict(protocol=PROTOCOL, state='stopped', session=self.session, message='已关闭底座')
        if verb == 'prepare' and captures_photos(validate(app.data, verb, body)) != isinstance(self.hw, PhotoSimulator):
            raise ValueError('虚拟相机与终端拍照配置不符')
        if verb == 'status':
            if app.photos and (not app.child or app.finishing):
                Event().wait(.01)
            if app.child and not app.finishing:
                if self.steps is None:
                    self.steps = self.progress()
                event = next(self.steps, None)
                if event:
                    record = dict(phase=event[0], message=event[1])
                    if len(event) == 3:
                        record.update(event[2])
                    if event[0] == 'ROUTE':
                        track = app.task['ugvTrack']
                        record.update(points=track['points'], length_m=track['length_m'])
                    with (app.folder/'progress.jsonl').open('a') as stream:
                        print(json.dumps(record), file=stream)
            if app.finishing:
                if app.child and app.child.send_signal.called:
                    app.child.poll.return_value = 1
                    self.hw.still = True
                if app.hw.mode == 'OFF':
                    self.hw.closed = True
            app.tick()
        return app.command(verb, body)


@contextmanager
def simulation(site_id='mn_four', *, photos=False):
    with TemporaryDirectory(prefix='mn-four-sim-') as tmp:
        folder = Path(tmp)
        with patch.dict(cs.os.environ, ORANGE_SITE=site_id), \
                patch.multiple(cs, STATE=folder, TRIPS=folder/'nav_test'):
            api = Simulation(folder, photos=photos)
            try:
                yield api
            finally:
                if photos:
                    api.hw.close()
