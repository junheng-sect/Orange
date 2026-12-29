"""真实底座状态机和模拟硬件。仅生成临时任务进度，不调用板端 RPC 或 ROS。"""
from contextlib import contextmanager
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import uuid
from unittest.mock import patch

import console_session as cs
from console_protocol import PROTOCOL, ROUNDTRIP, captures_photos, start_catalog, validate
from map_manager.four_stations import CROSSING
from test_console_session import Simulator


class Simulation:
    def __init__(self, folder):
        self.STATE = folder
        self.session = uuid.uuid4().hex
        self.app = self.steps = None
        self.hw = Simulator()

    def observed_map(self, site):
        return dict(mapId=site['ugvMapId'], floorId=site['floorId'], generation=1)

    def start(self, body, *, on_session, import_task=None):
        validate(start_catalog(body, simulated=True, state=self.STATE, import_task=import_task), 'up', body)
        if body['siteId'] != cs.os.environ['ORANGE_SITE'] or body['session'] != self.session or self.app or body['switchMap']:
            raise ValueError('模拟会话或地图不符')
        self.session = uuid.uuid4().hex
        on_session(self.session)
        self.app = cs.Session(self.hw, 'ugv', self.session, level_ev=body.get('levelEv', False),
                              level_flight=body.get('levelFlight'), simulated=True, terminal_task=body.get('terminalTask'))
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
        self.hw.closed = self.hw.still = False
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
        if verb == 'prepare' and captures_photos(validate(app.data, verb, body)):
            raise ValueError('终端不应启动拍照')
        if verb == 'status':
            if app.child and not app.finishing:
                if self.steps is None:
                    self.steps = self.progress()
                event = next(self.steps, None)
                if event:
                    record = dict(phase=event[0], message=event[1])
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
def simulation(site_id='mn_four'):
    with TemporaryDirectory(prefix='mn-four-sim-') as tmp:
        folder = Path(tmp)
        with patch.dict(cs.os.environ, ORANGE_SITE=site_id), \
                patch.multiple(cs, STATE=folder, TRIPS=folder/'nav_test'):
            yield Simulation(folder)
