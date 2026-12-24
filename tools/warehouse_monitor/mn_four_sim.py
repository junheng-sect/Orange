"""真实底座状态机和模拟硬件。仅生成临时任务进度，不调用板端 RPC 或 ROS。"""
from contextlib import contextmanager
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import uuid
from unittest.mock import patch

import console_session as cs
from console_protocol import PROTOCOL, captures_photos, catalog, validate
from test_console_session import Simulator


class Simulation:
    def __init__(self, folder):
        self.STATE = folder
        self.session = uuid.uuid4().hex
        self.app = self.steps = None
        self.hw = Simulator()

    def observed_map(self, site):
        return dict(mapId=site['ugvMapId'], floorId=site['floorId'], generation=1)

    def start(self, body, *, on_session):
        validate(catalog(site_id=cs.os.environ['ORANGE_SITE']), 'up', body)
        if body['session'] != self.session or self.app or body['switchMap']:
            raise ValueError('模拟会话或地图不符')
        self.session = uuid.uuid4().hex
        on_session(self.session)
        self.app = cs.Session(self.hw, 'ugv', self.session)
        return self.app.status()

    def progress(self):
        app = self.app
        yield 'PREWIND', '预紧，CH6 低位'
        yield 'WAIT_RECORD', '等待本趟 CH6 开包'
        self.hw.closed = self.hw.still = False
        yield 'HOME', '录包已确认，载机驶至 S29'
        self.hw.still, self.hw.mode = True, 'AUTO'
        app.custody.phase = 'auto'
        yield 'WAIT_ARM', 'S29 停稳，模拟等待解锁'
        self.hw.landed = False
        yield 'TAKEOFF', '模拟起飞'
        for stop in app.task['stops']:
            yield 'POINT_DONE', f"{stop['index']+1}/{len(app.task['stops'])} · {stop['name']} 完成"
        yield 'ROOF_ALIGN', '末站精准返顶'
        self.hw.landed = True
        app.child.poll.return_value = 0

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
                    with (app.folder/'progress.jsonl').open('a') as stream:
                        print(json.dumps(dict(phase=event[0], message=event[1])), file=stream)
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
