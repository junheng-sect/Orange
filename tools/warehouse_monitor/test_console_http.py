"""Real loopback HTTP, fake board session and hardware. No SSH."""
from contextlib import ExitStack
import json
from pathlib import Path
import tempfile
from threading import Thread, Event
import time
import unittest
from unittest.mock import patch
from urllib.error import HTTPError
from urllib.request import Request, build_opener, ProxyHandler
import uuid

import console_session as cs
from console_protocol import catalog, PROTOCOL
from console_dispatch import Dispatch
from desktop import serve
from test_console_session import Simulator


class ConsoleHttp(unittest.TestCase):
    def test_multi_trip_contract(self):
        with ExitStack() as ctx:
            cache = Path(ctx.enter_context(tempfile.TemporaryDirectory()))
            ctx.enter_context(patch.multiple(cs,STATE=cache,TRIPS=cache/'nav_test'))
            board = cs.Session(Simulator(),'ugv',uuid.uuid4().hex)
            board.tick()
            dispatch = Dispatch(catalog(),cache,'unused',[],Event(),'~')
            def rpc(verb,body):
                dispatch.board = board.command(verb,body)
                dispatch.received = time.monotonic()
                return dispatch.board
            rpc('status',{})
            ctx.enter_context(patch.object(dispatch,'update',side_effect=rpc))
            server = ctx.enter_context(serve(0,cache,None,dispatch=dispatch,stack=dispatch.stack))
            Thread(target=server.serve_forever,daemon=True).start()
            ctx.callback(server.shutdown)
            base = 'http://127.0.0.1:%d'%server.server_port
            client = build_opener(ProxyHandler({}))
            def post(url,body,expected=202,origin=base):
                req = Request(base+url, data=json.dumps(body).encode(), headers={'Origin':origin,'Content-Type':'application/json'})
                try:
                    res = client.open(req,timeout=2)
                except HTTPError as error:
                    res = error
                with res:
                    value = res.read()
                    self.assertEqual(res.status,expected,value[:160])
                    return json.loads(value) if expected == 202 else None

            data = json.load(client.open(base+'/tasks'))
            self.assertEqual(len(data['tasks']),3)
            (cache/'display').mkdir()
            for version in data['maps'].values():
                (cache/'display'/(version['key']+'.bin')).touch()
                (cache/'display'/(version['key']+'.json')).write_text(json.dumps(version))
            post('/task/submit',{'taskId':'tether_test6'},400)
            post('/api/stack/pnc',{},400)
            post('/task/prepare',{},403,origin='https://example.org')
            for task in data['tasks'][:1]*4:
                fields = dict(id=uuid.uuid4().hex,protocol=PROTOCOL,taskId=task['id'],mapKey=task['mapKey'],
                              revision=task['revision'],confirmed=True,session=board.session)
                self.assertEqual(post('/task/prepare',fields)['board']['active']['state'],'preparing')
                board.tick()
                post('/task/submit',fields)
                post('/task/submit',fields,400)
                board.tick()
                board.child.poll.return_value = 0
                board.tick()
                board.tick()
                self.assertIsNone(board.active)
            self.assertEqual(len(board.hw.executions),4)
