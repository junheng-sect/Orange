from concurrent.futures import ThreadPoolExecutor
from contextlib import ExitStack
from functools import partial
from http.server import ThreadingHTTPServer
import json
import os
from pathlib import Path
from queue import Queue, Empty
import socketserver
from tempfile import TemporaryDirectory
from threading import Thread
import unittest
from unittest.mock import patch
from urllib.error import HTTPError
from urllib.request import Request, build_opener, ProxyHandler

from desktop import ROOT, serve, temporary_path
from tether_config import AlignmentStore, DEFAULTS, TetherConfig, csp_connect_sources, load_site_calibrations, resolve_car_ws_urls
from server import Handler as CarWebHandler
from winch import WinchClient
from manual_control import ManualControl
from tether_winch_control.ownership import Authority


def sample():
    return dict(droneMapId="indoor", carMapId="1792549441088", droneFromCar=dict(x=1,y=2,z=.2,yawDeg=90),
                carBaseHeight=.2, carAnchorOffset=[0,0,.08], droneAttachOffset=[0,0,0])


class TetherConfigTests(unittest.TestCase):
    def test_shared_car_web_winch(self):
        frames = Queue()

        class Receiver(socketserver.StreamRequestHandler):
            def handle(self):
                frames.put(self.rfile.read())

        with TemporaryDirectory() as tmp, ExitStack() as stack:
            device = stack.enter_context(socketserver.TCPServer(("127.0.0.1", 0), Receiver))
            winch = WinchClient(*device.server_address, timeout_sec=.5)
            control = ManualControl(winch,Authority(Path(tmp)/"board").command,Path(tmp)/"session")
            stack.callback(control.close)
            backend = stack.enter_context(ThreadingHTTPServer(("127.0.0.1", 0), partial(CarWebHandler, winch=control)))
            config = TetherConfig(Path(tmp), temporary_path, car_web_port=backend.server_port)
            monitor = stack.enter_context(serve(0, Path(tmp), None, tether=config))
            for server in (device, backend, monitor):
                Thread(target=server.serve_forever, daemon=True).start()
                stack.callback(server.shutdown)

            base = f"http://127.0.0.1:{monitor.server_port}"
            opener = build_opener(ProxyHandler({}))
            with opener.open(base + "/api/winch/status?probe=1", timeout=3) as response:
                self.assertTrue(json.load(response)["online"])
            self.assertEqual(frames.get(timeout=1), b"")
            def post(url, action, body):
                request = Request(url+'/api/winch/'+action, data=json.dumps(body).encode(),
                                  headers={'Origin':url, 'Content-Type':'application/json'})
                try: response = opener.open(request,timeout=3)
                except HTTPError as error: response = error
                with response: return response.code,json.load(response)
            self.assertEqual(post(base,'duty',{'duty':10})[0],409)
            session=post(base,'take',{'page':'系留联合页'})[1]['session']
            self.assertEqual(post(f'http://127.0.0.1:{backend.server_port}','take',{'page':'小车控制台'})[0],409)
            press=post(base,'press',dict(session=session,seq=1))[1]['press']
            self.assertEqual(post(base,'duty',dict(session=session,seq=2,press=press,duty=10))[0],200)
            for expected in (b'',b'DUTY=0#',b'DUTY=10#'):
                self.assertEqual(frames.get(timeout=1),expected)
            post(base,'leave',dict(session=session,seq=3))
            self.assertEqual(frames.get(timeout=1),b'DUTY=0#')
            backend.shutdown()
            backend.server_close()
            with opener.open(base + "/api/winch/status?probe=1", timeout=3) as response:
                self.assertFalse(json.load(response)["configured"])
            with self.assertRaises(Empty):
                frames.get(timeout=.03)

    def test_calibration_and_ws_sources(self):
        sites = load_site_calibrations(ROOT.parents[1])
        tf = sites["20261021_110311_indoor::1792549441088"]["droneFromCar"]
        self.assertAlmostEqual(tf["yawDeg"], 1.81519, places=4)
        self.assertAlmostEqual(tf["z"], -.1589)
        self.assertFalse(any("outdoor" in key for key in sites))
        with TemporaryDirectory() as tmp, patch.dict(os.environ, {}, clear=True):
            root = Path(tmp)
            cfg = root / "tools/car_web/config.local.js"
            cfg.parent.mkdir(parents=True)
            cfg.write_text('window.CAR_ROSBRIDGE_URLS = ["ws://robot.local:9090/path"];')
            self.assertEqual(resolve_car_ws_urls(None, root), ["ws://robot.local:9090/path"])
            with patch.dict(os.environ, {"CAR_ROSBRIDGE_URLS": "wss://env.local:9443"}):
                self.assertEqual(resolve_car_ws_urls(None, root), ["wss://env.local:9443"])
                self.assertEqual(csp_connect_sources(resolve_car_ws_urls(["ws://cli.local:9090/a,ws://cli.local:9090/b"],root)), ["ws://cli.local:9090"])
            for url in ["https://bad.local", "ws://*","ws://user@robot.local","ws://ok.local;"]:
                with self.assertRaises(ValueError): csp_connect_sources([url])

    def test_desktop_car_env_and_darwin_socket(self):
        from winch_broker import BrokerClient
        with TemporaryDirectory() as tmp, patch.dict(os.environ, {}, clear=True):
            root = Path(tmp)
            (root / ".env").write_text('CAR_ROSBRIDGE_URL="ws://car.test:9090"\n')
            self.assertEqual(resolve_car_ws_urls(None, root), ["ws://car.test:9090"])
            with patch("winch_broker.sys.platform", "darwin"), \
                    patch("winch_broker.tempfile.gettempdir", return_value="/private/" + "a" * 110), \
                    patch("winch_broker.private_dir", side_effect=lambda path: path):
                client = BrokerClient("winch.test", 8080, .5)
                self.assertLess(len(os.fsencode(client.socket)), 104)
                self.assertEqual(client.socket.parent.parent, Path("/tmp"))

    def test_atomic_per_pair_and_validation(self):
        with TemporaryDirectory() as tmp:
            path=Path(tmp)/"state.json"; store=AlignmentStore(path,temporary_path); data=sample()
            store.write("first", 1, data);store.write("second", 1, data)
            with self.assertRaises(ValueError):store.write("first",1,{**data,"carBaseHeight":float("nan")})
            with self.assertRaises(ValueError):store.write("../first",1,data)
            with self.assertRaises(ValueError):store.write("first","?",data)
            store.write("first",1)
            self.assertEqual(list(AlignmentStore(path,temporary_path).read()),["second::1"])
            self.assertEqual(list(path.parent.iterdir()),[path])
            def save_separate(index):
                AlignmentStore(path, temporary_path).write("parallel", index, data)
            with ThreadPoolExecutor(4) as workers:
                list(workers.map(save_separate, range(1, 9)))
            self.assertEqual(len(store.read()), 9)

    def test_local_http_csp_origin_crud_and_tcp(self):
        frames=Queue()
        class Receiver(socketserver.StreamRequestHandler):
            def handle(self): frames.put(self.rfile.read())
        with TemporaryDirectory() as tmp, socketserver.TCPServer(("127.0.0.1",0),Receiver) as device:
            cache=Path(tmp)
            config=TetherConfig(cache,temporary_path,["ws://car.test:9090"],*device.server_address)
            with serve(0,cache,None,tether=config) as http:
                for server in (device,http):Thread(target=server.serve_forever,daemon=True).start()
                base=f"http://127.0.0.1:{http.server_port}";opener=build_opener(ProxyHandler({}))
                def req(path,method="GET",data=None,origin=base):
                    headers={"Content-Type":"application/json"}
                    if origin:headers["Origin"]=origin
                    try: response=opener.open(Request(base+path,headers=headers,method=method,data=None if data is None else json.dumps(data).encode()),timeout=3)
                    except HTTPError as error:response=error
                    with response:return response.code,response.headers,response.read()
                try:
                    root=req("/")[1]["Content-Security-Policy"]
                    joint=req("/tether")[1]["Content-Security-Policy"]
                    self.assertIn("connect-src 'self' ws://car.test:9090;", joint)
                    for route in ("/", "/car", "/stack", "/map-viewer"):
                        self.assertEqual(req(route)[1]["Content-Security-Policy"], joint)
                        self.assertIn(b'data-mode="offline"', req(route)[2])
                    for route in ("/car.css", "/app.js", "/maps.js", "/winch.js", "/rosbridge.js"):
                        self.assertEqual(req(route)[0], 200)
                    for route in ("/config.local.js", "/winch.local.json", "/.env", "/server.py"):
                        self.assertEqual(req(route)[0], 404)
                    self.assertEqual(json.loads(req("/api/tether/config")[2])["defaults"],DEFAULTS)
                    url="/api/tether/alignment"; key="indoor::1792549441088"; data=sample()
                    self.assertEqual(req(url,"POST",data,origin="http://wrong.local")[0],403)
                    self.assertIn(key,json.loads(req(url,"POST",data)[2]))
                    self.assertNotIn(key,json.loads(req(url+"?droneMap=indoor&carMap=1792549441088","DELETE")[2]))
                    self.assertTrue(json.loads(req("/api/winch/status?probe=1")[2])["online"])
                    self.assertEqual(frames.get(timeout=1),b"")
                    self.assertEqual(req("/api/winch/duty","POST",{"duty":100},origin=None)[0],403)
                    self.assertEqual(req("/api/winch/duty","POST",{"duty":True})[0],400)
                    self.assertEqual(req("/api/winch/duty","POST",{"duty":220})[0],409)
                    with self.assertRaises(Empty):frames.get(timeout=.03)
                finally:http.shutdown();device.shutdown()
