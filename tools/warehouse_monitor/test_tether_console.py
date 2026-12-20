from concurrent.futures import ThreadPoolExecutor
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
from tether_config import AlignmentStore, DEFAULTS, TetherConfig, csp_connect_sources, load_site_calibrations, resolve_ugv_ws_urls


def sample():
    return dict(uavMapId="indoor", ugvMapId="1792549441088", uavFromUgv=dict(x=1,y=2,z=.2,yawDeg=90),
                ugvBaseHeight=.2, ugvAnchorOffset=[0,0,.08], uavAttachOffset=[0,0,0])


class TetherConfigTests(unittest.TestCase):
    def test_calibration_and_ws_sources(self):
        sites = load_site_calibrations(ROOT.parents[1])
        tf = sites["indoor_fly"]["uavFromUgv"]
        self.assertAlmostEqual(tf["yawDeg"], 1.254076, places=4)
        self.assertAlmostEqual(tf["z"], -.156832916873914)
        self.assertFalse(any("outdoor" in key for key in sites))
        with TemporaryDirectory() as tmp, patch.dict(os.environ, {}, clear=True):
            root = Path(tmp)
            cfg = root / "tools/ugv_web/config.local.js"
            cfg.parent.mkdir(parents=True)
            cfg.write_text('window.UGV_ROSBRIDGE_URLS = ["ws://robot.local:9090/path"];')
            self.assertEqual(resolve_ugv_ws_urls(None, root), ["ws://robot.local:9090/path"])
            with patch.dict(os.environ, {"UGV_ROSBRIDGE_URLS": "wss://env.local:9443"}):
                self.assertEqual(resolve_ugv_ws_urls(None, root), ["wss://env.local:9443"])
                self.assertEqual(csp_connect_sources(resolve_ugv_ws_urls(["ws://cli.local:9090/a,ws://cli.local:9090/b"],root)), ["ws://cli.local:9090"])
            for url in ["https://bad.local", "ws://*","ws://user@robot.local","ws://ok.local;"]:
                with self.assertRaises(ValueError): csp_connect_sources([url])

    def test_desktop_ugv_env(self):
        with TemporaryDirectory() as tmp, patch.dict(os.environ, {}, clear=True):
            root = Path(tmp)
            (root / ".env").write_text('UGV_ROSBRIDGE_URL="ws://ugv.test:9090"\n')
            self.assertEqual(resolve_ugv_ws_urls(None, root), ["ws://ugv.test:9090"])

    def test_atomic_per_pair_and_validation(self):
        with TemporaryDirectory() as tmp:
            path=Path(tmp)/"state.json"; store=AlignmentStore(path,temporary_path); data=sample()
            store.write("first", 1, data);store.write("second", 1, data)
            with self.assertRaises(ValueError):store.write("first",1,{**data,"ugvBaseHeight":float("nan")})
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

    def test_registered_pair_retains_map_fingerprint_and_floor(self):
        with TemporaryDirectory() as tmp:
            store = AlignmentStore(Path(tmp) / "state.json", temporary_path)
            data = dict(sample(), source="registered", uavSha256="a"*64, floorId="35")
            store.write("warehouse", 12, data)
            for field, invalid in [("uavSha256", "bad"), ("floorId", "0")]:
                with self.assertRaises(ValueError):
                    store.write("warehouse", 12, {**data, field: invalid})
            saved = store.read()["warehouse::12"]
            for field in ["uavSha256", "floorId", "source"]:
                self.assertEqual(saved[field], data[field])

    def test_local_http_csp_origin_crud_and_tcp(self):
        frames=Queue()
        class Receiver(socketserver.StreamRequestHandler):
            def handle(self): frames.put(self.rfile.read())
        with TemporaryDirectory() as tmp, socketserver.TCPServer(("127.0.0.1",0),Receiver) as device:
            cache=Path(tmp)
            config=TetherConfig(cache,temporary_path,["ws://ugv.test:9090"],*device.server_address)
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
                    self.assertIn("connect-src 'self' ws://ugv.test:9090;", joint)
                    for route in ("/", "/ugv", "/stack", "/map-viewer"):
                        self.assertEqual(req(route)[1]["Content-Security-Policy"], joint)
                        self.assertIn(b'data-mode="offline"', req(route)[2])
                    for route in ("/ugv.css", "/app.js", "/maps.js", "/winch.js", "/rosbridge.js"):
                        self.assertEqual(req(route)[0], 200)
                    for route in ("/config.local.js", "/winch.local.json", "/.env", "/server.py"):
                        self.assertEqual(req(route)[0], 404)
                    self.assertEqual(json.loads(req("/api/tether/config")[2])["defaults"],DEFAULTS)
                    url="/api/tether/alignment"; key="indoor::1792549441088"; data=sample()
                    self.assertEqual(req(url,"POST",data,origin="http://wrong.local")[0],403)
                    self.assertIn(key,json.loads(req(url,"POST",data)[2]))
                    self.assertNotIn(key,json.loads(req(url+"?uavMap=indoor&ugvMap=1792549441088","DELETE")[2]))
                    self.assertFalse(json.loads(req("/api/winch/status?probe=1")[2])["online"])
                    self.assertEqual(req("/api/winch/hold","POST",{"duty":100},origin=None)[0],403)
                    self.assertEqual(req("/api/winch/hold","POST",{"duty":220})[0],409)
                    self.assertEqual(req("/api/winch/duty","POST",{"duty":220})[0],404)
                    with self.assertRaises(Empty):frames.get(timeout=.03)
                finally:http.shutdown();device.shutdown()
