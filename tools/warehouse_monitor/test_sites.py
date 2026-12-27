"""多场地契约，全部使用临时配置和假板端。"""
import json
from pathlib import Path
import shutil
from tempfile import TemporaryDirectory
from threading import Event
import time
import unittest
from unittest.mock import patch

import yaml

from console_dispatch import Dispatch, TaskConflict
from console_protocol import ROOT, PROTOCOL, binding, catalog, site_index, validate
import console_rpc as rpc
import console_session as cs
from test_console_session import Simulator
from tether_config import load_site_calibrations


class SiteTests(unittest.TestCase):
    def setUp(self):
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        self.data = catalog(site_id="indoor_fly")
        site = self.data["site"]
        self.observed = dict(mapId=site["ugvMapId"], floorId=site["floorId"], generation=7)
        self.up = dict(protocol=PROTOCOL, id="e"*32, session="f"*32, profile="ugv",
                       siteId=site["siteId"], siteSignature=site["siteSignature"],
                       siteRevision=site["revision"], confirmed=True, observedMap=self.observed, switchMap=False)
        self.cache = self.root / "display"
        self.cache.mkdir()
        self.local = self.cache / site["mapKey"]
        self.local.with_suffix(".bin").touch()
        self.local.with_suffix(".json").write_text(json.dumps({"sha256":site["mapSha256"]}))

    def test_discovery_and_isolation(self):
        for name in ("config/sites", "config/routes", "src/localization/uav_relocalization/config"):
            shutil.copytree(ROOT / name, self.root / name)
        index = Path("tools/warehouse_monitor/tasks.json")
        (self.root / index).parent.mkdir(parents=True)
        shutil.copyfile(ROOT / index, self.root / index)
        sites = self.root / "config/sites"
        (sites / "bad.yaml").write_text("ugv: [")
        indoor = yaml.safe_load((sites / "indoor_fly.yaml").read_text())
        indoor.update(site_id="second", title="同图新标定", routes={})
        indoor["ugv"]["map_from_ugv_map"]["x"] += .1
        (sites / "second.yaml").write_text(yaml.safe_dump(indoor))
        entries = {s["siteId"]:s for s in site_index(self.root, self.root)["sites"]}
        self.assertIn("error", entries["bad"])
        self.assertTrue(entries["indoor_fly"]["cacheOk"])
        self.assertEqual(entries["indoor_fly"]["trackPoints"], 31)
        self.assertFalse(entries["outdoor"]["cacheOk"])
        self.assertEqual(entries["outdoor"]["taskIds"], [])
        self.assertEqual(entries["second"]["taskIds"], ["uav_manual_ugv"])
        calibrations = load_site_calibrations(self.root)
        self.assertNotEqual(calibrations["second"]["signature"], calibrations["indoor_fly"]["signature"])
        self.assertNotEqual(calibrations["second"]["uavFromUgv"], calibrations["indoor_fly"]["uavFromUgv"])
        with patch.dict("os.environ", ORANGE_SITE="bad"):
            self.assertEqual([t["id"] for t in catalog(self.root)["tasks"]], ["uav_manual_fixed"])
        with self.assertRaises(ValueError):
            catalog(self.root, site_id="../indoor_fly")

    def test_mnpq_is_an_independent_parked_site(self):
        data = catalog(site_id='mnpq_level', include_terminal=True)
        site = data['site']
        self.assertEqual(site['mapId'], '20261220_170822_mnpq_clean_level')
        self.assertEqual((site['ugvMapId'], site['floorId']), ('1797759159851', '1797649731878'))
        self.assertTrue(site['parkedOnly'])
        self.assertEqual(site['trackPoints'], 0)
        self.assertFalse(any(task['automatic'] for task in data['tasks']))
        self.assertNotIn('mnpq_level', [item['siteId'] for item in site_index()['sites']])
        self.assertNotEqual(site['mapSha256'], catalog(site_id='mn_four_level')['site']['mapSha256'])

    def test_mn_point1_parked_manual_only(self):
        data = catalog(site_id='mn_point1')
        site = data['site']
        self.assertEqual((site['ugvMapId'], site['floorId']), ('1797652541960', '1797649731878'))
        self.assertEqual(site['mapId'], '20261219_105647_warehouse')
        self.assertEqual(site['taskIds'], ['uav_manual_ugv'])
        self.assertTrue(site['parkedOnly'])
        self.assertEqual(site['trackPoints'], 0)
        task, = [t for t in data['tasks'] if t['attachProfile'] == 'ugv']
        self.assertTrue(task['manual'])
        self.assertFalse(task['automatic'])
        self.assertNotIn('ugvTrack', task)
        tf = load_site_calibrations(ROOT)['mn_point1']['uavFromUgv']
        for key, value in dict(x=5.519458, y=-.601020, z=-.698213, yawDeg=-177.107685).items():
            self.assertAlmostEqual(tf[key], value, places=5)
        with patch.dict('os.environ', ORANGE_SITE='mn_point1'), \
                patch.multiple(cs, STATE=self.root, TRIPS=self.root/'trips'):
            sim = Simulator()
            app = cs.Session(sim, 'ugv', self.up['session'])
            app.tick()
            self.assertFalse(app.status()['driveAllowed'])
            cmd = dict(protocol=PROTOCOL, session=app.session, id='a'*32)
            body = dict(cmd, taskId=task['id'], revision=task['revision'], mapKey=task['mapKey'], confirmed=True)
            app.command('prepare', body)
            app.tick()
            app.command('submit', body)
            app.tick()
            self.assertEqual(sim.executions, ['uav_manual_ugv'])
            self.assertEqual(sim.mode, 'AUTO')
            self.assertIsNone(app.child)
            self.assertFalse(app.status()['driveAllowed'])
            app.command('stop', cmd)
            app.tick()
            app.tick()
            self.assertIsNone(app.active)
            self.assertEqual(sim.mode, 'OFF')
            self.assertFalse(app.status()['driveAllowed'])

    def test_map_confirmation_is_exact(self):
        validate(self.data, "up", self.up)
        other = dict(self.observed, floorId="19")
        validate(self.data, "up", dict(self.up, observedMap=other, switchMap=True))
        for change in (dict(switchMap=True), dict(observedMap=other), dict(switchMap=0),
                       dict(observedMap=None), dict(observedMap=dict(self.observed, generation=True)),
                       dict(siteRevision="old"), dict(protocol="orange-console-2")):
            with self.subTest(change=change), self.assertRaises(ValueError):
                validate(self.data, "up", dict(self.up, **change))

    def test_start_events_and_session_identity(self):
        with patch.object(rpc, "STATE", self.root), patch.object(rpc, "running", side_effect=[False, True]), \
                patch.object(rpc.subprocess, "run") as tmux:
            rpc.write(self.root/"generation",self.up["session"])
            start = rpc.start(dict(self.up, observedMap=dict(self.observed, mapId="2"), switchMap=True))
            self.assertEqual(start["state"], "starting")
            self.assertTrue(start["switchMap"])
            self.assertIn("observedMap", tmux.call_args.args[0][-1])
            for name, value in binding(self.data).items():
                self.assertEqual(start[name], value)

    def test_changed_bridge_or_cache_blocks_before_ssh(self):
        d = Dispatch(self.root, "unused", [], Event(), "~")
        d.board = dict(state="stopped", session=self.up["session"])
        d.received = time.monotonic()
        health = {}
        d.stack.health_provider = lambda:health
        with patch.object(d, "update") as send:
            for actual in (None, dict(self.observed,generation=8), dict(self.observed,mapId="123")):
                health["actualMap"] = actual
                with self.assertRaises(TaskConflict):
                    d.control(self.up, "up")
            health["actualMap"] = self.observed
            other = dict(self.up, observedMap=dict(self.observed, floorId="456"), switchMap=True)
            self.assertEqual(d.stack.snapshot()["actualMap"], self.observed)
            self.local.with_suffix(".json").write_text('{"sha256":"old"}')
            with self.assertRaisesRegex(ValueError, "缓存"):
                d.control(self.up, "up")
            send.assert_not_called()
            self.local.with_suffix(".json").write_text(json.dumps({"sha256":self.data["site"]["mapSha256"]}))
            d.control(self.up, "up")
            health["actualMap"] = other["observedMap"]
            d.control(other, "up")
            self.assertEqual(send.call_count, 2)

    def test_other_session_telemetry_and_stale_board_are_not_authoritative(self):
        d = Dispatch(self.root, "unused", [], Event(), "~")
        d.board = dict(binding(self.data), session=self.up["session"], profile="ugv", state="ready")
        d.received = time.monotonic()
        manager = dict(session_id="old", site_signature=self.data["siteSignature"], actual_uav_map="old")
        d.stack.health_provider = lambda:dict(actualMap=self.observed, map_manager=dict(status=manager))
        self.assertIsNone(d.stack.snapshot()["actualUavMap"])
        manager.update(session_id=d.board["session"], actual_uav_map=self.data["site"]["mapId"])
        status = d.stack.snapshot()
        self.assertEqual(status["actualUavMap"], status["expectedUavMap"])
        self.assertEqual(status["mapSwitch"], "matched")
        d.received -= 10
        self.assertIsNone(d.stack.snapshot()["actualMap"])

    def test_legacy_page_can_only_finish_existing_session(self):
        d = Dispatch(self.root, "unused", [], Event(), "~")
        d.board = dict(session=self.up["session"], state="ready", profile="ugv")
        d.received = time.monotonic()
        cmd = dict(protocol="orange-console-2", id=self.up["id"], session=d.board["session"])
        with patch("console_dispatch.catalog", side_effect=AssertionError), patch.object(d, "update") as send:
            for verb in ("up", "prepare", "submit"):
                with self.assertRaisesRegex(ValueError, "刷新"):
                    d.control(cmd, verb)
            with self.assertRaises(TaskConflict):
                d.control(dict(cmd, session="0"*32), "cancel")
            send.assert_not_called()
            d.control(cmd, "cancel")
            send.assert_called_once_with("cancel", dict(cmd, protocol=PROTOCOL))

    def test_frozen_session_keeps_cancel_after_catalog_change(self):
        with patch.multiple(cs, STATE=self.root, TRIPS=self.root/"trips"):
            app = cs.Session(Simulator(), "ugv", self.up["session"])
            app.tick()
            t = next(t for t in app.data["tasks"] if t["id"] == "uav_manual_ugv")
            cmd = dict(protocol=PROTOCOL, session=app.session, id="a"*32)
            body = dict(cmd, taskId=t["id"], revision=t["revision"], mapKey=t["mapKey"], confirmed=True)
            app.command("prepare", body)
            app.tick()
            with patch.object(cs, "catalog", side_effect=ValueError("场地失效")):
                with self.assertRaisesRegex(ValueError, "场地失效"):
                    app.command("submit", body)
                app.command("cancel", cmd)
                app.tick()
                app.tick()
                self.assertIsNone(app.active)
                app.command("down", dict(cmd, profile="ugv", confirmed=True))
                self.assertEqual(app.state, "stopping")
