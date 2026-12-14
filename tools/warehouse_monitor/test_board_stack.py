"""Unit tests for board_stack.py and Stage-4 attach-base logic in board_tasks.py."""
from contextlib import ExitStack
import fcntl
import json
import os
from pathlib import Path
import sys
import tempfile
import unittest
from test_recording_status import write_index_header
from unittest.mock import Mock, patch

import board_stack
import board_tasks
from task_dispatch import CONTINUOUS_FOLLOW, HANDFLY_WINCH, catalog, task_for, vertical_profile
from tether_tracks import load_track


def _fake_running_modules(profile_name, overrides=None):
    spec = board_stack.stack_ctl.PROFILE_SPECS[profile_name]
    defaults = spec.get("defaults", {})
    raw = {}
    for mod in board_stack.stack_ctl.ALL_MODULES:
        if mod in spec["modules"]:
            meta = {}
            if mod == "fusion":
                meta = dict(send_to_mavros=bool(defaults.get("send_to_mavros", True)), ev_mode="pose", voxel_size="0.20")
            elif mod == "winch":
                meta = dict(anchor_mode=defaults.get("winch_anchor", "car"), mock=False,
                            debug_mode=bool(defaults.get("winch_debug", False)))
            elif mod == "drone_gateway":
                meta = dict(enable_output=True, allow_planner_motion=bool(defaults.get("allow_planner_motion", True)))
            elif mod == "recorder":
                meta = dict(car_bag=not bool(defaults.get("no_car_bag", False)), bag_prefix=defaults.get("bag_prefix", "tether_test2"))
            if mod in board_stack.MAP_MODULES:
                meta["map_dir"] = str(board_tasks.MAPS / vertical_profile.MAP)
            raw[mod] = dict(running=True, pids=[1000], expected_procs=1, state="RUNNING", started_at=1.0, meta=meta)
        else:
            raw[mod] = dict(running=False, pids=[], state="STOPPED")
    if overrides:
        for mod, patch_data in overrides.items():
            raw[mod].update(patch_data)
    return raw


class BoardStackTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.root = Path(self.tmp.name)
        self.data = catalog(board_tasks.ROOT)

    def test_optional_recording_is_separate_from_flight_prerequisites(self):
        for state in ('STOPPED', 'DEGRADED', 'DEAD'):
            raw = _fake_running_modules('tether_test2_base', {'recorder': dict(state=state, meta={})})
            self.assertEqual(board_stack.verify_base_for_task(vertical_profile.TETHER_FOLLOW, raw),
                             'tether_test2_base')
            raw['drone_gateway']['state'] = state
            with self.assertRaises(ValueError):
                board_stack.verify_base_for_task(vertical_profile.TETHER_FOLLOW, raw)

    def test_verify_idle_allows_managed_base_nodes_for_attach_task(self):
        task = task_for(self.data, vertical_profile.TETHER_FOLLOW, self.data["maps"][vertical_profile.MAP]["key"])
        raw = _fake_running_modules("tether_test2_base")
        with patch.object(board_stack.stack_ctl, "collect_status", return_value=raw), \
                patch.object(board_stack, "STATE", self.root / "stack"), \
                patch.object(board_tasks, "tmux") as tmux_mock, \
                patch.object(board_tasks.subprocess, "check_output", return_value="http://127.0.0.1:4321 \t/offboard_gateway"), \
                patch.object(board_tasks, "node_owned_by", return_value=True) as owned, \
                patch.object(board_tasks, "_trip_lock_busy", return_value=False):
            tmux_mock.return_value.returncode = 1
            # Attach-base task MUST NOT fail with CONFLICT_NODES when managed base is running.
            board_tasks.verify_idle(attach_base=True, task=task)
            owned.assert_called_once_with("http://127.0.0.1:4321", "drone_gateway")
            owned.return_value = False
            with self.assertRaisesRegex(ValueError, "非受管.*offboard_gateway"):
                board_tasks.verify_idle(attach_base=True, task=task)
            # Legacy (attach_base=False) task MUST still be blocked with clear guidance.
            with self.assertRaisesRegex(ValueError, "常驻底座正在运行"):
                board_tasks.verify_idle(attach_base=False, task=task)

    def test_verify_idle_attach_rejects_debug_base_or_busy_trip_lock_or_mismatch(self):
        t2 = task_for(self.data, vertical_profile.TETHER_FOLLOW, self.data["maps"][vertical_profile.MAP]["key"])
        t1 = task_for(self.data, vertical_profile.TETHER_TASK, self.data["maps"][vertical_profile.MAP]["key"])
        with patch.object(board_stack, "STATE", self.root / "stack"), \
                patch.object(board_tasks.subprocess, "check_output", return_value=""), \
                patch.object(board_tasks, "tmux") as tmux_mock:
            tmux_mock.return_value.returncode = 1
            # Debug winch must be rejected for real flight
            bad_debug = _fake_running_modules("tether_test2_base", {
                "winch": dict(meta=dict(anchor_mode="car", debug_mode=True))
            })
            with patch.object(board_stack.stack_ctl, "collect_status", return_value=bad_debug):
                with self.assertRaisesRegex(ValueError, "禁止调试态误派实飞"):
                    board_tasks.verify_idle(attach_base=True, task=t2)
            # Fixed base cannot run moving tether_test2
            fixed_raw = _fake_running_modules("tether_fixed_base")
            with patch.object(board_stack.stack_ctl, "collect_status", return_value=fixed_raw):
                with self.assertRaisesRegex(ValueError, "底座 tether_test2_base 未就绪"):
                    board_tasks.verify_idle(attach_base=True, task=t2)
                # But tether_test1 passes on tether_fixed_base
                with patch.object(board_tasks, "_trip_lock_busy", return_value=False):
                    board_tasks.verify_idle(attach_base=True, task=t1)
            # Concurrent trip_lock blocks attach task
            t2_raw = _fake_running_modules("tether_test2_base")
            with patch.object(board_stack.stack_ctl, "collect_status", return_value=t2_raw), \
                    patch.object(board_tasks, "_trip_lock_busy", return_value=True):
                with self.assertRaisesRegex(ValueError, "已有其他导航或附着任务正在运行"):
                    board_tasks.verify_idle(attach_base=True, task=t2)

    def test_controller_selection(self):
        for mode in ('lower', 'car_lower', 'laser', 'car'):
            opts = dict(pncBackend='orange', pncMode=mode, pncConfirmed=True)
            cmd = board_stack.build_stack_command('up', 'tether_scan_base', opts)
            self.assertEqual(cmd[-4:], ['--pnc-backend', 'orange', '--pnc-mode', mode])
        vendor = dict(pncBackend='vendor', pncConfirmed=True)
        self.assertEqual(board_stack.build_stack_command('up', 'tether_test2_base', vendor)[-2:],
                         ['--pnc-backend', 'vendor'])
        for profile, opts in [('tether_test2_base', dict(vendor, pncMode='laser')),
                              ('debug_lidar', vendor), ('tether_scan_base', dict(vendor, pncConfirmed=False)),
                              ('debug_car_winch', dict(vendor, pncBackend='orange', pncMode='lower')),
                              ('tether_scan_base', dict(vendor, pncBackend='orange', pncMode='full'))]:
            with self.assertRaises(ValueError):
                board_stack.build_stack_command('up', profile, opts)

    def test_stack_commands_never_use_force_and_validate_whitelist(self):
        cmd_up = board_stack.build_stack_command("up", "tether_test2_base", {"liveGridOnly": True, "noCarBag": True,
            "pncBackend": "orange", "pncMode": "lower", "pncConfirmed": True})
        self.assertIn("tether_test2_base", cmd_up)
        self.assertIn("--live-grid-only", cmd_up)
        self.assertIn("--no-car-bag", cmd_up)
        self.assertNotIn("--force", cmd_up)

        cmd_down = board_stack.build_stack_command("down", "tether_test2_base")
        self.assertEqual(cmd_down[-2:], ["down", "tether_test2_base"])
        self.assertNotIn("--force", cmd_down)

        for mod in ("ego_planner", "reloc", "car_bridge", "car_motion", "recorder"):
            cmd_rst = board_stack.build_stack_command("restart", mod)
            self.assertEqual(cmd_rst[-2:], ["restart", mod])
            self.assertNotIn("--force", cmd_rst)

        for guarded in ("fusion", "drone_gateway", "winch"):
            with self.assertRaisesRegex(ValueError, "不支持网页单模块热重启"):
                board_stack.build_stack_command("restart", guarded)

        with self.assertRaises(ValueError):
            board_stack.build_stack_command("up", "unknown_profile")
        with self.assertRaises(ValueError):
            board_stack.build_stack_command("up", "tether_test2_base", {"force": True})

    def test_stack_rpc_blocks_when_active_task_and_handles_guard_block(self):
        raw = _fake_running_modules("tether_test2_base")
        with patch.object(board_stack, "STATE", self.root / "stack"), \
                patch.object(board_stack.stack_ctl, "collect_status", return_value=raw), \
                patch.object(board_stack, "session_exists", return_value=False):
            # Active task locks stack mutations
            res = board_stack.rpc("down", {"target": "tether_test2_base", "boot": board_stack.BOOT}, has_active_task=True)
            self.assertIn("当前有飞行任务正在运行", res["error"])
            res_rst = board_stack.rpc("restart", {"module": "ego_planner", "boot": board_stack.BOOT}, has_active_task=True)
            self.assertIn("当前有飞行任务正在运行", res_rst["error"])

            # Simulate run_job receiving [BLOCK] from stack_ctl FCU guard
            with patch.object(board_stack, "tmux") as tmux_mock, \
                    patch.object(board_stack, "session_exists", side_effect=lambda: tmux_mock.called):
                tmux_mock.return_value.returncode = 0
                snap = board_stack.rpc("down", {"target": "tether_test2_base", "boot": board_stack.BOOT}, has_active_task=False)
                self.assertNotIn("error", snap)
                job_id = snap["job"]["id"]
                fake_proc = Mock()
                fake_proc.stdout = ["[BLOCK] 整组未停止：飞控已解锁（mode=OFFBOARD），禁止停止 drone_gateway\n"]
                fake_proc.wait.return_value = 1
                with patch.object(board_stack.subprocess, "Popen") as spawn:
                    spawn.return_value.__enter__.return_value = fake_proc
                    rc = board_stack.run_job(job_id)
                self.assertEqual(rc, 1)
                done = board_stack.load_job()
                self.assertEqual(done["state"], "blocked")
                self.assertIn("安全守卫拦截", done["message"])
                self.assertIn("飞控已解锁", done["message"])

    def test_inspect_trip_bags_all_states(self):
        out = self.root / "trip_01"
        out.mkdir()
        # 1. Pending before CH6
        r0 = board_tasks.inspect_trip_bags(out, "tether_test2", expect_car_bag=True,
                                           session_info={"sessionSwitched": True, "deferred": False})
        self.assertEqual(r0["state"], "pending")
        # 2. Deferred session
        r_def = board_tasks.inspect_trip_bags(out, "tether_test2", expect_car_bag=True,
                                              session_info={"sessionSwitched": True, "deferred": True})
        self.assertEqual(r_def["state"], "warn")
        # 3. Recording active
        active_file = out / "tether_test2_000001.bag.active"
        active_file.write_bytes(b"active")
        r1 = board_tasks.inspect_trip_bags(out, "tether_test2", expect_car_bag=True,
                                           health={"rc_path": "OPEN " + str(active_file)})
        self.assertEqual(r1["state"], "recording")
        # 4. Drone closed, waiting car bag pull
        active_file.unlink()
        write_index_header(out / "tether_test2_000001.bag")
        r2 = board_tasks.inspect_trip_bags(out, "tether_test2", expect_car_bag=True)
        self.assertEqual(r2["state"], "pairing")
        self.assertFalse(r2["paired"])
        # 5. Single-drone mode (tether_test1) is immediately paired/ok
        r2_single = board_tasks.inspect_trip_bags(out, "tether_test2", expect_car_bag=False)
        self.assertEqual(r2_single["state"], "ok")
        self.assertTrue(r2_single["paired"])
        # 6. Car bag pulled + SHA-256 verified
        (out / "car_m65_000001.bag").write_bytes(b"carbag")
        self.assertEqual(board_tasks.inspect_trip_bags(out, "tether_test2", True)["state"], "pairing")
        (out / "car_m65_000001_meta.json").write_text(json.dumps({"pulled": True, "sha256": "a" * 64, "error": None}))
        r3 = board_tasks.inspect_trip_bags(out, "tether_test2", expect_car_bag=True)
        self.assertEqual(r3["state"], "ok")
        self.assertTrue(r3["paired"])
        self.assertTrue(r3["sha256Ok"])
        self.assertIn("SHA-256", r3["detail"])
        # 7. Car bag error in meta
        (out / "car_m65_000001_meta.json").write_text(json.dumps({"pulled": False, "error": "连接超时"}))
        r4 = board_tasks.inspect_trip_bags(out, "tether_test2", expect_car_bag=True)
        self.assertEqual(r4["state"], "bad")
        self.assertIn("连接超时", r4["detail"])

    def test_progress_four_checks_and_attach_script_commands(self):
        out = self.root / "trip_checks"
        out.mkdir()
        progress = board_tasks.Progress(attach_base=True)
        progress.collect([
            f"[ OK ] 录包会话切换成功（立即生效）：{out} / tether_test2",
            "[ OK ] 网关地面装参与回读通过（run_seq=4, height=0.85m, land_vel=0.14m/s）",
            "[ OK ] 绞盘串行预收通过：串行预收完成（writes=25）",
            "[12:00:01] " + board_tasks.CAR_LANDING_OK,
            "tether_test2 阶段：DONE",
        ])
        health = dict(
            car_motion=dict(state="STOPPED", stop_confirmed=True, allow_landing=True, online=True),
            gateway=dict(run_seq=4, vertical_test_height=0.85, vertical_test_land_vel=0.14),
        )
        checks = progress.build_checks(vertical_profile.TETHER_FOLLOW, health, str(out), "tether_test2", True)
        self.assertEqual(checks["configureRun"]["state"], "ok")
        self.assertEqual(checks["configureRun"]["runSeq"], 4)
        self.assertEqual(checks["prewind"]["state"], "ok")
        self.assertEqual(checks["prewind"]["writes"], 25)
        self.assertEqual(checks["carStop"]["state"], "ok")
        self.assertTrue(checks["carStop"]["allowLanding"])
        self.assertTrue(checks["recording"]["sessionSwitched"])
        # Auto-done for attach-base without waiting for legacy clean_exit banner
        task_t2 = task_for(self.data, vertical_profile.TETHER_FOLLOW, self.data["maps"][vertical_profile.MAP]["key"])
        self.assertTrue(progress.stopped_cleanly(task_t2, stopping=False, returncode=0, attach_base=True))

        # STOP_UNCONFIRMED turns carStop red
        health_bad = dict(car_motion=dict(state="STOP_UNCONFIRMED", stop_confirmed=False, allow_landing=False, reason="速度未归零"))
        checks_bad = progress.build_checks(vertical_profile.TETHER_FOLLOW, health_bad, str(out), "tether_test2", True)
        self.assertEqual(checks_bad["carStop"]["state"], "bad")
        self.assertFalse(checks_bad["carStop"]["allowLanding"])

        # Command generation for all 4 attach tasks
        cmd_t2 = board_tasks.script_command(task_t2, vertical=dict(height=0.85, distance=1.4, land_vel=0.14),
                                            attach_base=True, out_dir=str(out))
        self.assertIn("--attach-base", cmd_t2)
        self.assertIn("--out", cmd_t2)

        task_t1 = task_for(self.data, vertical_profile.TETHER_TASK, self.data["maps"][vertical_profile.MAP]["key"])
        cmd_t1 = board_tasks.script_command(task_t1, vertical=dict(height=0.70, land_vel=0.12),
                                            attach_base=True, out_dir=str(out))
        self.assertIn("--attach-base", cmd_t1)
        self.assertIn("--tether-fixed", cmd_t1)

        task_cf = task_for(self.data, CONTINUOUS_FOLLOW, self.data["maps"][vertical_profile.MAP]["key"])
        cmd_cf = board_tasks.script_command(task_cf, follow=dict(height=0.70, step_distance=0.5, steps=3, hover=2.0, land_vel=0.12),
                                            attach_base=True, out_dir=str(out))
        self.assertIn("continuous_follow.py", cmd_cf[2])
        self.assertIn("--steps", cmd_cf)
        self.assertEqual(cmd_cf[cmd_cf.index("--steps") + 1], "3")

        task_hf = task_for(self.data, HANDFLY_WINCH, "")
        cmd_hf = board_tasks.script_command(task_hf, attach_base=True, out_dir=str(out), skip_prewind=True)
        self.assertIn("--attach-base", cmd_hf)
        self.assertIn("--no-prewind", cmd_hf)

    def test_merge_module_lamps_combines_process_and_ros_health(self):
        raw = _fake_running_modules("tether_test2_base")
        mods = {m: dict(name=m, label=m, running=info["running"], state=info["state"], pids=info["pids"],
                        expectedProcs=1, meta=info.get("meta", {}), restartable=m in board_stack.RESTARTABLE_MODULES,
                        quickRestart=m in board_stack.QUICK_RESTART_MODULES, fcuGuarded=m in board_stack.stack_ctl.FCU_GUARDED_MODULES)
                for m, info in raw.items()}
        health = dict(
            fusion=dict(ok=True, state="READY", detail="里程计新鲜"),
            reloc=dict(ok=False, state="SEARCHING", detail="等待重定位"),
            car_motion=dict(ok=False, state="STOP_UNCONFIRMED", detail="停车未确认"),
            ego_planner=dict(ok=True, executor="IDLE", priorGridReady=True, detail="执行器 IDLE"),
        )
        merged = board_stack.merge_module_lamps(mods, health)
        self.assertEqual(merged["fusion"]["lamp"], "ready")
        self.assertEqual(merged["reloc"]["lamp"], "starting")
        self.assertEqual(merged["car_motion"]["lamp"], "error")
        self.assertEqual(merged["ego_planner"]["lamp"], "ready")

    def test_tether_test3_catalog_command_and_progress(self):
        task_id = vertical_profile.TETHER_FOUR_POINT
        task = task_for(self.data, task_id, self.data["maps"][vertical_profile.MAP]["key"])
        self.assertTrue(task["attachOnly"])
        self.assertEqual(task["attachProfile"], "tether_test2_base")
        self.assertEqual([p[2] for p in task["points"]], [.95, 1.35, 1.35, .95])
        with patch.object(board_stack.stack_ctl, "collect_status",
                          return_value=_fake_running_modules("tether_test2_base")):
            self.assertEqual(board_stack.verify_base_for_task(task_id), "tether_test2_base")
        params = dict(height=.55, low_z=.90, hold=2.5, land_vel=.12)
        self.assertEqual(board_tasks.script_command(task, vertical=params, attach_base=True, out_dir=self.root),
                         [str(board_tasks.SCRIPTS / "nav_tether_test3.sh"), "--attach-base", "--out", str(self.root),
                          "--height", "0.55", "--low-z", "0.9", "--hold", "2.5", "--land-vel", "0.12"])

        progress = board_tasks.Progress(attach_base=True)
        progress.collect([
            f"[ OK ] 录包会话切换成功（立即生效）：{self.root} / tether_test3",
            "[ OK ] 网关地面装参与回读通过（run_seq=2, height=0.55m, land_vel=0.12m/s）",
            "[ OK ] 绞盘串行预收通过：已通过（writes=24）",
            board_tasks.CAR_LANDING_OK,
            "tether_test3 阶段：LANDING",
        ])
        write_index_header(self.root / "tether_test3_000001.bag")
        (self.root / "car_m65_000001.bag").write_bytes(b"bag")
        (self.root / "car_m65_000001_meta.json").write_text(json.dumps(dict(pulled=True, sha256="a" * 64)))
        checks = progress.build_checks(task_id, {}, str(self.root), task_id, True)
        self.assertEqual({name: item["state"] for name, item in checks.items()},
                         dict(configureRun="ok", prewind="ok", carStop="ok", recording="ok"))
        self.assertTrue(checks["recording"]["paired"])
        self.assertEqual(progress.stage(task, {}, True, vertical=params), ("running", "车顶慢降，等待着地上锁"))
        for prefix in ("tether_test3 终止：", "tether_test3 地面终止：", "系流test3 中止："):
            with self.subTest(prefix=prefix):
                failure = board_tasks.Progress(attach_base=True)
                failure.collect([prefix + "测试故障"])
                self.assertEqual(failure.vertical_error, "测试故障")

    def test_track_dispatch_and_trip_specific_wait_arm(self):
        task_id = vertical_profile.TETHER_TRACK
        task = task_for(self.data, task_id, self.data["maps"][vertical_profile.MAP]["key"])
        spec = task["carTrack"]
        self.assertEqual(spec['labels'], 'PBCQDAP')
        self.assertEqual(spec['track_id'], 'tether_test6-grid-PQ-v2')
        self.assertEqual([round(v, 3) for v in spec['points'][0][:2]], [1.149, .712])
        self.assertEqual([round(v, 3) for v in spec['points'][69][:2]], [.691, 1.368])
        self.assertTrue(task["attachOnly"])
        self.assertNotIn("carModes", task)
        self.assertEqual(board_stack.verify_base_for_task(task_id, _fake_running_modules("tether_test2_base")),
                         "tether_test2_base")
        with self.assertRaises(ValueError):
            board_tasks.script_command(task, attach_base=False)
        self.assertEqual(board_tasks.script_command(task, attach_base=True, out_dir=self.root),
                         [str(board_tasks.SCRIPTS / "nav_tether_test6.sh"), "--out", str(self.root)])
        p = board_tasks.Progress(attach_base=True)
        p.collect(["[ OK ] 网关地面装参与回读通过（run_seq=5, height=0.70m, land_vel=0.10m/s）",
                   "[ OK ] 绞盘串行预收通过：已通过（writes=24）", "tether_test6 阶段：PREFLIGHT"])
        state = dict(ready=True, ground=True, mode="POSCTL",
                     gateway=dict(run_seq=5, state="PREPARED"),
                     track=dict(run_seq=5, stage="APPROACH", track_id=spec["track_id"], ready=False),
                     car_motion=dict(online=True, map_ok=True, map_id=spec["map_id"], track_id=spec["track_id"],
                                     localized=True, stopped=True, stop_confirmed=True, drive_mode_ok=True,
                                     state="STOPPED", track_phase="track_lap", allow_landing=False,
                                     path_backend="orange", pnc=dict(ready=True, owned=True, mode="lower",
                                                                    laser_only=False, track_id=spec["track_id"])))

        def stage(**overrides):
            return p.stage(task, dict(state, **overrides), False, task["fixedParameters"])[0]

        self.assertEqual(stage(), "approach")
        state["track"].update(stage="VERIFY")
        self.assertEqual(stage(), "verify_start")
        p.collect(["tether_test6 阶段：WAIT_ARM"])
        self.assertNotEqual(stage(), "wait_arm")
        state["track"].update(stage="WAIT_ARM", ready=True, xy_error_m=.02, pnc_mode="lower")
        self.assertEqual(stage(), "wait_arm")
        pnc = state["car_motion"]["pnc"]
        pnc.update(mode="laser", laser_only=True)
        self.assertNotEqual(stage(), "wait_arm")
        state["track"]["pnc_mode"] = "laser"
        self.assertEqual(stage(), "wait_arm")
        for change in (dict(mode="car"), dict(mode=None), dict(laser_only=False), dict(owned=False), dict(ready=False)):
            with self.subTest(pnc=change):
                self.assertNotEqual(stage(car_motion=dict(state["car_motion"], pnc=dict(pnc, **change))), "wait_arm")
        for change in (dict(ground=False), dict(mode="OFFBOARD"), dict(ready=False), dict(track={}),
                       dict(gateway=dict(run_seq=4)), dict(track=dict(state["track"], run_seq=4)),
                       dict(track=dict(state["track"], track_id="old")), dict(track=dict(state["track"], ready=False)),
                       dict(car_motion={}), dict(car_motion=dict(state["car_motion"], stopped=False)),
                       dict(car_motion=dict(state["car_motion"], map_id="other")),
                       dict(car_motion=dict(state["car_motion"], track_phase="track_start")),
                       dict(car_motion=dict(state["car_motion"], track_id="old")),
                       dict(car_motion=dict(state["car_motion"], state="STOP_UNCONFIRMED"))):
            with self.subTest(change=change):
                self.assertNotEqual(stage(**change), "wait_arm")
        p.collect(["tether_test6 阶段：ROUTE"])
        state["track"].update(stage="LAP", ready=False)
        state["car_motion"].update(segment="BC", progress=.36)
        self.assertEqual(stage(), "running")
        self.assertEqual(p._track_stage(task, state)[1], "车机随动 · BC · 36% · 车机水平偏差 20 mm")
        for segment, leg in [('CQ', 'PBCQ'), ('AP', 'QDAP')]:
            car = dict(state['car_motion'], segment=segment, lap_leg=leg, correcting=True)
            self.assertIn(segment + ' · ' + leg[-1] + ' 点补位或对向',
                          p._track_stage(task, dict(state, car_motion=car))[1])
        self.assertNotIn("20 mm", p._track_stage(task, dict(state, track=dict(state["track"], xy_error_m=None)))[1])
        state["track"].update(stage="RECHECK")
        self.assertIn("尚未发车", p._track_stage(task, state)[1])
        state["track"].update(stage="HOLD", hold_reason="起飞复核未确认")
        self.assertIn("等待人工处置", p._track_stage(task, state)[1])
        state["track"].update(stage="LANDING")
        self.assertIn("慢降", p._track_stage(task, state)[1])
        state["track"].update(landing_attempt=1, recovering=True)
        self.assertIn("重新对准", p._track_stage(task, state)[1])
        state["track"].update(landing_attempt=2, recovering=False)
        self.assertIn("第 2 次慢降", p._track_stage(task, state)[1])
        p.collect(["tether_test6 终止：停车未确认"])
        self.assertEqual(stage(), "action_done")
        self.assertIn("停车未确认", p.vertical_error)

    def test_two_station_dispatch_gate_and_stage_messages(self):
        task_id = vertical_profile.TETHER_SCAN_SYNC
        task = task_for(self.data, task_id, self.data["maps"][vertical_profile.MAP]["key"])
        spec = task["carTrack"]
        self.assertEqual(task["attachProfile"], "tether_scan_base")
        self.assertTrue(task["attachOnly"])
        self.assertEqual(task["scanSaveFramesOptions"], ["off", "failed", "all"])
        self.assertEqual(spec["breaks"], [0, 30])
        self.assertEqual([p[2] for p in task["points"]], [.95, 1.35, 1.35, .95])
        with self.assertRaisesRegex(ValueError, "camera_scan"):
            board_stack.verify_base_for_task(task_id, _fake_running_modules("tether_test2_base"))
        self.assertEqual(board_stack.verify_base_for_task(task_id, _fake_running_modules("tether_scan_base")),
                         "tether_scan_base")
        with self.assertRaises(ValueError):
            board_tasks.script_command(task, attach_base=False)
        self.assertEqual(board_tasks.script_command(task, attach_base=True, scan_save_frames="failed", out_dir=self.root),
                         [str(board_tasks.SCRIPTS / "nav_tether_test7.sh"), "--scan-save-frames", "failed",
                          "--out", str(self.root)])
        progress = board_tasks.Progress(attach_base=True)
        progress.collect(["[ OK ] 网关地面装参与回读通过（run_seq=8, height=0.70m, land_vel=0.10m/s）",
                          "tether_test7 阶段：PREFLIGHT"])
        car = dict(online=True, map_ok=True, map_id=spec["map_id"], track_id=spec["track_id"], localized=True,
                   stopped=True, stop_confirmed=True, drive_mode_ok=True, state="READY",
                   path_backend="orange", pnc=dict(ready=True, owned=True, mode="laser", laser_only=True,
                                                    track_id=spec["track_id"]),
                   lease_active=True, lease_id="scan#2", track_phase="scan_transfer")
        status = dict(run_seq=8, stage="APPROACH", track_id=spec["track_id"], ready=False, lease_id="scan#2",
                      pnc_mode="laser")
        health = dict(ready=True, ground=True, mode="POSCTL", gateway=dict(run_seq=8, state="PREPARED", scan_run=True),
                      track=status, car_motion=car)

        def stage(**changes):
            return progress.stage(task, dict(health, **changes), False, task["fixedParameters"])

        self.assertIn("P1", stage()[1])
        progress.collect(["tether_test7 阶段：WAIT_ARM"])
        self.assertNotEqual(stage()[0], "wait_arm")
        status.update(stage="WAIT_ARM", ready=True)
        self.assertEqual(stage()[0], "wait_arm")
        for changed in (dict(mode="car"), dict(mode="lower", laser_only=False), dict(ready=False),
                        dict(track_id=""), dict(owned=False), dict(track_id="previous")):
            self.assertNotEqual(stage(car_motion=dict(car, pnc=dict(car["pnc"], **changed)))[0], "wait_arm")
        self.assertNotEqual(stage(car_motion=dict(car, path_backend="vendor"))[0], "wait_arm")
        self.assertIn("--pnc-mode", board_tasks.script_command(task, attach_base=True, pnc_mode="laser"))
        for change in (dict(track={}), dict(track=dict(status, run_seq=7)), dict(track=dict(status, ready=False)),
                       dict(gateway=dict(health["gateway"], scan_run=False)), dict(car_motion=dict(car, lease_id="old")),
                       dict(car_motion=dict(car, track_phase="scan_start")), dict(car_motion=dict(car, stopped=False)),
                       dict(car_motion=dict(car, lease_active=False)), dict(car_motion=dict(car, state="IDLE")),
                       dict(car_motion=dict(car, track_id="old")), dict(car_motion=dict(car, map_id="other"))):
            self.assertNotEqual(stage(**change)[0], "wait_arm")
        progress.collect(["tether_test7 阶段：ROUTE",
                          'TETHER_SCAN_EVENT {"name":"左上","action":"读码结束","tagId":2,"attempt":1,'
                          '"status":"failed","willRetry":true}'])
        status.update(stage="SCAN_LEFT", ready=False, scan_ok=2, scan_failed=0)
        self.assertRegex(stage()[1], "原位补扫.*失败 0")
        self.assertNotIn("失败", progress.note)
        progress.collect(['TETHER_SCAN_EVENT {"name":"左上","action":"读取 QR","tagId":2,"attempt":2}'])
        status.update(stage="SCAN_LEFT", ready=False, scan_ok=2, scan_failed=1)
        self.assertRegex(stage()[1], "左上.*Tag 2.*第 2 次.*成功 2.*失败 1")
        status.update(stage="TRANSFER", xy_error_m=.036, relative_z_m=.85)
        car.update(progress=.55)
        self.assertRegex(stage()[1], "P1 → P2.*55%.*36 mm.*0.85 m")
        status.update(stage="SCAN_RIGHT")
        self.assertNotIn("左上", stage()[1])
        status.update(stage="LANDING", landing_attempt=3)
        self.assertRegex(stage()[1], "P2.*第 3 次降落")
        progress.collect(["tether_test7 终止：停车未确认"])
        self.assertEqual(stage()[0], "action_done")
        self.assertIn("停车未确认", progress.vertical_error)

    def test_two_station_grid_validated_before_exposing_route(self):
        config = self.root / "src/navigation/car_motion/config"
        config.mkdir(parents=True)
        for task_id in ("tether_test6", "tether_test7"):
            src = board_tasks.ROOT.parents[1] / "src/navigation/car_motion/config" / (task_id + ".json")
            (config / src.name).write_bytes(src.read_bytes())
        self.assertEqual(load_track(self.root, "tether_test7")["grid"], load_track(self.root, "tether_test6")["grid"])
        lap = config / "tether_test6.json"
        data = json.loads(lap.read_text())
        lap.write_text(json.dumps(dict(data, track_id='tether_test6-grid-PQ-v1')))
        with self.assertRaisesRegex(ValueError, '版本'):
            load_track(self.root, 'tether_test6')
        self.assertEqual(load_track(self.root, 'tether_test7')['grid'], data['grid'])
        data["grid"]["data"][0] = 0 if data["grid"]["data"][0] else 100
        lap.write_text(json.dumps(data))
        with self.assertRaisesRegex(ValueError, "车图指纹"):
            load_track(self.root, "tether_test7")

    def test_scan_profile_gate_camera_ownership_and_logs(self):
        task = task_for(self.data, vertical_profile.TETHER_SCAN, self.data["maps"][vertical_profile.MAP]["key"])
        self.assertEqual(task["scanSaveFramesOptions"], ["off", "failed", "all"])
        self.assertEqual(task["verticalParameters"]["hold"]["min"], 3.)
        base = _fake_running_modules("tether_test2_base")
        with self.assertRaisesRegex(ValueError, "camera_scan"):
            board_stack.verify_base_for_task(task["id"], base)
        raw = _fake_running_modules("tether_scan_base")
        self.assertEqual(board_stack.verify_base_for_task(task["id"], raw), "tether_scan_base")
        self.assertEqual(board_stack.verify_base_for_task("tether_test3", raw), "tether_test2_base")
        self.assertEqual(board_tasks.CONFLICT_NODE_OWNERS["/barcode_reader_camera"], "camera_scan")
        self.assertEqual(board_stack.build_stack_command("restart", "camera_scan")[-2:], ["restart", "camera_scan"])
        for ok, expected in ((True, "ready"), (False, "starting")):
            lamps = board_stack.merge_module_lamps(raw, {"camera_scan": {"ok": ok}})
            self.assertEqual(lamps["camera_scan"]["lamp"], expected)

        values = {key: spec["default"] for key, spec in task["verticalParameters"].items()}
        cmd = board_tasks.script_command(task, vertical=values, attach_base=True, out_dir=self.root,
                                         scan_save_frames="failed")
        self.assertEqual(cmd[:4], [str(board_tasks.SCRIPTS / "nav_tether_test4.sh"), "--attach-base",
                                  "--scan-save-frames", "failed"])
        self.assertIn(str(self.root), cmd)
        progress = board_tasks.Progress(attach_base=True)
        progress.collect(["[ OK ] 扫码会话切换成功：/tmp/trip/barcode/rec (存图=failed)",
                          '[12:00:01] TETHER_SCAN_EVENT {"name":"左下","action":"读取 QR","tagId":12}'])
        self.assertEqual(progress.scan["tagId"], 12)
        self.assertIn("扫码会话切换成功", progress.logs[0]["text"])
        for prefix in ("tether_test4 终止：", "tether_test4 地面终止：", "系流test4 中止："):
            failed = board_tasks.Progress(attach_base=True)
            failed.collect([prefix + "相机断流"])
            self.assertEqual(failed.vertical_error, "相机断流")


if __name__ == "__main__":
    unittest.main()
