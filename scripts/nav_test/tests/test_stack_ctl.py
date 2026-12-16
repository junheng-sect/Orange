"""Unit tests for scripts/stack_ctl.py stop guards, process lifecycle and hot-attach reuse."""
import hashlib
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import patch

SCRIPTS = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(SCRIPTS))

import stack_ctl  # noqa: E402


class StackCtlTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.prev = os.environ.get('ORANGE_STACK_STATE_DIR')
        os.environ['ORANGE_STACK_STATE_DIR'] = self.tmp.name

    def test_scan_base_tolerates_only_recorder_failure(self):
        def spawn(mod, *args, **kwargs):
            if mod == 'recorder':
                raise RuntimeError('recorder unavailable')

        with patch.object(stack_ctl, 'spawn_module', side_effect=spawn), patch.object(stack_ctl, 'wait_module_ready') as wait:
            self.assertEqual(stack_ctl.main(['up', 'tether_scan_base']), 0)
            modules = [call.args[0] for call in wait.call_args_list]
            self.assertIn('camera_scan', modules)
            self.assertIn('drone_gateway', modules)
            self.assertNotIn('recorder', modules)
            self.assertEqual(stack_ctl.main(['up', 'recorder']), 1)

    def test_pnc_after_base_and_before_shutdown(self):
        events = []
        with patch.object(stack_ctl, 'spawn_module'), patch.object(stack_ctl, 'wait_module_ready',
                side_effect=lambda mod, **kw: events.append(mod)), patch.object(stack_ctl, 'run_pnc',
                side_effect=lambda op: events.append(op) or 0):
            self.assertEqual(stack_ctl.main(['up', 'car_motion', '--pnc-backend', 'orange',
                                             '--pnc-mode', 'car_lower']), 0)
            self.assertEqual(events, ['car_motion', 'car_lower'])
        receipt = Path(self.tmp.name) / 'owner'
        receipt.touch()
        with patch.object(stack_ctl, 'PNC_RECEIPT', receipt), patch.object(stack_ctl, 'run_pnc',
                return_value=1) as release, patch.object(stack_ctl, 'stop_module') as stop:
            self.assertEqual(stack_ctl.main(['down', 'car_motion']), 1)
            release.assert_called_once_with('release')
            stop.assert_not_called()
            release.side_effect = lambda op: receipt.unlink() or 0
            self.assertEqual(stack_ctl.main(['down', 'car_motion']), 0)
            stop.assert_called_once()

    def tearDown(self):
        # Stop any leftover sleeper test processes.
        for mod in stack_ctl.ALL_MODULES:
            if stack_ctl.load_module_record(mod) is not None:
                stack_ctl.stop_module(mod, force=True)
        if self.prev is None:
            os.environ.pop('ORANGE_STACK_STATE_DIR', None)
        else:
            os.environ['ORANGE_STACK_STATE_DIR'] = self.prev
        self.tmp.cleanup()

    def test_tiered_stop_guards(self):
        armed_air = lambda: dict(connected=True, armed=True, on_ground=False, mode='OFFBOARD', fresh=True, ext_present=True)
        disarmed_ground = lambda: dict(connected=True, armed=False, on_ground=True, mode='POSCTL', fresh=True, ext_present=True)
        no_fcu = lambda: dict(connected=False, armed=False, on_ground=True, mode='', fresh=False, ext_present=False)

        # ego_planner / car_motion / recorder / car_bridge are always free to stop even while armed.
        for mod in ('ego_planner', 'car_motion', 'recorder', 'car_bridge'):
            ok, _ = stack_ctl.check_stop_guard(mod, {}, fcu_probe=armed_air)
            self.assertTrue(ok, mod)

        # fusion / drone_gateway / winch are blocked while FCU armed/airborne.
        for mod in ('fusion', 'drone_gateway', 'winch'):
            ok, _ = stack_ctl.check_stop_guard(mod, {'enable_output': True}, fcu_probe=armed_air)
            self.assertFalse(ok, mod)

        # Disarmed on ground -> allowed.
        for mod in ('fusion', 'drone_gateway', 'winch'):
            ok, _ = stack_ctl.check_stop_guard(mod, {'enable_output': True}, fcu_probe=disarmed_ground)
            self.assertTrue(ok, mod)

        # Missing/stale state is not a ground confirmation; debug must be explicit per module.
        for mod, debug in [('fusion', {'send_to_mavros': False}), ('winch', {'mock': True}),
                           ('drone_gateway', {'enable_output': False})]:
            self.assertTrue(stack_ctl.check_stop_guard(mod, debug, fcu_probe=no_fcu)[0])
            self.assertFalse(stack_ctl.check_stop_guard(mod, {}, fcu_probe=no_fcu)[0])
            self.assertFalse(stack_ctl.check_stop_guard(mod, {}, fcu_probe=lambda: dict(disarmed_ground(), fresh=False))[0])
            self.assertFalse(stack_ctl.check_stop_guard(mod, debug, fcu_probe=armed_air)[0])

    def test_group_down_preflights_before_any_signal(self):
        with patch.object(stack_ctl, 'tagged_pids', return_value=[123]), \
                patch.object(stack_ctl, 'probe_fcu_state', return_value=dict(armed=True, mode='OFFBOARD')), \
                patch.object(stack_ctl, 'stop_module', return_value=True) as stop:
            self.assertEqual(stack_ctl.main(['down', 'tether_test2_base']), 1)
            stop.assert_not_called()
            self.assertEqual(stack_ctl.main(['down', 'ego_planner']), 0)
            stop.assert_called_once_with('ego_planner', force=False)

    def test_up_keeps_tagged_survivor_when_guard_denies(self):
        mod = 'drone_gateway'
        stack_ctl.save_module_record(mod, dict(procs=[dict(pid=-1)], meta={'enable_output': True}))
        with subprocess.Popen([sys.executable, '-c', 'import time; time.sleep(30)'],
                              env=dict(os.environ, ORANGE_STACK_UNIT=stack_ctl.unit_tag(mod))) as child:
            try:
                with patch.object(stack_ctl, 'probe_fcu_state', return_value={'armed': True}), \
                        patch.object(stack_ctl.subprocess, 'Popen') as spawn:
                    with self.assertRaisesRegex(RuntimeError, '取消启动'):
                        stack_ctl.spawn_module(mod, {'preview': True})
                    spawn.assert_not_called()
                    self.assertIsNone(child.poll())
                    self.assertTrue(stack_ctl.load_module_record(mod)['meta']['enable_output'])
            finally:
                child.terminate()

    def test_reuse_rejects_conflicting_effective_config_without_rewriting_yaml(self):
        for module, opts, change in [('drone_gateway', {}, {'preview': True}),
                                     ('drone_gateway', {}, {'map': self.tmp.name}),
                                     ('reloc', {}, {'map': self.tmp.name}),
                                     ('winch', {'winch_host': 'localhost'}, {'mock_winch': True})]:
            with self.subTest(module=module, change=change):
                _, meta = stack_ctl.build_module_specs(module, opts)
                rec = dict(procs=[dict(pid=42)], meta=meta)
                with patch.object(stack_ctl, 'module_running', return_value=True), \
                        patch.object(stack_ctl, 'load_module_record', return_value=rec), \
                        patch.object(stack_ctl, 'stop_module') as stop:
                    with self.assertRaisesRegex(RuntimeError, '配置冲突'):
                        stack_ctl.spawn_module(module, dict(opts, **change))
                    stop.assert_not_called()
                    self.assertFalse((Path(self.tmp.name) / 'navigation.base.yaml').exists())

    def test_prior_must_verify_actual_selected_file_and_map(self):
        folder = Path(self.tmp.name)
        opts = dict(map=str(folder), preview=True)
        build = lambda **extra: stack_ctl.build_module_specs('ego_planner', dict(opts, **extra))
        with self.assertRaisesRegex(ValueError, '缺少先验'):
            build()
        pcd = b'map'
        (folder / 'map_world.pcd').write_bytes(pcd)
        sha = hashlib.sha256(pcd).hexdigest()
        payload = b'\x01'
        hashes = [sha, hashlib.sha256(payload).hexdigest()] + ['0' * 64] * 4
        grid = folder / 'prior_grid.bin'
        grid.write_bytes(('EGO_PRIOR_1 drone_map 0.05 0 0 0 1 1 1 ' + ' '.join(hashes) + '\n').encode() + payload)
        self.assertEqual(build()[1]['prior_sha'], sha)
        with self.assertRaisesRegex(ValueError, '--prior-sha'):
            build(prior_sha='wrong')
        bad = folder / 'custom.bin'
        bad.write_bytes(b'bad')
        with self.assertRaises(ValueError):
            build(prior_grid=str(bad), prior_sha=sha)
        (folder / 'map_world.pcd').write_bytes(b'replacement')
        with self.assertRaisesRegex(ValueError, 'SHA-256'):
            build()
        self.assertEqual(build(live_grid_only=True)[1]['prior_grid'], '')

    def test_spawn_reuse_and_guarded_stop(self):
        sleeper = [dict(name='dummy', cmd=[sys.executable, '-c', 'import time; time.sleep(30)'],
                        env=dict(os.environ), stop_sig=15, stop_timeout=3.0)]
        with patch.object(stack_ctl, 'build_module_specs', return_value=(sleeper, {'enable_output': True})):
            rec1 = stack_ctl.spawn_module('drone_gateway', {}, reuse=True)
            pid1 = rec1['procs'][0]['pid']
            self.assertTrue(stack_ctl.module_running('drone_gateway'))

            # Hot reuse keeps exact same PID.
            rec2 = stack_ctl.spawn_module('drone_gateway', {}, reuse=True)
            self.assertEqual(rec2['procs'][0]['pid'], pid1)

        # Armed FCU blocks stop_module('drone_gateway').
        armed = lambda: dict(connected=True, armed=True, on_ground=False, mode='OFFBOARD', fresh=True, ext_present=True)
        self.assertFalse(stack_ctl.stop_module('drone_gateway', force=False, fcu_probe=armed))
        self.assertTrue(stack_ctl.module_running('drone_gateway'))

        # Ground disarmed allows stop_module.
        ground = lambda: dict(connected=True, armed=False, on_ground=True, mode='POSCTL', fresh=True, ext_present=True)
        self.assertTrue(stack_ctl.stop_module('drone_gateway', force=False, fcu_probe=ground))
        self.assertFalse(stack_ctl.module_running('drone_gateway'))

    def test_stage2_profiles_and_defaults(self):
        self.assertEqual(stack_ctl.expand_targets(['tether_fixed_base']),
                         ['fusion', 'reloc', 'recorder', 'winch', 'drone_gateway'])
        self.assertEqual(stack_ctl.expand_targets(['handfly_winch_base']),
                         ['fusion', 'recorder', 'winch'])
        self.assertEqual(stack_ctl.expand_targets(['debug_car_winch']),
                         ['car_bridge', 'car_motion', 'winch'])
        self.assertEqual(stack_ctl.expand_targets(['debug_lidar']),
                         ['fusion', 'recorder'])

        fixed_opts = stack_ctl.resolve_profile_opts(['tether_fixed_base'], {})
        self.assertTrue(fixed_opts['send_to_mavros'])
        self.assertEqual(fixed_opts['winch_anchor'], 'fixed')
        self.assertTrue(fixed_opts['no_car_bag'])
        self.assertEqual(fixed_opts['bag_prefix'], 'tether_fixed')
        self.assertFalse(fixed_opts['winch_debug'])
        self.assertTrue(fixed_opts['winch_auto_enable'])

        dbg_car = stack_ctl.resolve_profile_opts(['debug_car_winch'], {})
        self.assertEqual(dbg_car['winch_anchor'], 'car')
        self.assertTrue(dbg_car['winch_debug'])
        self.assertFalse(dbg_car['winch_auto_enable'])

        dbg_lidar = stack_ctl.resolve_profile_opts(['debug_lidar'], {})
        self.assertFalse(dbg_lidar['send_to_mavros'])
        self.assertTrue(dbg_lidar['no_car_bag'])
        self.assertEqual(dbg_lidar['bag_prefix'], 'debug_lidar')

        # Explicit CLI override beats profile default.
        over = stack_ctl.resolve_profile_opts(['debug_lidar'], {'bag_prefix': 'custom_lidar'})
        self.assertEqual(over['bag_prefix'], 'custom_lidar')
        self.assertFalse(over['send_to_mavros'])

        # Conflicting multi-profile defaults raise ValueError unless explicitly disambiguated.
        with self.assertRaisesRegex(ValueError, '组合配方冲突'):
            stack_ctl.resolve_profile_opts(['debug_lidar', 'tether_test2_base'], {})

    def test_fixed_and_debug_winch_and_fusion_specs(self):
        # Fixed winch uses ORANGE_FIXED_WINCH_HOST and supports high_duty.
        specs, meta = stack_ctl.build_module_specs('winch', dict(
            winch_anchor='fixed', winch_host='127.0.0.1', winch_port=18080, winch_high_duty=150,
        ))
        self.assertIn('anchor_mode:=fixed', specs[0]['cmd'])
        self.assertIn('high_duty:=150', specs[0]['cmd'])
        self.assertEqual(specs[0]['env']['ORANGE_FIXED_WINCH_HOST'], '127.0.0.1')
        self.assertEqual(specs[0]['env']['ORANGE_FIXED_WINCH_PORT'], '18080')
        self.assertEqual(meta['anchor_mode'], 'fixed')
        self.assertEqual(meta['high_duty'], 150)
        self.assertFalse(meta['debug_mode'])
        self.assertTrue(meta['auto_enable'])

        # high_duty is forbidden for moving car anchor.
        with self.assertRaisesRegex(ValueError, '固定锚点'):
            stack_ctl.build_module_specs('winch', dict(
                winch_anchor='car', winch_host='127.0.0.1', winch_high_duty=150,
            ))

        # Debug winch sets auto_enable:=false and meta.debug_mode=True.
        dbg_specs, dbg_meta = stack_ctl.build_module_specs('winch', dict(
            winch_anchor='car', winch_host='127.0.0.1', winch_debug=True,
        ))
        self.assertIn('auto_enable:=false', dbg_specs[0]['cmd'])
        self.assertTrue(dbg_meta['debug_mode'])
        self.assertFalse(dbg_meta['auto_enable'])
        self.assertIn('passive_only:=true', dbg_specs[0]['cmd'])
        with self.assertRaisesRegex(ValueError, '自动使能'):
            stack_ctl.resolve_profile_opts(['tether_fixed_base'], {'winch_debug': True})

        # Debug fusion passes --no-mavros and marks send_to_mavros=False.
        f_specs, f_meta = stack_ctl.build_module_specs('fusion', dict(send_to_mavros=False))
        self.assertIn('--no-mavros', f_specs[0]['cmd'])
        self.assertFalse(f_meta['send_to_mavros'])

    def test_debug_winch_stop_guard_and_hot_upgrade_conflicts(self):
        no_fcu = lambda: dict(connected=False, armed=False, on_ground=False, mode='', fresh=False, ext_present=False)
        armed_air = lambda: dict(connected=True, armed=True, on_ground=False, mode='OFFBOARD', fresh=True, ext_present=True)

        # A legacy debug tag (even with startup auto-enable off) cannot prove the
        # running node forbids re-enabling. Only the new passive mode can.
        for auto in (False, True):
            self.assertFalse(stack_ctl.check_stop_guard('winch', {'debug_mode': True, 'auto_enable': auto}, fcu_probe=no_fcu)[0])
        passive = {'passive_only': True, 'auto_enable': False}
        self.assertTrue(stack_ctl.check_stop_guard('winch', passive, fcu_probe=no_fcu)[0])
        self.assertFalse(stack_ctl.check_stop_guard('winch', passive, fcu_probe=armed_air)[0])

        # handfly_winch_base -> tether_fixed_base hot-reuses fusion, recorder and winch cleanly.
        hf_opts = stack_ctl.resolve_profile_opts(['handfly_winch_base'], {'winch_host': '127.0.0.1'})
        tf_opts = stack_ctl.resolve_profile_opts(['tether_fixed_base'], {'winch_host': '127.0.0.1'})
        for mod in ('fusion', 'recorder', 'winch'):
            _, hf_meta = stack_ctl.build_module_specs(mod, hf_opts)
            _, tf_meta = stack_ctl.build_module_specs(mod, tf_opts)
            hf_cmp = {k: v for k, v in hf_meta.items() if k != 'opts'}
            tf_cmp = {k: v for k, v in tf_meta.items() if k != 'opts'}
            self.assertEqual(hf_cmp, tf_cmp, 'handfly -> tether_fixed should reuse %s' % mod)

        # debug_car_winch winch conflicts with tether_test2_base winch and emits down hint.
        dbg_opts = stack_ctl.resolve_profile_opts(['debug_car_winch'], {'winch_host': '127.0.0.1'})
        t2_opts = stack_ctl.resolve_profile_opts(['tether_test2_base'], {'winch_host': '127.0.0.1'})
        _, dbg_meta = stack_ctl.build_module_specs('winch', dbg_opts)
        with patch.object(stack_ctl, 'module_running', return_value=True), \
                patch.object(stack_ctl, 'load_module_record', return_value=dict(procs=[dict(pid=99)], meta=dbg_meta)):
            with self.assertRaisesRegex(RuntimeError, 'stack_ctl.py down winch'):
                stack_ctl.spawn_module('winch', t2_opts, reuse=True)

        # debug_lidar fusion conflicts with tether_fixed_base fusion and emits down hint.
        dl_opts = stack_ctl.resolve_profile_opts(['debug_lidar'], {})
        _, dl_meta = stack_ctl.build_module_specs('fusion', dl_opts)
        with patch.object(stack_ctl, 'module_running', return_value=True), \
                patch.object(stack_ctl, 'load_module_record', return_value=dict(procs=[dict(pid=88)], meta=dl_meta)):
            with self.assertRaisesRegex(RuntimeError, 'stack_ctl.py down fusion'):
                stack_ctl.spawn_module('fusion', tf_opts, reuse=True)

    def test_scan_profile_adds_only_the_free_stop_camera_chain(self):
        original = stack_ctl.expand_targets(['tether_test2_base'])
        self.assertEqual(len(original), 8)
        self.assertEqual(stack_ctl.expand_targets(['tether_scan_base']), original + ['camera_scan'])
        self.assertEqual(stack_ctl.expand_targets(['tether_test2_base', 'tether_scan_base']),
                         original + ['camera_scan'])
        base_opts = stack_ctl.resolve_profile_opts(['tether_test2_base'], {})
        self.assertEqual(stack_ctl.resolve_profile_opts(['tether_scan_base'], {}), base_opts)
        self.assertTrue(stack_ctl.check_stop_guard('camera_scan')[0])
        procs, meta = stack_ctl.build_module_specs('camera_scan', base_opts)
        self.assertEqual(Path(procs[0]['cmd'][-1]), SCRIPTS.parent / 'tools/uav/tether_scan_camera.launch')
        self.assertEqual(meta['pose_topic'], '/tether_test4/target_tag_pose')

    def test_profiles_and_status_cli(self):
        self.assertEqual(stack_ctl.main(['profiles']), 0)
        self.assertEqual(stack_ctl.main(['profiles', '--json']), 0)
        self.assertEqual(stack_ctl.main(['status']), 0)


if __name__ == '__main__':
    unittest.main()
