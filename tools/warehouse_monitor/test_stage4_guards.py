"""Regression cases for stage-4 admission and per-trip evidence. No hardware or master."""
from contextlib import ExitStack
import fcntl
from pathlib import Path
import signal
import subprocess
import sys
from tempfile import TemporaryDirectory
from threading import Event, Lock, Thread
import time
from types import SimpleNamespace as NS
import unittest
from test_recording_status import write_index_header
from unittest.mock import Mock, patch

import board_stack as stack
import board_tasks as tasks
from stack_dispatch import StackManager
from task_dispatch import Dispatch, TaskConflict, catalog, vertical_profile
from test_board_stack import _fake_running_modules


class Stage4Guards(unittest.TestCase):
    def setUp(self):
        ctx = ExitStack()
        self.addCleanup(ctx.close)
        self.root = Path(ctx.enter_context(TemporaryDirectory()))
        for module, name, path in ((stack, 'STATE', 'stack'), (stack, 'TRIP_LOCK', 'trip.lock'),
                                   (tasks, 'STATE', 'tasks'), (tasks, 'NAV_OUT_ROOT', 'out')):
            ctx.enter_context(patch.object(module, name, self.root / path))
        self.body = dict(id='a' * 32, taskId='handfly_winch', mapKey='', confirmAuto=False, attachBase=True)
        self.data = catalog(tasks.ROOT)

    def test_web_job_reservation_holds_task_lock(self):
        def assert_locked(*args, **kwargs):
            with (tasks.STATE / 'lock').open('a') as other:
                with self.assertRaises(BlockingIOError):
                    fcntl.flock(other, fcntl.LOCK_EX | fcntl.LOCK_NB)
        with patch.object(stack, 'rpc', side_effect=assert_locked) as reserve:
            tasks.rpc('stack_restart', dict(boot=stack.BOOT, module='reloc'))
            reserve.assert_called_once()

    def test_cli_lock_blocks_admission_and_worker_rechecks_it(self):
        rid = 'b' * 32
        with stack.locked():
            stack.save_job(dict(id=rid, boot=stack.BOOT, state='running', action='restart', target='reloc',
                                logs=[], cmd=['touch', str(self.root / 'ran')]))
        with stack.TRIP_LOCK.open('a') as trip, patch.object(stack, 'session_exists', return_value=True):
            fcntl.flock(trip, fcntl.LOCK_EX)
            self.assertEqual(stack.run_job(rid), stack.LOCK_CONFLICT)
            self.assertFalse((self.root / 'ran').exists())
            self.assertEqual(stack.load_job()['state'], 'blocked')
            with patch.object(stack, 'session_exists', return_value=False), patch.object(stack, 'collect_modules', return_value={}):
                snap = tasks.rpc('stack_restart', dict(module='reloc', boot=stack.BOOT))
                self.assertTrue(snap['hasActiveTask'])
                self.assertFalse(snap['canOperate'])
                self.assertIn('终端', snap['error'])
        self.assertFalse(stack.trip_lock_busy())

    def test_command_holds_trip_lease_until_exit(self):
        rid = 'c' * 32
        probe = "import subprocess,sys; sys.exit(subprocess.call(['flock','-n','-E','75',sys.argv[1],'true']) != 75)"
        with stack.locked():
            stack.save_job(dict(id=rid, boot=stack.BOOT, action='up', state='running', target='test', logs=[],
                                cmd=[sys.executable, '-c', probe, str(stack.TRIP_LOCK)]))
        self.assertEqual(stack.run_job(rid), 0)
        self.assertFalse(stack.trip_lock_busy())

    def test_mock_or_unknown_transport_never_matches_flight_profile(self):
        for task, profile in stack.ATTACH_PROFILE.items():
            mods = _fake_running_modules(profile)
            for mock in (True, None):
                if mock is True:
                    mods['winch']['meta']['mock'] = True
                else:
                    del mods['winch']['meta']['mock']
                with self.subTest(task=task, mock=mock):
                    self.assertNotIn(profile, stack.evaluate_profiles(mods)[1])
                    with self.assertRaisesRegex(ValueError, 'mock'):
                        stack.verify_base_for_task(task, mods)

    def test_handfly_requires_fresh_operating_fixed_tcp_winch(self):
        task = {'id': 'handfly_winch'}
        progress = tasks.Progress(attach_base=True, skip_prewind=True)
        progress.handfly_ready = True
        flight = tasks.FlightStatus.__new__(tasks.FlightStatus)
        stamp = Mock(is_zero=lambda: False)
        now = Mock(); now.__sub__ = Mock(return_value=NS(to_sec=lambda: .1))
        flight.ros_time = lambda: now
        flight.lock = Lock()
        h = NS(stamp=stamp, frame_id='drone_odom')
        t = time.monotonic()
        winch = NS(header=h, _connection_header={'anchor_mode': 'fixed'}, transport='tcp', enabled=True,
                   input_valid=True, command_valid=True, mode='LOW', communication_error='',
                   last_send_time=NS(to_sec=lambda: 1.), last_sent_duty=0.)
        flight.latest = dict(fcu=(t, NS(header=h, connected=True, mode='POSCTL', armed=False)),
                             ext=(t, NS(header=h, landed_state=1)),
                             fastlio=(t, NS(header=h, child_frame_id='drone_base')), winch=(t, winch))
        def stage():
            return progress.stage(task, flight.snapshot(task), False)
        self.assertEqual(stage()[0], 'wait_pilot')
        self.assertIn('已跳过预收', stage()[1])
        for key, bad in (('transport', 'mock'), ('enabled', False), ('communication_error', 'broken'),
                         ('_connection_header', {'anchor_mode': 'car'}), ('mode', 'FAULT')):
            with self.subTest(key=key), patch.object(winch, key, bad):
                self.assertEqual(stage()[0], 'preparing')
        flight.latest['winch'] = (t - 1., winch)
        self.assertEqual(stage()[0], 'preparing')

    def test_per_trip_configure_and_requested_signal_stop(self):
        p = tasks.Progress(attach_base=True)
        health = dict(gateway=dict(run_seq=1, vertical_test_height=.7, vertical_test_land_vel=.1))
        def check():
            return p.build_checks('tether_test2', health)['configureRun']
        self.assertEqual(check()['state'], 'pending')
        p.collect(['[ OK ] 网关地面装参与回读通过（run_seq=2, height=0.85m, land_vel=0.14m/s）'])
        self.assertEqual((check()['state'], check()['runSeq'], check()['height']), ('ok', 2, .85))
        task = {'id': 'handfly_winch'}
        self.assertTrue(p.stopped_cleanly(task, True, -signal.SIGTERM, attach_base=True))
        self.assertFalse(p.stopped_cleanly(task, False, -signal.SIGTERM, attach_base=True))
        self.assertFalse(p.stopped_cleanly(task, True, -signal.SIGKILL, attach_base=True))

    def test_previous_trip_parking_or_ground_precheck_cannot_confirm_this_trip(self):
        progress = tasks.Progress(attach_base=True)
        progress.collect(["M65 电机锁已关闭，直达路径及净空通过"])
        old = dict(car_motion=dict(state="STOPPED", stop_confirmed=True, allow_landing=True))
        self.assertEqual(progress.build_checks("tether_test2", old)["carStop"]["state"], "pending")
        progress.collect(["已发 /navi_stop，已复核停车"])
        self.assertEqual(progress.build_checks("tether_test2", old)["carStop"]["state"], "warn")
        progress.collect([tasks.CAR_LANDING_OK])
        self.assertEqual(progress.build_checks("tether_test2")["carStop"]["state"], "ok")
        progress.collect(["停车未确认，请现场急停并复核"])
        self.assertEqual(progress.build_checks("tether_test2")["carStop"]["state"], "bad")
        progress.collect(["已发 /navi_stop，已复核停车"])
        self.assertEqual(progress.build_checks("tether_test2")["carStop"]["state"], "warn")

    def test_flight_dispatch_requires_matching_map_and_live_health(self):
        mods = _fake_running_modules("tether_test2_base")
        path = tasks.MAPS / vertical_profile.MAP
        self.assertEqual(stack.verify_base_for_task("tether_test2", mods, map_dir=path), "tether_test2_base")
        for mod in stack.MAP_MODULES:
            mods[mod]["meta"]["map_dir"] = str(path.with_name("other-map"))
        with self.assertRaisesRegex(ValueError, "地图"):
            stack.verify_base_for_task("tether_test2", mods, map_dir=path)

        manager = StackManager("mock", [], Event())
        with patch.object(stack.stack_ctl, "collect_status", return_value=mods):
            manager.board = tasks.rpc("stack_status", {})
        manager.online, manager.board_at = True, time.monotonic()
        snap = manager.snapshot()
        self.assertEqual(snap["profileStates"]["tether_test2_base"]["mapId"], "other-map")
        self.assertEqual(snap["profileStates"]["tether_test2_base"]["state"], "waiting")
        self.assertNotIn("tether_test2_base", snap["readyProfiles"])

    def test_delayed_submit_cannot_reopen_unconfirmed_trip(self):
        body = dict(self.body, boot=tasks.BOOT, remaining=30)
        receipt = tasks.rpc("resolve_attach", dict(id=body["id"], boot=tasks.BOOT))["request"]
        self.assertEqual(receipt["state"], "failed")
        with patch.object(tasks, "tmux") as tm:
            self.assertEqual(tasks.rpc("submit", body)["request"], receipt)
            tm.assert_not_called()

    def test_stack_poll_cannot_overwrite_new_operation_receipt(self):
        manager = StackManager("mock", [], Event())
        manager.online = True
        manager.board_at = manager.watched_at = time.monotonic()
        manager.board = dict(boot="boot", canOperate=True)
        poll_started, resume = Event(), Event()
        fresh = dict(boot="boot", canOperate=False, job=dict(state="running"))

        def remote(verb, _body):
            if verb == "stack_status":
                poll_started.set()
                self.assertTrue(resume.wait(3))
                return dict(boot="boot", canOperate=True, job=None)
            return fresh

        with patch.object(manager, "remote", side_effect=remote):
            poll = Thread(target=manager.tick)
            change = Thread(target=manager.restart, args=(dict(module="reloc"),))
            poll.start()
            try:
                self.assertTrue(poll_started.wait(3))
                change.start()
            finally:
                resume.set()
                poll.join(3)
                if change.ident is not None:
                    change.join(3)
            self.assertIs(manager.board, fresh)
            self.assertFalse(manager.snapshot()["canOperate"])

    def test_no_car_bag_trip_finishes_after_drone_bag_closes(self):
        from task_dispatch import vertical_profile
        body = dict(self.body, taskId='tether_test2', confirmAuto=True, mapKey=self.data['maps'][vertical_profile.MAP]['key'],
                    vertical=dict(height=.7, distance=1., land_vel=.1), boot=tasks.BOOT, remaining=30)
        mods = _fake_running_modules('tether_test2_base')
        mods['recorder']['meta']['car_bag'] = False
        with patch.object(tasks, 'catalog', return_value=self.data), patch.object(stack, 'collect_modules', return_value=mods), \
                patch.object(tasks, 'tmux') as tm, patch.object(tasks, 'session_exists', side_effect=lambda: tm.called):
            tm.return_value.returncode = 0
            snap = tasks.rpc('submit', body)
            self.assertNotIn('error', snap)
            trip = snap['request']
            self.assertFalse(trip['expectCarBag'])
            out = Path(trip['outDir']); out.mkdir(parents=True)
            write_index_header(out / 'tether_test2_000001.bag')
            rec = tasks.rpc('status', {'id': trip['id']})['recent'][0]['checks']['recording']
            self.assertEqual((rec['state'], rec['carBag']), ('ok', ''))

    def test_attach_not_queued_offline_stale_or_after_lost_response(self):
        for delivered in (False, True):
            d = Dispatch(self.data, self.root, 'mock', [], Event())
            sm = StackManager('mock', [], Event())
            sm.board = dict(boot='test', profiles=stack.profile_catalog(), profileStates={},
                            readyProfiles=['handfly_winch_base'], modules=_fake_running_modules('handfly_winch_base'))
            sm.health_provider = lambda: {name: dict(ok=True) for name in ('fusion', 'recorder', 'winch')}
            with patch.object(d, 'remote') as remote:
                for online, age in ((False, 0), (True, 30)):
                    sm.online, sm.board_at = online, time.monotonic() - age
                    self.assertEqual(sm.snapshot()['readyProfiles'], [])
                    with self.assertRaises(TaskConflict):
                        d.submit(self.body, stack_snapshot=sm.snapshot)
                    self.assertIsNone(d.request)
                    remote.assert_not_called()
                sm.board_at = time.monotonic()
                receipt = dict(id=self.body['id'], state='waiting_fcu' if delivered else 'failed',
                               message='received' if delivered else 'closed')
                remote.side_effect = [TimeoutError(), dict(boot='test', request=receipt)]
                d.submit(self.body, stack_snapshot=sm.snapshot)
                self.assertEqual(d.request['state'], 'unconfirmed')
                d.tick()
                self.assertEqual(d.request['state'], 'delivered' if delivered else 'failed')
                self.assertEqual([c.args[0] for c in remote.call_args_list], ['submit', 'resolve_attach'])

    def test_desktop_offline_import_without_procfs(self):
        code = '''
from pathlib import Path
from unittest.mock import patch
import sys
orig = Path.read_text
def no_proc(path, *a, **kw):
    if str(path).startswith('/proc/'):
        raise FileNotFoundError(path)
    return orig(path, *a, **kw)
with patch.object(Path, 'read_text', no_proc):
    from desktop import offline_snapshot
    assert 'board_stack' not in sys.modules
    assert set(offline_snapshot()['profiles']) == {'car', 'fixed'}
    assert not offline_snapshot()['canOperate']
'''
        subprocess.run([sys.executable, '-B', '-c', code], cwd=tasks.ROOT, check=True)


if __name__ == '__main__':
    unittest.main()
