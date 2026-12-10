"""Contract between the indoor preset, desktop queue, board receipt and CLI."""
import json
from contextlib import ExitStack
from pathlib import Path
import subprocess
import sys
import tempfile
from threading import Event
import unittest
from unittest.mock import Mock, patch

import yaml
import board_tasks
from task_dispatch import Dispatch, TaskConflict, catalog, task_for, vertical_profile


class VerticalDispatchTest(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.cache = Path(self.temp.name)
        for name, path in (("STATE", "stack"), ("TRIP_LOCK", "trip.lock")):
            guard = patch.object(board_tasks.board_stack, name, self.cache / path)
            guard.start()
            self.addCleanup(guard.stop)
        self.data = catalog(board_tasks.ROOT)
        version = self.data['maps'][vertical_profile.MAP]
        self.key = version['key']
        self.task = task_for(self.data, vertical_profile.TASK, self.key)
        display = self.cache / 'display'
        display.mkdir()
        (display / (self.key + '.json')).write_text(json.dumps(version))
        (display / (self.key + '.bin')).touch()
        self.queue = Dispatch(self.data, self.cache, 'mock', [], Event())
        self.body = dict(id='a'*32, taskId=vertical_profile.TASK, mapKey=self.key, confirmAuto=True,
                         vertical=dict(height=.73, hover=4.5, delay=2.25, land_vel=.15))

    def test_repeat_flight_offboard_wait_is_visible_and_cancellable(self):
        health = dict(connected=True, ground=True, armed=False, mode='OFFBOARD', landed=1)
        rid = self.body['id']
        with ExitStack() as stack:
            stack.enter_context(patch.dict(sys.modules, rospy=Mock()))
            stack.enter_context(patch.object(board_tasks, 'STATE', self.cache / 'board'))
            stack.enter_context(patch.object(board_tasks, 'catalog', return_value=self.data))
            tmux = stack.enter_context(patch.object(board_tasks, 'tmux'))
            tmux.return_value.returncode = 0
            stack.enter_context(patch.object(board_tasks, 'session_exists', side_effect=lambda: tmux.called))
            stack.enter_context(patch.object(self.queue, 'remote', board_tasks.rpc))
            flight = stack.enter_context(patch.object(board_tasks, 'FlightStatus')).return_value
            flight.snapshot.return_value = health
            spawn = stack.enter_context(patch.object(board_tasks.subprocess, 'Popen'))
            self.queue.submit(self.body)
            self.queue.tick()

            def cancel_while_waiting(_):
                self.queue.tick()
                active = self.queue.snapshot()['board']['active']
                self.assertEqual(active['mode'], 'OFFBOARD')
                self.assertIn('POSCTL', active['message'])
                self.assertTrue(active['canCancel'])
                self.queue.control(dict(id=rid), 'cancel')
                self.queue.tick()

            stack.enter_context(patch.object(board_tasks.time, 'sleep', side_effect=cancel_while_waiting))
            board_tasks.supervise(rid)
            snap = self.queue.snapshot()
            self.assertIsNone(snap['board']['active'])
            self.assertEqual(snap['request']['state'], 'cancelled')
            self.assertEqual(snap['logs'][-1]['text'], '已取消待启动任务')
            spawn.assert_not_called()
            self.queue.submit(dict(self.body, id='b'*32))

    def test_round_trip_and_replay(self):
        with patch.object(board_tasks, 'STATE', self.cache / 'board'), \
                patch.object(board_tasks, 'catalog', return_value=self.data), \
                patch.object(board_tasks, 'session_exists', return_value=False), \
                patch.object(board_tasks, 'tmux') as tmux, patch.object(self.queue, 'remote', board_tasks.rpc):
            tmux.return_value.returncode = 0
            self.queue.submit(self.body)
            self.queue.tick()
            self.queue.submit(self.body)
            payload = dict(self.body, remaining=60, boot=board_tasks.BOOT)
            self.assertNotIn('error', board_tasks.rpc('submit', payload))
            tmux.assert_called_once()
            changed = dict(self.body, vertical=dict(self.body['vertical'], land_vel=.20))
            with self.assertRaises(TaskConflict):
                self.queue.submit(changed)
            self.assertIn('error', board_tasks.rpc('submit', dict(payload, vertical=changed['vertical'])))
            record = board_tasks.get_record(self.body['id'])
        command = board_tasks.script_command(self.task, vertical=record['vertical'])
        self.assertEqual(command[1:], ['--height', '0.73', '--hover', '4.5', '--delay', '2.25', '--land-vel', '0.15'])
        dry = subprocess.check_output(command + ['--dry-run'], text=True)
        for value in ('0.73 m', '4.5 s', '2.25 s', '0.15 m/s'):
            self.assertIn(value, dry)
        resolved = self.cache / 'navigation.resolved.yaml'
        cfg = board_tasks.SCRIPTS / 'nav_test/indoor_fly_nav.yaml'
        subprocess.run(['bash', '-c', 'source "$1"; shift; nt_write_nav_config "$@"', 'test',
                        str(cfg.with_name('common.sh')), str(cfg), str(Path.home()/'test_data/mapping'/vertical_profile.MAP),
                        '0', str(resolved), self.task['id'], command[2], *command[-2:]], check=True, capture_output=True)
        settings = yaml.safe_load(resolved.read_text())['config']
        self.assertEqual(settings['takeoff_height'], record['vertical']['height'])
        self.assertIs(settings['vertical_test_guard'], True)
        self.assertEqual(settings['vertical_test_land_vel'], record['vertical']['land_vel'])

    def test_legacy_request_and_persisted_board_receipt(self):
        legacy = dict(height=.5, hover=3., delay=3.)
        self.queue.submit(dict(self.body, vertical=legacy))
        current = dict(legacy, land_vel=.10)
        self.queue.submit(dict(self.body, vertical=current))
        self.assertEqual(self.queue.request['vertical'], current)
        self.assertEqual(board_tasks.script_command(self.task, vertical=legacy)[-2:], ['--land-vel', '0.1'])
        with patch.object(board_tasks, 'STATE', self.cache / 'board'), \
                patch.object(board_tasks, 'catalog', return_value=self.data), patch.object(board_tasks, 'tmux') as tmux:
            with board_tasks.locked():
                board_tasks.save(dict(self.body, vertical=legacy, state='done', boot=board_tasks.BOOT))
            payload = dict(self.body, vertical=current, remaining=60, boot=board_tasks.BOOT)
            self.assertNotIn('error', board_tasks.rpc('submit', payload))
            self.assertIn('error', board_tasks.rpc('submit', dict(payload, vertical=dict(legacy, land_vel=.2))))
            tmux.assert_not_called()

    def test_fixed_tether_preset_round_trip_and_replay(self):
        task = task_for(self.data, vertical_profile.TETHER_TASK, self.key)
        self.assertEqual(task['label'], '系流test1')
        specs = task['verticalParameters']
        self.assertEqual({k: v['default'] for k, v in specs.items()}, dict(height=.7, land_vel=.1))
        body = dict(self.body, taskId=task['id'], vertical=dict(height=.7, land_vel=.15))
        for change in (dict(vertical={}), dict(vertical=dict(height=.7, land_vel=.21)),
                       dict(vertical=dict(body['vertical'], delay=3)), dict(confirmAuto=False), dict(mapKey='outdoor')):
            with self.subTest(change=change), self.assertRaises(ValueError):
                self.queue.submit(dict(body, **change))
        with patch.object(board_tasks, 'STATE', self.cache / 'board'), \
                patch.object(board_tasks, 'catalog', return_value=self.data), \
                patch.object(board_tasks, 'session_exists', return_value=False), \
                patch.object(board_tasks, 'tmux') as tmux, patch.object(self.queue, 'remote', board_tasks.rpc):
            tmux.return_value.returncode = 0
            self.queue.submit(body)
            self.queue.tick()
            self.queue.submit(dict(body))
            payload = dict(body, remaining=60, boot=board_tasks.BOOT)
            self.assertNotIn('error', board_tasks.rpc('submit', payload))
            self.assertIn('error', board_tasks.rpc('submit', dict(payload, vertical=dict(body['vertical'], height=.8))))
            tmux.assert_called_once()
            record = board_tasks.get_record(body['id'])
        command = board_tasks.script_command(task, vertical=record['vertical'])
        self.assertEqual(command[1:], ['--tether-fixed', '--height', '0.7', '--land-vel', '0.15'])
        dry = subprocess.check_output(command + ['--dry-run'], text=True)
        for value in ('0.7 m', '0.15 m/s', '固定锚点', '预收'):
            self.assertIn(value, dry)
        progress = board_tasks.Progress()
        health = dict(ready=True, ground=True, mode='POSCTL', armed=False)
        progress.collect(['test_indoor_takeoff_land 阶段：WAIT_ARM'])
        self.assertEqual(progress.stage(task, health, False, body['vertical'])[0], 'preparing')
        progress.collect(['固定锚点绞盘已就绪。起飞点预检通过。通道 6 开录包'])
        self.assertEqual(progress.stage(task, health, False, body['vertical'])[0], 'wait_arm')
        progress.collect(['test_indoor_takeoff_land 阶段：HOVER'])
        self.assertIn('3 s', progress.stage(task, health, True, body['vertical'])[1])
        progress.collect(['原地起降中止：固定锚点绞盘状态断流'])
        self.assertIn('绞盘状态断流', progress.stage(task, health, True, body['vertical'])[1])

    def test_follow_dispatch_to_its_board_entry(self):
        task = task_for(self.data, vertical_profile.TETHER_FOLLOW, self.key)
        legacy = dict(height=.85, land_vel=.12)
        self.assertEqual(vertical_profile.validate_web(task['id'], legacy), dict(legacy, distance=1.))
        body = dict(self.body, taskId=task['id'], vertical=dict(legacy, distance=1.4))
        for distance in (None, False, '1', -.3, 0, .19, float('nan'), float('inf')):
            with self.subTest(distance=distance), self.assertRaises(ValueError):
                self.queue.submit(dict(body, vertical=dict(legacy, distance=distance)))
        self.queue.submit(body)
        command = board_tasks.script_command(task, vertical=self.queue.request['vertical'])
        self.assertEqual(Path(command[0]).name, 'nav_tether_test2.sh')
        self.assertEqual(command[1:], ['--height', '0.85', '--distance', '1.4', '--land-vel', '0.12'])
        dry = subprocess.check_output(command + ['--dry-run'], text=True)
        for text in ('移动锚点', '0.85 m', '先飞 1.4 m', '跟进 1.4 m', '3 s', '0.12 m/s'):
            self.assertIn(text, dry)
        car = subprocess.check_output(command + ['--car-only', '--dry-run'], text=True)
        self.assertIn('前进 1.4 m', car)
        progress = board_tasks.Progress()
        progress.collect(['系流test2 中止：小车断线', '停车未确认，请现场急停并复核'])
        state, message = progress.stage(task, dict(ready=True, ground=False, armed=True, mode='OFFBOARD'),
                                        True, body['vertical'])
        self.assertEqual(state, 'action_done')
        self.assertIn('停车未确认', message)

    def test_tether_preflight_failure_survives_cleanup(self):
        for prefix, reason in (('', '绞盘 127.0.0.1:8080 连接失败（timed out）。'),
                               ('', 'M65 通信或反馈中断，停车未确认：小车栅格地图无效'),
                               ('系流test2 中止：', 'M65 反馈校验失败：小车 /map 尺寸与栅格数据不符')):
            with self.subTest(reason=reason):
                progress = board_tasks.Progress()
                progress.collect(['[FAIL] fusion.sh 或首帧探针已退出，最后几行：',
                                  '[FAIL] ' + prefix + reason, '收尾', '全部记录：test'])
                self.assertEqual(progress.vertical_error, reason)

    def test_invalid_options_never_queue(self):
        values = self.body['vertical']
        for bad in ({}, None, dict(values, height=.29), dict(values, hover=31), dict(values, delay=.5),
                    dict(values, height=True), dict(values, height=float('nan')), dict(values, other=1),
                    *(dict(values, land_vel=v) for v in (.09, .21, None, True, '0.15', float('nan')))):
            with self.subTest(bad=bad), self.assertRaises(ValueError):
                self.queue.submit(dict(self.body, vertical=bad))
        for change in (dict(taskId='test_indoor6'), dict(mapKey='outdoor'), dict(confirmAuto=False)):
            with self.subTest(change=change), self.assertRaises(ValueError):
                self.queue.submit(dict(self.body, **change))
        self.assertIsNone(self.queue.request)
