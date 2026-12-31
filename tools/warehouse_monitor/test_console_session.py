"""Exercise the real board state machine without starting ROS or touching devices."""
import json
from pathlib import Path
from tempfile import TemporaryDirectory
from threading import Event
import time
import unittest
from unittest.mock import Mock, patch
import uuid

import console_session as cs
from console_dispatch import Dispatch, TaskConflict
from console_protocol import PROTOCOL, TASKS, catalog, validate
from scan_records import run_detail, run_ids


class Simulator:
    def __init__(self):
        self.ugv_state = 'IDLE'
        self.ugv_pose = [1., 1., 0.]
        self.landed = self.still = self.closed = self.written = True
        self.mode, self.duty = 'LOW', 0
        self.starts, self.releases, self.executions = [], [], []
        self.current = None

    def ground(self, after=0):
        return self.landed

    def parked(self):
        return self.still

    def idle_recorder(self):
        return self.closed

    def arm_ready(self):
        return self.landed and self.still

    def ready(self, task=None):
        if not self.landed or not self.still or not self.closed:
            raise ValueError('waiting')

    def prepare(self, task, folder):
        assert not self.current
        self.current = task['id']
        self.starts.append((task['id'], folder))

    def winch(self):
        return ('LOW' if self.mode == 'AUTO' else self.mode), self.duty, 1.

    def stop_motion(self):
        self.stopped = True

    def execute(self, task, folder, *, request_id=None):
        self.executions.append(task['id'])
        if not task['automatic']:
            return None
        process = Mock()
        process.poll.return_value = None
        return process

    def evidence(self, folder, task):
        return {'paired':False,'state':'pending'}

    def switch(self, mode):
        self.mode, self.duty = mode, 0
        return time.monotonic()

    def hold(self, duty):
        self.duty = duty

    def confirmed(self, value, after):
        return self.mode == value and self.written

    def release(self):
        assert self.landed and self.still and self.closed and self.mode == 'OFF'
        self.releases.append(self.current)
        self.current = None


class SessionTests(unittest.TestCase):
    def setUp(self):
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        paths = patch.multiple(cs, STATE=self.root, TRIPS=self.root/'nav_test')
        paths.start()
        self.addCleanup(paths.stop)
        self.sim = Simulator()
        self.app = cs.Session(self.sim, 'ugv', 'f'*32)
        self.app.tick()

    def body(self, task):
        item = next(t for t in self.app.data['tasks'] if t['id'] == task)
        return dict(protocol=PROTOCOL, session=self.app.session, id=uuid.uuid4().hex,
                    taskId=task, mapKey=item['mapKey'], revision=item['revision'], confirmed=True)

    def dispatch(self, task):
        body = self.body(task)
        app = self.app
        app.command('prepare',body)
        app.command('prepare',body)
        app.tick()
        self.assertEqual(app.active['state'],'prepared')
        self.assertIsNone(app.child)
        app.command('submit',body)
        with self.assertRaises(ValueError):
            app.command('submit',body)
        app.tick()
        self.assertEqual(app.active['state'],'running')
        return body

    def test_four_station_session(self):
        with patch.dict(cs.os.environ, ORANGE_SITE='mn_four'):
            self.app = app = cs.Session(self.sim, 'ugv', 'f'*32)
            app.tick()
            self.assertFalse(app.status()['driveAllowed'])
            self.assertEqual(app.data['site']['taskIds'], ['uav_mn_four', 'uav_mn_four_28', 'uav_mn_four_20', 'uav_mn_roundtrip', 'uav_mn_four_40'])
            self.dispatch('uav_mn_four')
            self.assertEqual(self.sim.mode, 'OFF')
            self.assertEqual(app.task['rows'], [1.33, 2.09])
            self.assertTrue(app.task['recordBeforeHome'] and app.task['returnBeforeArm'])
            self.assertEqual(len(app.task['points']), 8)
            self.assertFalse(app.task['dllObserver'])
            self.assertEqual(app.flight['track']['labels'], ['点 1','S29','S28','S27','S26'])
            saved = json.loads((app.folder / 'flight_uav_mn_four.json').read_text())
            self.assertEqual(saved['thresholds'], cs.threshold_snapshot())
            self.assertEqual(saved['thresholds']['sha256'], saved['thresholds_sha256'])
            self.assertEqual(saved['task_title'], app.task['title'])
            self.assertFalse(saved['level_ev'])
            self.assertNotIn('pace', saved)  # 不改变原标准档任务的派发和接回协议。
            self.assertEqual(saved['inspection_profile'], dict(
                mode='standard', uav_level=0, ugv_level=0, velocity_only=False, uav_scale=1.,
                ugv_scale=1., uav_acc_scale=1., ugv_acc_scale=1., car_profile='standard'))
            self.sim.landed = self.sim.still = False
            self.sim.mode = 'AUTO'
            self.sim.takeover_status = lambda: '无人机 HOVER · 绞盘 AUTO'
            (app.folder/'progress.jsonl').write_text('{"phase":"OBSTACLE","message":"遇障"}\n')
            app.child.poll.return_value = 1
            app.tick()
            self.assertEqual(self.sim.mode, 'AUTO')
            self.assertIn('等待飞手接管', app.active['message'])

    def test_ground_grid_and_air_walls_both_recorded(self):
        with patch.dict(cs.os.environ, ORANGE_SITE='mn_four'):
            app = cs.Session(self.sim, 'ugv', 'f'*32)
            app.tick()
            task = next(t for t in app.data['tasks'] if t['id'] == 'uav_mn_four')
            track = task['ugvTrack']
            track['planning'] = dict(map_backend='incremental', virtual_walls=dict(sha256='a'*64),
                                     ground_grid_sha256=track['grid']['sha256'])
            track['terminal_release'] = 'D05S2C3TV'
            app.prepare(task, uuid.uuid4().hex)
        saved = json.loads((app.folder / 'flight_uav_mn_four.json').read_text())['track']
        self.assertEqual(saved['virtual_walls_sha256'], 'a'*64)
        self.assertEqual(saved['grid_sha256'], track['grid']['sha256'])
        self.assertEqual(saved['planning']['map_backend'], 'incremental')
        self.assertEqual(saved['terminal_release'], 'D05S2C3TV')

    def test_missing_optional_snapshot_does_not_block_dispatch(self):
        with patch.dict(cs.os.environ, ORANGE_SITE='mn_four'):
            self.app = cs.Session(self.sim, 'ugv', 'f'*32)
            self.app.tick()
            with patch.object(cs, 'threshold_snapshot', side_effect=RuntimeError('private')), \
                    patch.object(cs, 'inspection_profile', return_value={'bad': float('nan')}):
                self.dispatch('uav_mn_four')
        saved = json.loads((self.app.folder / 'flight_uav_mn_four.json').read_text())
        self.assertEqual(saved['thresholds_sha256'], cs.DIGEST)
        self.assertNotIn('thresholds', saved)
        self.assertNotIn('inspection_profile', saved)
        self.assertEqual(len(saved['parameter_notes']), 2)
        self.assertNotIn('private', str(saved['parameter_notes']))

    def test_inspection_profiles_record_separate_speed_and_acceleration(self):
        from tools.uav.mn_pace import Pace
        for velocity_only in (True, False):
            pace = Pace('fast', 2, 4, velocity_only)
            row = cs.inspection_profile(pace, {})
            self.assertEqual((row['uav_scale'], row['ugv_scale']), (1.5, 2.))
            self.assertEqual((row['uav_acc_scale'], row['ugv_acc_scale']),
                             (1., 1.) if velocity_only else (1.5, 2.))
            self.assertEqual(row['car_profile'], 'v4' if velocity_only else 'c4')
        row = cs.inspection_profile(Pace(), {'home_profile': 'd06'})
        self.assertEqual((row['car_profile'], row['ugv_scale']), ('d06', 1.))

    def test_ground_roundtrip(self):
        with patch.dict(cs.os.environ, ORANGE_SITE='mn_four'):
            self.app = app = cs.Session(self.sim, 'ugv', 'f'*32)
            app.tick()
            task = next(t for t in app.data['tasks'] if t.get('groundOnly'))
            self.assertFalse(task['dllObserver'])
            self.assertFalse(task.get('prewind'))
            self.assertNotIn('height',task)
            self.assertEqual(task['points'][0],task['points'][-1])
            self.assertAlmostEqual(task['ugvTrack']['length_m'],55.5236,places=3)
            self.sim.mode = 'AUTO'
            self.sim.written = False
            body = self.body(task['id'])
            app.command('prepare',body)
            app.tick()
            self.assertEqual(self.sim.mode, 'OFF')
            self.assertEqual(app.active['state'],'preparing')
            self.sim.written = True
            app.tick()
            self.sim.mode = 'AUTO'
            with self.assertRaisesRegex(ValueError,'OFF'):
                app.command('submit',body)
            self.assertEqual(self.sim.executions,[])
            self.sim.mode = 'OFF'
            app.command('submit',body)
            app.tick()
            self.assertEqual(self.sim.executions,[task['id']])
            self.assertEqual(self.sim.mode,'OFF')
            self.assertFalse(app.status()['armPrompt'])
            self.assertEqual(app.flight['track']['sample_s'],5.)
            self.sim.closed = False
            app.child.poll.return_value = 0
            app.tick()
            app.tick()
            self.assertIn('关包',app.active['message'])
            self.sim.closed = True
            app.tick()
            self.assertIsNone(app.active)
            self.assertEqual(self.sim.mode,'OFF')

    def test_ground_grid_isolation(self):
        from map_manager.validator import read
        normal = catalog(site_id='mn_four')
        def missing(path):
            if path.name == 'roundtrip_grid.json':
                raise FileNotFoundError(2,'missing',str(path))
            return read(path)
        with patch('map_manager.roof.read',side_effect=missing):
            current = catalog(site_id='mn_four')
        self.assertEqual(normal['tasks'][:3],current['tasks'][:3])
        self.assertEqual(normal['site']['revision'],current['site']['revision'])
        self.assertTrue(current['tasks'][3]['blocked'])
        self.assertTrue(current['tasks'][4]['blocked'])
        self.assertEqual(current['tasks'][4]['stops'][-1]['name'], 'R10-02')

    def test_40_policy_is_bound_to_route(self):
        from map_manager.validator import read
        def wrong_policy(path):
            data = read(path)
            if path.name == 'four_40.yaml':
                data['planning']['press_policy'] = 'standard'
            return data
        with patch.dict(cs.os.environ, ORANGE_SITE='mn_four'):
            self.app = cs.Session(self.sim, 'ugv', 'f'*32)
            request = self.body('uav_mn_four_40')
            with patch('map_manager.four_stations.read', side_effect=wrong_policy):
                data = catalog(site_id='mn_four')
            for verb in ['prepare','submit']:
                with self.assertRaisesRegex(ValueError,'仅供预览'):
                    validate(data,verb,request)
            self.assertEqual(self.app.data['tasks'][:4],data['tasks'][:4])

    def test_ten_station_session_and_grid_isolation(self):
        with patch.dict(cs.os.environ, ORANGE_SITE='mn_four'):
            self.app = app = cs.Session(self.sim, 'ugv', 'f'*32)
            app.tick()
            low,high,ten = app.data['tasks'][:3]
            self.assertEqual([len(t['points']) for t in (low,high,ten)],[8,28,20])
            self.assertEqual(ten['stops'][-1]['name'],'R20-02')
            self.assertFalse(ten['dllObserver'])
            self.assertEqual(ten['rows'],[1.33,2.09])
            self.assertEqual(len({t['routeRevision'] for t in (low,high,ten)}),3)
            from map_manager.validator import read
            def missing(path):
                if path.name == 'four_20_grid.json':
                    raise FileNotFoundError(2,'missing',str(path))
                return read(path)
            with patch('map_manager.roof.read', side_effect=missing):
                degraded = catalog(site_id='mn_four')
                self.assertEqual(degraded['site']['revision'],app.data['site']['revision'])
                self.assertEqual(degraded['tasks'][:2],[low,high])
                unavailable = degraded['tasks'][2]
                self.assertEqual(unavailable['points'],ten['points'])
                self.assertIsNone(unavailable['ugvTrack']['grid'])
                for verb in ('prepare','submit'):
                    with self.assertRaisesRegex(ValueError,'仅供预览'):
                        validate(degraded,verb,self.body(ten['id']))
                validate(degraded,'prepare',self.body(low['id']))
                validate(degraded,'prepare',self.body(high['id']))
            self.dispatch(ten['id'])
            self.assertEqual(app.active['bagPrefix'],ten['id'])
            self.assertEqual(app.flight['track']['planning']['prior_grid'],'prior_grid_20.bin')
            self.assertEqual(app.flight['track']['labels'][-1],'S20')
            self.assertEqual(len(app.flight['track']['stations']),10)

    def test_28_task_and_pilot_takeover(self):
        with patch.dict(cs.os.environ, ORANGE_SITE='mn_four'):
            self.app = app = cs.Session(self.sim,'ugv','f'*32)
            app.tick()
            low, high = app.data['tasks'][:2]
            self.assertEqual((low['id'],high['id']),('uav_mn_four','uav_mn_four_28'))
            self.assertNotEqual(low['routeRevision'], high['routeRevision'])
            self.assertEqual([s['seconds'] for s in high['stops']], [1.]*28)
            self.assertFalse(high['dllObserver'])
            self.assertTrue(high['recordBeforeHome'] and high['returnBeforeArm'])
            self.dispatch(high['id'])
            self.assertEqual(self.sim.mode,'OFF')
            self.assertEqual(app.active['bagPrefix'],high['id'])
            self.assertEqual(app.flight['track']['planning']['prior_grid'],'prior_grid_28.bin')
            self.sim.landed = self.sim.still = False
            self.sim.mode = 'AUTO'
            app.child.poll.return_value = cs.PILOT_TAKEOVER_EXIT
            app.tick()
            self.assertIn('飞手接管',app.active['message'])
            self.assertEqual(self.sim.mode,'AUTO')
            self.sim.landed = True
            app.tick()
            self.assertEqual(self.sim.mode,'OFF')
            self.assertIsNotNone(app.active)
            self.sim.still=True
            app.tick()
            self.assertIsNone(app.active)
            self.assertEqual(app.flight['end'],'ABORTED')

    def test_dead_photo_worker_aborts_preparation_without_waiting_for_deadline(self):
        from tools.uav.mn_pace import TIMED
        with patch.dict(cs.os.environ, ORANGE_SITE='mn_four'):
            self.app = app = cs.Session(self.sim, 'ugv', 'f'*32)
            app.tick()
            app.command('prepare', self.body('uav_mn_four'))
            app.pace = TIMED
            app.active['capturePhotos'] = True
            app.photos = photos = Mock()
            photos.progress.return_value = dict(error='照片写盘进程退出')
            photos.finish.return_value = dict(error='照片写盘进程退出')
            self.assertLess(time.monotonic(), app.deadline)
            app.tick()
            self.assertEqual(app.active['state'], 'finishing')
            self.assertIn('禁止发车', app.finishing[1])
            self.assertFalse(self.sim.executions)
            photos.stop_capture.assert_called_once()
            self.sim.closed = False
            app.tick()
            app.tick()
            self.assertEqual(self.sim.mode, 'OFF')
            photos.finish.assert_not_called()
            self.sim.closed = True
            app.tick()
            self.assertEqual(app.flight['end'], 'ABORTED')
            self.assertFalse(self.sim.executions)

    def test_dead_photo_worker_in_flight_only_updates_progress(self):
        from tools.uav.mn_pace import TIMED
        with patch.dict(cs.os.environ, ORANGE_SITE='mn_four'):
            self.app = app = cs.Session(self.sim, 'ugv', 'f'*32)
            app.tick()
            self.dispatch('uav_mn_four')
            app.pace = TIMED
            app.active['capturePhotos'] = True
            app.photos = photos = Mock()
            photos.progress.return_value = dict(error='照片写盘进程退出')
            self.sim.landed = False
            self.sim.mode = 'AUTO'
            app.tick()
            self.assertEqual(app.active['state'], 'running')
            self.assertEqual(app.active['photoProgress']['error'], '照片写盘进程退出')
            self.assertIsNone(app.finishing)
            self.assertEqual(self.sim.mode, 'AUTO')
            photos.stop_capture.assert_not_called()

    def test_photos_wait_for_ground_winch_and_recorder_after_takeover(self):
        with patch.dict(cs.os.environ, ORANGE_SITE='mn_four'):
            self.sim.photos = photos = Mock()
            self.app = app = cs.Session(self.sim,'ugv','f'*32)
            app.tick()
            self.dispatch('uav_mn_four_20')
            point = dict(phase='POINT', point='R29-02', index=1, message='到位')
            (app.folder/'progress.jsonl').write_text(json.dumps(point)+'\n')
            self.sim.landed = self.sim.closed = False
            self.sim.mode = 'AUTO'
            app.tick()
            photos.observe.assert_called_once_with(point)
            app.child.poll.return_value = cs.PILOT_TAKEOVER_EXIT
            app.tick()
            photos.stop_capture.assert_called_once()
            self.assertEqual(self.sim.mode, 'AUTO')
            self.sim.landed, self.sim.written = True, False
            app.tick()
            app.tick()
            self.assertEqual(self.sim.mode, 'OFF')
            self.sim.written = True
            app.tick()
            photos.finish.assert_not_called()
            self.sim.closed = True
            summary = dict(saved=1, total=20, missed=[], write_failed=[], not_reached=['R29-03'])
            photos.finish.side_effect = [None, summary]
            app.tick()
            self.assertFalse(self.sim.releases)
            self.assertIn('请勿断电', app.active['message'])
            app.tick()
            self.assertEqual(app.flight['photos'], summary)
            self.assertEqual(app.flight['end'], 'ABORTED')
            self.assertIn('已保存 1/20', app.flight['reason'])
            self.assertEqual(len(self.sim.releases), 1)

    def test_low_takeover_fault_never_restarts_auto(self):
        with patch.dict(cs.os.environ, ORANGE_SITE='mn_four'):
            self.app = app = cs.Session(self.sim,'ugv','f'*32)
            app.tick()
            self.dispatch('uav_mn_four')
            self.sim.landed = False
            self.sim.mode = 'AUTO'
            self.sim.duty = -1
            app.child.poll.return_value = cs.PILOT_TAKEOVER_EXIT
            app.tick()
            self.assertTrue(self.sim.stopped)
            self.assertIn('写出失败',app.active['message'])
            self.assertEqual(self.sim.mode,'AUTO')
            self.sim.mode, self.sim.duty = 'OFF', 0
            app.tick()
            self.assertEqual(self.sim.mode,'OFF')
            self.assertIn('已写零',app.active['message'])

    def test_short_follow_obstacle_preserves_auto_until_landed(self):
        with patch.dict(cs.os.environ, ORANGE_SITE='mn_follow'):
            self.app = app = cs.Session(self.sim, 'ugv', 'f'*32)
            app.tick()
            self.assertFalse(app.status()['driveAllowed'])
            self.dispatch('uav_mn_follow')
            self.assertEqual(self.sim.mode, 'OFF')  # 子进程将预紧一次
            self.sim.landed = self.sim.closed = self.sim.still = False
            self.sim.mode = 'AUTO'
            self.sim.takeover_status = lambda: '无人机 HOVER · 绞盘 AUTO'
            (app.folder/'progress.jsonl').write_text('{"phase":"OBSTACLE","message":"遇障"}\n')
            app.child.poll.return_value = 1
            app.tick()
            self.assertIn('等待飞手接管', app.active['message'])
            self.assertIn('AUTO', app.active['message'])
            self.assertEqual(self.sim.mode, 'AUTO')
            self.assertFalse(self.sim.releases)
            self.sim.landed = True
            app.tick()
            self.assertEqual(self.sim.mode, 'OFF')
            self.assertFalse(self.sim.releases)
            self.sim.still = self.sim.closed = True
            app.tick()
            self.assertIsNone(app.active)
            self.assertEqual(app.recent[0]['state'],'failed')
            self.assertTrue(app.recent[0]['obstacle'])

    def test_follow_terminal_starts_only_base_after_confirmation(self):
        import mn_follow as entry
        data = catalog(site_id='mn_follow')
        site = data['site']
        site['cacheOk'] = True
        stack = dict(protocol=PROTOCOL, online=True, state='stopped', canOperate=True,
                     session='a'*32, actualMap=dict(mapId=site['ugvMapId'],floorId=site['floorId'],generation=1))
        posts = []
        def server(path, body=None):
            if body is None:
                return stack if path == '/api/stack' else data
            self.assertEqual(path, '/api/stack/up')
            validate(data,'up',body)
            posts.append(body)
        with patch.object(entry,'request',server), patch.object(entry.webbrowser,'open') as browser, \
                patch('sys.argv',['mn_follow.py','--start-base']), patch('builtins.input',side_effect=['no','YES']):
            entry.main()
            self.assertFalse(posts)
            entry.main()
            self.assertEqual(len(posts),1)
            self.assertFalse(posts[0]['switchMap'])
            browser.assert_called_once_with(entry.URL)
            stack['actualMap']['mapId'] = '999'
            with self.assertRaises(RuntimeError):
                entry.main()
            self.assertEqual(len(posts),1)

    def test_site_contract(self):
        data = catalog()
        self.assertEqual(set(TASKS), {'uav_test7','uav_manual_fixed','uav_manual_ugv','uav_mn_follow',
                                     'uav_mn_four','uav_mn_four_15','uav_mn_four_28','uav_mn_four_20',
                                     'uav_mn_roundtrip','uav_mn_four_40','uav_mn_four_42','uav_mn_four_56','uav_mn_four_70',
                                     'uav_mn_four_left8','uav_mn_four_left20','uav_mn_four_left28',
                                     'uav_mn_four_rl16','uav_mn_four_rl56','uav_mn_four_203'})
        self.assertEqual([t['id'] for t in catalog(site_id='outdoor')['tasks']], ['uav_manual_fixed'])
        body = dict(protocol=PROTOCOL, session=self.app.session, id=uuid.uuid4().hex, profile='ugv',
                    observedMap=dict(mapId=data["site"]["ugvMapId"], floorId=data["site"]["floorId"], generation=1),
                    switchMap=False, siteRevision=data["site"]["revision"],
                    confirmed=True, siteId=data['siteId'],siteSignature=data['siteSignature'])
        validate(data,'up',body)
        with self.assertRaises(ValueError):
            validate(data,'up',dict(body, siteSignature='different'))

    def test_four_trips_same_session(self):
        expected = ['uav_test7'] * 4
        for task in expected:
            body = self.dispatch(task)
            self.sim.landed = False
            self.app.child.poll.return_value = 0
            self.app.tick()
            self.assertTrue(self.sim.current)
            self.sim.landed = True
            self.sim.closed = False
            self.app.tick()
            self.app.tick()
            self.assertTrue(self.sim.current)
            self.sim.closed = True
            self.app.tick()
            self.assertIsNone(self.app.active)
            with self.assertRaises(ValueError):
                self.app.command('prepare',body)
        self.assertEqual(self.sim.releases,expected)
        self.assertEqual(self.sim.executions,expected)
        self.assertEqual(len({d for _, d in self.sim.starts}),4)
        for key, folder in self.sim.starts:
            doc = json.loads((folder/('flight_'+key+'.json')).read_text())
            self.assertEqual(doc['end'],'SUCCEEDED')
            self.assertEqual(doc['test'],key)
            self.assertEqual(len(doc['scan_preview']['targets']), 4)
            self.assertEqual(doc['scan_preview']['targets'][0]['uav_map'][2], .95)
            self.assertEqual(len(doc['scan_preview']['stations']), 2)
            self.assertNotIn('state_events', doc)
            self.assertTrue(doc['phases'])
            self.assertTrue(all({'phase', 'wall', 'message'} <= p.keys() for p in doc['phases']))

    def test_cancel_unknown_ground_ugv_and_winch(self):
        body = self.dispatch('uav_test7')
        self.sim.landed = self.sim.still = self.sim.written = False
        self.app.command('cancel',{k:body[k] for k in ('session','protocol','id')})
        self.app.child.send_signal.assert_called_once()
        self.app.child.poll.return_value = 1
        for field in ('landed','still','written'):
            self.app.tick()
            self.app.tick()
            self.assertTrue(self.app.active)
            setattr(self.sim, field, True)
        self.app.tick()
        self.assertEqual(self.app.recent[0]['state'],'cancelled')

    def test_both_manual_sessions(self):
        for profile in ('fixed','ugv'):
            self.app = cs.Session(self.sim, profile, uuid.uuid4().hex)
            body = self.dispatch('uav_manual_'+profile)
            self.assertIsNone(self.app.child)
            self.app.command('stop',{k:body[k] for k in ('session','protocol','id')})
            self.app.tick()
            self.app.tick()
            self.assertIsNone(self.app.active)

    def test_winch_off_first_drop_and_delayed_command(self):
        b = dict(id=uuid.uuid4().hex,session=self.app.session,seq=1,duty=120)
        def send(action,n):
            self.app.command('winch',dict(b, action=action, seq=n))
        with self.assertRaises(ValueError):
            send('hold',1)
        send('off',2)
        self.sim.written = False
        with self.assertRaises(ValueError):
            send('hold',3)
        self.sim.written = True
        send('hold',4)
        self.assertEqual(self.sim.duty,120)
        self.app.expires = 0
        self.app.tick()
        self.assertEqual((self.sim.mode,self.sim.duty),('OFF',0))
        with self.assertRaises(ValueError):
            send('hold',5)
        self.sim.landed = False
        b['id'] = uuid.uuid4().hex
        with self.assertRaises(ValueError):
            send('auto',6)

    def test_expired_or_legacy_submission(self):
        body = self.body('uav_test7')
        for change in [dict(protocol='old'),dict(taskId='tether_test7'),dict(revision='old'),dict(confirmed=False),
                       dict(pncMode='laser'),dict(mapKey='other')]:
            with self.assertRaises(ValueError):
                validate(self.app.data,'prepare',dict(body,**change))
        with self.assertRaises(ValueError):
            self.app.command('prepare',dict(body,session='0'*32))
        self.assertFalse(self.sim.starts)

    def test_lost_receipt_not_retried(self):
        d = Dispatch(self.root,'mock',[],Event(),'~/catkin_ws')
        self.app = cs.Session(self.sim, 'fixed', uuid.uuid4().hex)
        d.board, d.received = self.app.status(), time.monotonic()
        b = self.body('uav_manual_fixed')
        with patch('console_dispatch.subprocess.run', side_effect=OSError()) as send:
            with self.assertRaises(TaskConflict):
                d.control(b,'prepare')
            self.assertFalse(d.snapshot()['online'])
            with self.assertRaises(TaskConflict):
                d.control(b,'prepare')
            send.assert_called_once()

    def test_scan_journal_and_unique_frame(self):
        folder = self.root/'uav_scan/20261216_165032'
        (folder/'frames').mkdir(parents=True)
        (folder/'scan_result.json').write_text(json.dumps([dict(tag=7,code='A',point='左下'),dict(point='右下',error='失败')]))
        csv = folder/'frames/attempts.csv'
        csv.write_text('result,codes,frames,result_frame\nok,QRCode:A,2,1\n')
        key, = run_ids(cs.TRIPS)
        self.assertEqual(run_detail(cs.TRIPS,key)['rows'][0]['frame'],2)
        csv.write_text(csv.read_text()+'ok,QRCode:A,1,0\n')
        self.assertIsNone(run_detail(cs.TRIPS,key)['rows'][0]['frame'])


if __name__ == '__main__':
    unittest.main()
