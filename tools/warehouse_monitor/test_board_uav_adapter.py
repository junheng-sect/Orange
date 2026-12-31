"""Noetic only, synthetic messages & processes. No Master or device connection."""
from contextlib import ExitStack
import json
import signal
from pathlib import Path
import tempfile
import time
from types import SimpleNamespace as NS
import unittest
from unittest.mock import Mock, call, patch

try:
    import rospy
except ImportError:
    rospy = None


@unittest.skipIf(rospy is None, '仅隔离 Noetic')
class BoardAdapter(unittest.TestCase):
    def test_timed_photo_socket_only_passed_to_matching_trip(self):
        import console_session
        import console_hardware as h
        from tools.uav.mn_pace import TIMED, D05S2C3T_DIGEST
        from map_manager.site import BCLEAR
        hw = h.Hardware.__new__(h.Hardware)
        hw.photos = Mock()
        hw.photos.fileno.return_value = 18
        task = dict(id='uav_mn_four', siteId=BCLEAR, importDigest=D05S2C3T_DIGEST, automatic=True,
                    revision='task', routeRevision='row', levelEv=True, capturePhotos=True,
                    pace=TIMED.as_dict(), ugvTrack=dict(terminal_aisle='D05S2C3T', imported=True))
        with tempfile.TemporaryDirectory() as directory, patch.dict(h.os.environ, ORANGE_PHOTO_FD='22'), \
                patch.multiple(h.base, site=NS(site_id=BCLEAR), owner='session'), \
                patch.object(h.subprocess,'Popen') as child:
            hw.execute(task, Path(directory), request_id='trip')
            hw.photos.ready.assert_called_once()
            self.assertEqual(child.call_args.kwargs['pass_fds'], (18,))
            env = child.call_args.kwargs['env']
            self.assertEqual((env['ORANGE_CAPTURE_PHOTOS'],env['ORANGE_PHOTO_FD']),('1','18'))
            hw.execute(dict(task,capturePhotos=False), Path(directory), request_id='trip2')
            self.assertFalse(child.call_args.kwargs['pass_fds'])
            self.assertNotIn('ORANGE_PHOTO_FD',child.call_args.kwargs['env'])

    def test_d05s2c3_uses_bound_process_and_cannot_leak_to_standard(self):
        import console_session
        import console_hardware as h
        from tools.uav.mn_pace import D05S2C3_DIGEST, EXPERIMENT, ENV
        from map_manager.site import BCLEAR, load_site
        site = load_site(BCLEAR, validate_routes=False, allow_unbound=True)
        task = dict(id='uav_mn_four', siteId=BCLEAR, importDigest=D05S2C3_DIGEST,
                    levelEv=True, capturePhotos=False, pace=EXPERIMENT.as_dict(),
                    ugvTrack=dict(terminal_aisle='D05S2C3', imported=True))
        data = dict(levelTask=task['id'], tasks=[task],
                    maps={site.mapping.name: dict(sha256=site.uav['map_sha256'])})
        hw = h.Hardware.__new__(h.Hardware)
        hw.fixed, hw.inputs = False, NS(ttl={}, subs=[])
        with patch.multiple(h.base, site=site, mapping=site.mapping), patch.object(rospy, 'Subscriber'), \
                patch.object(h, 'fingerprint', return_value=site.uav['map_sha256']), \
                patch.object(h.base, 'start') as start, patch.dict(h.os.environ, ORANGE_IMPORT_DIGEST=''):
            with self.assertRaisesRegex(ValueError, 'D05S2C3'):
                hw.start(data, Mock(), level_ev=True)
            start.assert_not_called()
            h.os.environ['ORANGE_IMPORT_DIGEST'] = D05S2C3_DIGEST
            hw.start(data, Mock(), level_ev=True)
            self.assertEqual(start.call_args.kwargs['car_profile'], 'd05c3')
            env = h.trip_environment(task)
            self.assertEqual(json.loads(env[ENV]), task['pace'])
            self.assertEqual(env['ORANGE_IMPORT_DIGEST'], task['importDigest'])
            with patch.dict(h.os.environ, env):
                self.assertNotIn(ENV, h.trip_environment({}))
        with patch.object(h.base, 'wait_for') as wait:
            h.base.check_car_profile('d05c3')
            accept = wait.call_args.args[2]
            msg = NS(data=f'pace2-d05c3 {h.base.DIGEST} 0 42 1 MOVING')
            self.assertTrue(accept(msg))
            self.assertFalse(accept(NS(data=msg.data.replace(' 0 42', ' 5 42'))))
            h.base.check_car_profile('')
            with self.assertRaisesRegex(RuntimeError, '不能复用'):
                wait.call_args.args[2](msg)

    def test_entry_zone_only_reaches_bound_terminal_session(self):
        import console_session  # 加载板端模块搜索路径
        import console_hardware as h
        from map_manager.site import BCLEAR, load_site
        from tools.orange_task.profiles import K_PROFILE, resources
        site = load_site(BCLEAR, validate_routes=False, allow_unbound=True)
        _, track, _ = resources(site, K_PROFILE)
        task = dict(id='uav_mn_four', importDigest='b'*64, ugvTrack=track)
        data = dict(levelTask=task['id'], tasks=[task],
                    maps={site.mapping.name: dict(sha256=site.uav['map_sha256'])})
        hw = h.Hardware.__new__(h.Hardware)
        hw.fixed, hw.inputs = False, NS(ttl={}, subs=[])
        with patch.multiple(h.base, site=site, mapping=site.mapping), patch.object(rospy, 'Subscriber'), \
                patch.object(h, 'fingerprint', return_value=site.uav['map_sha256']), \
                patch.object(h.base, 'start') as start, patch.object(type(site), 'verify_localization') as verify, \
                patch.dict(h.os.environ, ORANGE_IMPORT_DIGEST=task['importDigest']):
            with self.assertRaisesRegex(ValueError, '终端签名'):
                hw.start(data, Mock(), level_ev=True)
            start.assert_not_called()
            track['terminal_aisle'] = 'D07'
            hw.start(data, Mock(), level_ev=True)
            verify.assert_called_once_with(site.mapping, check_cache=True)
            chosen = start.call_args.kwargs['reloc_site']
            self.assertIn('--zone-cache', chosen.reloc_args())
            self.assertNotIn('--zone-cache', h.base.site.reloc_args())
            self.assertEqual(chosen.uav['reloc_center_xy_m'], track['planning']['reloc_center_m'][:2])

    def test_mn_terminal_reads_only_fresh_connected_map(self):
        from contextlib import redirect_stdout
        from io import StringIO
        import mn_four
        from ugv_bridge.msg import UGVStatus
        sample = UGVStatus()
        sample.ws_connected, sample.connection_gen = True, 7
        sample.header.stamp = rospy.Time.from_sec(10.)
        sample.map_id, sample.floor_id = '123', '456'
        out = StringIO()
        with patch.object(rospy, 'init_node'), patch.object(rospy, 'get_time', return_value=10.), \
                patch.object(rospy, 'wait_for_message', return_value=sample) as wait, redirect_stdout(out):
            mn_four.probe_map()
            self.assertEqual(wait.call_args.args, ('/ugv/status', UGVStatus))
            self.assertEqual(json.loads(out.getvalue()), dict(mapId='123', floorId='456', generation=7))
            sample.ws_connected = False
            with self.assertRaisesRegex(RuntimeError, '断开'):
                mn_four.probe_map()
            sample.ws_connected = True
            sample.header.stamp = rospy.Time()
            with self.assertRaisesRegex(RuntimeError, '时间戳'):
                mn_four.probe_map()

    def test_roundtrip_uses_measured_start_without_uav_launch(self):
        import console_session
        import console_hardware as h
        from console_protocol import ROUNDTRIP, catalog
        from geometry_msgs.msg import PoseStamped
        task = next(t for t in catalog(site_id='mn_four')['tasks'] if t['id']==ROUNDTRIP)
        track = task['ugvTrack']
        pose = PoseStamped()
        pose.pose.position.x, pose.pose.position.y = track['points'][0][:2]
        pose.pose.orientation.w = 1.
        feedback = {'/ugv/status': NS(map_id=track['map_id'],floor_id=track['floor_id']),
                    '/ugv/roof_state': NS(data='v1 0 READY'), '/ugv/pose':pose}
        hw = h.Hardware.__new__(h.Hardware)
        hw.inputs = NS(get=feedback.__getitem__)
        hw.ready, hw.recorder, hw.observer, hw.aux = Mock(), Mock(), Mock(), {}
        with patch.object(h.rosnode,'get_node_names',return_value=[]), patch.object(h.rosgraph,'Master') as master, \
                patch.object(h.subprocess,'Popen') as proc:
            master.return_value.getSystemState.return_value = [[],[],[]]
            hw.prepare(task, Path('/trip'))
            hw.recorder.assert_called_once_with(Path('/trip'),ROUNDTRIP)
            hw.observer.start.assert_not_called()
            proc.assert_not_called()
        hw.check_track(task)
        pose.pose.position.x += .15
        hw.check_track(task)
        pose.pose.orientation.w, pose.pose.orientation.z = 0.,1.
        with self.assertRaisesRegex(ValueError,'车头方向'):
            hw.check_track(task)

    def test_level_flight_child_checks_session_before_ros(self):
        import console_session
        import console_hardware as h
        from mn_four import selection, PATROL_TASKS, LEVEL_ONLY_TASKS
        from trip_entry import check_flight
        from map_manager.site import load_site
        site = load_site('mn_four_level')
        hw = h.Hardware.__new__(h.Hardware)
        with tempfile.TemporaryDirectory() as folder, patch.multiple(h.base, site=site, owner='a'*32), \
                patch.object(h.subprocess,'Popen') as proc:
            for target, name in PATROL_TASKS.items():
                _, task = selection(target, site.site_id, level_ev=True)
                hw.execute(task, Path(folder), request_id='b'*32)
                env = proc.call_args.kwargs['env']
                self.assertEqual(env['ORANGE_LEVEL_EV'], '1')
                self.assertEqual(env['ORANGE_CAPTURE_PHOTOS'], '0')
                data = dict(level_ev=True, end='RUNNING', test=name, site_id=site.site_id,
                            request_id='b'*32, session_id='a'*32, revision=task['revision'],
                            route_revision=task['routeRevision'])
                (Path(folder)/('flight_'+name+'.json')).write_text(json.dumps(data))
                with patch.dict(h.os.environ,env):
                    check_flight(name)
                    for key in ('LEVEL_EV','TRIP_ID','BASE_SESSION','TASK_REVISION','ROUTE_REVISION'):
                        with patch.dict(h.os.environ,{'ORANGE_'+key:'0'}), self.assertRaises(ValueError):
                            check_flight(name)
                    if name in LEVEL_ONLY_TASKS:
                        (Path(folder)/('flight_'+name+'.json')).write_text(json.dumps(dict(data, level_ev=False)))
                        with patch.dict(h.os.environ, ORANGE_LEVEL_EV='0'), self.assertRaises(ValueError):
                            check_flight(name)

    def test_roundtrip_child_uses_session_route(self):
        import console_session
        import console_hardware as h
        import mission_mn_roundtrip as mission
        from console_protocol import ROUNDTRIP, catalog
        from map_manager.site import load_site
        site = load_site('mn_four_level')
        hw = h.Hardware.__new__(h.Hardware)
        with tempfile.TemporaryDirectory() as folder, patch.multiple(h.base, site=site, owner='a'*32), \
                patch.object(h.subprocess, 'Popen') as proc:
            for level, distance in ((True, 20.), (False, 27.761807535)):
                data = catalog(site_id=site.site_id, include_terminal=True, level_ev=level)
                task = next(t for t in data['tasks'] if t['id'] == ROUNDTRIP)
                hw.execute(task, Path(folder))
                env = proc.call_args.kwargs['env']
                self.assertEqual(env['ORANGE_LEVEL_EV'], '1' if level else '0')
                with patch.dict(mission.os.environ, env), patch.object(h.base, 'select_site', return_value=site), \
                        patch.object(rospy, 'init_node', side_effect=InterruptedError('before ROS')) as init:
                    with self.assertRaises(InterruptedError):
                        mission.main()
                    init.assert_called_once()
                    self.assertAlmostEqual(task['ugvTrack']['length_m']/2, distance)
                    mission.os.environ['ORANGE_LEVEL_EV'] = '0' if level else '1'
                    with self.assertRaisesRegex(RuntimeError, '受管底座'):
                        mission.main()
                    init.assert_called_once()

    def test_follow_prepare_uses_live_position_and_keeps_heading_guard(self):
        import console_session
        import console_hardware as h
        from geometry_msgs.msg import PoseStamped
        from console_protocol import ROOF, catalog
        task = next(t for t in catalog(site_id='mn_follow')['tasks'] if t['id']==ROOF)
        track = task['ugvTrack']
        pose = PoseStamped()
        pose.pose.position.x, pose.pose.position.y = .036, .101
        pose.pose.orientation.w = 1.
        feedback = {'/ugv/status': NS(map_id=track['map_id'], floor_id=track['floor_id']),
                    '/ugv/roof_state': NS(data='v1 0 READY'), '/ugv/pose': pose}
        hw = h.Hardware.__new__(h.Hardware)
        hw.inputs = NS(get=feedback.__getitem__)
        hw.check_track(task)
        pose.pose.orientation.w, pose.pose.orientation.z = 0., 1.
        with self.assertRaisesRegex(ValueError, '车头方向'):
            hw.check_track(task)

    def test_four_station_preflight_before_launch(self):
        import math
        import console_session
        import console_hardware as h
        from map_manager.site import load_site
        from console_protocol import FOUR, catalog
        from orange_gates import DIGEST
        from geometry_msgs.msg import PoseStamped
        task = next(t for t in catalog(site_id='mn_four')['tasks'] if t['id'] == FOUR)
        site = load_site('mn_four')
        track = task['ugvTrack']
        pose = PoseStamped()
        x, y, a = track['points'][0]
        # 位置、车头均偏离保存点，仍须走到 S26 的空间检查。
        pose.pose.position.x, pose.pose.position.y = x+.062, y
        a += math.pi
        pose.pose.orientation.z, pose.pose.orientation.w = math.sin(a/2), math.cos(a/2)
        feedback = {'/ugv/status': NS(map_id=track['map_id'], floor_id=track['floor_id']),
                    '/ugv/mn_roof_state': NS(data=f'mn1 0 READY 3 {DIGEST} 0 0 0'), '/ugv/pose': pose}
        hw = h.Hardware.__new__(h.Hardware)
        hw.inputs = NS(get=feedback.__getitem__)
        with patch.object(feedback['/ugv/mn_roof_state'], 'data', 'v1 0 READY'), self.assertRaisesRegex(RuntimeError, '激光策略'):
            hw.check_track(task)
        hw.ready, hw.recorder, hw.observer, hw.aux = Mock(), Mock(), Mock(), {}
        with ExitStack() as ctx:
            root = Path(ctx.enter_context(tempfile.TemporaryDirectory()))
            prior = root/'prior_grid.bin'
            cells = bytearray([1])*(140*90*90)
            header = b'EGO_PRIOR_1 uav_map 0.05 -3 -2 -1 140 90 90\n'
            ctx.enter_context(patch.multiple(h.base,site=site,mapping=root))
            ctx.enter_context(patch.object(type(site),'verify_map',return_value=prior))
            ctx.enter_context(patch.object(h,'verify'))
            ctx.enter_context(patch.object(h.rosnode,'get_node_names',return_value=[]))
            master = ctx.enter_context(patch.object(h.rosgraph,'Master'))
            master.return_value.getSystemState.return_value = [[],[],[]]
            ctx.enter_context(patch.object(rospy,'Subscriber'))
            proc = ctx.enter_context(patch.object(h.subprocess,'Popen'))
            target = track['stations'][-1]['targets'][0]['uav_map']
            ix, iy, iz = (math.floor((p-o)/.05) for p, o in zip(target, (-3, -2, -1)))
            bad = (ix*90+iy)*90+iz
            cells[bad] = 0
            prior.write_bytes(header+cells)
            with self.assertRaisesRegex(ValueError,'S26.*未观测'):
                hw.prepare(task,root)
            proc.assert_not_called()
            cells[bad] = 1
            prior.write_bytes(header+cells)
            hw.prepare(task,root)
            ctx.callback(hw.out.close)
            self.assertEqual(proc.call_count,1)
            self.assertEqual(set(hw.aux),{'uav'})
            self.assertIn('relative_follow:=true',proc.call_args.args[0])
            self.assertFalse(hw.prior_ready)
            self.assertTrue((root/'uav.yaml').is_file())
            high = next(t for t in catalog(site_id='mn_four')['tasks'] if t['id']=='uav_mn_four_28')
            hw.aux.clear()
            hw.out.close()
            prior.write_bytes(b'EGO_PRIOR_1 uav_map 0.05 -3 -2 -1 140 90 150\n'+bytes([1])*(140*90*150))
            hw.prepare(high, root)
            ctx.callback(hw.out.close)
            self.assertIn('ego_ceil_z:=6.0',proc.call_args.args[0])
            self.assertEqual(h.yaml.safe_load((root/'uav.yaml').read_text())['bounds_max'][2],5.7)
            self.assertEqual(site.uav['local_max_m'][2],4.7)
            ten = next(t for t in catalog(site_id='mn_four')['tasks'] if t['id']=='uav_mn_four_20')
            hw.aux.clear()
            hw.out.close()
            with self.assertRaisesRegex(ValueError, 'S20.*先验栅格'):
                hw.prepare(ten,root)
            self.assertEqual(proc.call_count,2)
            prior.write_bytes(b'EGO_PRIOR_1 uav_map 0.05 -3 -2 -1 250 90 90\n'+bytes([1])*(250*90*90))
            with patch.object(h, 'PhotoTrip') as photo:
                terminal = dict(ten, capturePhotos=False)
                hw.prepare(terminal, root)
                photo.assert_not_called()
                self.assertEqual(set(hw.aux), {'uav'})
                self.assertEqual(proc.call_count, 3)
                hw.execute(terminal, root)
                self.assertEqual(proc.call_args.kwargs['env']['ORANGE_CAPTURE_PHOTOS'], '0')
                hw.out.close()
                hw.aux.clear()
                hw.prepare(ten,root)
                photo.assert_called_once_with(root, ten['stops'])
                photo.return_value.start.assert_called_once_with(hw.out)
            ctx.callback(hw.out.close)
            self.assertEqual(proc.call_count,5)
            self.assertNotIn('ego_ceil_z:=6.0',proc.call_args.args[0])
            hw.execute(ten, root)
            self.assertEqual(proc.call_args.kwargs['env']['ORANGE_CAPTURE_PHOTOS'], '1')
            self.assertEqual(h.yaml.safe_load((root/'uav.yaml').read_text())['bounds_max'][2],4.7)
            hw.aux.clear()
            hw.out.close()
            long = next(t for t in catalog(site_id='mn_four')['tasks'] if t['id']=='uav_mn_four_40')
            prior.write_bytes(b'EGO_PRIOR_1 uav_map 0.05 -3 -2 -1 460 100 90\n'+bytes([1])*(460*100*90))
            hw.prepare(long, root)
            ctx.callback(hw.out.close)
            self.assertEqual(set(hw.aux), {'uav'})
            self.assertIn('ego_size_x:=40.0', proc.call_args.args[0])
            self.assertIn('column_inflation:=true', proc.call_args.args[0])
            cfg = h.yaml.safe_load((root/'uav.yaml').read_text())
            self.assertEqual(cfg['bounds_max'], [19.6,9.6,4.7])
            self.assertEqual(cfg['press_policy'],'fast_depth')
            hw.aux.clear()
            hw.out.close()
            tasks = catalog(site_id='mn_four',include_terminal=True)['tasks']
            seventy = next(t for t in tasks if t['id']=='uav_mn_four_70')
            prior.write_bytes(b'EGO_PRIOR_1 uav_map 0.05 -3 -2 -1 250 90 150\n'+bytes([1])*(250*90*150))
            with patch.object(h,'PhotoTrip') as photo:
                hw.prepare(seventy, root)
                ctx.callback(hw.out.close)
                photo.assert_not_called()
            self.assertEqual(set(hw.aux), {'uav'})
            self.assertIn('ego_ceil_z:=6.0',proc.call_args.args[0])
            self.assertNotIn('ego_size_x:=40.0',proc.call_args.args[0])
            self.assertNotIn('column_inflation:=true',proc.call_args.args[0])
            cfg = h.yaml.safe_load((root/'uav.yaml').read_text())
            self.assertEqual(cfg['bounds_max'], [9.6,9.6,5.7])
            self.assertEqual(cfg['press_policy'],'fast_depth')
            hw.recorder.assert_called_with(root,'uav_mn_four_70')
            hw.execute(seventy, root)
            self.assertEqual(proc.call_args.kwargs['env']['ORANGE_CAPTURE_PHOTOS'], '0')
            hw.aux.clear()
            hw.out.close()
            h.base.site = load_site('mn_four_level')
            tasks = catalog(site_id='mn_four_level',include_terminal=True)['tasks']
            low = next(t for t in tasks if t['id']=='uav_mn_four_56')
            prior.write_bytes(b'EGO_PRIOR_1 uav_map 0.05 -3 -2 -1 620 110 90\n'+bytes([1])*(620*110*90))
            with patch.object(h,'PhotoTrip') as photo:
                hw.prepare(low, root)
                ctx.callback(hw.out.close)
                photo.assert_not_called()
            self.assertEqual(set(hw.aux), {'uav'})
            for arg in ('ego_size_x:=60.0', 'ego_ceil_z:=3.0', 'column_inflation:=true'):
                self.assertIn(arg, proc.call_args.args[0])
            self.assertFalse(any(arg.startswith(('radius:=','half_height:=')) for arg in proc.call_args.args[0]))
            cfg = h.yaml.safe_load((root/'uav.yaml').read_text())
            self.assertEqual(cfg['bounds_max'], [29.6,9.6,2.7])
            self.assertEqual(cfg['bounds_min'], [-9.6,-9.6,-.5])
            hw.recorder.assert_called_with(root,'uav_mn_four_56')
            hw.execute(low, root)
            self.assertEqual(proc.call_args.kwargs['env']['ORANGE_CAPTURE_PHOTOS'], '0')
            hw.aux.clear()
            hw.out.close()
            key = 'uav_mn_four_left20'
            tasks = catalog(site_id='mn_four_level',include_terminal=True,level_ev=True,level_task=key)['tasks']
            hw.prepare(next(t for t in tasks if t['id']==key), root)
            ctx.callback(hw.out.close)
            for arg in ('radius:=0.3','half_height:=0.2','column_inflation:=true'):
                self.assertIn(arg, proc.call_args.args[0])
            self.assertEqual(h.yaml.safe_load((root/'uav.yaml').read_text())['body_half_extent'], [.27,.27,.15])
            prior.write_bytes(b'EGO_PRIOR_1 uav_map 0.05 -3 -2 -1 640 110 150\n'+bytes([1])*(640*110*150))
            for n in (42,15,203):
                hw.aux.clear()
                hw.out.close()
                key = 'uav_mn_four_'+str(n)
                tasks = catalog(site_id='mn_four_level',include_terminal=True,level_ev=True,level_task=key)['tasks']
                with patch.object(h,'PhotoTrip') as photo:
                    hw.prepare(next(t for t in tasks if t['id']==key), root)
                    ctx.callback(hw.out.close)
                    photo.assert_not_called()
                hw.recorder.assert_called_with(root, key)
                cfg = h.yaml.safe_load((root/'uav.yaml').read_text())
                self.assertEqual(cfg['press_policy'], 'fast_depth')
                args = proc.call_args.args[0]
                if n == 203:
                    for arg in ('ego_size_x:=40.0', 'ego_size_y:=17.0', 'ego_center_x:=10.0',
                                'ego_ceil_z:=6.0', 'column_inflation:=true'):
                        self.assertIn(arg, args)
                    self.assertNotIn('column_inflation:=false', args)
                    self.assertEqual(cfg['bounds_min'], [-9.6,-8.1,-.5])
                    self.assertEqual(cfg['bounds_max'], [29.6,8.1,5.7])
                    self.assertFalse(any(s.startswith(('radius:=','half_height:=')) for s in args))
                elif n == 42:
                    for arg in ('ego_size_x:=60.0', 'ego_size_y:=16.0', 'ego_ceil_z:=5.0', 'column_inflation:=true'):
                        self.assertIn(arg, args)
                    self.assertEqual(cfg['bounds_min'], [-9.6,-7.6,-.5])
                    self.assertEqual(cfg['bounds_max'], [29.6,7.6,4.7])
                else:
                    self.assertIn('ego_ceil_z:=6.0', args)
                    self.assertNotIn('ego_size_y:=16.0', args)
                    self.assertNotIn('column_inflation:=true', args)
                    self.assertEqual(cfg['bounds_min'], [-9.6,-9.6,-.5])
                    self.assertEqual(cfg['bounds_max'], [9.6,9.6,5.7])
            hw.aux.clear()
            hw.out.close()
            with patch.dict(low['ugvTrack']['planning'], ego_center_x_m=10., ego_size_x_m=40.,
                            ego_size_y_m=17., local_half_y_m=8.1, ego_ceil_z_m=7.5, local_max_z_m=7.2,
                            press_policy='standard'):
                hw.prepare(low, root)
                ctx.callback(hw.out.close)
                args = proc.call_args.args[0]
                for arg in ('ego_size_x:=40.0', 'ego_size_y:=17.0', 'ego_ceil_z:=7.5',
                            'ego_center_x:=10.0', 'column_inflation:=true'):
                    self.assertIn(arg, args)
                self.assertNotIn('column_inflation:=false', args)
                cfg = h.yaml.safe_load((root/'uav.yaml').read_text())
                self.assertEqual(cfg['bounds_min'], [-9.6,-8.1,-.5])
                self.assertEqual(cfg['bounds_max'], [29.6,8.1,7.2])

    def test_pace_child_environment_is_bound_to_selected_trip(self):
        import os
        import console_session
        import console_hardware as h
        from mn_four import selection
        from tools.uav.mn_pace import ENV, Pace
        with patch.dict(os.environ, {ENV:'not inherited'}):
            self.assertNotIn(ENV, h.trip_environment(dict(id='uav_test7')))
            for mode in ('shadow','timing','motion','fast'):
                p = Pace(mode)
                _, task = selection(15, 'mn_four_level', level_ev=True, pace=p)
                self.assertEqual(json.loads(h.trip_environment(task)[ENV]),p.as_dict())
                with self.assertRaises(ValueError):
                    h.trip_environment(dict(task,id='uav_mn_four_20'))
                with self.assertRaises(ValueError):
                    h.trip_environment(dict(task,capturePhotos=True))

    def test_base_checks_home_receipt_and_only_publishes_stop(self):
        import console_session
        import console_hardware as h
        hw = h.Hardware.__new__(h.Hardware)
        hw.inputs = Mock()
        hw.inputs.localized.return_value = True
        hw.ground = hw.parked = Mock(return_value=True)
        from orange_gates import DIGEST
        hw.home_goal = (2., 1., 0.)
        pose = NS(pose=NS(position=NS(x=2.,y=1.,z=0.), orientation=NS(x=0.,y=0.,z=0.,w=1.)))
        path = NS(header=NS(frame_id='ugv_map', stamp=NS(to_nsec=lambda: 456)), poses=[None,pose])
        hw.inputs.latest = {'/ugv/mn_roof_path': (0.,path)}
        data = {'/mavros/state':NS(mode='POSCTL'),'/ugv/state':NS(data='ARRIVED'),
                '/ugv/mn_roof_state':NS(data=f'mn1 456 ARRIVED 3 {DIGEST} 0 0 123'),'/map/status':NS(),
                '/winch/state':NS(data='OFF'),'/winch/duty':NS(data=0),'/winch/distance':NS(data=1.2)}
        hw.inputs.get.side_effect = data.__getitem__
        with patch.object(h.base,'map_valid',return_value=True):
            hw.check_ground_winch(456)
            hw.continuous_home = True
            with self.assertRaises(ValueError):
                hw.check_ground_winch(456)
            with patch.object(path, 'poses', [pose,pose,pose]):
                hw.check_ground_winch(456)
                with self.assertRaises(ValueError):
                    hw.check_ground_winch(455)
            hw.continuous_home = False
            with self.assertRaises(ValueError):
                hw.check_ground_winch(455)
            for key, value in [('state','LOW'),('duty',-1),('distance',float('nan'))]:
                with patch.object(data['/winch/'+key],'data',value), self.assertRaises(ValueError):
                    hw.check_ground_winch(456)
            pose.pose.position.x += .01
            with self.assertRaises(ValueError):
                hw.check_ground_winch(456)
        hw.brakes = dict(ugv=Mock(),uav=Mock())
        hw.brakes['ugv'].publish.side_effect = RuntimeError('无连接')
        with self.assertRaises(RuntimeError):
            hw.stop_motion()
        hw.brakes['uav'].publish.assert_called_once()

    def test_arm_prompt_uses_map_only_on_mobile_base(self):
        import console_session
        import console_hardware as h
        hw = h.Hardware.__new__(h.Hardware)
        hw.fixed, hw.aux = True, {}
        hw.ground, hw.winch = Mock(return_value=True), Mock(return_value=('LOW', 0, 1.))
        hw.inputs = Mock()
        state = NS(mode='POSCTL')
        feedback = {'/mavros/state': state, '/uav/state': NS(data='IDLE'), '/uav/ready': NS(data=True)}
        hw.inputs.get.side_effect = feedback.__getitem__
        self.assertTrue(hw.arm_ready())
        hw.inputs.localized.assert_not_called()
        state.mode = 'MANUAL'
        self.assertFalse(hw.arm_ready())
        state.mode = 'POSCTL'
        hw.fixed, hw.parked = False, Mock(return_value=True)
        hw.inputs.localized.return_value = True
        self.assertFalse(hw.arm_ready())
        feedback['/map/status'] = Mock()
        with patch.object(h.base, 'map_valid', side_effect=[False, True]):
            self.assertFalse(hw.arm_ready())
            self.assertTrue(hw.arm_ready())

    def test_ugv_recheck_exits_on_disconnect(self):
        import console_session  # Load the board's Python search paths.
        from console_hardware import base
        base.select_site()
        status = NS(ws_connected=True, ugv_alive=True, location_ok=True, floor_id=base.site.ugv["floor_id"],
                    map_id=str(base.site.ugv['map_id']), connection_gen=1)
        lost = NS(ws_connected=False, pose_fresh=False, odom_fresh=False)
        with patch.object(rospy, 'wait_for_message', side_effect=[status, NS(data='IDLE'), lost]) as read:
            with self.assertRaisesRegex(RuntimeError, '车桥未连接'):
                base.check_ugv()
            self.assertEqual(read.call_count, 3)

    def test_level_start_requires_raw_then_current_relocation_then_ev(self):
        import console_session
        import console_hardware as h
        base = h.base
        with ExitStack() as ctx:
            ctx.enter_context(patch.multiple(base, site=None, mapping=None, owner='b'*32))
            site = base.select_site('mn_four_level')
            ctx.enter_context(patch.dict(h.os.environ,RC_RECORD_CONFIG='mock'))
            ctx.enter_context(patch.object(Path,'is_file',return_value=True))
            ctx.enter_context(patch.object(h.rosnode,'get_node_names',return_value=[]))
            master = ctx.enter_context(patch.object(h.rosgraph,'Master'))
            pubs = master.return_value.getSystemState
            pubs.return_value = [[('/mavros/vision_pose/pose_cov',['/stale'])],[],[]]
            with self.assertRaisesRegex(RuntimeError,'已有定位'):
                base.start(level_ev=True)
            pubs.return_value = [[],[],[]]
            ctx.enter_context(patch.object(rospy,'Publisher'))
            ctx.enter_context(patch.object(rospy,'loginfo'))
            for name in ('ground','banner','show_pair','check_ugv','start_frames','parking_feedback',
                         'wait_parked','check_map_link','launch','wait_for'):
                ctx.enter_context(patch.object(base,name))
            events = []
            base.launch.side_effect = lambda key,*args: events.append(key)
            def wait(topic,*args,**kwargs):
                events.append(topic)
                if topic == '/uav_reloc/status':
                    info = dict(valid=True,state='LOCALIZED',map=site.mapping.name)
                    self.assertFalse(args[1](NS(data=json.dumps(info))))
                    self.assertTrue(args[1](NS(data=json.dumps(dict(info,level_session=base.owner)))))
                if topic == '/fastlio/level_start':
                    self.assertFalse(args[1](NS(data=json.dumps(dict(session_id='a'*32)))))
                    self.assertTrue(args[1](NS(data=json.dumps(dict(session_id=base.owner)))))
                return NS(map_id=site.ugv['map_id'],floor_id=site.ugv['floor_id'])
            base.wait_for.side_effect = wait
            with self.assertRaisesRegex(RuntimeError, '缺少调平定位'):
                base.start(level_flight=True)
            base.start(level_ev=True, level_flight=True)
            order = ['手飞定位','/fastlio/odom_world_raw','重定位','/uav_reloc/status','/fastlio/level_start',
                     '/fastlio/odom_world','/mavros/vision_pose/pose_cov','/rc_record/status']
            self.assertEqual([events.index(x) for x in order], sorted(events.index(x) for x in order))
            self.assertEqual([c.args[-2:] for c in base.launch.call_args_list[1:]],
                             [('--level-session',base.owner)]*2)
            self.assertEqual([c.args[0] for c in base.launch.call_args_list
                              if '--allow-unsynced-clock' in c.args], ['手飞定位'])

    def test_base_progress_follows_evidence(self):
        import console_session  # Load the board's Python search paths.
        import console_hardware as h
        base = h.base
        base.select_site()
        for fixed, reuse in ((True, False), (False, True), (False, False)):
            with self.subTest(fixed=fixed, reuse=reuse), ExitStack() as ctx:
                ctx.enter_context(patch.dict(h.os.environ, RC_RECORD_CONFIG='mock', UGV_HOST='localhost'))
                ctx.enter_context(patch.object(Path, 'is_file', return_value=True))
                ctx.enter_context(patch.object(h, 'fingerprint', return_value='match'))
                ctx.enter_context(patch.object(h.rosnode, 'get_node_names', return_value=[]))
                ctx.enter_context(patch.object(rospy, 'Publisher'))
                ctx.enter_context(patch.object(rospy, 'loginfo'))
                ctx.enter_context(patch.object(base, 'own_ugv', False))
                for name in ('launch', 'banner', 'ground', 'show_pair', 'check_ugv', 'wait_for'):
                    ctx.enter_context(patch.object(base, name))
                deploy = ctx.enter_context(patch.object(base, 'manage_ugv'))
                base.check_ugv.side_effect = [reuse, True, True]
                base.show_pair.return_value = '距离 0.3 m'
                events = []
                def wait(topic, *args, **kwargs):
                    events.append(('wait', topic))
                    if topic == '/map/frame_status':
                        return NS(configured=True)
                base.wait_for.side_effect = wait
                hw = h.Hardware.__new__(h.Hardware)
                hw.fixed = fixed
                data = dict(maps={base.mapping.name: dict(sha256='match')})
                hw.start(data, lambda level, message: events.append((level, message)))
                self.assertFalse(any('--allow-unsynced-clock' in c.args for c in base.launch.call_args_list))
                def index(text):
                    return next(i for i, (_, value) in enumerate(events) if text in value)
                self.assertLess(index('等待首帧'), index('/fastlio/odom_world'))
                self.assertLess(index('/fastlio/odom_world'), index('已输出里程计'))
                self.assertLess(index('/rc_record/status'), index('CH6 录包器就绪'))
                self.assertEqual(events[-2], ('wait', '/winch/duty'))
                self.assertIn('AUTO 和写出反馈已确认', events[-1][1])
                self.assertEqual(deploy.call_count, int(not fixed and not reuse))
                self.assertEqual(any('重定位成功' in text for _, text in events), not fixed)
                self.assertEqual(any('复用空闲' in text for _, text in events), reuse)
                self.assertEqual(hw.mode.publish.call_args_list[0][0], ('OFF',))
                self.assertEqual(hw.mode.publish.call_args_list[1][0], ('AUTO',))
                if fixed:
                    events.clear()
                    base.wait_for.side_effect = RuntimeError('未收到绞盘反馈')
                    with self.assertRaises(RuntimeError):
                        hw.start(data, lambda level, message: events.append((level, message)))
                    self.assertFalse(any('已确认' in text for _, text in events))

    def test_real_prepare_and_release(self):
        import console_session as cs
        import console_hardware as h
        from console_protocol import PROTOCOL, SCAN
        import uuid

        with ExitStack() as ctx:
            root = Path(ctx.enter_context(tempfile.TemporaryDirectory()))
            ctx.enter_context(patch.multiple(cs, TRIPS=root/'nav_test', STATE=root))
            ctx.enter_context(patch.object(rospy,'Subscriber'))
            ctx.enter_context(patch.object(rospy,'Publisher'))
            ctx.enter_context(patch.object(rospy,'Timer'))
            ctx.enter_context(patch.object(h.rosnode,'get_node_names',return_value=[]))
            ctx.enter_context(patch.object(h.rosservice,'get_service_list',return_value=list(h.SERVICES)))
            ctx.enter_context(patch('map_manager.site.Site.verify_map', return_value=Path('prior_grid.bin')))
            ctx.enter_context(patch.object(h.base,'map_valid', return_value=True))
            ctx.enter_context(patch.object(h,'verify'))
            cam = ctx.enter_context(patch.object(h,'CameraScanTelemetry'))
            cam.return_value.snapshot.return_value = {'ok':True}
            master = ctx.enter_context(patch.object(h.rosgraph,'Master'))
            proc = ctx.enter_context(patch.object(h.subprocess,'Popen'))
            killpg = ctx.enter_context(patch('tools.uav.dll_observer.os.killpg'))
            hw = h.Hardware('ugv',uuid.uuid4().hex)
            hw.mode = Mock()
            hw.ugv_gen = 1
            status = NS(connection_gen=1, ws_connected=True, ugv_alive=True, location_ok=True,
                        pose_fresh=True, odom_fresh=True, map_id=str(h.base.site.ugv['map_id']),
                        floor_id=h.base.site.ugv['floor_id'], why='')
            bridge = {'/ugv/status':status, '/ugv/state':NS(data='IDLE'),
                      '/ugv/odom':NS(twist=NS(twist=NS(linear=NS(x=0.,y=0.),angular=NS(z=0.)))),
                      '/ugv/pose':NS(pose=NS(position=NS(x=0.,y=0.,z=0.),orientation=NS(x=0.,y=0.,z=0.,w=1.)))}
            app = cs.Session(hw,'ugv',uuid.uuid4().hex)
            launched = []
            def launch(cmd, **kwargs):
                launched.append(cmd)
                p = Mock()
                p.poll.return_value = None
                return p
            proc.side_effect = launch
            def recorder(folder,prefix):
                hw.recording(NS(data=json.dumps(dict(bag_dir=folder,bag_prefix=prefix))), 'rc_session')
                return NS(success=True, deferred=False, active_bag_dir=folder, active_bag_prefix=prefix)
            ctx.enter_context(patch.object(rospy,'ServiceProxy',return_value=recorder))
            def signals():
                for key in hw.inputs.ttl:
                    hw.receive(NS(data='LOW',child_frame_id='uav_control'),key)
                hw.receive(NS(connected=True,armed=False,mode='POSCTL'),'/mavros/state')
                hw.receive(NS(landed_state=1),'/mavros/extended_state')
                hw.receive(NS(data='IDLE'),'/uav/state')
                hw.receive(NS(data=True),'/uav/ready')
                hw.receive(NS(data='1'),'/uav/_ego/status')
                hw.receive(NS(data=0),'/winch/duty')
                hw.receive(NS(data=1.),'/winch/distance')
                hw.receive(NS(data='OFF' if hw.mode.publish.called and hw.mode.publish.call_args.args[0] == 'OFF' else 'LOW'),'/winch/state')
                hw.receive(NS(data='state=IDLE bags=0 last=- rc_valid=True healthy=True'),'/rc_record/status')
                hw.receive(NS(data=json.dumps(dict(valid=True,state='LOCALIZED',map=h.base.mapping.name))),'/uav_reloc/status')
                for key, msg in bridge.items():
                    hw.receive(msg, key)
                hw.rest_since = time.monotonic()-h.UGV['stopped_s']
            tasks = {task['id']: task for task in app.data['tasks']}
            signals()
            hw.ugv_state = 'IDLE'
            rest = hw.rest_since
            healthy = hw.module_states()
            self.assertEqual(hw.rest_since, rest)
            self.assertTrue(all(level == 'ok' for level, _ in healthy.values()))
            hw.receive(NS(data='HIGH'), '/winch/state')
            self.assertEqual(hw.module_states(), healthy)
            hw.receive(NS(data=-1), '/winch/duty')
            self.assertEqual(hw.module_states()['绞盘'][0], 'error')
            hw.inputs.latest.pop('/fastlio/odom_world')
            self.assertEqual(hw.module_states()['定位融合'][0], 'warn')
            for task_id in ('uav_test7',)*2:
                t = tasks[task_id]
                signals()
                launched.clear()
                killpg.reset_mock()
                track = t.get('ugvTrack')
                if track:
                    status.map_id, status.floor_id = str(track['map_id']), str(track['floor_id'])
                master.return_value.getSystemState.return_value = [[],[],[]]
                b = dict(taskId=t['id'],revision=t['revision'],id=uuid.uuid4().hex,session=app.session,
                         mapKey=t['mapKey'],protocol=PROTOCOL,confirmed=True)
                app.command('prepare',b)
                self.assertEqual(app.active['state'],'preparing',app.active)
                self.assertEqual(len(launched),3 if t['id'] in SCAN else 2)
                self.assertTrue(t['dllObserver'])
                self.assertIn('start_observer.sh', launched[0][4])
                observer = hw.observer.process
                exited = cam.call_count == 1
                if exited:
                    observer.poll.return_value = 1  # Optional process can exit before READY.
                    hw.observer.announce()
                    self.assertIn('note', hw.observer.marker)
                self.assertEqual(hw.observer.marker['run'], str(hw.trip_directory))
                self.assertIn('relative_follow:='+('true' if t['id']=='uav_test7' else 'false'),launched[-1])
                self.assertFalse(any(a.startswith('roof_follow:') for a in launched[-1]))
                self.assertEqual(hw.record['rc_session'][1]['bag_prefix'],t['id'])
                master.return_value.getSystemState.return_value = [[('/mavros/setpoint_raw/local',['/uav'])],[],[]]
                app.tick()
                self.assertEqual(app.active['state'],'prepared',app.active)
                app.command('submit',b)
                signals()
                app.tick()
                self.assertEqual(launched[-1][-1],t['id'],app.active)
                app.child.poll.return_value = 0
                modules = list(hw.aux.values())
                app.tick()
                signals()
                app.tick()
                signals()
                app.tick()
                self.assertIsNone(app.active)
                self.assertFalse(hw.aux)
                self.assertIsNone(hw.observer.process)
                if exited:
                    killpg.assert_not_called()
                else:
                    killpg.assert_called_once_with(observer.pid, signal.SIGINT)
                    observer.wait.assert_called_once()
                self.assertEqual(hw.record['rc_session'][1]['bag_prefix'],'manual_ugv')
                for process in modules:
                    process.send_signal.assert_called_once()
                    process.wait.assert_called_once()
            self.assertEqual(cam.call_count,2)
            for manual in (tasks['uav_manual_ugv'], tasks['uav_manual_fixed']):
                self.assertFalse(manual['dllObserver'])
                hw.fixed = manual['attachProfile'] == 'fixed'
                with patch.object(hw, 'ready'), patch.object(hw, 'recorder'):
                    master.return_value.getSystemState.return_value = [[], [], []]
                    size = len(launched)
                    hw.prepare(manual, root)
                    hw.release()
                    self.assertEqual(len(launched), size)


@unittest.skipIf(rospy is None, '仅隔离 Noetic')
class MapSwitch(unittest.TestCase):
    def setUp(self):
        import console_session
        from console_hardware import base
        self.base = base
        ctx = ExitStack()
        self.addCleanup(ctx.close)
        self.now = 10.
        self.initial = self.health(10.)
        self.loaded = self.health(12.75, floor_id='2')
        ctx.enter_context(patch.multiple(base, own_ugv=False, site=NS(ugv=dict(map_id='1', floor_id='2')),
                                         time=NS(monotonic=lambda: self.now, sleep=lambda _: None)))
        self.manage = ctx.enter_context(patch.object(base, 'manage_ugv'))
        self.ros = ctx.enter_context(patch.object(base, 'rospy'))
        self.ros.is_shutdown.return_value = False
        self.ros.get_time.side_effect = lambda: self.now
        self.ros.wait_for_message.side_effect = [self.initial, self.loaded]
        self.request = self.ros.ServiceProxy.return_value
        self.request.return_value = NS(accepted=True)
        self.stream = ctx.enter_context(patch.object(base, 'Queue')).return_value
        self.stream.empty.return_value = True
        self.events = self.samples()
        def advance(timeout):
            topic, self.now, msg = next(self.events)
            return topic, self.now, msg
        self.stream.get.side_effect = advance

    @staticmethod
    def health(t, **changes):
        fields = dict(header=NS(stamp=rospy.Time.from_sec(t)), connection_gen=3, ws_connected=True,
                      ugv_alive=True, odom_fresh=True, location_ok=True, map_id='1', floor_id='1')
        fields.update(changes)
        return NS(**fields)

    @staticmethod
    def odom(t, speed=0.):
        return NS(header=NS(stamp=rospy.Time.from_sec(t)),
                  twist=NS(twist=NS(linear=NS(x=speed, y=0.), angular=NS(z=0.))))

    def samples(self, fault=None):
        for i in range(12):
            t = 10.+i/4
            if fault and i == 5:
                yield fault
            if i % 2 == 0:
                yield '/ugv/status', t, self.health(t)
            yield '/ugv/state', t, NS(data='IDLE')
            yield '/ugv/odom', t, self.odom(t)
            if i % 4 == 0:
                yield '/mavros/state', t, NS(connected=True, armed=False)
        # 首条着地回执比连续停稳完成晚 0.75 s，期间仍有新轮速。
        yield '/mavros/extended_state', t, NS(landed_state=1)

    def test_confirmed_map_and_generation(self):
        seen = dict(mapId='1', floorId='1', generation=3)
        for field, value in [('generation', 1), ('mapId', '2'), ('floorId', '3')]:
            with self.subTest(field=field):
                self.ros.wait_for_message.side_effect = [self.initial]
                with self.assertRaisesRegex(RuntimeError, '连接已变化|确认时'):
                    self.base.set_map_once(dict(seen, **{field:value}))
        self.ros.wait_for_message.side_effect = [self.loaded]
        self.now = 12.75
        self.base.set_map_once(seen)
        self.request.assert_not_called()

    def test_confirmed_switch_requires_localization(self):
        self.loaded.location_ok = False
        # 已完成加载但定位无效，模拟等待至原有超时。
        self.base.time.sleep = lambda _: setattr(self, "now", self.now + self.base.LIMITS["readiness"]["startup_s"] + 1)
        with self.assertRaisesRegex(RuntimeError, "/ugv/status 未就绪"):
            self.base.set_map_once(dict(mapId="1", floorId="1", generation=3))
        self.request.assert_called_once_with("1", "2", 0)

    def test_late_ground_evidence_and_reuse(self):
        self.base.set_map_once()
        self.request.assert_called_once_with('1', '2', 0)
        self.manage.assert_not_called()
        self.assertFalse(self.base.own_ugv)
        self.assertEqual(self.ros.Subscriber.return_value.unregister.call_count, 5)

    def test_parked_site_must_wait_even_when_map_matches(self):
        with self.base.parking_feedback() as samples:
            self.assertTrue(self.base.wait_parked(samples, self.initial))
        self.assertGreaterEqual(self.now-10., self.base.LIMITS['ugv']['stopped_s'])
        self.assertEqual(self.ros.Subscriber.return_value.unregister.call_count, 5)
        self.request.assert_not_called()
        self.manage.assert_not_called()

    def test_point1_start_checks_wheels_before_auto_without_driving(self):
        base = self.base
        for moving in (True, False):
            with self.subTest(moving=moving), ExitStack() as ctx:
                ctx.enter_context(patch.object(base, 'mapping', None))
                site = base.select_site('mn_point1')
                self.now = 10.
                self.events = self.samples(('/ugv/odom', 11.1, self.odom(11.1, .2)) if moving else None)
                initial = self.health(10.)
                def fill_map(msg):
                    msg.map_id, msg.floor_id = site.ugv['map_id'], site.ugv['floor_id']
                    return msg
                stream = self.events
                self.events = ((topic, ts, fill_map(msg) if topic == '/ugv/status' else msg)
                               for topic, ts, msg in stream)
                ctx.enter_context(patch.dict(base.os.environ, RC_RECORD_CONFIG='mock'))
                ctx.enter_context(patch.object(Path, 'is_file', return_value=True))
                ctx.enter_context(patch.object(base.rosnode, 'get_node_names', return_value=[]))
                for name in ('banner', 'ground', 'show_pair', 'check_ugv'):
                    ctx.enter_context(patch.object(base, name))
                launch = ctx.enter_context(patch.object(base, 'launch'))
                def wait(topic, *args, **kwargs):
                    if topic == '/map/frame_status':
                        return NS(configured=True)
                    if topic == '/ugv/status':
                        return fill_map(initial)
                ctx.enter_context(patch.object(base, 'wait_for', side_effect=wait))
                written = self.ros.Publisher.return_value.publish
                written.reset_mock()
                if moving:
                    with self.assertRaisesRegex(RuntimeError, '未停稳'):
                        base.start()
                    self.assertEqual(written.call_args_list, [call('OFF')])
                else:
                    base.start()
                    self.assertEqual(written.call_args_list, [call('OFF'), call('AUTO')])
                self.assertEqual([c.args[0] for c in launch.call_args_list],
                                 ['场地管理', '坐标桥', '绕线器', '手飞定位', '重定位'])
                self.assertEqual(launch.call_args.args[4:], tuple(site.reloc_args()))
                self.ros.Publisher.assert_called_with('/winch/mode', base.String, queue_size=1)
                self.request.assert_not_called()
                self.manage.assert_not_called()

    def test_abort_even_if_next_sample_recovers(self):
        for fault, reason in [
                (('/ugv/state', 11.1, NS(data='MOVING')), '未空闲'),
                (('/ugv/odom', 11.1, self.odom(11.1, .2)), '未停稳'),
                (('/ugv/odom', 11.1, self.odom(10.)), '时间戳'),
                (('/ugv/odom', 11.6, self.odom(11.6)), '反馈中断'),
                (('/ugv/status', 11.1, self.health(11.1, floor_id='3')), '楼层已变化'),
                (('/ugv/status', 11.1, self.health(11.1, connection_gen=4)), '连接已变化'),
                (('/ugv/status', 11.1, self.health(11.1, odom_fresh=False)), '轮速失效'),
                (('/mavros/state', 11.1, NS(connected=True, armed=True)), '上锁'),
                (('/mavros/extended_state', 11.1, NS(landed_state=2)), '着地')]:
            with self.subTest(reason=reason):
                self.now = 10.
                self.ros.wait_for_message.side_effect = [self.initial]
                self.events = self.samples(fault)
                with self.assertRaisesRegex(RuntimeError, reason):
                    self.base.set_map_once()
                self.request.assert_not_called()
                self.manage.assert_not_called()

    def test_rejected_once_and_cleanup_only_owned_ugv(self):
        self.initial.ugv_alive = False
        self.request.return_value = NS(accepted=False, reason='拒绝切图')
        with self.assertRaisesRegex(RuntimeError, '拒绝切图'):
            self.base.set_map_once()
        self.assertTrue(self.base.own_ugv)
        self.request.assert_called_once()
        with patch.object(self.base.signal, 'signal'), patch.object(self.base, 'banner'):
            self.assertTrue(self.base.cleanup())
        self.assertEqual(self.manage.call_args_list, [call('start'), call('stop')])

    def test_accepted_does_not_bypass_generation_check(self):
        self.loaded.connection_gen += 1
        with self.assertRaisesRegex(RuntimeError, '连接已变化'):
            self.base.set_map_once()
        self.request.assert_called_once()
