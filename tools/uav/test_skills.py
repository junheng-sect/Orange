"""动作组合、取消语义和非 ROS 路线预览。"""
from contextlib import contextmanager
from dataclasses import replace
import json
from pathlib import Path
import sys
import tempfile
from types import SimpleNamespace as NS
import unittest
from unittest.mock import MagicMock, Mock, call, patch

import numpy as np
import yaml

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE/'missions')]
import mission_test7 as mission
from skills import (MissionContext, RoofBinding, follow_leg, home_ugv, land_on_roof, mission_guard,
                    prewind, return_to_roof, scan_station, takeoff_from_ugv)
from tether_inspection import inspect_stations
from math_util import rz


class SkillsTest(unittest.TestCase):
    def setUp(self):
        self.log = Mock()
        self.uav, self.ugv, self.winch, self.scan = u, ugv, w, s = MagicMock(), Mock(), Mock(), Mock()
        self.ctx = MissionContext(u, ugv, w, s, feedback=self.log.feedback)
        for name, item in (('uav', u), ('ugv', ugv), ('winch', w), ('scanner', s)):
            self.log.attach_mock(item, name)
        ugv._closed, ugv.state, ugv.loc_score = False, 'ARRIVED', .9
        ugv.wait_arrived.return_value = True
        u.fcu.connected, u.fcu.armed, u.ext.landed_state = True, False, 1
        u.c = NS(short_leg_m=.2, arrival_deg=5.)
        u.pose.return_value = (0., 0., 1., 0.)
        self.roof = RoofBinding((.1, .02, .3), 10.)
        u.measure_roof_offset.return_value = self.roof.offset, self.roof.yaw_offset_deg
        u.roof_goal.return_value = ((1., 2., 1.5, -89.5), 1.3)
        u.transform.return_value = rz(np.pi), np.array([.2,.1,-.15])
        s.results, s.scan_here.return_value = [], True
        self.plan = replace(mission.load_plan(), transfer_pause_s=0.)
        self.sessions = []

        @contextmanager
        def follow(*args, **kwargs):
            lease = str(len(self.sessions)+1)
            self.sessions.append(lease)
            self.log.active(lease)
            try:
                yield NS(lease_id=lease)
            finally:
                self.log.hover(lease)
        u.follow_ugv.side_effect = follow

    def test_test7_order_once_per_dispatch(self):
        def recording(ugv, **kwargs):
            self.log.recording()
        with patch.object(mission, 'wait_recording', recording):
            for _ in range(2):
                self.log.reset_mock()
                mission.run_test7(self.ctx, self.plan)
                events = [c[0] for c in self.log.mock_calls]
                expected = ['uav.wait_ready', 'winch.prewind', 'winch.mode', 'recording', 'ugv.send_goal',
                            'ugv.wait_arrived', 'uav.wait_ready', 'uav.wait_follow_ready', 'uav.measure_roof_offset',
                            'ugv.check_ready', 'uav.wait_arm', 'uav.takeoff', 'uav.hover', 'winch.mode',
                            'scanner.scan_here', 'scanner.scan_here', 'uav.follow_ugv', 'active', 'ugv.send_path',
                            'ugv.wait_arrived', 'hover', 'scanner.scan_here', 'scanner.scan_here',
                            'uav.return_to_roof', 'uav.land', 'winch.mode']
                pos = -1
                for name in expected:
                    pos = events.index(name, pos+1)
                self.winch.prewind.assert_called_once()
                self.assertEqual(self.winch.mode.call_args_list, [call('OFF'),call('AUTO'),call('OFF')])
                self.ugv.send_goal.assert_called_once_with(*self.plan.home_pose)
                self.ugv.send_path.assert_called_once_with(self.plan.ugv_legs[0])
                self.uav.wait_arm.assert_called_once_with(prompt='请保持 CH6 高位录包，在 POSCTL 人工解锁')
                self.uav.takeoff.assert_called_once_with(.7)
                self.uav.hover.assert_called_once_with(3.)
                self.uav.follow_ugv.assert_called_once_with((.1,.02,.3), 1.35, height_frame='uav_map',
                    yaw_mode='map_fixed', yaw_frame='uav_map', yaw_deg=-89.5)
                self.assertEqual(self.uav.goto.call_args_list[2], call(1.,2.,1.5,-89.5,frame='map'))
                self.uav.return_to_roof.assert_called_once_with((.1,.02,.3),10.,1.35,
                    height_frame='uav_map',precision=True)
                self.uav.land.assert_called_once_with(.1,precision=True)
                finish = [item.args[2] for item in self.scan.scan_here.call_args_list]
                np.testing.assert_allclose(finish[1], [-.8,-1.9,1.35])
                self.assertEqual([item.kwargs for item in self.scan.scan_here.call_args_list], [{'retry':True}]*4)
                self.assertEqual(self.uav.goto.call_args.args, self.plan.stations[-1][-1][1])

    def test_armed_or_cancel_during_prewind_no_motion(self):
        for early in (False, True):
            with self.subTest(early=early), patch.object(mission, 'wait_recording') as recording:
                self.uav.fcu.armed = early
                self.winch.prewind.side_effect = KeyboardInterrupt
                with self.assertRaises((KeyboardInterrupt, RuntimeError)):
                    mission.run_test7(self.ctx, self.plan)
                self.ugv.send_goal.assert_not_called()
                self.uav.takeoff.assert_not_called()
                recording.assert_not_called()
                self.winch.mode.assert_called_with('OFF')
        self.winch.prewind.assert_called_once()

    def test_real_prewind_timing_before_recording(self):
        ros, mode, duty = Mock(), Mock(), Mock()
        ros.Publisher.side_effect = [mode, duty]
        ros.is_shutdown.return_value = False
        cfg = yaml.safe_load((HERE.parent/'winch/winch.yaml').read_text())['prewind']
        stamp, events = [0.], []
        def emit(kind, value):
            events.append((kind, value, stamp[0]))
        mode.publish.side_effect = lambda m: emit('mode',m)
        duty.publish.side_effect = lambda d: emit('duty',d)
        self.uav.wait_ready.side_effect = lambda: emit('ready',True)
        def wait_recording(*args, **kwargs):
            emit('record',True)
            raise InterruptedError('模拟等待开包时取消')
        with patch.dict(sys.modules, {'rospy':ros, 'std_msgs.msg':Mock()}):
            import winch_client
            with patch.object(winch_client,'rospy',ros), patch.object(winch_client,'time') as clock, \
                    patch.object(mission,'wait_recording',wait_recording):
                clock.monotonic.side_effect = lambda: stamp[0]
                clock.sleep.side_effect = lambda dt: stamp.__setitem__(0, stamp[0]+dt)
                self.ctx.winch = winch_client.WinchClient()
                with self.assertRaises(InterruptedError):
                    mission.run_test7(self.ctx, self.plan)
        self.assertEqual(events[0][:2],('ready',True))
        i = next(i for i,row in enumerate(events) if row[0]=='record')
        self.assertEqual(events[i-1][:2], ('mode','OFF'))
        self.assertEqual(events[i-2][:2], ('duty',0))
        self.assertAlmostEqual(events[i-1][2]-events[i-2][2],cfg['settle_s'])
        manual = [v for k,v,_ in events[:i-2] if k=='duty']
        self.assertEqual(set(manual),{cfg['duty']})
        self.assertGreaterEqual(events[i-2][2]-events[2][2],cfg['duration_s'])
        self.ugv.send_goal.assert_not_called()

    def test_prewind_early_arm_after_zero(self):
        self.winch.prewind.side_effect = lambda **kw: setattr(self.uav.fcu, 'armed', True)
        with self.assertRaisesRegex(RuntimeError,'上锁'):
            prewind(self.ctx)
        self.winch.mode.assert_called_once_with('OFF')

    def test_guard_preserves_original_and_does_not_decide(self):
        with mission_guard(self.ctx):
            pass
        self.assertEqual(self.log.mock_calls, [])
        self.ugv.stop.side_effect = RuntimeError('断开')
        with self.assertRaisesRegex(InterruptedError, '原始取消'), mission_guard(self.ctx):
            raise InterruptedError('原始取消')
        self.ugv.stop.assert_called_once()
        self.uav.stop.assert_called_once()
        self.winch.mode.assert_called_once_with('OFF')

    def test_cancellation_callback_each_action(self):
        self.ctx.cancelled = lambda: True
        for fn, args, kw in [(prewind, (), {}), (home_ugv, (self.plan.home_pose,), {}),
                (takeoff_from_ugv, (.7,), {}), (follow_leg, (self.roof, [1]), dict(height=1.)),
                (scan_station, (self.plan.stations[0],), {}), (return_to_roof, (self.roof,1.), {}),
                (land_on_roof, (self.roof,1.), {})]:
            with self.subTest(fn=fn), self.assertRaises(InterruptedError):
                fn(self.ctx, *args, **kw)
        self.assertEqual(self.log.mock_calls, [])

    def test_home_and_lost_feedback(self):
        self.assertEqual(home_ugv(self.ctx, self.plan.home_pose), .9)
        self.ugv._closed = True
        self.ugv.wait_arrived.return_value = False
        with self.assertRaises(RuntimeError):
            home_ugv(self.ctx, self.plan.home_pose)
        self.uav.wait_follow_ready.side_effect = TimeoutError()
        with self.assertRaises(TimeoutError):
            takeoff_from_ugv(self.ctx, .7)
        self.uav.wait_arm.assert_not_called()

    def test_no_departure_without_receipt(self):
        self.uav.follow_ugv.side_effect = TimeoutError
        with self.assertRaises(TimeoutError):
            follow_leg(self.ctx, self.roof, [1], height=1.)
        self.ugv.send_path.assert_not_called()

    def test_follow_leg_skips_goto_when_already_above_roof(self):
        self.uav.pose.return_value = (1.03, 1.98, 1.51, -88.0)
        follow_leg(self.ctx, self.roof, [1], height=1.35, pause_s=0.)
        self.uav.goto.assert_not_called()
        self.uav.follow_ugv.assert_called_once()
        self.ugv.send_path.assert_called_once_with([1])
        # 距离小于 short_leg_m 但航向偏差超限时，仍须先 goto 对准航向。
        self.uav.reset_mock()
        self.uav.pose.return_value = (1.03, 1.98, 1.51, -70.0)
        follow_leg(self.ctx, self.roof, [1], height=1.35, pause_s=0.)
        self.uav.goto.assert_called_once_with(1., 2., 1.5, -89.5, frame='map')
        # 距离达到或超过 short_leg_m 时，照常调用 goto。
        self.uav.reset_mock()
        self.uav.pose.return_value = (1.21, 2., 1.5, -89.5)
        follow_leg(self.ctx, self.roof, [1], height=1.35, pause_s=0.)
        self.uav.goto.assert_called_once_with(1., 2., 1.5, -89.5, frame='map')

    def test_abort_after_moving_and_disconnect(self):
        for closed in (True, False):
            self.ugv.state = 'MOVING'
            def wait(_):
                self.ugv.state = 'IDLE'
                self.ugv._closed = closed
                return False
            self.ugv.wait_arrived.side_effect = wait
            with self.assertRaises(RuntimeError), mission_guard(self.ctx):
                follow_leg(self.ctx, self.roof, [1], height=1.)
            self.ugv.stop.assert_called()
            self.uav.stop.assert_called()
            self.winch.mode.assert_called_with('OFF')

    def test_three_legs_no_camera(self):
        self.ctx.scanner = None
        with mission_guard(self.ctx):
            prewind(self.ctx)
            home_ugv(self.ctx, self.plan.home_pose)
            roof = takeoff_from_ugv(self.ctx, .7)
            for a,b in [(1,2),(2,3),(3,1)]:
                follow_leg(self.ctx, roof, [a,b], height=1.35, pause_s=0.)
            land_on_roof(self.ctx, roof, 1.35)
        self.assertEqual(self.sessions, ['1','2','3'])
        self.assertEqual(self.log.hover.call_count, 3)
        self.assertEqual(self.ugv.send_path.call_count, 3)
        self.assertEqual(self.uav.follow_ugv.call_args.kwargs['yaw_deg'], 10.)
        self.scan.scan_here.assert_not_called()
        self.uav.land.assert_called_once_with(.1,precision=True)

    def test_dynamic_station_count_and_track_splits(self):
        with tempfile.TemporaryDirectory() as folder:
            route, track = Path(folder)/'route.yaml', Path(folder)/'track.json'
            for count in (1,3):
                cfg = dict(yaw_deg=22.,stations=[[dict(name=str(i), xyz=[i,0.,1.])] for i in range(count)])
                route.write_text(yaml.safe_dump(cfg))
                data = dict(map_id='x', floor_id='y', breaks=list(range(count)),
                            points=[[i,0.,0.] for i in range(count)])
                track.write_text(json.dumps(data))
                plan = mission.build_plan(cfg, data, transfer_pause_s=0.)
                self.assertEqual(len(plan.ugv_legs), count-1)
                inspect_stations(self.ctx, plan, self.roof)
                self.assertEqual(self.ugv.send_path.call_count, count-1)
                if count > 1:
                    self.assertEqual(plan.ugv_legs[0][-1],plan.ugv_legs[1][0])
            for bad in (dict(breaks=[0,2]),dict(breaks=[0,0,2]),dict(uav_map_sha256='mismatch')):
                track.write_text(json.dumps(dict(data,**bad)))
                with self.assertRaises(ValueError):
                    mission.build_plan(cfg, dict(data,**bad))
