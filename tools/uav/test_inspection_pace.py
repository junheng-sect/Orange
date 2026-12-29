"""MN 航段的离线计时、档位切换和随动退出回归，不启动 ROS。"""
from pathlib import Path
from types import SimpleNamespace as NS
from unittest.mock import Mock, patch
import math
import json
import os
import sys
import unittest

import numpy as np
import yaml

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parents[1]/'src/navigation/orange_gates/src')]
from inspection_pace import RowEvidence, inspection_actions, pace_profile, row_profile, verify_profiles
from math_util import line_step, SHORT_LINE_MAX_VEL, SHORT_LINE_MAX_VEL_Z, SHORT_LINE_MAX_ACC, SHORT_LINE_MAX_ACC_Z
from mn_pace import ENV, EXPERIMENT, TIMED, Pace
from node import Control, Node, ZERO, Z


def setup(mode):
    c = NS(**yaml.safe_load((HERE/'uav.yaml').read_text()))
    n = Control(c, mode if isinstance(mode, Pace) else Pace(mode))
    n.state, n.mode = 'HOVER', 'OFFBOARD'
    n.ready = n.armed = n.connected = n.air = True
    n.p = n.measured = Z*.5
    n.actual = (n.p,ZERO,0.)
    n.cancel, n.warn, n.progress, n.send_goal = Mock(), Mock(), Mock(), Mock()
    return n


def sample(n, t):
    n.lio_at = n.status_at = n.ext_at = t
    n.observe_row(t)
    n.move(t, .02)


def climb(mode, action='row'):
    n = setup(mode)
    n.command(10., 'goal', (Z*1.26,0.), inspection=action)
    n.spline_at = 10.
    n.spline = Mock(duration=2., return_value=(Z*1.26,ZERO,ZERO))
    n.measured = n.target.copy()
    for i in range(11):
        sample(n, 11.+i/10)
    return n


class EvidenceTest(unittest.TestCase):
    def test_reset_and_freshness(self):
        e = RowEvidence()
        for t in (10.,10.2,10.2,10.4):
            e.update(t, True, .5)
        self.assertAlmostEqual(e.elapsed, .4)
        for stamp in (11.,10.,float('nan')):
            e.update(stamp, True, .5)
            self.assertEqual(e.elapsed, 0.)
        e.update(12., True, .5)
        e.update(12.1, False, .5)
        self.assertIsNone(e.first)

    def test_elapsed_after_full_execution(self):
        n = climb('timing')
        self.assertEqual(n.state, 'MOVING')
        self.assertEqual(n.phase, 'turn')
        self.assertAlmostEqual(n.evidence.elapsed, 1.)
        n.move(12.05,.02)
        self.assertEqual(n.state, 'MOVING')  # 未收到指令归零后的新帧
        sample(n,12.1)
        self.assertEqual(n.state,'HOVER')
        np.testing.assert_array_equal(n.v,ZERO)
        self.assertEqual(n.progress.call_count,2)

    def test_shadow_keeps_legacy_clock(self):
        n = climb('shadow')
        sample(n,12.1)
        self.assertEqual(n.state,'MOVING')
        self.assertAlmostEqual(n.progress.call_args.kwargs['early_s'],1.)
        sample(n,13.)
        self.assertEqual(n.state,'HOVER')

    def test_invalid_samples_reset(self):
        for what,bad in (('speed',.12*Z),('heading',.5),('measured',Z*.8),('air',False)):
            with self.subTest(what):
                n = climb('fast')
                was = getattr(n,what)
                setattr(n,what,bad)
                sample(n,12.1)
                self.assertEqual(n.evidence.elapsed,0.)
                setattr(n,what,was)
                sample(n,12.2)
                self.assertEqual(n.state,'MOVING')
                for t in (12.5,12.9,13.3):
                    sample(n,t)
                self.assertEqual(n.state,'HOVER')

    def test_stop_and_replan(self):
        n = climb('motion')
        n.stop()
        self.assertIsNone(n.evidence.first)
        self.assertIsNone(n.inspection)
        n.command(13.,'goal',(Z*1.26,0.),inspection='row')
        n.spline_at = 13.8
        n.spline = Mock(duration=2.,return_value=(Z*1.26,ZERO,ZERO))
        n.lio_at = 13.7
        n.observe_row(13.8)
        self.assertIsNone(n.evidence.first)


class InspectionTest(unittest.TestCase):
    def test_timed_midpoint_only_and_new_frame(self):
        self.assertEqual(inspection_actions(TIMED), ('row','row_timed','entry'))
        self.assertEqual(inspection_actions(EXPERIMENT), ('row',))
        for mode in (EXPERIMENT, Pace('fast', 2, 3), Pace('standard')):
            n = setup(mode)
            n.command(10.,'goal',(Z*1.26,0.),inspection='row_timed')
            self.assertEqual(n.state, 'HOVER')
            n.send_goal.assert_not_called()
        end = climb(TIMED)
        middle = climb(TIMED,'row_timed')
        for n in (end,middle):
            n.move(12.04,.02)
            self.assertEqual(n.state,'MOVING')
            sample(n,12.1)
        self.assertEqual(middle.state,'HOVER')
        self.assertEqual(end.state,'MOVING')
        sample(end,13.)
        self.assertEqual(end.state,'HOVER')
        self.assertAlmostEqual(end.progress.call_args.kwargs['after_s'],1.)

    def test_timed_midpoint_invalid_sample_clears_evidence(self):
        n = climb(TIMED,'row_timed')
        n.speed = Z*.11
        sample(n,12.1)
        self.assertIsNone(n.evidence.first)
        n.speed = ZERO
        for t in (12.2,12.5,12.9,13.1):
            sample(n,t)
            self.assertEqual(n.state,'MOVING')
        sample(n,13.3)
        self.assertEqual(n.state,'HOVER')

    def test_timed_midpoint_future_stamp_is_not_a_post_finish_sample(self):
        n = setup(TIMED)
        n.command(10.,'goal',(Z*1.26,0.),inspection='row_timed')
        n.spline_at = 10.
        n.spline = Mock(duration=2.,return_value=(Z*1.26,ZERO,ZERO))
        n.measured = n.target.copy()
        for t in (11.,11.4,11.8):
            sample(n,t)
        n.lio_at = 12.01
        n.observe_row(11.99)
        n.move(12.,.02)
        n.move(12.04,.02)
        self.assertEqual(n.state,'MOVING')
        sample(n,12.1)
        self.assertEqual(n.state,'HOVER')

    def test_timed_row_rejection_matches_only_row_request(self):
        n = setup(TIMED)
        n.command(10., 'goal', (Z*1.26,0.), inspection='row_timed')
        n.pending_segment = (10,20)
        n.on_reject = Mock()
        err = dict(code='GOAL_OCCUPIED', sec=10, nsec=20)
        n.segment_result(dict(err,row=False))
        n.on_reject.assert_not_called()
        n.segment_result(dict(err,row=True))
        self.assertEqual(n.state,'HOVER')
        self.assertEqual(n.phase,'brake')
        self.assertEqual(n.on_reject.call_args.args[0]['inspection'],'row_timed')

    def test_timed_entry_ack_requires_fixed_yaw_and_brake_completion(self):
        n = setup(TIMED)
        n.follow_lease,n.state,n.begin = 'lease','FOLLOWING',10.
        n.rel_feed = Mock()
        n.v = Z*.05
        n.align.t = ZERO
        n.px,n.pv,n.pa = n.actual
        n.rel_yaw_mode = 0
        args = (10.1,'lease',23,10.,[0.,0.,.54,0.])
        self.assertFalse(n.release_entry(*args))
        n.rel_yaw_mode = 1
        self.assertTrue(n.release_entry(*args))
        self.assertEqual(n.phase,'brake')
        n.command(10.11,'goal',(Z*.54,0.),inspection='entry')
        self.assertEqual(n.phase,'brake')
        n.fcu_at = n.px_at = n.ext_at = n.lio_at = 10.1
        for i in range(12):
            n.tick(10.1+.02*i,.02)
        np.testing.assert_array_equal(n.v,ZERO)
        n.progress.assert_not_called()
        n.speed = Z*.11
        n.lio_at = 10.35
        n.tick(10.36,.02)
        n.progress.assert_not_called()
        n.speed = ZERO
        n.lio_at = 10.4
        n.tick(10.4,.02)
        n.tick(10.42,.02)
        n.progress.assert_called_once_with(event='released',lease_id='lease',roof_token=23)
        n.command(10.43,'goal',(Z*.54,0.),inspection='entry')
        self.assertEqual(n.phase,'line')

    def test_timed_entry_only_credits_short_correction(self):
        n = setup(TIMED)
        n.entry = ('lease',23,[0.,0.,.51,0.])
        n.goal_stamp = (10,10)
        n.command(10.,'goal',(Z*.51,0.),inspection='entry')
        for j in range(10):
            sample(n,10.1+.1*j)
        self.assertEqual(n.state,'MOVING')
        self.assertEqual(n.phase,'turn')
        self.assertLess(n.trajectory_end,11.)
        sample(n,11.2)
        self.assertEqual(n.state,'HOVER')
        result = n.progress.call_args.kwargs
        self.assertEqual(result['event'],'entry_arrived')
        self.assertEqual(result['goal_stamp'],(10,10))
        self.assertGreaterEqual(result['observed_s'],n.c.settle_s)
        self.assertLess(result['after_s'],n.c.settle_s)
        # 指令点很近，实测却距下一点 22 cm，必须走普通 EGO 且完整确认。
        n = setup(TIMED)
        n.entry = ('lease',23,[0.,0.,.51,0.])
        n.measured = Z*.29
        n.command(10.,'goal',(Z*.51,0.),inspection='entry')
        self.assertEqual(n.phase,'ego')
        n.send_goal.assert_called_once()
        n.spline_at = 10.
        n.spline = Mock(duration=2.,return_value=(Z*.51,ZERO,ZERO))
        n.measured = n.target.copy()
        for j in range(20):
            sample(n,11.+.1*j)
        self.assertIsNone(n.evidence.first)
        self.assertEqual(n.state,'MOVING')
        sample(n,13.)
        self.assertEqual(n.state,'HOVER')

    def test_d05s2c3_output_requires_bound_import(self):
        env = {ENV:json.dumps(EXPERIMENT.as_dict()), 'ORANGE_MN_TASK':'uav_mn_four',
               'ORANGE_SITE':'mnpq_bclear_level', 'ORANGE_LEVEL_EV':'1'}
        params = {'~mn_pace':EXPERIMENT.mode, '~uav_speed_level':EXPERIMENT.uav_level}
        with patch.dict(os.environ, env, clear=True), \
             patch('node.rospy', NS(get_param=params.get), create=True), \
             self.assertRaisesRegex(ValueError, 'D05S2C3'):
            Node(NS(enable_output=True, relative_follow=True))

    def test_d05s2c3_vertical_only_readback(self):
        pace = EXPERIMENT
        base = setup('standard').c
        c = NS(**pace.follow_config(vars(base)))
        row = row_profile(c, pace)
        for key in ('max_vel', 'max_acc'):
            self.assertAlmostEqual(row[key], .5/math.sqrt(3))
            self.assertAlmostEqual(row[key+'_z'], .75/math.sqrt(3))
        self.assertIs(row['z_only'], True)
        uav = pace_profile(pace, c)
        self.assertAlmostEqual(uav['follow_max_vel'], .675)
        self.assertAlmostEqual(uav['follow_max_acc'], .60)
        saved = {'/uav/pace_profile':uav, '/uav_ego/row_profile':row}
        verify_profiles(c, pace, saved.get)
        # 拒绝缺少分轴能力标志、全轴 S2、只提速度、车机随动未联调的回读。
        legacy = dict(row)
        del legacy['z_only']
        for bad in (legacy, dict(row, z_only=1), row_profile(c, Pace('fast', 2, 3)),
                    dict(row, max_vel=row['max_vel_z']), dict(row, max_acc_z=row['max_acc'])):
            with self.subTest(bad=bad), self.assertRaises(RuntimeError):
                verify_profiles(c, pace, {**saved, '/uav_ego/row_profile':bad}.get)
        for key in ('follow_max_vel', 'follow_max_acc'):
            saved['/uav/pace_profile'] = {**uav, key:getattr(base, key)}
            with self.assertRaises(RuntimeError):
                verify_profiles(c, pace, saved.get)

    def test_d05s2c3_full_settle_and_short_recovery(self):
        n = climb(EXPERIMENT)
        sample(n, 12.9)
        self.assertEqual(n.state, 'MOVING')
        sample(n, 13.)
        self.assertEqual(n.state, 'HOVER')
        self.assertIsNone(n.inspection)
        self.assertEqual(n.progress.call_args.kwargs['after_s'], n.c.settle_s)
        n.send_goal.reset_mock()
        n.command(13.1, 'goal', (Z*1.16, 0.))
        self.assertEqual(n.phase, 'line')
        self.assertIsNone(n.inspection)
        n.send_goal.assert_not_called()

    def test_profile_readback_and_speed_only(self):
        n = setup('motion')
        for level in range(5):
            for v_only in (True,False):
                pace = Pace('fast',uav_level=level,velocity_only=v_only)
                profile = row_profile(n.c,pace)
                self.assertAlmostEqual(profile['max_vel_z'], .5/math.sqrt(3)*pace.uav_scale)
                self.assertAlmostEqual(profile['max_acc_z'], .5/math.sqrt(3)*(1. if v_only else pace.uav_scale))
                saved = {'/uav/pace_profile':pace_profile(pace, n.c), '/uav_ego/row_profile':profile}
                verify_profiles(n.c,pace,saved.get)
                profile['level'] = 9
                with self.assertRaises(RuntimeError):
                    verify_profiles(n.c,pace,saved.get)

    def test_first_yaw_only(self):
        for mode,kind in [('motion','first'),('motion',None),('shadow','first'),('standard',None)]:
            n = setup(mode)
            n.command(10.,'goal',(n.p+.1*Z,.8),inspection=kind)
            n.move(10.1,.02)
            self.assertEqual(n.a>0,kind == 'first' and mode == 'motion')
            self.assertLessEqual(n.a,math.radians(n.c.yaw_rate_deg)*.02)
            self.assertIsNone(n.acc)
        n = setup('motion')
        n.command(11.,'goal',(Z,.8),align=True,inspection='first')
        self.assertEqual(n.state,'HOVER')
        n.command(11.,'goal',(Z,.8),align=True)
        self.assertIsNotNone(n.alignment)
        self.assertIsNone(n.inspection)

    def test_short_limits(self):
        n = setup('motion')
        for delta in (Z*.001,Z*.15,np.array([.15,.1,.01])):
            curve = np.array([line_step(t,ZERO,delta,n.c,trim=True) for t in np.linspace(0,3,301)])
            for j,v,vz in [(1,SHORT_LINE_MAX_VEL,SHORT_LINE_MAX_VEL_Z),(2,SHORT_LINE_MAX_ACC,SHORT_LINE_MAX_ACC_Z)]:
                self.assertLessEqual(np.linalg.norm(curve[:,j,:],axis=1).max(),v+1e-12)
                self.assertLessEqual(abs(curve[:,j,2]).max(),vz+1e-12)
            np.testing.assert_allclose(curve[-1],[delta,ZERO,ZERO])
        self.assertGreater(line_step(.9,ZERO,Z*.001,n.c)[1][2],0.)
        self.assertEqual(line_step(.9,ZERO,Z*.001,n.c,trim=True)[1][2],0.)

    def test_release_only_once_and_brake_before_target(self):
        n = setup('motion')
        n.follow_lease,n.state,n.begin = 'lease','FOLLOWING',10.
        n.rel_feed = Mock()
        n.v = Z*.05
        n.actual = (Z*.2,ZERO,.3)  # 指令与实测位置不相同，不能突然跳回
        target = [0.,0.,.54,0.]
        self.assertFalse(n.release_entry(10.1,'stale',1,10.,target))
        self.assertFalse(n.release_entry(10.1,'lease',1,9.,target))
        self.assertTrue(n.release_entry(10.1,'lease',1,10.,target))
        self.assertFalse(n.release_entry(10.1,'lease',1,10.,target))
        self.assertIn('lease',n.revoked_leases)
        np.testing.assert_allclose(n.p,Z*.5)
        n.command(10.2,'goal',(Z*.54,0.),inspection='entry')
        self.assertIsNone(n.entry)
        self.assertEqual(n.phase,'goal_brake')
        for i in range(10):
            n.move(10.2+i*.02,.02)
        self.assertEqual(n.phase,'line')
        self.assertGreater(n.start[2],.5)

    def test_client_rejects_replay_and_mismatched_target(self):
        fake = {k:Mock() for k in ('rospy','tf2_ros','tf2_geometry_msgs','geometry_msgs.msg',
                                   'mavros_msgs.msg','std_msgs.msg')}
        with patch.dict(sys.modules,fake):
            from uav_client import UAVClient
            u = UAVClient.__new__(UAVClient)
            u.pace = Pace('motion')
            u.guard, u.feedback, u.wait = Mock(), Mock(), Mock()
            goal = (1., 2., .5, 90.)
            u.c, u.pose = setup('motion').c, Mock(return_value=goal)
            u.pub = dict(goal=Mock(), entry_goal=Mock())
            for key, candidate in ((('other',41),goal), (('a',42),goal),
                                   (('a',41),(2.,2.,.5,90.))):
                u.entry = ('a',41,goal)
                with self.assertRaises(RuntimeError):
                    u.goto(*candidate,frame='map',inspection='entry',handoff=key)
            u.pub['entry_goal'].publish.assert_not_called()
            u.entry = ('a',41,goal)
            u.goto(*goal,frame='map',inspection='entry',handoff=('a',41))
            self.assertIsNone(u.entry)
            u.pub['entry_goal'].publish.assert_called_once()
            u.goto(*goal,frame='map',inspection='entry')
            u.pub['goal'].publish.assert_called_once()
            u.pace = TIMED
            with self.assertRaisesRegex(RuntimeError,'缺少'):
                u.goto(*goal,frame='map',inspection='entry')
            u.active_goal = [12,13]
            def receipt(stamp):
                u.pace_feedback(NS(data=json.dumps(dict(event='entry_arrived', goal_stamp=stamp))))
            receipt([11,13])
            self.assertIsNone(u.arrival_receipt)
            receipt([12,13])
            self.assertEqual(u.arrival_receipt,('entry_arrived',[12,13]))

    def test_handoff_failure_stops(self):
        fake = {k:Mock() for k in ('rospy','tf2_ros','tf2_geometry_msgs','geometry_msgs.msg',
                                   'mavros_msgs.msg','std_msgs.msg')}
        with patch.dict(sys.modules,fake):
            from uav_client import FollowSession
            u = Mock(pace=Pace('motion'))
            session = FollowSession(u,NS(yaw_mode=1,YAW_MAP_FIXED=1))
            u.session = session
            session.lease_id = 'unique'
            session.thread = Mock()
            u.follow_receipt.return_value = NS(active=True,lease_id='unique')
            session.prepare_entry(41,[0.,0.,.5,0.])
            u.release_entry.side_effect = TimeoutError
            with self.assertRaises(TimeoutError):
                session.close()
            u.stop.assert_called_once()


if __name__ == '__main__':
    unittest.main()
