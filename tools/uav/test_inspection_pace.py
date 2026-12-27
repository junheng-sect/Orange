"""MN 航段的离线计时、档位切换和随动退出回归，不启动 ROS。"""
from pathlib import Path
from types import SimpleNamespace as NS
from unittest.mock import Mock, patch
import math
import sys
import unittest

import numpy as np
import yaml

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parents[1]/'src/navigation/orange_gates/src')]
from inspection_pace import RowEvidence, pace_profile, row_profile, verify_profiles
from math_util import line_step, SHORT_LINE_MAX_VEL, SHORT_LINE_MAX_VEL_Z, SHORT_LINE_MAX_ACC, SHORT_LINE_MAX_ACC_Z
from mn_pace import Pace
from node import Control, ZERO, Z


def setup(mode):
    c = NS(**yaml.safe_load((HERE/'uav.yaml').read_text()))
    n = Control(c, Pace(mode))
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


def climb(mode):
    n = setup(mode)
    n.command(10., 'goal', (Z*1.26,0.), inspection='row')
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
