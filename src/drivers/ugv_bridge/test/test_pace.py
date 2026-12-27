"""MN 停稳预累计的纯本机时序与故障测试。"""
from pathlib import Path
import math
import sys
import unittest
from types import SimpleNamespace as NS

ROOT = Path(__file__).resolve().parents[4]
sys.path.extend(str(ROOT/k) for k in ['src/drivers/ugv_bridge/src', 'src/navigation/orange_gates/src'])
from ugv_bridge.pace import RestWindow, decode_pace
from ugv_bridge.ros_client import Arrival
from orange_gates import DIGEST


class PaceTest(unittest.TestCase):
    def test_decode(self):
        msg = f'pace1 {DIGEST} 5 1200000000 11 REST'
        self.assertEqual(decode_pace(msg, DIGEST), (5,1200000000,11,'REST'))
        for invalid in [None, 'mn1 5 ARRIVED', msg+' 5', msg.replace('REST','READY'),
                        msg.replace(DIGEST,'old'), msg.replace(' 11 ',' 0 '),
                        msg.replace('1200000000','0'), msg.replace('1200000000','-20')]:
            self.assertIsNone(decode_pace(invalid,DIGEST))

    def test_no_early_release(self):
        for apply in (False,True):
            a = Arrival({'rest_hold_s':2.})
            a.observe_rest(3,1.,apply=apply)
            a.on_state('MOVING')
            twist = NS(linear=NS(x=0.),angular=NS(z=0.))
            for i in range(34):
                t = 1.+i/10
                stage = 'MOVING' if i<2 else 'REST' if i<12 else 'ARRIVED'
                state = 'ARRIVED' if stage == 'ARRIVED' else 'MOVING'
                a.on_state(state)
                a.window.feed(t,3,round(t*1e9),i+1,stage)
                a.update(t,state,None,twist)
                self.assertEqual(a.done, i >= (22 if apply else 32))
            self.assertAlmostEqual(a.shadow_credit,1.)
            if apply:
                self.assertAlmostEqual(a.applied_credit,1.)
            else:
                self.assertIsNone(a.applied_credit)
            a.on_state('MOVING')
            self.assertFalse(a.done)
            self.assertIsNone(a.window.first)

    def test_missing_source_stream_keeps_old_wait(self):
        a = Arrival({'rest_hold_s':2.})
        a.observe_rest(3,1.,apply=True)
        a.on_state('MOVING')
        twist = NS(linear=NS(x=0.),angular=NS(z=0.))
        for i in range(21):
            a.on_state('ARRIVED')
            a.update(i/10,'ARRIVED',None,twist)
            self.assertEqual(a.done, i==20)
        self.assertIsNone(a.applied_credit)
        a.reset(None)
        self.assertIsNone(a.window)

    def test_restart_after_gap_speed_or_wrong_token(self):
        for bad in ('wrong','skip','same','back','gap','slow_clock','motion','lost'):
            with self.subTest(bad=bad):
                w = RestWindow(42,2.,1.,.5)
                for i in range(25):
                    stamp = 10**9+i*10**8
                    stage = 'REST' if i<10 else 'ARRIVED'
                    if i==13:
                        if bad=='lost':
                            continue
                        if bad=='back':
                            stamp-=2*10**8
                        if bad=='same':
                            stamp-=10**8
                        if bad=='motion':
                            stage='MOVING'
                    w.feed(i/10+(.6 if bad=='gap' and i>=13 else 0.),
                           7 if bad=='wrong' and i==13 else 42,
                           stamp//2 if bad=='slow_clock' else stamp,
                           i+1+int(bad=='skip' and i>=13),stage)
                self.assertEqual(w.eligible(2.4,1.),0.)

    def test_rest_must_have_ended_at_official_arrival(self):
        w = RestWindow(42,2.,1.,.5)
        for i in range(36):
            t=1.+i/10
            stamp=round(t*1e9)
            credit = w.feed(t,42,stamp,i+1,'REST' if i<25 else 'ARRIVED')
            if i < 25:
                self.assertEqual(credit,0.)
            elif i<35:
                self.assertEqual(w.eligible(t,3.5),0.)
        self.assertEqual(credit,1.)
        self.assertEqual(w.eligible(4.5,3.5),1.)
        self.assertEqual(w.eligible(5.1,3.5),0.)
        self.assertEqual(w.feed(math.nan,42,stamp,37,'REST'),0.)

    def test_live_wheel_speed_disagrees_with_auxiliary(self):
        for bad in ('v','w','nan','infinite','missing'):
            with self.subTest(bad=bad):
                a = Arrival({'rest_hold_s':2.})
                a.observe_rest(42,1.,apply=True)
                for i in range(25):
                    t=1.+i/10
                    phase='REST' if i<10 else 'ARRIVED'
                    a.window.feed(t,42,round(t*1e9),i+1,phase)
                    if i == 13 and bad=='missing':
                        continue
                    state='MOVING' if i<10 else 'ARRIVED'
                    a.on_state(state)
                    v, w = 0.,0.
                    if i == 13:
                        v = {'v':.2,'nan':math.nan,'infinite':math.inf}.get(bad,0.)
                        w = .2 if bad=='w' else 0.
                    a.update(t,state,None,NS(linear=NS(x=v),angular=NS(z=w)))
                if bad != 'missing':
                    self.assertFalse(a.done)
                else:
                    self.assertTrue(a.done)  # 权威源序号全，接收间隔仍在新鲜度内
