"""模拟传输和单调时钟，使用真实地面路线、客户端、录包监护及到站逻辑。"""
import itertools
import math
from pathlib import Path
import sys
from types import SimpleNamespace as NS
import unittest
from unittest.mock import Mock, patch

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
sys.path[:0] = [str(HERE), str(HERE/'missions'), str(ROOT)]
for sub in ('drivers/ugv_bridge','localization/map_manager','navigation/orange_gates'):
    sys.path.append(str(ROOT/'src'/sub/'src'))
from map_manager.site import load_site
from map_manager.roundtrip import ROUNDTRIP, check_route, load_roundtrip
from ugv_bridge import ros_client
import mission_mn_roundtrip as rt


class GroundTest(unittest.TestCase):
    def setUp(self):
        self.track, _ = load_roundtrip(load_site('mn_four'))
        self.pnc = rt.config('tools/ugv/pnc.yaml')
        self.start = list(self.track['points'][0])
        self.start[0] += .15  # 超过旧点 1 的 5 cm 范围
        self.start[2] += .01

    def test_geometry(self):
        check_route(self.track,self.start,self.pnc)
        self.assertAlmostEqual(self.track['length_m'],55.523615,places=5)
        for pos in ((.0206,.1075,-.02449),(.022,.110,-.0245),self.start):
            run = check_route(self.track,pos,self.pnc)
            self.assertEqual(run[3][:2],list(pos[:2]))
            self.assertEqual(run[4],list(pos))
            self.assertEqual(run[1][:2],self.track['points'][1][:2])
        for bad in [[-9.,0.,0.],[*self.start[:2],math.pi]]:
            with self.assertRaises(ValueError):
                check_route(self.track,bad,self.pnc)
        g = self.track['grid']
        for val in (-1,100):
            i = int((14-g['origin'][0])/g['resolution'])
            j = int((-.3-g['origin'][1])/g['resolution'])
            g['data'][j*g['width']+i] = val
            with self.assertRaisesRegex(ValueError,'未知或占据'):
                check_route(self.track,self.start,self.pnc)

    def test_monitor_with_actual_simple_profile(self):
        cfg = rt.config('tools/uav/rc_record_simple.yaml')['rc_bag_recorder']
        modules = {k:Mock() for k in ('rospy','geometry_msgs.msg','mavros_msgs.msg','nav_msgs.msg',
                                       'std_msgs.msg','map_manager.msg')}
        def monitor(config):
            modules['rospy'].get_param.side_effect = {'/rc_bag_recorder':config}.get
            return rt.GroundMonitor(NS(mapping=Path('warehouse')),lambda:False)
        with patch.dict(sys.modules,modules), patch.dict(rt.os.environ,ORANGE_TRIP_FOLDER='/test/trip'):
            for profile in (cfg,dict(cfg,active_high=True)):
                m = monitor(profile)
                lo = NS(channels=[0]*5+[cfg['rc_threshold']-1])
                hi = NS(channels=[0]*5+[cfg['rc_threshold']])
                self.assertFalse(m.high(lo))
                self.assertTrue(m.high(hi))
                m.record.path = '/test/trip/main.bag'
                m.save(lo,'/mavros/rc/in')
                m.save(hi,'/mavros/rc/in')
                self.assertTrue(m.release.is_set())
            for bad in (dict(active_high=False),dict(rc_channel=7),dict(rc_threshold=None),
                        dict(rc_topic='/other'),dict(active_high='false')):
                with self.subTest(bad=bad), self.assertRaisesRegex(RuntimeError,'CH6'):
                    monitor(dict(cfg,**bad))

    def test_level_diagnostics_do_not_stop_the_car(self):
        from scripts.rc_record.recording_registry import quality_rules
        import json
        topics = {'/fastlio/odom_world_raw','/fastlio/level_start','/fastlio/velocity_world',
                  '/mavros/vision_pose/pose_cov','/mavros/estimator_status'}
        self.assertTrue(topics.isdisjoint(rt.STREAMS))
        rules = quality_rules(ROUNDTRIP,requested=topics)
        self.assertFalse(any(rules.get(k,{}).get('required') for k in topics))
        m = rt.GroundMonitor.__new__(rt.GroundMonitor)
        m.cancelled = lambda:False
        m.grounded = m.localized = lambda *args:True
        m.release, m.record = rt.Event(), Mock()
        m.record.observe.return_value = True
        m.base, m.threshold = NS(map_valid=lambda _:True), 1650
        now = rt.time.monotonic()
        m.latest = {'/rc_record/health':(now,NS(data='{}')), '/rc_record/session':(now,NS(data='{}'))}
        data = {'/winch/state':NS(data='OFF'),'/winch/duty':NS(data=0),'/map/status':NS(),
                '/mavros/rc/in':NS(channels=[1900]*6),'/rc_record/status':NS(data='state=REC')}
        for i,(topic,frame) in enumerate(zip(rt.ODOM,('uav_odom','px4_map'))):
            pose = NS(position=NS(x=0.,y=0.,z=100.*i),orientation=NS(x=0.,y=0.,z=i,w=1-i))
            data[topic] = NS(header=NS(frame_id=frame,stamp=NS(to_sec=lambda:1.)),pose=NS(pose=pose))
        m.get = data.__getitem__
        self.assertTrue(m.check())
        m.latest['/rc_record/health'] = (now,NS(data=json.dumps({'state':'ok','topics':[]})))
        self.assertTrue(m.check())

    def test_recording(self):
        folder = '/test/trip'
        session = dict(bag_dir=folder, bag_prefix=ROUNDTRIP, recording=False)
        idle = 'state=IDLE bags=0 last=- rc_valid=True healthy=True'
        rec = rt.Recording(folder)
        with self.assertRaises(RuntimeError):
            rec.observe(session,idle,True,0,{})
        self.assertFalse(rec.observe(session,idle,False,0,{}))
        path = folder+'/'+ROUNDTRIP+'_000001.bag'
        session.update(active_bag_path=path,recording=True)
        status = f'state=REC bags=1 last={path} rc_valid=True healthy=True'
        def health(n):
            return dict(recording=True,bag_path=path,state='ok',
                        topics=[dict(topic=k,written=n,connected=True) for k in rt.STREAMS])
        self.assertFalse(rec.observe(session,status,True,1,{}))
        self.assertFalse(rec.observe(session,status,True,2,health(10)))
        self.assertTrue(rec.observe(session,status,True,3,health(20)))
        self.assertTrue(rec.observe(session,status,True,3,health(20)))
        for i,(ses,st,high,h) in enumerate([
                (session,status,True,health(20)), (session,status,False,health(30)),
                (session,idle,True,health(30)),(session,status,True,dict(health(30),topics=[])),
                (session,status,True,dict(health(30),bag_path='/other.bag')),
                (dict(session,bag_dir='/old'),status,True,health(30)),
                (session,status,True,dict(health(30),state='bad'))]):
            with self.subTest(i=i), self.assertRaises(RuntimeError):
                rec.observe(ses,st,high,i+4,h)

    def simulate(self, fault=None):
        modules = {k:Mock() for k in ('rospy','geometry_msgs.msg','nav_msgs.msg','std_msgs.msg','ugv_bridge.msg')}
        clock = NS(now=10.)
        clock.monotonic = lambda: clock.now
        stamps = itertools.count(100)
        modules['rospy'].Time.now.side_effect = lambda: NS(to_nsec=lambda value=next(stamps): value)
        modules['rospy'].Publisher.side_effect = lambda *a,**k: Mock()
        modules['nav_msgs.msg'].Path.side_effect = lambda:NS(header=NS(), poses=[])
        modules['geometry_msgs.msg'].PoseStamped.side_effect = lambda header:NS(header=header,
            pose=NS(position=NS(),orientation=NS(x=0.,y=0.)))
        with patch.dict(sys.modules,modules), patch.object(ros_client,'time',clock), patch.object(rt,'time',clock):
            state = NS(pose=self.start, name='IDLE', result='READY', active=None)
            def guard():
                if fault == 'rc' and state.name=='MOVING':
                    raise RuntimeError('CH6')
                return True
            self.car = car = rt.RoundtripCar(self.track,self.pnc,guard)
            car.connected = Mock(return_value=True)
            def receive(dt):
                clock.now += dt
                x,y,a = state.pose
                car.receive(NS(ws_connected=True,ugv_alive=True,connection_gen=4,location_ok=True,
                               pose_fresh=True,odom_fresh=True,map_id=self.track['map_id'],
                               floor_id=self.track['floor_id']), 'status')
                car.receive(NS(data=state.name),'state')
                car.receive(NS(data=f'v1 {car.roof_token or 0} {state.result}'),'roof_state')
                car.receive(NS(pose=NS(position=NS(x=x,y=y,z=0.),
                                       orientation=NS(x=0.,y=0.,z=math.sin(a/2),w=math.cos(a/2)))),'pose')
                car.receive(NS(twist=NS(twist=NS(linear=NS(x=0.,y=0.),angular=NS(z=0.)))),'odom')
            clock.sleep = receive
            self.commands = []
            def sent(msg):
                self.assertEqual(len(msg.poses),2)
                self.assertEqual(msg.header.frame_id,'ugv_map')
                self.commands.append((clock.now,car.roof_token,list(car.goal)))
                state.name = state.result = 'MOVING'
                state.active = clock.now
                receive(.01)
                if fault == 'obstacle':
                    state.result = 'OBSTACLE'
                    receive(.01)
                if fault == 'lost':
                    car.dead = True
            car.pub['roof_path'].publish.side_effect = sent
            def advance(timeout):
                if state.name=='MOVING' and clock.now-state.active >= (100 if car.leg%2 else 6):
                    state.name = state.result = 'ARRIVED'
                    state.pose = list(car.goal)
                    if fault == 'miss':
                        state.pose[0] += .1
                receive(.1)
            car.cv.wait = advance
            receive(0.)
            self.events = []
            def event(phase,msg,**kw):
                self.events.append((phase,kw))
            rt.run(car,guard,event)

    def test_level_ev_short_turn_and_measured_return(self):
        site = load_site('mn_four_level')
        old, _ = load_roundtrip(site)
        self.track, _ = load_roundtrip(site, level_ev=True)
        start, turn = self.track['points'][:2]
        self.assertAlmostEqual(math.dist(start[:2], turn[:2]), 20.)
        self.assertEqual(turn[2], old['points'][1][2])
        self.assertAlmostEqual(turn[0], 19.975153103)
        self.assertAlmostEqual(turn[1], -.455598240)
        self.simulate()
        goals = [g for _,_,g in self.commands]
        self.assertEqual([g[:2] for g in goals], [turn[:2], turn[:2], self.start[:2], self.start[:2]])
        self.assertAlmostEqual(goals[-1][2], self.start[2])
        self.assertEqual(sum(event=='SAMPLE_DONE' for event,_ in self.events), 5)

    def test_level_ev_invalid_config_never_uses_long_route(self):
        from map_manager import roundtrip
        site = load_site('mn_four_level')
        cfg = roundtrip.read(site.paths['roundtrip'])
        cfg.pop('level_ev_one_way_m')
        for value in (None, False, 0, -1, 28, math.nan):
            bad = cfg if value is None else dict(cfg, level_ev_one_way_m=value)
            with patch.object(roundtrip, 'read', return_value=bad.copy()), self.assertRaises(ValueError):
                load_roundtrip(site, level_ev=True)
        with self.assertRaises(ValueError):
            load_roundtrip(load_site('mn_four'), level_ev=True)

    def test_two_long_runs(self):
        self.simulate()
        holds = [m['hold_s'] for name,m in self.events if name=='SAMPLE_DONE']
        self.assertEqual(len(holds),5)
        self.assertTrue(all(5 <= s < 5.1 for s in holds))
        self.assertEqual([t for _,t,_ in self.commands],[100,101,102,103])
        self.assertGreaterEqual(self.commands[1][0]-self.commands[0][0],105)
        self.assertGreaterEqual(self.commands[3][0]-self.commands[2][0],105)
        goals = [g for _,_,g in self.commands]
        self.assertEqual(goals[0][:2],goals[1][:2])
        self.assertEqual(goals[2][:2],goals[3][:2])
        self.assertEqual(goals[2][:2],self.start[:2])
        self.assertAlmostEqual(goals[-1][2],self.start[2])
        self.assertEqual(self.events[-1][0],'PARKED')
        car = self.car
        car.pub['stop'].publish.assert_not_called()
        car.pub['path'].publish.assert_not_called()
        with self.assertRaises(RuntimeError):
            car.target(self.start)

    def test_abort_no_followup(self):
        for fault in ('rc','obstacle','lost','miss'):
            with self.subTest(fault=fault):
                with self.assertRaises((RuntimeError,ValueError)):
                    self.simulate(fault)
                self.assertEqual(len(self.commands),1)
                self.car.pub['stop'].publish.assert_called_once()


if __name__ == '__main__':
    unittest.main()
