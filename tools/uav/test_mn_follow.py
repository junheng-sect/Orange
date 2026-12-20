"""点 1 短程任务，纯仿真，不连接设备。"""
import math
from pathlib import Path
import sys
from types import SimpleNamespace as NS
import unittest
from unittest.mock import MagicMock, Mock, patch, call

import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
sys.path[:0] = [str(HERE), str(HERE/'missions')]
for sub in ('drivers/ugv_bridge', 'localization/map_manager', 'navigation/orange_gates'):
    sys.path.append(str(ROOT/'src'/sub/'src'))
from map_manager.site import load_site
from map_manager.roof import load_roof, check_start_heading, segment, require_clear
from ugv_bridge.ros_client import roof_result, RoofObstacle, UGVRosClient, FRESH
from node import Control
from math_util import rotation
from skills import MissionContext
from roof_route import Corridor, config, controller_config
import mission_mn_follow as mn


class ShortTrip(unittest.TestCase):
    def setUp(self):
        self.site = load_site('mn_follow')
        self.r, self.t, _ = load_roof(self.site)
        self.cfg = controller_config(self.site)
        self.pnc = config('tools/ugv/pnc.yaml')

    def test_route_identity_and_start(self):
        p = self.r['start']
        self.assertAlmostEqual(math.dist(p[:2], self.t['points'][1][:2]), 2.)
        check_start_heading([.036,.101,-.0102],p[2],self.pnc)
        for bad in ([float('nan'),0.,p[2]], [*p[:2],math.pi]):
            with self.assertRaises(ValueError):
                check_start_heading(bad,p[2],self.pnc)
        require_clear(self.t,self.t['points'],self.pnc)
        self.t['grid']['data'] = [-1]*len(self.t['grid']['data'])
        with self.assertRaises(ValueError):
            require_clear(self.t,self.t['points'],self.pnc)

    def client(self):
        # 实际构造客户端，只替换 ROS 传输。此前模拟测试跳过了预紧前的车位检查。
        modules = {'rospy': Mock(), 'geometry_msgs.msg': Mock(), 'nav_msgs.msg': Mock(),
                   'std_msgs.msg': Mock(), 'ugv_bridge.msg': Mock()}
        with patch.dict(sys.modules, modules):
            car = UGVRosClient(self.t, self.pnc)
        car.receive(NS(ws_connected=True, ugv_alive=True, connection_gen=1, location_ok=True,
                       pose_fresh=True, odom_fresh=True, map_id=self.t['map_id'],
                       floor_id=self.t['floor_id']), 'status')
        car.receive(NS(data='IDLE'),'state')
        car.receive(NS(data='v1 0 READY'),'roof_state')
        p = NS(x=.036, y=.101, z=0.)
        q = NS(x=0., y=0., z=0., w=1.)
        car.receive(NS(pose=NS(position=p,orientation=q)), 'pose')
        twist = NS(linear=NS(x=0.),angular=NS(z=0.))
        car.receive(NS(twist=NS(twist=twist)), 'odom')
        return car

    def test_real_client_stationary_start_and_landing(self):
        car = self.client()
        p = car.pose.pose.position
        twist = car.odom.twist.twist
        self.assertGreater(math.dist((p.x,p.y),self.r['start'][:2]),self.pnc['goal_xy_tol'])
        start = mn.require_stationary(car)
        self.assertEqual(start,(p.x,p.y,0.))
        goal = segment(start,self.r['distance_m'])[1]
        with self.assertRaisesRegex(ValueError,'降落点'):
            mn.require_stationary(car,landing_goal=goal)
        p.x,p.y = goal[:2]
        mn.require_stationary(car,landing_goal=goal)
        twist.linear.x = .1
        with self.assertRaisesRegex(RuntimeError,'未停稳'):
            mn.require_stationary(car)

    def dispatch(self, state='IDLE'):
        car = self.client()
        car.receive(NS(data=state),'state')
        car.receive(NS(data='v1 11 ARRIVED'),'roof_state')
        ros = Mock()
        ros.Time.now.return_value.to_nsec.return_value = 12
        path = NS(header=NS(), poses=[])
        modules = {'rospy':ros, 'nav_msgs.msg':NS(Path=lambda: path),
                   'geometry_msgs.msg':NS(PoseStamped=MagicMock())}
        with patch.dict(sys.modules, modules), patch.object(car,'connected',return_value=True):
            car.send_path(self.t['points'])
        car.pub['roof_path'].publish.assert_called_once_with(path)
        return car

    def test_first_check_before_callback(self):
        for state in ('IDLE','ARRIVED'):
            car = self.dispatch(state)
            self.assertIsNone(car.check_ride())
            self.assertFalse(car.wait_arrived(0))
            car.receive(NS(data='v1 12 MOVING'),'roof_state')
            self.assertEqual(car.check_ride(),'MOVING')
            self.assertFalse(car.wait_arrived(0))
            car.receive(NS(data='MOVING'),'state')
            car.receive(NS(data='v1 12 OBSTACLE'),'roof_state')
            with self.assertRaises(RoofObstacle):
                car.check_ride()

    def test_dispatch_preserves_feedback_expiry(self):
        for key in ('pose','odom','state','roof_state'):
            car = self.dispatch()
            car.at[key] -= FRESH+1
            with self.assertRaises(RuntimeError):
                car.check_ride()
        car = self.dispatch()
        car.sent_at -= FRESH+1
        with self.assertRaisesRegex(RuntimeError,'本趟行车回执'):
            car.check_ride()

    def test_warehouse_and_odom_both_required(self):
        c = Control(NS(**self.cfg))
        self.assertFalse(c.inside(np.zeros(3)))
        c.map_tf = np.eye(3), np.array([2.45,4.45,.65])
        self.assertTrue(c.inside(np.array([2.,0.,1.85])))
        self.assertFalse(c.inside(np.array([0.,4.,1.])))
        self.assertFalse(c.inside(np.array([11.,0.,1.])))
        c.map_tf = np.eye(3), np.array([0.,0.,6.])
        self.assertFalse(c.inside(np.array([0.,0.,1.1])))
        old = Control(NS(**config('tools/uav/uav.yaml')))
        old.map_tf = np.eye(3), np.zeros(3)
        self.assertFalse(old.inside(np.array([0.,0.,1.8])))

    def test_unobserved_or_occupied_volume_refused(self):
        import tempfile
        with tempfile.TemporaryDirectory() as d:
            prior = Path(d)/'prior'
            cells = np.ones((120,90,90), np.uint8)
            prior.write_bytes(b'EGO_PRIOR_1 uav_map 0.05 1 -3 -1 120 90 90\n'+cells.tobytes())
            c = Corridor(self.site,self.t,prior)
            c.check(self.r['start'])
            start = [.036,.101,-.0102]
            self.assertEqual(c.check(start),segment(start,2.))
            with self.assertRaisesRegex(ValueError,'车头方向'):
                c.check([.036,.101,math.pi])
            # 只在 +Y 投影扩出的边缘放障碍，水平地图的名义检查仍可通过。
            c.cells[99,46,55] = 2
            c.check(self.r['start'])
            angle = math.radians(.9)/2
            r = rotation([math.sin(angle),0.,0.,math.cos(angle)])
            with self.assertRaisesRegex(ValueError,'占用'):
                c.check(self.r['start'], (0.,0.,.418), (r, np.zeros(3)))
            c.cells[99,46,55] = 1
            for value in (0,2):
                c.cells[70,46,55] = value
                with self.assertRaises(ValueError):
                    c.check(self.r['start'])

    def test_receipt_belongs_to_trip(self):
        self.assertIsNone(roof_result('v1 11 OBSTACLE',12))
        self.assertEqual(roof_result('v1 12 ARRIVED',12),'ARRIVED')
        with self.assertRaises(RoofObstacle):
            roof_result('v1 12 OBSTACLE',12)
        for msg in ('', 'MOVING', 'v1 12 CANCELLED','v1 12 REJECTED'):
            with self.assertRaises(RuntimeError):
                roof_result(msg,12)

    def test_endpoint_needs_trip_and_continuous_stop(self):
        car = self.dispatch()
        car.receive(NS(data='ARRIVED'),'state')
        with self.assertRaisesRegex(RuntimeError,'到站回执'):
            mn.confirmed_endpoint(car,self.t['points'][-1])
        car.receive(NS(data='v1 12 ARRIVED'),'roof_state')
        with self.assertRaisesRegex(RuntimeError,'停稳证据'):
            mn.confirmed_endpoint(car,self.t['points'][-1])

    def simulate(self, outcome):
        uav, car, winch, inputs, corridor = MagicMock(), Mock(), Mock(), Mock(), Mock()
        ctx = MissionContext(uav,car,winch,feedback=Mock())
        uav.fcu.connected, uav.fcu.armed, uav.ext.landed_state = True,False,1
        uav.c.arrival_m = self.cfg['arrival_m']
        uav.c.arrival_deg = self.cfg['arrival_deg']
        uav.c.short_leg_m = self.cfg['short_leg_m']
        uav.measure_roof_offset.return_value = ((0,0,.4),0.)
        uav.transform.return_value = (np.eye(3), np.zeros(3))
        uav.pose.side_effect = lambda frame, ugv=False: (0.,0.,.2 if ugv else (2.5 if uav.takeoff.called else .65),0.)
        uav.roof_goal.return_value = ((0.,0.,2.5,0.),2.3)
        uav.follow_ugv.return_value.__enter__.return_value = NS(lease_id='confirmed')
        car._closed, car.state = False, 'ARRIVED'
        car.roof_token = 12
        car.odom.twist.twist.linear.x = car.odom.twist.twist.angular.z = 0.
        car.pose, car.pnc = self.client().pose, self.pnc
        p, q = car.pose.pose.position, car.pose.pose.orientation
        p.x, p.y, angle = self.t['points'][-1]
        q.z, q.w = math.sin(angle/2), math.cos(angle/2)
        car.wait_arrived.return_value = True
        car.check_ride.return_value = 'ARRIVED'
        if outcome:
            car.check_ride.side_effect = outcome
        corridor.check.return_value = self.t['points']
        inputs.get.side_effect = lambda k: NS(data={'/winch/state':'LOW','/winch/duty':0,'/winch/distance':1.}[k])
        with patch.object(mn,'wait_recording'), patch.object(mn,'require_stationary',return_value=self.r['start']), \
                patch('skills.time.sleep'), patch('skills.time.monotonic',side_effect=range(100)):
            self.ctx = ctx
            return mn.run(ctx,self.r,corridor,inputs)

    def test_arrival(self):
        self.assertTrue(self.simulate(None))
        uav = self.ctx.uav
        uav.takeoff.assert_called_once_with(1.85)
        uav.goto.assert_not_called()
        self.ctx.ugv.send_path.assert_called_once_with(self.t['points'])
        self.assertEqual(uav.roof_goal.call_args.args[0], (0,0,.4))
        self.assertEqual(uav.follow_ugv.call_args.args[0], (0,0,.4))
        self.assertAlmostEqual(uav.follow_ugv.call_args[0][1],2.3)
        uav.land.assert_called_once_with(.1,precision=True)
        self.assertEqual(self.ctx.winch.mode.call_args,call('OFF'))
        self.ctx.feedback.assert_any_call('FOLLOWING', '小车到站，正在核实连续停稳',
                                          ugv_state='ARRIVED', roof_token=12)

    def test_obstacle_no_auto_resume_or_landing(self):
        self.assertFalse(self.simulate(RoofObstacle()))
        self.ctx.ugv.stop.assert_called_once()
        self.ctx.uav.land.assert_not_called()
        self.assertEqual(self.ctx.winch.mode.call_args,call('AUTO'))
        self.assertEqual(self.ctx.feedback.call_args[0][0],'OBSTACLE')

    def test_other_fault_off(self):
        with self.assertRaises(RuntimeError):
            self.simulate(RuntimeError('失联'))
        self.assertTrue(self.ctx.ugv.stop.called)
        self.ctx.uav.land.assert_not_called()
        self.assertEqual(self.ctx.winch.mode.call_args,call('OFF'))
