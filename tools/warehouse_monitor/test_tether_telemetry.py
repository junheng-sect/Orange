"""Noetic 消息接口，不连接 Master 或硬件。"""
import base64
import json
import math
from pathlib import Path
from types import SimpleNamespace as NS
import unittest
from unittest.mock import patch

import numpy as np
from monitor import Monitor, quaternion
from live_topics import WINCH_AGE


class TetherTelemetryTests(unittest.TestCase):
    def setUp(self):
        clock = patch("monitor.time.monotonic", return_value=100.)
        self.now = clock.start()
        self.addCleanup(clock.stop)
        self.m = Monitor(Path("/tmp/maps"))
        self.m.map_key = 'map'
        self.m.relocation = (100., True, 'LOCALIZED')
        self.m.solution = (np.array([0., 0., 0., 1.]), np.zeros(3))
        self.m.transform = (100., *self.m.solution)

    def winch(self, key, value, caller='/winch'):
        msg = value if key == 'endpoints' else NS(data=value)
        msg._connection_header = {'callerid': caller}
        self.m.receive_live(msg, '/winch/' + key)

    def test_ego_rejection_details(self):
        self.m.receive_live(NS(data='HOVER'),'/uav/state')
        self.m.receive_live(NS(data='1'),'/uav/_ego/status')
        self.m.receive_live(NS(data=json.dumps(dict(detail='目标被占用'))),'/uav/_ego/rejected')
        self.assertEqual(self.m.snapshot({})['stackHealth']['ego_planner'],
                         dict(ok=False,detail='目标被占用'))

    def test_map_before_base_is_fresh_and_connected(self):
        car = NS(map_id='17', floor_id='29', connection_gen=4, ws_connected=True,
                 header=NS(stamp=NS(to_sec=lambda:100.)))
        with patch("monitor.rospy.get_time", side_effect=lambda:self.now.return_value):
            self.m.receive_live(car, '/ugv/status')
            def actual():
                return self.m.snapshot({})["stackHealth"]["actualMap"]
            self.assertEqual(actual(), dict(mapId='17', floorId='29', generation=4))
            car.ws_connected = False
            self.assertIsNone(actual())
            car.ws_connected = True
            self.now.return_value = 110.
            self.assertIsNone(actual())
            self.m.receive_live(car, '/ugv/status')
            self.assertIsNone(actual())

    def test_fresh_statuses_optional_tf_and_nonfinite_fields(self):
        m = self.m

        def edge(child):
            return NS(header=NS(frame_id="map"), child_frame_id=child,
                      transform=NS(translation=NS(x=1,y=2,z=3), rotation=NS(x=0,y=0,z=0,w=1)))

        m.on_mount(NS(transforms=[edge("ugv_map"),edge("uav_map")], _connection_header={"callerid":"/tf_bridge"}))
        self.assertIsNone(m.snapshot({})["ugvBridge"]["status"])
        m.on_ugv_status(NS(actual_ugv_map_id='123', expected_ugv_map_id='123',
                           actual_ugv_floor_id='1', expected_ugv_floor_id='1', ugv_ready=True,
                           why='', actual_uav_map='indoor', expected_uav_map='indoor',uav_ready=True,ready=True,site_id='indoor',
                           site_signature='x',session_id='s'))
        self.winch('state', 'LOW')
        self.winch('distance', 2.)
        self.winch('endpoints', NS(header=NS(frame_id="map"), poses=[
            NS(position=NS(x=0.,y=0.,z=h)) for h in (.23,.50)]))
        status = m.snapshot({})
        json.dumps(status, allow_nan=False)
        self.assertEqual(status["tetherEndpoints"], [[0.,0.,.23],[0.,0.,.50]])
        self.assertEqual(status["winch"]["frame"], "map")
        self.assertEqual(status["winch"]["anchorMode"], "ugv")
        self.assertIsNone(status["winch"]["lastSentDuty"])
        self.assertEqual(status["ugvBridge"]["mapFromUgvMap"]["x"], 1)
        self.winch('duty', -1)
        self.assertEqual(m.snapshot({})['winch']['communicationError'], '写出失败')
        self.assertFalse(m.snapshot({})['stackHealth']['winch']['ok'])
        self.winch('distance', math.nan)
        self.assertIsNone(m.snapshot({})['tetherEndpoints'])
        self.now.return_value = 100.8
        self.assertTrue(m.snapshot({})["ugvBridge"]["status"]["valid"])
        self.now.return_value = 104.
        self.assertIsNone(m.snapshot({})["ugvBridge"]["status"])

    def test_fixed_anchor_and_expired_state_do_not_fall_back(self):
        self.m.anchor_mode = 'fixed'
        self.winch('state', 'OFF')
        self.winch('duty', 0)
        self.winch('distance', 1.)
        self.winch('endpoints', NS(header=NS(frame_id='map'), poses=[NS(), NS()]), '/other')
        status = self.m.snapshot({})
        self.assertEqual(status['winch']['anchorMode'], 'fixed')
        self.assertIsNone(status['tetherEndpoints'])
        self.assertTrue(status['stackHealth']['winch']['ok'])
        self.now.return_value += WINCH_AGE + .01
        status = self.m.snapshot({})
        self.assertIsNone(status['winch'])
        self.assertIsNone(status['tetherEndpoints'])
        self.assertFalse(status['stackHealth']['winch']['ok'])

    def test_unit_quaternion_required_before_normalization(self):
        for q in ([0., 0., 0., 2.], [math.nan, 0., 0., 1.], [1., 0., 0.], [0.]*4):
            with self.assertRaises(ValueError):
                quaternion(q)
        np.testing.assert_allclose(quaternion([0., 0., 0., 1.0001]), [0., 0., 0., 1.])

    def test_ego_cubic_preview_and_rejected_messages(self):
        m = self.m
        m.receive_live(NS(data='MOVING'), '/uav/state')
        msg = NS(order=3, traj_id=1, start_time=NS(to_sec=lambda: 100.),
                 pos_pts=[NS(x=i, y=1., z=2.) for i in range(5)], knots=list(range(9)))
        m.on_uav_plan(msg)
        view = m.snapshot({})
        points = np.frombuffer(base64.b64decode(view['plan']), dtype='<f4').reshape(-1, 3)
        np.testing.assert_allclose(points[:, 0], np.linspace(1., 3., 51))
        np.testing.assert_allclose(points[:, 1:], np.tile([1., 2.], (51, 1)))
        with patch('monitor.rospy.logwarn_throttle') as warning:
            for change in (dict(order=2), dict(start_time=NS(to_sec=lambda: math.nan)),
                           dict(knots=np.arange(9)*.001), dict(knots=np.arange(9)*200.),
                           dict(knots=[0.]*9)):
                m.on_uav_plan(NS(**dict(vars(msg), **change)))
                self.assertEqual(m.snapshot({})['planId'], view['planId'])
            self.assertEqual(warning.call_count, 5)
