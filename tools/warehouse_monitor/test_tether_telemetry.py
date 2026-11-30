"""Run with the Noetic workspace sourced."""
import json
import math
from pathlib import Path
from types import SimpleNamespace as NS
import unittest
from unittest.mock import patch
from monitor import Monitor


class TetherTelemetryTests(unittest.TestCase):
    def test_fresh_statuses_optional_tf_and_nonfinite_fields(self):
        m=Monitor(Path("/tmp/maps"))
        def edge(child):
            return NS(header=NS(frame_id="map"), child_frame_id=child,
                      transform=NS(translation=NS(x=1,y=2,z=3), rotation=NS(x=0,y=0,z=0,w=1)))
        with patch("monitor.time.monotonic",return_value=100.):
            m.on_mount(NS(transforms=[edge("car_map"),edge("drone_map")],_connection_header={"callerid":"bridge"}))
            self.assertIsNone(m.snapshot({})["carBridge"]["status"])
            m.on_car_status(NS(data='{"valid":true,"map_id":123,"score":NaN}',_connection_header={"callerid":"bridge"}))
            m.on_winch(NS(mode="LOW",enabled=True,input_valid=True,reason="ok",distance_m=2.,radial_velocity_mps=.1,
                       command_valid=True,target_duty=10.,last_sent_duty=math.nan,last_send_time=NS(to_sec=lambda:0.),
                       communication_error=""))
            status=m.snapshot({});json.dumps(status,allow_nan=False)
            self.assertIsNone(status["winch"]["lastSentDuty"])
            self.assertEqual(status["carBridge"]["mapFromCarMap"]["x"],1)
        with patch("monitor.time.monotonic",return_value=102.):
            self.assertIsNone(m.snapshot({})["winch"])
            self.assertTrue(m.snapshot({})["carBridge"]["status"]["valid"])
        with patch("monitor.time.monotonic",return_value=104.):
            self.assertIsNone(m.snapshot({})["carBridge"]["status"])
