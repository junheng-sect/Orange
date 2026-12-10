"""Unit tests for tether_winch_control serial ~prewind service and ownership isolation."""
import json
import os
from pathlib import Path
import tempfile
import threading
import time
import unittest
from contextlib import ExitStack
from unittest.mock import patch

import rospy
from mavros_msgs.msg import ExtendedState, State
from std_msgs.msg import String

from tether_winch_control.node import WinchNode
from tether_winch_control.ownership import Authority
from tether_winch_control.srv import PrewindRequest


class _DummyPub:
    def __init__(self, *args, **kwargs):
        self.messages = []

    def publish(self, msg):
        self.messages.append(msg)


def _make_node(transport_name='mock', authority=None, params=None):
    params = dict(params or {})
    defaults = {
        '~controller': {
            'frame_id': 'drone_odom',
            'low_duty': 0,
            'mid_duty': 130,
            'high_duty': 140,
            'fallback_duty': 0,
        },
        '~anchor_mode': 'fixed',
        '~auto_enable': False,
        '~status_rate_hz': 20.0,
        '~tcp': {},
    }
    defaults.update(params)

    def _get_param(k, default=None):
        return defaults.get(k, default)

    with ExitStack() as stack:
        stack.enter_context(patch.object(rospy, 'Publisher', side_effect=lambda *a, **kw: _DummyPub()))
        stack.enter_context(patch.object(rospy, 'Subscriber'))
        stack.enter_context(patch.object(rospy, 'Service'))
        stack.enter_context(patch.object(rospy, 'on_shutdown'))
        stack.enter_context(patch.object(rospy, 'get_param', side_effect=_get_param))
        stack.enter_context(patch.object(rospy, 'Time'))
        stack.enter_context(patch.object(rospy, 'is_shutdown', return_value=False))
        rospy.Time.now.return_value = rospy.Time.from_sec(10.0)
        rospy.Time.from_sec = lambda s: s
        node = WinchNode(transport_name, authority)
    return node


def _feed_ground_ready(node, *, armed=False, landed=ExtendedState.LANDED_STATE_ON_GROUND, car_stopped=True, allow_landing=True):
    node._on_fcu_state(State(connected=True, armed=armed, mode='POSCTL'))
    node._on_fcu_ext(ExtendedState(landed_state=landed))
    node._on_car_motion_status(String(data=json.dumps(dict(
        online=True,
        state='READY' if allow_landing else 'STOP_UNCONFIRMED',
        allow_landing=allow_landing,
        drive_mode_ok=True,
        stopped=car_stopped,
    ))))


class PrewindServiceTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.prev_dir = os.environ.get('ORANGE_WINCH_STATE_DIR')
        os.environ['ORANGE_WINCH_STATE_DIR'] = self.tmp.name
        self.auth = Authority(Path(self.tmp.name))
        self._stack = ExitStack()
        mock_time = self._stack.enter_context(patch.object(rospy, 'Time'))
        mock_time.now.return_value = rospy.rostime.Time.from_sec(10.0)
        mock_time.from_sec.side_effect = lambda s: rospy.rostime.Time.from_sec(s)
        self._stack.enter_context(patch.object(rospy, 'get_time', return_value=10.0))
        self._stack.enter_context(patch.object(rospy, 'is_shutdown', return_value=False))
        self.node = _make_node('mock', authority=self.auth)

    def tearDown(self):
        self.node.shutdown()
        self._stack.close()
        if self.prev_dir is None:
            os.environ.pop('ORANGE_WINCH_STATE_DIR', None)
        else:
            os.environ['ORANGE_WINCH_STATE_DIR'] = self.prev_dir
        self.tmp.cleanup()

    def test_prewind_checks_ground_and_car_then_pulses_and_zeros(self):
        # Reject when FCU armed.
        _feed_ground_ready(self.node, armed=True)
        resp = self.node.on_prewind(PrewindRequest(duty=220, duration_sec=0.3, settle_sec=0.1, check_car_stopped=True))
        self.assertFalse(resp.success)
        self.assertIn('解锁', resp.message)

        # Reject when car is STOP_UNCONFIRMED.
        _feed_ground_ready(self.node, armed=False, allow_landing=False)
        resp = self.node.on_prewind(PrewindRequest(duty=220, duration_sec=0.3, settle_sec=0.1, check_car_stopped=True))
        self.assertFalse(resp.success)
        self.assertIn('未确认', resp.message)

        # Succeed when disarmed on ground and car stopped.
        _feed_ground_ready(self.node, armed=False, car_stopped=True, allow_landing=True)
        resp = self.node.on_prewind(PrewindRequest(duty=220, duration_sec=0.3, settle_sec=0.1, check_car_stopped=True))
        self.assertTrue(resp.success, resp.message)
        prewind_cmds = [c.duty for c in self.node.transport.commands if c.mode == 'PREWIND']
        self.assertGreaterEqual(len(prewind_cmds), 2)
        self.assertEqual(prewind_cmds[0], 220)
        self.assertEqual(prewind_cmds[-1], 0)

    def test_passive_node_cannot_be_enabled_or_prewind(self):
        from std_srvs.srv import SetBoolRequest
        with self.assertRaisesRegex(ValueError, 'auto_enable=false'):
            _make_node(params={'~passive_only': True, '~auto_enable': True})
        passive = _make_node(params={'~passive_only': True, '~auto_enable': False})
        try:
            _feed_ground_ready(passive)
            self.assertFalse(passive.on_enabled(SetBoolRequest(data=True)).success)
            response = passive.on_prewind(PrewindRequest(duty=220))
            self.assertFalse(response.success)
            self.assertEqual(response.writes_sent, 0)
            self.assertTrue(all(c.duty == 0 for c in passive.transport.commands))
        finally:
            passive.shutdown()

    def test_car_anchor_enforces_car_guards_even_when_caller_opts_out(self):
        moving = _make_node('mock', authority=self.auth, params={'~anchor_mode': 'car', '~controller': {}})
        self.addCleanup(moving.shutdown)
        req = PrewindRequest(duty=220, duration_sec=0.05, settle_sec=0.01, check_car_stopped=False)
        for field in ('online', 'stopped', 'drive_mode_ok', 'allow_landing'):
            with self.subTest(field=field):
                _feed_ground_ready(moving)
                car = dict(moving._car_motion_status, **{field: False})
                moving._on_car_motion_status(String(data=json.dumps(car)))
                resp = moving.on_prewind(req)
                self.assertFalse(resp.success)
                self.assertEqual(resp.writes_sent, 0)
        self.assertFalse(any(c.mode == 'PREWIND' for c in moving.transport.commands))
        # Fixed anchors remain independent of the car when the caller opts out.
        _feed_ground_ready(self.node, allow_landing=False)
        self.assertTrue(self.node.on_prewind(req).success)

    def test_manual_authority_takeover_aborts_prewind_without_writing_zero(self):
        _feed_ground_ready(self.node, armed=False, car_stopped=True, allow_landing=True)
        token = 'a' * 64

        def _takeover():
            time.sleep(0.15)
            rev = self.auth.read()['revision']
            self.auth.command('take', token, rev)

        t = threading.Thread(target=_takeover, daemon=True)
        t.start()
        resp = self.node.on_prewind(PrewindRequest(duty=220, duration_sec=1.0, settle_sec=0.2, check_car_stopped=True))
        t.join(timeout=1.0)
        self.assertFalse(resp.success)
        self.assertIn('手动接管', resp.message)
        prewind_cmds = [c.duty for c in self.node.transport.commands if c.mode == 'PREWIND']
        # Must NOT have written a trailing DUTY=0 after manual takeover!
        self.assertTrue(all(d == 220 for d in prewind_cmds), prewind_cmds)


if __name__ == '__main__':
    unittest.main()
