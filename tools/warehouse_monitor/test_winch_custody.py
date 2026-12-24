"""底座托管边界，使用私有临时套接字和模拟设备。"""
import os
from pathlib import Path
import socket
import socketserver
import tempfile
from threading import Thread
from types import SimpleNamespace as NS
import unittest
from unittest.mock import Mock, patch

import console_rpc
import console_session as cs
from console_protocol import PROTOCOL, validate
from test_console_session import Simulator
from winch_custody import PREWIND, TripWinch, describe_winch


class CustodyTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        for item in (patch.dict(os.environ,ORANGE_SITE='mn_four'),
                     patch.multiple(cs, STATE=self.root, TRIPS=self.root/'trips')):
            item.start()
            self.addCleanup(item.stop)
        self.hw = hw = Simulator()
        self.app = cs.Session(hw, 'ugv', 'a'*32)
        self.task = task = next(t for t in self.app.data['tasks'] if t['id']=='uav_mn_four_40')
        self.body = dict(protocol=PROTOCOL,id='b'*32,session=self.app.session,
                         taskId=task['id'],revision=task['revision'],confirmed=True,mapKey=task['mapKey'])
        hw.check_ground_winch = Mock()
        hw.zero_manual = Mock(side_effect=lambda: hw.hold(0))
        hw.switch = Mock(wraps=hw.switch)
        self.app.tick()
        self.app.command('prepare', self.body)
        self.app.tick()
        self.app.command('submit', self.body)
        self.app.tick()
        self.c = self.app.custody
        self.app.child.pid = os.getpid()
        hw.switch.reset_mock()

    def request(self, action, token=None, **override):
        args = dict(self.c.binding, action=action, token=token)
        args.update(override)
        return self.app.trip_winch(args, self.app.child.pid)

    def test_identity_version_and_sequence(self):
        for key in ('id','session','revision','taskId'):
            with self.assertRaises(ValueError):
                self.request('prewind', **{key:'wrong'})
        with self.assertRaises(ValueError):
            self.app.trip_winch(dict(self.c.binding,action='prewind',token=None),-1)
        for action in ('auto','OFF','manual'):
            with self.assertRaises(ValueError):
                self.request(action)
        self.hw.switch.assert_not_called()
        self.request('prewind')
        with self.assertRaises(ValueError):
            self.request('prewind')
        self.app.child.poll.return_value = -9
        with self.assertRaises(ValueError):
            self.request('status')
        self.app.tick()
        self.hw.zero_manual.assert_called_once()
        self.assertTrue(self.hw.stopped)

    @unittest.skipUnless(hasattr(socket, 'SO_PEERCRED'), 'Linux 板端本地套接字')
    def test_real_local_socket_prewind_and_auto_no_off_from_child(self):
        clock = NS(now=1.)
        clock.monotonic = lambda:clock.now
        def step(dt):
            clock.now += dt
            self.app.tick()
        clock.sleep = step
        path = str(self.root/'control')
        with patch.object(console_rpc,'SOCKET',path), patch('winch_custody.time',clock), \
                patch.dict(os.environ,ORANGE_BASE_SESSION=self.app.session, ORANGE_TRIP_ID=self.body['id'],
                           ORANGE_TASK_REVISION=self.task['revision']), \
                socketserver.UnixStreamServer(path,cs.Handler) as server:
            server.session = self.app
            thread = Thread(target=server.serve_forever,args=(.01,),daemon=True)
            thread.start()
            try:
                client = TripWinch(self.task['id'],console_rpc.exchange)
                self.assertFalse(hasattr(client,'mode'))
                client.prewind(check_cancel=lambda:None)
                self.assertEqual(self.hw.duty,0)
                self.assertGreaterEqual(clock.now, 1.+PREWIND['duration_s']+PREWIND['settle_s'])
                self.hw.zero_manual.assert_called_once()
                client.enable_auto(4321,check_cancel=lambda:None)
                self.hw.check_ground_winch.assert_called_with(4321)
                self.hw.switch.assert_called_once_with('AUTO')
                with self.assertRaises(RuntimeError):
                    client.enable_auto(4321,check_cancel=lambda:None)
                self.hw.switch.assert_called_once_with('AUTO')
            finally:
                server.shutdown()
                thread.join()

    def test_fault_during_prewind_never_hands_over(self):
        self.request('prewind')
        self.app.tick()
        self.assertEqual(self.hw.duty,PREWIND['duty'])
        self.hw.check_ground_winch.side_effect = ValueError('地面状态失效')
        self.app.tick()
        self.assertEqual(self.hw.duty,0)
        with self.assertRaisesRegex(RuntimeError,'预紧失败'):
            self.request('auto',345)
        self.hw.switch.assert_not_called()

    def test_killed_child_when_airborne_or_unknown_and_normal_cleanup(self):
        self.hw.mode, self.hw.landed, self.hw.closed = 'AUTO',False,False
        self.app.child.poll.return_value = -9
        self.app.tick()
        self.assertTrue(self.hw.stopped)
        self.assertIsNotNone(self.app.active)
        self.assertIn('AUTO',self.app.active['message'])
        self.hw.winch = Mock(side_effect=RuntimeError('反馈丢失'))
        self.app.tick()
        self.assertIn('待核实', self.app.active['message'])
        self.hw.winch.side_effect = None
        self.hw.winch.return_value = ('LOW',0,float('nan'))
        self.app.tick()
        self.assertIn('定位保护', self.app.active['message'])
        self.hw.winch.return_value = ('MID',130,1.)
        self.app.tick()
        self.assertIn('AUTO', self.app.active['message'])
        self.hw.switch.assert_not_called()
        self.hw.still = self.hw.written = False
        self.hw.landed = True
        self.app.tick()
        self.hw.switch.assert_called_once_with('OFF')
        for field in ('still','written','closed'):
            self.app.tick()
            self.assertIsNotNone(self.app.active)
            setattr(self.hw, field, True)
        self.app.tick()
        self.assertIsNone(self.app.active)
        self.assertEqual(self.app.flight['end'],'ABORTED')

    def test_manual_off_or_error_does_not_restart(self):
        self.hw.landed = False
        self.hw.mode = 'OFF'
        self.app.child.poll.return_value = 1
        self.app.tick()
        self.assertIn('OFF',describe_winch(self.hw))
        self.hw.duty = -1
        self.app.tick()
        self.assertIn('写出失败',describe_winch(self.hw))
        self.hw.switch.assert_not_called()

    def test_cancel_in_air_stops_motion_but_not_winch(self):
        self.hw.mode,self.hw.landed = 'AUTO',False
        self.app.command('cancel',dict(protocol=PROTOCOL,session=self.app.session,id=self.body['id']))
        self.app.tick()
        self.assertTrue(self.hw.stopped)
        self.hw.switch.assert_not_called()
        self.app.child.poll.return_value = 1
        self.app.tick()
        self.hw.switch.assert_not_called()

    def test_no_arm_prompt_before_auto_or_when_off(self):
        self.app.phase('WAIT_ARM','等待解锁')
        self.assertFalse(self.app.status()['armPrompt'])
        self.c.phase = 'auto'
        self.hw.mode = 'AUTO'
        self.assertTrue(self.app.status()['armPrompt'])
        self.hw.mode = 'OFF'
        self.assertFalse(self.app.status()['armPrompt'])

    def test_unexpected_zero_exit_while_airborne(self):
        self.hw.mode, self.hw.landed = 'AUTO', False
        self.app.child.poll.return_value = 0
        self.app.tick()
        self.assertTrue(self.hw.stopped)
        self.assertEqual(self.app.finishing[0],'failed')
        self.hw.switch.assert_not_called()

    def test_revision_and_snapshot(self):
        self.assertEqual(self.app.flight['stationPolicy'], self.task['stationPolicy'])
        for verb in ('prepare','submit'):
            with self.assertRaises(ValueError):
                validate(self.app.data,verb,dict(self.body,revision='old'))
            with patch('console_protocol.load',return_value={}), self.assertRaises(ValueError):
                validate(self.app.data,verb,self.body)
            with patch.dict(self.task['stationPolicy'],frames=1), self.assertRaises(ValueError):
                validate(self.app.data,verb,self.body)
