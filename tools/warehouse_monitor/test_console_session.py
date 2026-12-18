"""Exercise the real board state machine without starting ROS or touching devices."""
import json
from pathlib import Path
from tempfile import TemporaryDirectory
from threading import Event
import time
import unittest
from unittest.mock import Mock, patch
import uuid

import console_session as cs
from console_dispatch import Dispatch, TaskConflict
from console_protocol import PROTOCOL, TASKS, catalog, validate
from scan_records import run_detail, run_ids


class Simulator:
    def __init__(self):
        self.ugv_state = 'IDLE'
        self.ugv_pose = [1., 1., 0.]
        self.landed = self.still = self.closed = self.written = True
        self.mode, self.duty = 'LOW', 0
        self.starts, self.releases, self.executions = [], [], []
        self.current = None

    def ground(self, after=0):
        return self.landed

    def parked(self):
        return self.still

    def idle_recorder(self):
        return self.closed

    def arm_ready(self):
        return self.landed and self.still

    def ready(self, task=None):
        if not self.landed or not self.still or not self.closed:
            raise ValueError('waiting')

    def prepare(self, task, folder):
        assert not self.current
        self.current = task['id']
        self.starts.append((task['id'], folder))

    def execute(self, task, folder):
        self.executions.append(task['id'])
        if not task['automatic']:
            return None
        process = Mock()
        process.poll.return_value = None
        return process

    def evidence(self, folder, task):
        return {'paired':False,'state':'pending'}

    def switch(self, mode):
        self.mode, self.duty = mode, 0
        return time.monotonic()

    def hold(self, duty):
        self.duty = duty

    def confirmed(self, value, after):
        return self.mode == value and self.written

    def release(self):
        assert self.landed and self.still and self.closed and self.mode == 'OFF'
        self.releases.append(self.current)
        self.current = None


class SessionTests(unittest.TestCase):
    def setUp(self):
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        paths = patch.multiple(cs, STATE=self.root, TRIPS=self.root/'nav_test')
        paths.start()
        self.addCleanup(paths.stop)
        self.sim = Simulator()
        self.app = cs.Session(self.sim, 'ugv', 'f'*32)
        self.app.tick()

    def body(self, task):
        item = next(t for t in self.app.data['tasks'] if t['id'] == task)
        return dict(protocol=PROTOCOL, session=self.app.session, id=uuid.uuid4().hex,
                    taskId=task, mapKey=item['mapKey'], revision=item['revision'], confirmed=True)

    def dispatch(self, task):
        body = self.body(task)
        app = self.app
        app.command('prepare',body)
        app.command('prepare',body)
        app.tick()
        self.assertEqual(app.active['state'],'prepared')
        self.assertIsNone(app.child)
        app.command('submit',body)
        with self.assertRaises(ValueError):
            app.command('submit',body)
        app.tick()
        self.assertEqual(app.active['state'],'running')
        return body

    def test_site_contract(self):
        data = catalog()
        self.assertEqual(set(TASKS), {'uav_test7','uav_manual_fixed','uav_manual_ugv'})
        self.assertEqual([t['id'] for t in catalog(site_id='outdoor')['tasks']], ['uav_manual_fixed'])
        body = dict(protocol=PROTOCOL, session=self.app.session, id=uuid.uuid4().hex, profile='ugv',
                    observedMap=dict(mapId=data["site"]["ugvMapId"], floorId=data["site"]["floorId"], generation=1),
                    switchMap=False, siteRevision=data["site"]["revision"],
                    confirmed=True, siteId=data['siteId'],siteSignature=data['siteSignature'])
        validate(data,'up',body)
        with self.assertRaises(ValueError):
            validate(data,'up',dict(body, siteSignature='different'))

    def test_four_trips_same_session(self):
        expected = ['uav_test7'] * 4
        for task in expected:
            body = self.dispatch(task)
            self.sim.landed = False
            self.app.child.poll.return_value = 0
            self.app.tick()
            self.assertTrue(self.sim.current)
            self.sim.landed = True
            self.sim.closed = False
            self.app.tick()
            self.app.tick()
            self.assertTrue(self.sim.current)
            self.sim.closed = True
            self.app.tick()
            self.assertIsNone(self.app.active)
            with self.assertRaises(ValueError):
                self.app.command('prepare',body)
        self.assertEqual(self.sim.releases,expected)
        self.assertEqual(self.sim.executions,expected)
        self.assertEqual(len({d for _, d in self.sim.starts}),4)
        for key, folder in self.sim.starts:
            doc = json.loads((folder/('flight_'+key+'.json')).read_text())
            self.assertEqual(doc['end'],'SUCCEEDED')
            self.assertEqual(doc['test'],key)
            self.assertNotIn('state_events', doc)
            self.assertTrue(doc['phases'])
            self.assertTrue(all({'phase', 'wall', 'message'} <= p.keys() for p in doc['phases']))

    def test_cancel_unknown_ground_ugv_and_winch(self):
        body = self.dispatch('uav_test7')
        self.sim.landed = self.sim.still = self.sim.written = False
        self.app.command('cancel',{k:body[k] for k in ('session','protocol','id')})
        self.app.child.send_signal.assert_called_once()
        self.app.child.poll.return_value = 1
        for field in ('landed','still','written'):
            self.app.tick()
            self.app.tick()
            self.assertTrue(self.app.active)
            setattr(self.sim, field, True)
        self.app.tick()
        self.assertEqual(self.app.recent[0]['state'],'cancelled')

    def test_both_manual_sessions(self):
        for profile in ('fixed','ugv'):
            self.app = cs.Session(self.sim, profile, uuid.uuid4().hex)
            body = self.dispatch('uav_manual_'+profile)
            self.assertIsNone(self.app.child)
            self.app.command('stop',{k:body[k] for k in ('session','protocol','id')})
            self.app.tick()
            self.app.tick()
            self.assertIsNone(self.app.active)

    def test_winch_off_first_drop_and_delayed_command(self):
        b = dict(id=uuid.uuid4().hex,session=self.app.session,seq=1,duty=120)
        def send(action,n):
            self.app.command('winch',dict(b, action=action, seq=n))
        with self.assertRaises(ValueError):
            send('hold',1)
        send('off',2)
        self.sim.written = False
        with self.assertRaises(ValueError):
            send('hold',3)
        self.sim.written = True
        send('hold',4)
        self.assertEqual(self.sim.duty,120)
        self.app.expires = 0
        self.app.tick()
        self.assertEqual((self.sim.mode,self.sim.duty),('OFF',0))
        with self.assertRaises(ValueError):
            send('hold',5)
        self.sim.landed = False
        b['id'] = uuid.uuid4().hex
        with self.assertRaises(ValueError):
            send('auto',6)

    def test_expired_or_legacy_submission(self):
        body = self.body('uav_test7')
        for change in [dict(protocol='old'),dict(taskId='tether_test7'),dict(revision='old'),dict(confirmed=False),
                       dict(pncMode='laser'),dict(mapKey='other')]:
            with self.assertRaises(ValueError):
                validate(self.app.data,'prepare',dict(body,**change))
        with self.assertRaises(ValueError):
            self.app.command('prepare',dict(body,session='0'*32))
        self.assertFalse(self.sim.starts)

    def test_lost_receipt_not_retried(self):
        d = Dispatch(self.root,'mock',[],Event(),'~/catkin_ws')
        self.app = cs.Session(self.sim, 'fixed', uuid.uuid4().hex)
        d.board, d.received = self.app.status(), time.monotonic()
        b = self.body('uav_manual_fixed')
        with patch('console_dispatch.subprocess.run', side_effect=OSError()) as send:
            with self.assertRaises(TaskConflict):
                d.control(b,'prepare')
            self.assertFalse(d.snapshot()['online'])
            with self.assertRaises(TaskConflict):
                d.control(b,'prepare')
            send.assert_called_once()

    def test_scan_journal_and_unique_frame(self):
        folder = self.root/'uav_scan/20261216_165032'
        (folder/'frames').mkdir(parents=True)
        (folder/'scan_result.json').write_text(json.dumps([dict(tag=7,code='A',point='左下'),dict(point='右下',error='失败')]))
        csv = folder/'frames/attempts.csv'
        csv.write_text('result,codes,frames,result_frame\nok,QRCode:A,2,1\n')
        key, = run_ids(cs.TRIPS)
        self.assertEqual(run_detail(cs.TRIPS,key)['rows'][0]['frame'],2)
        csv.write_text(csv.read_text()+'ok,QRCode:A,1,0\n')
        self.assertIsNone(run_detail(cs.TRIPS,key)['rows'][0]['frame'])


if __name__ == '__main__':
    unittest.main()
