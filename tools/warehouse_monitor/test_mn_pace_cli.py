"""MN 提速任务的隔离入口、跟随会话的版本、故障及兼容回归。"""
from contextlib import redirect_stderr, redirect_stdout
from io import StringIO
import json
import os
from threading import Event
import unittest
from unittest.mock import patch

import mn_four as cli
from console_protocol import start_catalog, validate
from mn_four_sim import simulation
from tools.uav.mn_pace import ENV, Pace, current, for_task
from trip_entry import check_flight

SITE = 'mn_four_level'
FAST = Pace('fast', 4, 4)


class PaceCLI(unittest.TestCase):
    def setUp(self):
        for obj, name in ((cli.board, 'rpc'), (cli.board, 'start'), (cli, 'observed_map')):
            guard = patch.object(obj, name, side_effect=AssertionError('不允许访问真实硬件'))
            guard.start()
            self.addCleanup(guard.stop)

    def test_parse_and_scope(self):
        for mode in ('standard', 'shadow', 'timing', 'motion'):
            with self.assertRaises(ValueError):
                Pace(mode, ugv_level=1)
            with self.assertRaises(ValueError):
                Pace(mode, velocity_only=True)
        for params in ({'mode': 'bad'}, {'ugv_level': 5}, {'uav_level': 2.0}, {'velocity_only': 1},
                       {'uav_level': False}, {'ugv_level': -1}, {'other': 'unbound'}):
            with self.assertRaises(ValueError):
                Pace.parse({**FAST.as_dict(), **params})
        with patch.dict(os.environ, {ENV: json.dumps(FAST.as_dict())}):
            self.assertEqual(current(), FAST)
            os.environ[ENV] = '{}'
            with self.assertRaises(ValueError):
                current()
            del os.environ[ENV]
            self.assertEqual(current(), Pace())
        for n in (8, 20, 28, 40, 70, cli.ROUNDTRIP):
            with self.assertRaises(ValueError):
                cli.selection(n, SITE, level_ev=True, pace=FAST)
        for n, site, level in ((56, SITE, False), (15, SITE, False), (56, 'mn_four', True)):
            with self.assertRaises(ValueError):
                cli.selection(n, site, level_ev=level, pace=FAST)
        for key, val in [('capturePhotos', True), ('levelEv', 1), ('siteId', 'mn_four'), ('id', 'uav_mn_four_rl56')]:
            task = dict(id='uav_mn_four_56', siteId=SITE, levelEv=True, capturePhotos=False, pace=FAST.as_dict())
            task[key] = val
            with self.assertRaises(ValueError):
                for_task(task)

    def test_preview_and_argument_scope(self):
        base = ['mn_four.py', '--points', '56', '--site', SITE, '--level-ev']
        params = ['--pace', 'fast', '--uav-speed-level', '4', '--ugv-speed-level', '1', '--velocity-only']
        for argv in (base+['--route','rl56']+params, base+['--preview','--pace','motion','--uav-speed-level','1'],
                     base+['--preview','--pace','fast','--ugv-speed-level','5'], ['mn_four.py','--attach', *params],
                     ['mn_four.py','--status','--pace','shadow'], ['mn_four.py','--attach','--ugv-speed-level','0']):
            with patch('sys.argv', argv), redirect_stderr(StringIO()), self.assertRaises(SystemExit):
                cli.main()
        text = StringIO()
        with patch('sys.argv', base+params+['--preview']), redirect_stdout(text):
            self.assertEqual(cli.main(), 0)
        for item in ('fast', 'S4 / C1', '只调速度', '起飞悬停 3 秒', '到点悬停 0.5 秒', 'R02-02'):
            self.assertIn(item, text.getvalue())

    def test_real_cli_passes_bound_options_without_contacting_devices(self):
        import tempfile
        from pathlib import Path
        with tempfile.TemporaryDirectory() as root, patch.object(cli.board, 'STATE', Path(root)), \
                patch.object(cli.sys.stdin, 'isatty', return_value=True), patch.object(cli, 'run', return_value=0) as run:
            for n in (15, 56, 42):
                args = ['mn_four.py','--points',str(n),'--site',SITE,'--level-ev',
                        '--pace','fast','--uav-speed-level','4','--ugv-speed-level','4']
                with patch('sys.argv', args), redirect_stdout(StringIO()):
                    self.assertEqual(cli.main(), 0)
                self.assertEqual(run.call_args.kwargs['pace'], Pace('fast', 4, 4))
                self.assertIs(run.call_args.args[2], cli.board)
                self.assertFalse(run.call_args.args[3].simulated)
        cfg = dict(follow_max_vel=.45, follow_max_acc=.4)
        self.assertEqual(Pace('fast',4,4).follow_config(cfg), dict(follow_max_vel=.9, follow_max_acc=.8))
        self.assertEqual(Pace('fast',4,4,True).follow_config(cfg), dict(follow_max_vel=.9, follow_max_acc=.4))
        self.assertEqual(Pace().follow_config(cfg), cfg)

    def test_revisions_are_isolated(self):
        for count in (15, 56, 42):
            normal, old = cli.selection(count, SITE, level_ev=True)
            self.assertNotIn('pace', old)
            self.assertEqual(for_task(old), Pace())
            revisions = {old['revision']}
            for pace in (Pace('shadow'), Pace('timing'), Pace('motion'), FAST, Pace('fast', 4, 2),
                         Pace('fast', 3, 1), Pace('fast', 4, 1, True)):
                data, task = cli.selection(count, SITE, level_ev=True, pace=pace)
                self.assertEqual(data['site'], normal['site'])
                self.assertEqual(for_task(task), pace)
                self.assertNotIn(task['revision'], revisions)
                revisions.add(task['revision'])
                for key in ('points','routeRevision','stationPolicy','hover','delay','landVel'):
                    self.assertEqual(task[key], old[key])
                self.assertEqual(task['hover'], 3.)
                self.assertEqual(task['dwell'], 1. if pace.shadow else .5)
                self.assertEqual({s['seconds'] for s in task['stops']}, {task['dwell']})
                self.assertTrue(all('pace' not in t for t in data['tasks'] if t != task))

    def _trip(self, api, pace, observer, *, count=15, attach=False):
        stop, rpc = Event(), api.rpc
        calls = []
        def wrapped(verb, body):
            calls.append(verb)
            self.assertLess(len(calls), 120)
            view = rpc(verb, body)
            observer(verb, body, view)
            if view.get('recent') and view['state'] == 'ready':
                stop.set()
            return view
        with patch.object(api, 'rpc', wrapped), patch.object(cli.time, 'sleep'), redirect_stdout(StringIO()):
            code = (cli.run(None, stop, api, cli.Display(True), attach_only=True) if attach else
                    cli.run(count, stop, api, cli.Display(True), SITE, level_ev=True, pace=pace))
        self.assertEqual(code, 0)
        return [x for x in calls if x != 'status']

    def test_bound_software_trip(self):
        for count, pace in ((15, FAST), (42, FAST), (56, FAST), (42, Pace('timing')), (56, Pace('shadow'))):
            with simulation(SITE) as api, patch.object(api, 'start', wraps=api.start) as setup:
                def inspect(verb, body, view):
                    if verb in ('prepare','submit'):
                        self.assertEqual(view['active']['pace'], pace.as_dict())
                        with self.assertRaises(ValueError):
                            validate(api.app.data, verb, dict(body, pace=Pace().as_dict()))
                        with self.assertRaises(ValueError):
                            validate(api.app.data, verb, {k:v for k,v in body.items() if k!='pace'})
                self.assertEqual(self._trip(api, pace, inspect, count=count), ['prepare','submit','down'])
                body = setup.call_args.args[0]
                validate(start_catalog(body), 'up', body)
                changed = dict(body, levelFlight=dict(body['levelFlight'], pace=Pace('motion').as_dict()))
                with self.assertRaises(ValueError):
                    validate(start_catalog(changed), 'up', changed)
                self.assertEqual(body['levelFlight']['pace'], pace.as_dict())
                flight = json.loads(next(api.app.folder.glob('flight_*.json')).read_text())
                self.assertEqual(flight['pace'], pace.as_dict())
                self.assertEqual(flight['parameters']['dwell'], pace.dwell(1.))
                self.assertEqual(flight['parameters']['hover'], 3.)
                self.assertEqual(api.hw.executions, [cli.POINT_TASKS[count]])

    def test_child_checks_and_attach_preserve_exact_options(self):
        with simulation(SITE) as api:
            def lost(verb, body, view):
                if verb=='submit':
                    raise ConnectionError()
            with self.assertRaises(ConnectionError):
                self._trip(api, FAST, lost)
            task = api.app.task
            owner = api.STATE/'mn_four.json'
            trip = json.loads(owner.read_text())
            path = next(api.app.folder.glob('flight_*.json'))
            flight = json.loads(path.read_text())
            with patch.dict(os.environ, ORANGE_TRIP_FOLDER=str(api.app.folder), ORANGE_MN_PACE=json.dumps(trip['pace']),
                            ORANGE_BASE_SESSION=trip['session'], ORANGE_SITE=SITE, ORANGE_LEVEL_EV='1',
                            ORANGE_CAPTURE_PHOTOS='0', ORANGE_TRIP_ID=trip['id'],
                            ORANGE_TASK_REVISION=task['revision'], ORANGE_ROUTE_REVISION=task['routeRevision']):
                path.write_text(json.dumps(dict(flight, end='RUNNING')))
                check_flight(task['id'])
                with patch.dict(os.environ, ORANGE_MN_PACE=json.dumps(Pace('motion').as_dict())), self.assertRaises(ValueError):
                    check_flight(task['id'])
                path.write_text(json.dumps(flight))
            owner.write_text(json.dumps(dict(trip, pace=Pace('timing').as_dict())))
            with self.assertRaises(ValueError):
                self._trip(api, None, lambda *args: None, attach=True)
            owner.write_text(json.dumps(trip))
            self.assertEqual(self._trip(api, None, lambda *args: None, attach=True), ['down'])
            self.assertEqual(len(api.hw.executions), 1)


if __name__ == '__main__':
    unittest.main()
