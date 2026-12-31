"""整面签名巡检的原始几何、场地、回收与拍照隔离。只读本地配置和测试用终端件。"""
import base64
from copy import deepcopy
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

from . import aisle, archive, gateway, live_map, plan
from import_route import build, loader
from map_manager import site as sites
from tools.uav import mn_pace as pace


class LongEgo(unittest.TestCase):
    def test_right_face_requires_signed_d07_and_first_aisle(self):
        for invalid in (None, dict(id='1230-D07'), dict(id='1230-D07P19')):
            with self.assertRaises(ValueError):
                aisle.point_source(pace.S203P18, invalid)
        site = plan.load_site(sites.BCLEAR, validate_routes=False, allow_unbound=True)
        _, track, _ = plan.resources(site, plan.EGO_PROFILES[pace.S203P18])
        _, ref, _ = plan.resources(site, plan.EGO_PROFILES[pace.D05P16])
        self.assertEqual(track, ref)
        self.assertNotIn('reloc_center_m', track['planning'])
        self.assertEqual(track['planning']['press_policy'], 'standard')
        self.assertEqual(track['station_profile'], 'pnc')
        with self.assertRaises(ValueError):
            plan.resources(plan.load_site(sites.MN_LEVEL, validate_routes=False),
                           plan.EGO_PROFILES[pace.S203P18])
        with self.assertRaises(ValueError):
            aisle.point_source(pace.D07P19)

    def test_single_matches_203_and_recovery(self):
        task = plan.prepare(aisle.single_source())
        self.assertEqual(aisle.code_for(task), pace.S203E18)
        self.assertNotIn(plan.FOUR_203, plan.PRESET_TASKS)
        site = plan.task_site(task)
        _, original, _ = plan.load_four(site, plan.FOUR_203)
        _, selected = build(task)
        track = selected['ugvTrack']
        self.assertEqual(track['points'], original['points'])
        self.assertEqual(track['labels'], ['点 1']+[f'S{n:02}' for n in range(29, 0, -1)])
        self.assertEqual(track['grid'], original['grid'])
        self.assertEqual(track['station_profile'], 'scan')
        self.assertEqual(track['planning']['press_policy'], 'fast_depth')
        self.assertEqual(track['planning']['ego_ceil_z_m'], 6.)
        self.assertNotIn('reloc_center_m', track['planning'])
        self.assertNotIn('return_via', track)
        for i, (actual, source) in enumerate(zip(track['stations'], original['stations'])):
            self.assertNotIn('turns', actual)
            self.assertEqual([(p['name'], p['xyz']) for p in actual['targets']],
                             [(p['name'], p['xyz']) for p in source['targets']])
            self.assertEqual([p['name'] for p in actual.get('exit_via', ())],
                             [p['name'] for p in original['return_via']] if i == 28 else [])
        self.assertEqual(len(selected['stops']), 203)
        self.assertEqual(sum(p['seconds'] == .5 for p in selected['stops']), 145)

    def test_digest_binds_whole_route_and_recovery(self):
        task = aisle.single_source()
        for mutate in (lambda t: t['stations'].reverse(),
                       lambda t: t['stations'][-1].pop('exit_via'),
                       lambda t: t['stations'][-1]['exit_via'].reverse(),
                       lambda t: t['stations'][0]['targets'][1].update(hover_s=1.),
                       lambda t: t.update(site=sites.BCLEAR),
                       lambda t: t.update(profile=plan.K_PROFILE),
                       lambda t: t.update(id='1230-D07E19'),
                       lambda t: t.update(pace=pace.EXPERIMENT.as_dict())):
            changed = deepcopy(task)
            mutate(changed)
            with self.assertRaises(ValueError):
                plan.prepare(changed)
        with self.assertRaises(ValueError):
            aisle.double_source(plan.prepare(task))
        with self.assertRaises(ValueError):
            build(plan.prepare(task), photos=True)

    def test_long_digest_never_authorizes_photos_or_other_site(self):
        for code in pace.LONG_RELEASES:
            digest = pace.EGO_DIGESTS[code]
            site = pace.EGO_SITES[code]
            pace.TIMED.check_scope(plan.FOUR, site, True, False, import_digest=digest)
            for alt, capture in [(site, True), (site, 0), (site, None),
                                 (next(s for s in sites.MONITOR_SITES if s != site), False)]:
                with self.subTest(code=code, site=alt, capture=capture), self.assertRaises(ValueError):
                    pace.TIMED.check_scope(plan.FOUR, alt, True, capture, import_digest=digest)
            with self.assertRaises(ValueError):
                pace.TIMED.check_scope(plan.FOUR_203, site, True, False, import_digest=digest)

    def test_single_not_executable_via_monitor(self):
        task = plan.prepare(aisle.single_source())
        with TemporaryDirectory() as tmp, patch.multiple(gateway.board, STATE=Path(tmp),
                                                        rpc=lambda *_: dict(state='stopped')), \
                patch.object(archive, 'verify', return_value=task), patch.object(gateway, 'spawn') as spawn:
            api = gateway.Gateway()
            with self.assertRaisesRegex(ValueError, '仅支持巡检终端'):
                api.prepare(dict(archive=base64.b64encode(b'test').decode()))
            self.assertIsNone(api.preview)
            spawn.assert_not_called()

    @unittest.skipUnless((Path.home()/'.config/orange-task/terminal/D07E19.orangetask').is_file(),
                         '须在安装了长路线原件的隔离 HOME 校验')
    def test_real_signed_routes_and_start_binding(self):
        d07 = aisle.read_release('D07')
        self.check_signed_routes(d07, [(pace.S203E18, aisle.single_source()), (pace.D07E19, aisle.double_source(d07))])

    @unittest.skipUnless((Path.home()/'.config/orange-task/terminal/D07P19.orangetask').is_file(),
                         '须在安装点云版长路线的隔离 HOME 校验')
    def test_real_signed_point_routes_and_start_binding(self):
        d07 = aisle.read_release('D07')
        with patch('map_manager.virtual_walls.load', side_effect=AssertionError('不可读取墙模型')):
            self.check_signed_routes(d07, [(pace.S203P18, aisle.point_source(pace.S203P18, d07)),
                                           (pace.D07P19, aisle.point_source(pace.D07P19, d07))])

    def check_signed_routes(self, d07, cases):
        for code, source in cases:
            task = aisle.read_release(code)
            self.assertEqual(task, plan.prepare(source))
            self.assertEqual(task, plan.prepare(task, signed=True))
            site = plan.task_site(task)
            _, selected = build(task)
            track = selected['ugvTrack']
            self.assertEqual(pace.for_task(selected), pace.TIMED)
            self.assertIs(selected['capturePhotos'], False)
            self.assertEqual(track['terminal_release'], code)
            self.assertEqual(track['planning']['ground_grid_sha256'], track['grid']['sha256'])
            self.assertEqual(track['planning']['map_backend'],
                             'rolling' if code in pace.POINT_RELEASES else 'concurrent')
            if code in pace.POINT_RELEASES:
                self.assertEqual(task['version'], '1.0.3' if code == pace.S203P18 else '1.3.6')
                self.assertNotIn('virtual_walls', track['planning'])
                self.assertEqual((track['planning']['prior_grid'], track['planning']['prior_sha256']),
                                 pace.POINT_PRIORS[site.site_id])
            else:
                self.assertNotIn('prior_grid', track['planning'])
            self.assertEqual(loader(task, selected)(site)[1:], (track, selected['routeRevision']))
            with self.assertRaises(ValueError):
                build(task, photos=True)
            body = dict(profile='ugv', levelEv=True, switchMap=False, siteId=site.site_id,
                        observedMap=dict(mapId=site.ugv['map_id'], floorId=site.ugv['floor_id'], generation=1),
                        levelFlight=dict(importDigest=selected['importDigest'], pace=selected['pace']))
            with patch.object(live_map, 'verify_active') as active:
                for bad in (dict(switchMap=True), dict(levelEv=False),
                            dict(levelFlight=dict(body['levelFlight'], capturePhotos=True)),
                            dict(levelFlight=dict(body['levelFlight'], importDigest=pace.D05E17_DIGEST))):
                    with self.assertRaises(ValueError):
                        aisle.check_start(code, dict(body, **bad), task)
                active.assert_not_called()
                aisle.check_start(code, body, task)
                if code == pace.S203E18:
                    active.assert_not_called()
                    with self.assertRaises(ValueError):
                        aisle.check_start(code, dict(body, observedMap={'mapId': sites.MNPQ_MAP}), task)
                    continue
                active.assert_called_once_with()
            old = build(d07)[1]['ugvTrack']
            if code == pace.S203P18:
                first = build(aisle.read_release(pace.D05P16), photos=True)[1]['ugvTrack']
                self.assertEqual(track['points'][0], first['points'][0])
                self.assertEqual(track['planning'], first['planning'])
                self.assertEqual(track['points'][1:], old['points'][30:])
                self.assertEqual(track['labels'][1:], old['labels'][30:])
                self.assertEqual(task['stations'], aisle.double_source(d07)['stations'][29:])
                self.assertEqual(len(selected['stops']), 203)
                self.assertEqual([i for i,s in enumerate(track['stations'], 1) if s.get('exit_via')], [29])
                self.assertFalse(any(s.get('turns') for s in track['stations']))
                self.assertEqual(track['stations'][-1]['exit_via'], track['stations'][-1]['targets'][-2::-1])
                with patch.object(live_map, 'verify_active') as active:
                    for wrong in (dict(mapId=sites.SINGLE_MAP, floorId=site.ugv['floor_id']),
                                  dict(mapId=sites.MNPQ_MAP, floorId='wrong')):
                        with self.assertRaises(ValueError):
                            aisle.check_start(code, dict(body, observedMap=wrong), task)
                    active.assert_not_called()
                for change in (dict(site=sites.MN_LEVEL), dict(stations=task['stations'][::-1]),
                               dict(stations=d07['stations'][:29])):
                    with self.assertRaises(ValueError):
                        plan.prepare(dict(task, **change), signed=True)
                continue
            self.assertEqual(track['points'], old['points'])
            self.assertEqual(track['station_profile'], 'pnc')
            self.assertEqual(track['planning']['reloc_center_m'], old['planning']['reloc_center_m'])
            self.assertEqual(len(selected['stops']), 406)
            self.assertEqual(sum(p['seconds'] == .5 for p in selected['stops']), 290)
            self.assertEqual([i for i,s in enumerate(track['stations'], 1) if s.get('exit_via')], [25, 58])
            self.assertEqual([i for i,s in enumerate(track['stations'], 1) if s.get('turns')], [29])
            for a,b in zip(task['stations'], d07['stations']):
                self.assertEqual(a.get('exit_via'), b.get('exit_via'))
                self.assertEqual([dict(p, hover_s=1.) for p in a['targets']], b['targets'])
