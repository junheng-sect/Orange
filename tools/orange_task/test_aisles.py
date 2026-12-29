"""签名地图、独立策略与后登记车图。只使用临时目录、内存签名及模拟设备。"""
import base64
from contextlib import ExitStack
from dataclasses import replace
import hashlib
import io
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch
from zipfile import ZipFile

from . import aisle, archive, gateway, live_map, plan, registration
from .simulate import simulate
import import_route
from map_manager import site as sites
from map_manager.validator import read


class IndependentTasks(unittest.TestCase):
    def setUp(self):
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.tmp = Path(tmp.name)
        self.reg = self.tmp/'binding.json'
        self.stack = ExitStack()
        self.addCleanup(self.stack.close)
        self.stack.enter_context(patch.object(sites, 'registration_path', return_value=self.reg))
        self.source = dict(read(Path(__file__).with_name('example.yaml')), profile='aisle-short')

    def double(self):
        return plan.prepare(dict(self.source, site=sites.BCLEAR))

    def test_k_profile_preserves_base_and_binds_descents(self):
        src = dict(self.source, site=sites.BCLEAR, profile='aisle-rack-k')
        a, b = src['stations']
        for point in a['targets']:
            point.update(xyz=[a['x'], a['y'], point['xyz'][2]], yaw_deg=1.)
        a['exit_via'] = ['A2', 'A1']
        task = plan.prepare(src)
        result, selected, site = plan.compile_details(task)
        tr = selected['ugvTrack']
        chosen = plan.flight_site(site, tr)
        self.assertEqual(chosen.uav['local_min_m'][0], -6.6)
        self.assertEqual(chosen.uav['local_max_m'][0], 32.6)
        self.assertEqual(tr['planning']['ego_center_x_m'], 13.)
        self.assertNotIn('--zone-cache', site.reloc_args())
        self.assertIn('--zone-cache', chosen.reloc_args())
        self.assertNotEqual(chosen.uav['reloc_center_xy_m'], site.uav['reloc_center_xy_m'])
        self.assertEqual(chosen.signature, site.signature)
        self.assertEqual(len(selected['stops']), 5)
        self.assertEqual([p['name'] for p in tr['stations'][0]['exit_via']], ['A2','A1'])
        self.assertEqual([p[2] for p in result['transfers'][0]['points']],
                         [1.85, 1.47, 1.09, 1.09, 1.09, b['targets'][0]['xyz'][2]])
        with self.assertRaisesRegex(ValueError, '车站'):
            plan.prepare(dict(src, profile='aisle-rack'))
        for via in ([], ['A1'], ['A1','A2'], ['A2','B1']):
            with self.subTest(via=via), self.assertRaisesRegex(ValueError, '原列'):
                plan.prepare(dict(src, stations=[dict(a, exit_via=via), b]))
        with self.assertRaisesRegex(ValueError, '重新发布'):
            plan.prepare(dict(task, stations=[{k:v for k,v in a.items() if k!='exit_via'}, b],
                              profile='aisle-rack'), signed=True)

    def test_terminal_release_is_not_selected_by_name_or_point_count(self):
        self.reg.write_bytes(archive.encode(sites.replacement_binding()))
        task = dict(self.double(), id='1228-D06', version='1.1.1')
        self.assertIsNone(aisle.code_for(task))
        self.assertNotIn('home_profile', import_route.build(task)[1]['ugvTrack'])
        with patch.dict(aisle.RELEASES, D06=sites.digest(task)):
            data, selected = import_route.build(task)
            self.assertEqual(selected['ugvTrack']['home_profile'], 'd06')
            self.assertNotIn('pace', selected)
            self.assertIsNone(aisle.code_for(dict(task, name='D06')))
            body = dict(profile='ugv', levelEv=True, switchMap=False, siteId=data['siteId'],
                        levelFlight=dict(importDigest=selected['importDigest']))
            with patch.object(aisle, 'read_release', return_value=task), patch.object(live_map, 'verify_active') as check:
                for changed in [dict(switchMap=True), dict(levelEv=False), dict(levelFlight={})]:
                    with self.assertRaises(ValueError):
                        aisle.check_start('D06', {**body, **changed}, task)
                check.assert_not_called()
                aisle.check_start('D06', body, task)
                check.assert_called_once()
                with self.assertRaisesRegex(ValueError, '仅可预览'):
                    gateway.board.start(body, import_task=task)

    def test_localizer_and_full_grid_are_both_required(self):
        cmd = 'cartographer_node -configuration_basename spirit_localization.lua -load_state_filename '
        live_map.check_localizer(cmd+registration.PREFIX+'.pbstream')
        for wrong in ('', cmd+'single.pbstream', (cmd+registration.PREFIX+'.pbstream\n')*2):
            with self.assertRaises(ValueError):
                live_map.check_localizer(wrong)
        with self.assertRaisesRegex(ValueError, '栅格'):
            live_map.check_grid(dict(header=dict(frame_id='map'), info=dict(origin={},width=759,height=964),
                                     data=[]))

    def register(self, **kw):
        config = read(sites.site_file(sites.ROOT, sites.BCLEAR))['ugv']
        item = {k:config[k] for k in ('pgm_sha256', 'pbstream_sha256', 'floor_id')}
        item.update(site=sites.BCLEAR, map_id='9000000000001')
        item.update(kw)
        self.reg.write_bytes(archive.encode(item))

    def test_no_preset_or_catalog_at_runtime(self):
        fail = AssertionError('独立路线不应展开历史任务或调用旧航点模板')
        self.stack.enter_context(patch('console_protocol.load_four', side_effect=fail))
        for mod in (plan, import_route):
            self.stack.enter_context(patch.object(mod, 'catalog', unavailable))
        with patch.object(plan, 'preset', side_effect=fail):
            for site in sites.MONITOR_SITES:
                for profile in ('aisle-short','aisle-long','aisle-high','aisle-scan'):
                    with self.subTest(site=site, profile=profile):
                        task = plan.prepare(dict(self.source, site=site, profile=profile))
                        data, sel = import_route.build(task)
                        self.assertEqual(data['tasks'], [sel])
                        self.assertFalse(sel['capturePhotos'])
                        self.assertFalse(sel['importPreset'])
                        self.assertEqual(len(sel['stops']), 5)
                        self.assertEqual(sel['stops'][0]['name'], 'A1')
                        self.assertEqual(len(sel['ugvTrack']['stations']), 2)
                        self.assertEqual(sel['stationPolicy']['winch'], 'base-v1')
                        self.assertEqual(sel['ugvTrack']['station_profile'], 'scan' if profile=='aisle-scan' else 'pnc')

    def test_one_wall_file_and_one_profile_per_compile(self):
        source = dict(self.source, profile='aisle-virtual')
        original = Path.read_bytes
        reads = []
        def observe(path):
            reads.append(path.name)
            return original(path)
        with patch.object(Path, 'read_bytes', observe), \
                patch.object(import_route, 'resources', wraps=import_route.resources) as resources:
            plan.compile_details(source, signed=False)
            self.assertEqual(resources.call_count, 1)
            self.assertEqual(reads.count('mn_four_level_walls.json'), 1)
            self.assertEqual(reads.count('pnc.yaml'), 1)
            plan.compile_details(source, signed=False)
            self.assertEqual(reads.count('mn_four_level_walls.json'), 2)

    def test_single_pass_cloud_cache_and_prior(self):
        import builtins
        import numpy as np
        from uav_relocalization import cache, settings
        from map_manager.validator import validation_reads
        site = sites.load_site(sites.MN_LEVEL)
        folder = self.tmp/site.uav['map_id']
        folder.mkdir()
        pcd = folder/'map_world.pcd'
        pcd.write_bytes(b'point cloud fixture')
        sha = hashlib.sha256(pcd.read_bytes()).hexdigest()
        cfg = settings.load(site.reloc_config, zone_center_xy_m=site.uav['reloc_center_xy_m'],
                            zone_center_z_m=site.uav['reloc_center_z_m'])
        meta = b'{"floor":{"trusted":true}}'
        (folder/'meta.json').write_bytes(meta)
        key = cache.cache_key(meta, pcd, cfg)
        np.savez(folder/'reloc_cache_v2.npz', key=key, lo=0, dims=0, grid=0, n=0, good=0, res=0)
        default = folder/'prior_grid.bin'
        default.write_bytes(b'default')
        prior = folder/'selected.bin'
        payload = bytes([1, 0, 2])
        fields = [sha, hashlib.sha256(payload).hexdigest(), *(['0'*64]*4)]
        header = ('EGO_PRIOR_1 uav_map 0.05 0 0 0 3 1 1 '+' '.join(fields)+'\n').encode()
        prior.write_bytes(header+payload)
        base = replace(site, uav=dict(site.uav, map_sha256=sha,
                                      prior_sha256=hashlib.sha256(default.read_bytes()).hexdigest()))
        chosen = replace(site, uav=dict(base.uav, prior_grid=prior.name,
                                        prior_sha256=hashlib.sha256(prior.read_bytes()).hexdigest()))
        original, counts = builtins.open, []
        def count(path, *args, **kwargs):
            counts.append(Path(path))
            return original(path, *args, **kwargs)
        with patch('builtins.open', count), patch('io.open', count), validation_reads():
            grid = chosen.verify_map(folder, check_cache=True, navigation=True, base=base)
        self.assertEqual([counts.count(p) for p in (pcd, prior, default)], [1, 1, 1])
        self.assertEqual(grid.cells.ravel().tolist(), list(payload))
        self.assertFalse(grid.cells.flags.writeable)
        prior.write_bytes(header+bytes([1, 0, 1]))
        with self.assertRaisesRegex(ValueError, '内容校验'):
            chosen.verify_map(folder, navigation=True)
        pcd.write_bytes(b'changed')
        with self.assertRaisesRegex(ValueError, '缓存'):
            chosen.verify_localization(folder, check_cache=True)
        with self.assertRaisesRegex(ValueError, '指纹'):
            chosen.verify_localization(folder)

    def test_virtual_no_raster(self):
        from copy import deepcopy
        from tools.uav.missions.four_route import matches_prior
        for name,profile in [(sites.MN_LEVEL,'aisle-virtual'), (sites.BCLEAR,'aisle-virtual'),
                             (sites.BCLEAR,'aisle-virtual-second')]:
            task = plan.prepare(dict(self.source,site=name,profile=profile))
            selected = import_route.build(task)[1]
            track = selected['ugvTrack']
            self.assertNotIn('grid',track)
            p = track['planning']
            self.assertNotIn('prior_grid',p)
            model = p['virtual_walls']
            grid = dict(virtual_walls_file=str(plan.ROOT/model['file']),
                        virtual_walls_active_sha256=model['sha256'])
            self.assertTrue(matches_prior(None,p,grid))
            self.assertFalse(matches_prior(None,p,dict(grid,prior_grid_file='legacy')))
            self.assertFalse(matches_prior(None,p,dict(grid,virtual_walls_active_sha256='0'*64)))
            if name == sites.MN_LEVEL:
                result = plan.compile_plan(task)
                self.assertEqual(simulate(result)['state'], 'done')
                with self.assertRaisesRegex(ValueError,'相对起飞高度'):
                    source = dict(deepcopy(self.source),site=name,profile=profile)
                    source['stations'][0]['targets'][0]['xyz'][2]=4.
                    plan.compile_plan(plan.prepare(source))
            else:
                with patch.object(sites, 'registered_map', return_value='9000000000001'):
                    rebound = import_route.build(task)[1]['ugvTrack']
                    self.assertEqual(rebound['map_id'],'9000000000001')
                    self.assertEqual(rebound['planning'],p)

    def test_rolling_window_budget_and_signature(self):
        from . import profiles
        name = sites.MN_LEVEL
        site = plan.load_site(name, validate_routes=False, allow_unbound=True)
        profile = 'aisle-virtual'
        cfg = read(plan.ROOT/'config/monitor'/(name+'.yaml'))
        original = profiles.resources(site,profile)[2]
        selected = cfg['profiles'][profile]
        with patch.object(profiles,'read',return_value=cfg):
            selected['map_backend']='incremental'
            self.assertNotEqual(original, profiles.resources(site,profile)[2])
            selected['planning'].update(ego_size_x_m=200.,ego_size_y_m=100.)
            with self.assertRaises(ValueError):
                profiles.resources(site,profile)
            selected['map_backend']='rolling'
            _,track,revision=profiles.resources(site,profile)
            self.assertEqual(track['planning']['map_backend'],'rolling')
            self.assertNotEqual(original,revision)
            selected['planning']['ego_ceil_z_m']=24.
            with self.assertRaises(ValueError):
                profiles.resources(site,profile)

    def test_virtual_moving_tether(self):
        from tools.uav.missions.roof_route import VirtualCorridor
        from map_manager.virtual_walls import VirtualWalls
        import numpy as np
        tf = dict(x=0,y=0,z=0,yaw_deg=0)
        walls = VirtualWalls(dict(schema=1,frame='map',audited=True,front_margin_m=.1,
            axis=dict(uav_rotation_deg=0,offset_m=[0,0]),map_from_uav_map=tf,map_from_ugv_map=tf,
            boxes=[dict(id='横梁',lo=[-.1,-.1,1],hi=[.1,.1,2])],
            rooms=[dict(id='通道',lo=[-3,-3,0],hi=[3,3,5])]))
        cc = VirtualCorridor(walls,dict(body_half_extent=[.27,.27,.15],
            warehouse_min_m=[-3,-3,0],warehouse_max_m=[3,3,5]))
        with self.assertRaisesRegex(ValueError,'系留线.*横梁'):
            cc.sweep(np.array([[-1.,0,3]]),np.array([[1.,0,3]]),
                     np.array([-1.,0,.4]),np.array([1.,0,.4]),'转场')

    def test_only_selected_profile_affects_revision(self):
        task = plan.prepare(self.source)
        original = plan.compile_plan(task)
        from . import profiles
        def modified(path):
            obj = read(path)
            if 'profiles' in obj:
                del obj['profiles']['aisle-scan']
                del obj['priors']['high']
                del obj['grids']['full']
            return obj
        with patch.object(profiles, 'read', side_effect=modified):
            self.assertEqual(original, plan.compile_plan(task))
        other = dict(self.source, name='只改名称')
        self.assertNotEqual(plan.compile_plan(plan.prepare(other))['planId'], original['planId'])
        task['stations'][0]['targets'][0]['hover_s'] = 1.4
        self.assertNotEqual(plan.compile_plan(task)['planId'], original['planId'])
        for key, value in [('profile','aisle-scan'), ('site', sites.BCLEAR), ('mapSha256', '0'*64)]:
            with self.assertRaises(ValueError):
                import_route.build(dict(task, **{key:value}))

    def test_unregistered_refuses_real_preview_even_with_valid_signature(self):
        task = self.double()
        self.assertIsNone(plan.task_site(task, allow_unbound=True).ugv['map_id'])
        self.assertEqual(simulate(plan.compile_plan(task))['progress'], 5)
        self.assertFalse(self.reg.exists())
        self.assertIn('blocked', next(s for s in gateway.capabilities()['sites'] if s['id']==sites.BCLEAR))
        key = self.tmp/'keys'
        archive.keygen(key)
        payload = archive.sign(task, key/'publisher.key')
        original = archive.verify
        with patch.object(archive, 'verify', lambda b:original(b,key/'publisher.pem')), \
                patch.multiple(gateway.board, STATE=self.tmp, rpc=lambda *_:dict(state='stopped')), \
                patch.object(gateway,'spawn',side_effect=AssertionError('未注册不可启动')):
            gw = gateway.Gateway()
            with self.assertRaisesRegex(ValueError, '尚未绑定'):
                gw.prepare({'archive':base64.b64encode(payload).decode()})
            self.assertIsNone(gw.preview)
            self.assertIsNone(gw.payload)
            with self.assertRaises(ValueError):
                gw.start(dict(planId='bad', confirmed=True, requestId='1'*32))

    def test_registration_binds_device_not_source_file(self):
        original = self.double()
        self.register()
        a = plan.prepare(original, signed=True)
        before = plan.compile_plan(a)
        site = plan.task_site(a)
        self.assertEqual(site.ugv['map_id'], '9000000000001')
        self.assertEqual(site.asset_signature, original['siteSignature'])
        _, selected = import_route.build(a)
        self.register(map_id='9000000000002')
        after = plan.compile_plan(plan.prepare(a, signed=True))
        self.assertNotEqual(before['planId'], after['planId'])
        self.assertEqual(before['task'], after['task'])
        with self.assertRaisesRegex(ValueError, '不一致'):
            import_route.loader(a,selected)(plan.task_site(a))
        for change in [dict(pgm_sha256='0'*64), dict(pbstream_sha256='0'*64), dict(floor_id='7'),
                       dict(map_id='1797652541960'), dict(map_id='1797759159851'), dict(map_id='0')]:
            self.register(**change)
            with self.assertRaisesRegex(ValueError, 'B-clear'):
                plan.task_site(a)
        with self.assertRaisesRegex(ValueError, '停用'):
            sites.load_site('mnpq_level')
        self.assertEqual(plan.prepare(self.source)['site'], sites.MN_LEVEL)

    def test_mismatched_site_speed_and_profile(self):
        for invalid in [dict(profile='aisle-other'),dict(site='mnpq_level'),
                        dict(site=sites.BCLEAR,profile='uav_mn_four'),dict(ugv_map_id='5'),
                        dict(pace=plan.Pace('fast',4,4).as_dict())]:
            with self.assertRaises(ValueError):
                plan.prepare(dict(self.source,**invalid))

    def test_map_container_signature_and_names(self):
        from cryptography.hazmat.primitives.serialization import load_pem_public_key
        from cryptography.hazmat.backends import default_backend
        keys = self.tmp/'keys'
        archive.keygen(keys)
        site = sites.load_site(sites.BCLEAR,allow_unbound=True)
        folder = self.tmp/site.uav['map_id']
        folder.mkdir()
        pcd = b'FIELDS x y z\nTYPE F F F\nSIZE 4 4 4\nPOINTS 1\nDATA binary\n'+bytes(12)
        (folder/'map_world.pcd').write_bytes(pcd)
        with self.assertRaisesRegex(ValueError, '指纹'):
            archive.sign_map(site,folder,keys/'publisher.key')
        mapped = replace(site, uav=dict(site.uav,map_sha256=hashlib.sha256(pcd).hexdigest()))
        payload = archive.sign_map(mapped,folder,keys/'publisher.key')
        with ZipFile(io.BytesIO(payload)) as z:
            self.assertEqual(z.namelist(), ['map.json','signature.ed25519','map_world.pcd'])
            raw = z.read('map.json')
            key = load_pem_public_key((keys/'publisher.pem').read_bytes(),backend=default_backend())
            key.verify(z.read('signature.ed25519'), raw)
            self.assertEqual(json.loads(raw)['mapSha256'],hashlib.sha256(z.read('map_world.pcd')).hexdigest())
        with self.assertRaises(ValueError):
            archive.verify(payload,keys/'publisher.pem')

    def test_replacement_preview_checks_car_and_blocks_start(self):
        from . import live_map
        task = self.double()
        binding = sites.replacement_binding()
        self.reg.write_bytes(archive.encode(binding))
        site = plan.task_site(task)
        self.assertEqual(site.ugv['map_id'], sites.MNPQ_MAP)
        self.assertEqual(site.asset_signature, task['siteSignature'])
        payload = {'archive':base64.b64encode(b'signed').decode()}
        with patch.object(archive, 'verify', return_value=task), \
                patch.multiple(gateway.board, STATE=self.tmp, rpc=lambda *_:dict(state='stopped')), \
                patch.object(plan, 'check_map'), patch('tether_config.resolve_ugv_ws_urls', return_value=['fake']), \
                patch.object(live_map, 'RobotSshClient') as car, \
                patch.object(gateway, 'spawn', side_effect=AssertionError('不应产生设备动作')):
            read_only = car.return_value.run
            proof = ''.join(f'{sha}  {registration.PREFIX}.{key}\n' for key,sha in sites.REPLACEMENT_SHA.items())
            read_only.return_value = (0, proof)
            gw = gateway.Gateway()
            preview = gw.prepare(payload)
            self.assertTrue(read_only.call_args[0][0].startswith('sha256sum -- '))
            with self.assertRaisesRegex(ValueError, '仅可预览'):
                gw.start(dict(planId=preview['planId'], confirmed=True, requestId='1'*32))
            with self.assertRaisesRegex(ValueError, '仅可预览'):
                gateway.board.start(dict(siteId=sites.BCLEAR))
            for digest in sites.REPLACEMENT_SHA.values():
                read_only.return_value = (0, proof.replace(digest, '0'*64))
                with self.assertRaisesRegex(ValueError, '指纹'):
                    gw.prepare(payload)
                self.assertIsNone(gw.preview)
            read_only.side_effect = live_map.UgvBagError()
            with self.assertRaisesRegex(ValueError, '无法读取'):
                gw.prepare(payload)
        for change in [dict(mode='new'),dict(preview_only=False),dict(preview_only=1),
                       dict(yaml_sha256='0'*64),dict(floor_id='7'),dict(map_id=sites.SINGLE_MAP)]:
            self.reg.write_bytes(archive.encode(dict(binding,**change)))
            with self.assertRaises(ValueError):
                plan.task_site(task)

    def test_replace_requires_matching_exports(self):
        from shutil import copytree
        old, new = self.tmp/'before', self.tmp/'after'
        floor, mid = sites.MN_FLOOR, sites.MNPQ_MAP
        def make(fid, ids):
            folder = old/fid
            folder.mkdir(parents=True)
            items = []
            for k in ids:
                items.append(dict(mapId=k, mapFile=f'/home/spirit/.ros/maps/{fid}/{k}.pbstream'))
                for ext in registration.OLD_SHA:
                    (folder/(k+'.'+ext)).write_bytes(b'old')
            return dict(floorId=fid, defaultmap=ids[0], maps=items)
        doc = dict(defaultFloor=floor, floors=[make(floor,[sites.SINGLE_MAP,floor,mid]),
                                             make('3',['11','12','13','14','15'])])
        item = doc['floors'][0]['maps'][2]
        item.update(mapName='mnpq',points=[dict(pointId=1797759103816)],
                    initialId=1797759140721,chargeId=1797759128860,
                    systemPoints=[dict(pointId=1797759140721),dict(pointId=1797759128860)])
        (old/'spiritMaps.json').write_text(json.dumps(doc))
        copytree(old, new)
        item.update(mapName='双走廊',points=[],systemPoints=[],initialId=None,chargeId=None)
        (new/'spiritMaps.json').write_text(json.dumps(doc))
        def bind():
            return registration.binding(old,new,mid,replace_mnpq=True)
        with patch.dict(registration.OLD_SHA,{k:hashlib.sha256(b'old').hexdigest() for k in registration.OLD_SHA}), \
                patch.dict(sites.REPLACEMENT_SHA,{k:hashlib.sha256(b'new').hexdigest() for k in sites.REPLACEMENT_SHA}), \
                patch.object(registration,'read',side_effect=lambda p:dict(ugv=dict(
                    floor_id=floor,pgm_sha256=sites.REPLACEMENT_SHA['pgm'],
                    pbstream_sha256=sites.REPLACEMENT_SHA['pbstream'])) if p.suffix=='.yaml' else read(p)):
            for ext in registration.OLD_SHA:
                (new/floor/(mid+'.'+ext)).write_bytes(b'new')
            self.assertEqual(bind(),sites.replacement_binding())
            with self.assertRaises(ValueError):
                registration.binding(old,new,mid)
            for root,rel in [(old,f'{floor}/{mid}.pbstream'),(new,f'{floor}/{mid}.pgm'),
                             (new,f'{floor}/{mid}.yaml'),(new,'3/14.pgm')]:
                path = root/rel
                original = path.read_bytes()
                path.write_bytes(b'changed')
                with self.assertRaisesRegex(ValueError,'指纹'):
                    bind()
                path.write_bytes(original)
            item['chargeId'] = 1797759128860
            (new/'spiritMaps.json').write_text(json.dumps(doc))
            with self.assertRaisesRegex(ValueError,'登记表'):
                bind()

    def test_binding_from_two_exports(self):
        old,new = self.tmp/'before', self.tmp/'after'
        config = read(sites.site_file(sites.ROOT,sites.BCLEAR))
        ugv = config['ugv']
        floor, mid = ugv['floor_id'], '9000000000001'
        files = {'pgm':b'pixel', 'pbstream':b'localization'}
        for path, ids in [(old,[]),(new,[mid])]:
            (path/floor).mkdir(parents=True)
            items = [dict(mapId=k,mapFile=k+'.pbstream') for k in ['1797652541960','1797759159851']+ids]
            (path/'spiritMaps.json').write_text(json.dumps(dict(floors=[dict(floorId=floor,maps=items)])))
        for ext, payload in files.items():
            ugv[ext+'_sha256'] = hashlib.sha256(payload).hexdigest()
            (new/floor/(mid+'.'+ext)).write_bytes(payload)
        (new/floor/(mid+'.yaml')).write_text(json.dumps(dict(image=mid+'.pgm',resolution=.05,
              origin=[-17.9715606689,-5.5163482666,0.],negate=0,occupied_thresh=.65,free_thresh=.196)))
        original = registration.read
        with patch.object(registration,'read',side_effect=lambda p:config if p.name==sites.BCLEAR+'.yaml' else original(p)):
            self.assertEqual(registration.binding(old,new,mid)['map_id'],mid)
            with self.assertRaises(ValueError):
                registration.binding(new,new,mid)
            (new/floor/(mid+'.pgm')).write_bytes(b'changed')
            with self.assertRaisesRegex(ValueError, '指纹'):
                registration.binding(old,new,mid)


def unavailable(*_args, **_kwargs):
    raise AssertionError('不应加载无关模板')
