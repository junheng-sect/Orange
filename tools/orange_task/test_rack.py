"""仅用临时密钥测试桌面地图的 V1 兼容和 V2 货架签发。"""
from dataclasses import replace
import hashlib
from io import BytesIO
import json
import math
import os
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch
from zipfile import ZipFile, ZIP_STORED

from cryptography.hazmat.backends import default_backend
from cryptography.hazmat.primitives.serialization import load_pem_public_key

from . import archive, plan, rack


class RackMaps(unittest.TestCase):
    def setUp(self):
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.tmp = Path(tmp.name)
        archive.keygen(self.tmp/'keys')
        self.private = self.tmp/'keys/publisher.key'
        self.public = load_pem_public_key((self.tmp/'keys/publisher.pem').read_bytes(),
                                          backend=default_backend())
        site = plan.load_site('mn_four_level', validate_routes=False, allow_unbound=True)
        self.folder = self.tmp/'uav'/site.uav['map_id']
        self.folder.mkdir(parents=True)
        point = b'FIELDS x y z\nTYPE F F F\nSIZE 4 4 4\nPOINTS 1\nDATA binary\n'+bytes(12)
        (self.folder/'map_world.pcd').write_bytes(point)
        sha = hashlib.sha256(point).hexdigest()
        tf = dict(x=1., y=4., z=.45, yaw_deg=108.)
        self.site = replace(site, uav=dict(site.uav, map_sha256=sha, map_from_uav_map=tf))
        self.path = self.tmp/'data.json'
        self.bay = dict(v=1.4, posts=[[1, 1.1, 0, 4.1], [4, 4.1, 0, 4.2]],
                        beams=[[1.1, 4, 1, 1.2], [1.1, 4, 2, 2.15]])
        self.face = dict(id='S1R', bays=[self.bay], points=['不入包'], slots=['不入包'])
        self.data = dict(frame='map', map_id=self.folder.name, sha256=sha, map_from_uav_map=tf,
                         axis=dict(offset_m=[2, 3], uav_rotation_deg=18), faces=[self.face])

    def sign(self, **updates):
        self.path.write_text(json.dumps(dict(self.data, **updates)), encoding='utf-8')
        return archive.sign_map(self.site, self.folder, self.private, self.path)

    def unpack(self, payload):
        with ZipFile(BytesIO(payload)) as z:
            self.assertEqual(z.namelist(), ['map.json', 'signature.ed25519', 'map_world.pcd', 'rack.json'])
            self.assertTrue(all(i.compress_type == ZIP_STORED for i in z.infolist()))
            raw = z.read('map.json')
            self.public.verify(z.read('signature.ed25519'), raw)
            doc, body = json.loads(raw), z.read('rack.json')
            self.assertEqual(doc['schema'], 2)
            self.assertEqual(doc['rackSha256'], hashlib.sha256(body).hexdigest())
            self.assertEqual(doc['mapSha256'], hashlib.sha256(z.read('map_world.pcd')).hexdigest())
            model = json.loads(body)
            self.assertEqual(model['schema'], 1)
            self.assertEqual(model['frame'], 'map')
            for key in ('mapId', 'site', 'siteSignature', 'mapSha256', 'mapFromUavMap'):
                self.assertEqual(model[key], doc[key])
            return model

    def test_version_and_coordinates(self):
        old = archive.sign_map(self.site, self.folder, self.private)
        self.assertEqual(old, archive.sign_map(self.site, self.folder, self.private, None))
        with ZipFile(BytesIO(old)) as z:
            self.assertEqual(z.namelist(), ['map.json', 'signature.ed25519', 'map_world.pcd'])
            manifest = json.loads(z.read('map.json'))
            self.assertEqual(manifest['schema'], 1)
            self.assertNotIn('rackSha256', manifest)
        model = self.unpack(self.sign())
        self.assertEqual(model['yawDeg'], 90.)
        self.assertAlmostEqual(model['origin'][0], 4.)
        self.assertAlmostEqual(model['origin'][1], 2.)
        self.assertEqual(model['faces'], [dict(id='S1R', side='R', bays=[self.bay])])

    def test_measurement_identity_and_axis(self):
        for change in (dict(frame='uav_map'), dict(map_id='other'), dict(sha256='0'*64),
                       dict(map_from_uav_map=dict(self.data['map_from_uav_map'], z=.46)),
                       dict(axis=dict(self.data['axis'], offset_m=[True, 0]))):
            with self.subTest(change=change), self.assertRaises(ValueError):
                self.sign(**change)
        (self.tmp/'metrics.json').write_text(json.dumps(dict(pcd_sha256=self.data['sha256'],
                                                          axis=self.data['axis'])))
        with self.assertRaisesRegex(ValueError, '测量轴'):
            self.sign(axis=dict(self.data['axis'], uav_rotation_deg=19))

    def test_invalid_geometry(self):
        for bad in ([], [self.face, self.face], [dict(self.face, id='S1X')],
                    [dict(self.face, bays=[])], [dict(self.face, bays=[self.bay, self.bay])]):
            with self.subTest(bad=bad), self.assertRaises(ValueError):
                self.sign(faces=bad)
        for invalid in (dict(v=math.nan), dict(v=1e60), dict(posts=self.bay['posts'][::-1]),
                        dict(beams=[]), dict(beams=[[1.1, 4, 1, 6]]), dict(beams=[[1, 4, 1, 2]]),
                        dict(beams=[[1.1, 4, 1, 2], [1.1, 4, 1.8, 3]])):
            with self.subTest(invalid=invalid), self.assertRaises(ValueError):
                self.sign(faces=[dict(self.face, bays=[dict(self.bay, **invalid)])])
        for module, name in ((rack, 'MAX_BAYS'), (rack, 'MAX_BEAMS'), (archive, 'MAX_RACK')):
            with self.subTest(name=name), patch.object(module, name, 0), self.assertRaises(ValueError):
                self.sign()

    @unittest.skipUnless(os.environ.get('RACK_RESULTS'), '可设置 RACK_RESULTS 核对两套实测数据')
    def test_measured_maps(self):
        root = Path(os.environ['RACK_RESULTS'])
        for name, site_id, counts in [('single_aisle', 'mn_four_level', [12, 11]),
                                      ('double_aisle', 'mnpq_bclear_level', [12, 11, 11, 11])]:
            with self.subTest(name=name):
                site = plan.load_site(site_id, validate_routes=False, allow_unbound=True)
                folder = plan.ROOT/'maps'/name/'uav'/site.uav['map_id']
                path = root/name/'data.json'
                model = self.unpack(archive.sign_map(site, folder, self.private, path))
                self.assertEqual([len(f['bays']) for f in model['faces']], counts)
                source = json.loads(path.read_text(encoding='utf-8'))
                for original, face in zip(source['faces'], model['faces']):
                    self.assertEqual(face['id'], original['id'])
                    for b, measured in zip(face['bays'], original['bays']):
                        self.assertEqual(b, {k: measured[k] for k in ('v', 'posts', 'beams')})
