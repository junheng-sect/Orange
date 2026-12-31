"""独立临时密钥与合成地图验证签发，不访问现场资源。"""
import gzip
import hashlib
import io
import json
from pathlib import Path
import struct
import tempfile
import unittest
from zipfile import ZipFile, ZIP_STORED

from cryptography.hazmat.backends import default_backend
from cryptography.hazmat.primitives import serialization

from tools.orange_task import archive, ugv_map


def _record(payload):
    data = gzip.compress(payload, mtime=0)
    return struct.pack('<Q', len(data)) + data


def _state(resolution=0.05):
    # v2 头、一组轨迹、一个二维子图和一个节点，仅测试封装。
    return b''.join([
        ugv_map.MAGIC,
        _record(bytes([8, 2])),
        _record(bytes([10, 6, 34, 4, 10, 0, 18, 0])),
        _record(bytes([18, 2, 10, 0])),
        _record(bytes([26, 15, 18, 13, 34, 11, 10, 9, 9]) + struct.pack('<d', resolution)),
        _record(bytes([34, 2, 10, 0])),
    ])


YAML = (b'image: map.pgm\nresolution: 0.05\norigin: [-1, 2, 0.0]\nnegate: 0\n'
        b'occupied_thresh: 0.65\nfree_thresh: 0.196\n')
PGM = b'P5\r\n# Cartographer map\r\n3 2\r\n255\r\n' + bytes([10, 32, 35, 255, 0, 128])


class SignedUgvMap(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.folder = Path(temp.name)
        archive.keygen(self.folder/'keys')
        self.key = self.folder/'keys/publisher.key'
        self.public = serialization.load_pem_public_key(
            self.key.with_suffix('.pem').read_bytes(), backend=default_backend())
        for name, data in [('map.pgm', PGM), ('map.yaml', YAML), ('map.pbstream', _state())]:
            (self.folder/name).write_bytes(data)

    def sign(self, **kwargs):
        return ugv_map.sign_ugv_map(self.folder, self.key, '车图 一', '1.0.0', **kwargs)

    def open(self, data):
        with ZipFile(io.BytesIO(data)) as z:
            self.assertEqual(z.namelist(), ['map.json', 'signature.ed25519', 'map.pgm',
                                           'map.yaml', 'map.pbstream'])
            self.assertTrue(all(f.compress_type == ZIP_STORED and not f.flag_bits
                                for f in z.infolist()))
            raw = z.read('map.json')
            self.public.verify(z.read('signature.ed25519'), raw)
            doc = json.loads(raw)
            self.assertEqual(raw, archive.encode(doc))
            for name in z.namelist()[2:]:
                self.assertEqual(z.read(name), (self.folder/name).read_bytes())
                self.assertEqual(hashlib.sha256(z.read(name)).hexdigest(), doc[name[4:]+'Sha256'])
            return doc

    def test_preview(self):
        data = self.sign()
        self.assertEqual(self.sign(), data)
        doc = self.open(data)
        self.assertEqual((doc['width'], doc['height'], doc['kind']), (3, 2, 'measured'))
        self.assertEqual(doc['origin'], [-1, 2, 0])
        self.assertIsNone(doc['sourceSha256'])
        self.assertNotIn(str(self.folder).encode(), data)

    def test_revisions(self):
        source = hashlib.sha256(PGM).hexdigest()
        doc = self.open(self.sign(source_sha256=source, revision_note='封闭一格'))
        self.assertEqual(doc['kind'], 'edited')
        self.assertEqual(doc['sourceSha256'], source)
        for kw in [dict(source_sha256='?'), dict(revision_note='修改'),
                   dict(source_sha256=source, revision_note='')]:
            with self.assertRaises(ValueError):
                self.sign(**kw)

    def test_grid_and_paths(self):
        p = self.folder/'map.pgm'
        for bad in [b'', PGM[:-1], PGM+b'x', PGM.replace(b'P5', b'P2'),
                    PGM.replace(b'3 2', b'8193 2'), PGM.replace(b'255', b'127')]:
            p.write_bytes(bad)
            with self.assertRaises(ValueError):
                self.sign()
        p.unlink()
        with self.assertRaises(ValueError):
            self.sign()
        p.symlink_to(self.key)
        with self.assertRaises(ValueError):
            self.sign()

    def test_yaml(self):
        for bad in [YAML.replace(b'map.pgm', b'../map.pgm'), YAML+b'negate: 1\n',
                    YAML.replace(b'0.196', b'0.8'), YAML.replace(b'0.05', b'.inf'),
                    YAML.replace(b'2, 0.0', b'2, 1.0'), YAML+b'exec: 1\n']:
            (self.folder/'map.yaml').write_bytes(bad)
            with self.assertRaises(ValueError):
                self.sign()

    def test_state_and_resolution(self):
        for bad in [_state()[:-1], _state()+b'x', b'not a state', _state(.1),
                    _state()+_record(bytes([34, 2, 10, 0]))]:
            (self.folder/'map.pbstream').write_bytes(bad)
            with self.assertRaises(ValueError):
                self.sign()
        (self.folder/'map.pbstream').write_bytes(_state(0.05000000074505806))
        self.open(self.sign())


if __name__ == '__main__':
    unittest.main()
