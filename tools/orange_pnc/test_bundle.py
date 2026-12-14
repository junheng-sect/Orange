"""Offline consistency test for the controller source bundle and board pins."""
import hashlib
import io
import json
from pathlib import Path
import sys
import tarfile
import unittest

import deploy

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'src/navigation/car_motion/src'))
from car_motion import orange_path, orange_owner
from orange_gates import DIGEST


class BundleTests(unittest.TestCase):
    def test_site_and_controller_match_board_pins(self):
        archive = deploy.archive()
        self.assertEqual(deploy.release_id(archive), orange_path.VERSION)
        with tarfile.open(fileobj=io.BytesIO(archive)) as tar:
            site = tar.extractfile('site.json').read()
            header = tar.extractfile('thresholds.hpp').read().decode()
        self.assertEqual(hashlib.sha256(site).hexdigest(), orange_owner.SCAN_SITE_SHA)
        self.assertEqual(json.loads(site)['thresholds_sha256'], DIGEST)
        self.assertIn(DIGEST, header)
        self.assertNotIn('data', json.loads(site)['grid'])
        self.assertEqual(len(json.loads(site)['scan_transfer']['points']), 31)

    def test_session_refuses_missing_and_mismatched_digests(self):
        session = orange_path.Session('a'*16, 'full')
        status = dict(drive=True, state='IDLE', ready='', laser_only=False,
                      stopped=True, map_ok=True, floor_ok=True, walls_ok=True)
        self.assertTrue(session.blocked(status))
        status['thresholds_sha256'] = 'wrong'
        self.assertTrue(session.blocked(status))
        status['thresholds_sha256'] = DIGEST
        self.assertFalse(session.blocked(status))


if __name__ == '__main__':
    unittest.main()
