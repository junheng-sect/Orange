"""Offline consistency test for the controller source bundle and board pins."""
import hashlib
import io
import json
from pathlib import Path
import sys
import tarfile
import unittest
from unittest.mock import patch

import deploy

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'src/navigation/car_motion/src'))
from car_motion import orange_path, orange_owner
from orange_gates import DIGEST, LIMITS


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

    def test_lower_camera_snapshot_and_sources(self):
        with tarfile.open(fileobj=io.BytesIO(deploy.archive())) as tar:
            self.assertTrue({'lower_depth.hpp', 'lower_camera.hpp', 'test_lower_depth.cpp'}
                            <= set(tar.getnames()))
            header = tar.extractfile('thresholds.hpp').read().decode()
        for symbol, key in (('lower_min_height', 'lower_min_height_m'),
                            ('lower_max_height', 'lower_max_height_m'),
                            ('lower_range', 'lower_range_m'),
                            ('lower_half_angle', 'lower_half_angle_deg'),
                            ('lower_min_bin_points', 'lower_min_bin_points'),
                            ('lower_sparse_timeout', 'lower_sparse_timeout_s'),
                            ('scan_min_points', 'scan_min_points'),
                            ('obstacle_hold', 'obstacle_hold_s'),
                            ('scan_timeout', 'scan_timeout_s')):
            self.assertIn('constexpr double %s = %s;' % (symbol, LIMITS['car'][key]), header)

    def test_shadow_uses_requested_receipt(self):
        with patch.object(deploy, 'RobotSshClient') as client, patch.object(sys, 'argv', [
                'deploy.py', 'shadow', '--key', 'a'*16]):
            client.return_value.run.return_value = (0, 'PNC_RC_OK')
            deploy.main()
            command = client.return_value.run.call_args[0][0]
            self.assertIn('a'*16, command)
            self.assertNotIn('--enable-output', command)

    def test_session_refuses_missing_and_mismatched_digests(self):
        session = orange_path.Session('a'*16, 'lower')
        status = dict(drive=True, state='IDLE', ready='', laser_only=False, sensor_mode='lower', lower_depth={'fresh': True},
                      stopped=True, map_ok=True, floor_ok=True, walls_ok=True)
        self.assertTrue(session.blocked(status))
        status['thresholds_sha256'] = 'wrong'
        self.assertTrue(session.blocked(status))
        status['thresholds_sha256'] = DIGEST
        self.assertFalse(session.blocked(status))


if __name__ == '__main__':
    unittest.main()
