"""场地启动资源选择，不依赖 ROS 或设备。"""
import os
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from map_manager.site import MN_LEVEL, ROOT, Site, load_site
from map_manager.startup import verified_site
from map_manager.validator import read


class StartupTest(unittest.TestCase):
    def setUp(self):
        site = load_site(MN_LEVEL)
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.args = dict(site=MN_LEVEL, session='a'*32, signature=site.signature,
                         mapping=Path(folder.name), level_roundtrip=True, virtual_walls_sha256=None)
        env = patch.dict(os.environ, ORANGE_SITE=MN_LEVEL, ORANGE_SITE_SIGNATURE=site.signature,
                         ORANGE_IMPORT_DIGEST='')
        env.start()
        self.addCleanup(env.stop)

    def verify(self, **changes):
        return verified_site(SimpleNamespace(**dict(self.args, **changes)))

    def test_only_level_roundtrip_can_start_without_grid(self):
        with patch.object(Site, 'verify_localization') as localize:
            self.verify()
            localize.assert_called_once_with(self.args['mapping'], check_cache=True)
            with self.assertRaisesRegex(ValueError, '缺少任务先验'):
                self.verify(level_roundtrip=False)
            localize.side_effect = ValueError('重定位缓存无效')
            with self.assertRaisesRegex(ValueError, '重定位缓存'):
                self.verify()

    def test_ground_binding_must_match_session_and_site(self):
        with patch.object(Site, 'verify_localization') as localize:
            for change in (dict(virtual_walls_sha256='a'*64), dict(site=None), dict(session=''),
                           dict(signature=None), dict(signature='0'*64)):
                with self.subTest(change=change), self.assertRaises(ValueError):
                    self.verify(**change)
            for change in (dict(ORANGE_IMPORT_DIGEST='b'*64), dict(ORANGE_SITE='mn_four'),
                           dict(ORANGE_SITE_SIGNATURE='')):
                with self.subTest(change=change), patch.dict(os.environ, change), self.assertRaises(ValueError):
                    self.verify()
            localize.assert_not_called()

    def test_signed_virtual_walls_still_require_their_binding(self):
        binding = read(ROOT/'config/monitor'/(MN_LEVEL+'.yaml'))['virtual_walls']
        with patch.object(Site, 'verify_localization') as localize:
            with self.assertRaisesRegex(ValueError, '签名巡检'):
                self.verify(level_roundtrip=False, virtual_walls_sha256=binding['sha256'])
            with patch.dict(os.environ, ORANGE_IMPORT_DIGEST='b'*64):
                with self.assertRaisesRegex(ValueError, '虚拟墙版本'):
                    self.verify(level_roundtrip=False, virtual_walls_sha256='0'*64)
                self.verify(level_roundtrip=False, virtual_walls_sha256=binding['sha256'])
            localize.assert_called_once_with(self.args['mapping'])
