"""本机自检不依赖相机、板卡、网络、GStreamer 安装或 Linux /proc。"""
from contextlib import redirect_stderr, redirect_stdout
import io
import os
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import Mock, patch

import check_desktop as checker


class CheckDesktopTest(unittest.TestCase):
    def setUp(self):
        self.gst = Mock()
        for stub in (
            patch.object(checker, "gstreamer", return_value=self.gst),
            patch.object(checker, "check_opencv", return_value=True),
            patch.object(checker.shutil, "which", return_value="ssh"),
            patch.object(checker, "sys", version_info=(3, 11, 0)),
            patch.object(checker, "check_config", return_value=True),
        ):
            stub.start()
            self.addCleanup(stub.stop)

    def run_check(self):
        output = io.StringIO()
        with redirect_stdout(output), redirect_stderr(output):
            code = checker.main()
        return code, output.getvalue()

    def test_checkout_runs_without_devices_or_proc(self):
        original = Path.open

        def read_local(path, *args, **kwargs):
            if path.parts[:2] == ("/", "proc"):
                raise FileNotFoundError
            return original(path, *args, **kwargs)

        with patch.object(Path, "open", read_local), patch("subprocess.Popen") as process, \
                patch("socket.socket.connect") as connect, patch("socket.socket.bind") as bind:
            code, text = self.run_check()
        self.assertEqual(code, 0, text)
        process.assert_not_called()
        connect.assert_not_called()
        bind.assert_not_called()
        self.assertEqual([call.args[0] for call in self.gst.ElementFactory.make.call_args_list],
                         list(checker.GST_ELEMENTS))

    def test_report_missing_dependencies_together(self):
        checker.shutil.which.return_value = None
        checker.check_opencv.side_effect = ImportError
        self.gst.ElementFactory.make.side_effect = lambda name, _: None if name == "avdec_h264" else object()
        code, text = self.run_check()
        self.assertEqual(code, 1)
        for label in ("SSH", "OpenCV", "GStreamer avdec_h264"):
            self.assertIn("失败  " + label, text)

    def test_configuration_diagnostics_are_redacted(self):
        def malformed():
            print("PRIVATE_VALUE", file=sys.stderr)
            print("PRIVATE_VALUE")
            raise ValueError("PRIVATE_VALUE")

        checker.check_config.side_effect = malformed
        code, text = self.run_check()
        self.assertEqual(code, 1)
        self.assertIn("失败  板端", text)
        self.assertNotIn("PRIVATE_VALUE", text)

    def test_missing_assets_and_camera_runtime(self):
        checker.gstreamer.side_effect = ImportError
        with patch.object(Path, "read_bytes", return_value=b""):
            code, text = self.run_check()
        self.assertEqual(code, 1)
        self.assertIn("失败  已构建", text)
        self.assertIn("失败  PyGObject", text)


class ConfigTest(unittest.TestCase):
    def test_reads_private_settings_without_creating_a_broker(self):
        import tether_config
        with tempfile.TemporaryDirectory() as tmp, patch.dict(os.environ, {}, clear=True), \
                patch.object(tether_config, "BrokerClient", create=True) as broker:
            root = Path(tmp) / "tools/warehouse_monitor"
            ugv = root.parent / "ugv_web"
            ugv.mkdir(parents=True)
            (root.parents[1] / ".env").write_text("UGV_ROSBRIDGE_URL=ws://vehicle.test:9090\n")
            winch = ugv / "winch.local.json"
            winch.write_text('{"host":"winch.test","port":1234}')
            with patch.object(checker, "ROOT", root):
                self.assertTrue(checker.check_config())
                winch.write_text('{"host":"winch.test","port":-1}')
                self.assertTrue(checker.check_config())  # Independent 8080 config is irrelevant.
            broker.assert_not_called()


if __name__ == "__main__":
    unittest.main()
