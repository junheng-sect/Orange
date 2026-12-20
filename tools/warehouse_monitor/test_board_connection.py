from pathlib import Path
from threading import Event
import io
import json
import os
import subprocess
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import board_connection
import desktop
import telemetry_session
from camera_view import Camera, REMOTE
from console_dispatch import Dispatch, PROTOCOL


class BoardConnectionTests(unittest.TestCase):
    def test_mac_reuse_requires_same_user_checkout_and_read_only_flags(self):
        monitor = Path("/workspace/tools/warehouse_monitor/monitor.py")
        flags = ["--port", "8767", "--telemetry-only", "--stop-on-stdin-close", "--board-status"]
        row = 'LISTEN 0 5 127.0.0.1:8767 0.0.0.0:* users:(("python3",pid=123,fd=3))'
        cmd = b"\0".join(os.fsencode(x) for x in ["python3", str(monitor), *flags]) + b"\0"
        with patch.object(subprocess, "check_output", return_value="") as ss, \
                patch.object(Path, "stat", return_value=SimpleNamespace(st_uid=os.getuid())) as stat, \
                patch.object(Path, "read_bytes", return_value=cmd) as args:
            self.assertIsNone(telemetry_session.listener("8767", monitor, flags))
            ss.return_value = row
            self.assertEqual(telemetry_session.listener("8767", monitor, flags), Path("/proc/123/fd/3"))
            for other in (row.replace("127.0.0.1", "0.0.0.0"), row + "\n" + row, row.split(" users")[0]):
                ss.return_value = other
                with self.assertRaises(SystemExit):
                    telemetry_session.listener("8767", monitor, flags)
            ss.return_value = row
            for other in (cmd.replace(b"workspace", b"other"), cmd.replace(b"--telemetry-only\0", b"")):
                args.return_value = other
                with self.assertRaises(SystemExit):
                    telemetry_session.listener("8767", monitor, flags)
            args.return_value = cmd
            stat.return_value = SimpleNamespace(st_uid=os.getuid()+1)
            with self.assertRaises(SystemExit):
                telemetry_session.listener("8767", monitor, flags)

    def test_mac_only_forwards_after_verified_monitor_is_ready(self):
        telemetry = desktop.Telemetry("board", 8766, 8767, Event())
        telemetry.control_path = "/tmp/private/telemetry"
        ready = "只读仓库监看 http://127.0.0.1:8767/\n".encode()
        for data, count in ((b"busy\n", 0), (ready.replace(b"8767", b"8765"), 0),
                            (b"ATTACHED 8767\n", 1), (b"ATTACHED 8765\n", 0),
                            (b"log\n" + ready + ready, 1)):
            with self.subTest(data=data), patch.object(subprocess, "run") as run:
                r, w = os.pipe()
                with os.fdopen(r, "rb") as stream:
                    with os.fdopen(w, "wb") as writer:
                        writer.write(data)
                    telemetry.watch()
                    channel = SimpleNamespace(stdout=stream, stdin=io.BytesIO(), poll=lambda: None)
                    telemetry.watch_connection(channel)
                    self.assertEqual(channel.stdin.getvalue(), b"\n" if data == b"ATTACHED 8767\n" else b"")
                self.assertEqual(run.call_count, count)
                if count:
                    self.assertEqual(run.call_args.args[0][-7:], [
                        "-S", telemetry.control_path, "-O", "forward", "-L",
                        "127.0.0.1:8766:127.0.0.1:8767", "board"])

    def test_attached_channel_exits_on_socket_change_or_expired_view(self):
        with patch.object(telemetry_session.select, "select", return_value=([], [], [])), \
                patch.object(os, "readlink", side_effect=["socket:[1]", "socket:[2]"]) as link:
            telemetry_session.follow("fd", 15)
            self.assertEqual(link.call_count, 2)
        with patch.object(telemetry_session.time, "monotonic", side_effect=[0, 1, 16]), \
                patch.object(telemetry_session.select, "select", return_value=([], [], [])), \
                patch.object(os, "readlink", return_value="socket:[1]"):
            telemetry_session.follow("fd", 15)

    def test_mac_reconnect_does_not_change_other_tunnels(self):
        for platform, port, reuse in (("darwin", 8767, True), ("linux", 8765, False),
                                      ("darwin", 8769, False)):
            with patch.object(desktop, "sys", platform=platform), patch.object(subprocess, "Popen") as launch, \
                    desktop.tunnel("board", 8766, port, control_path="/tmp/private/telemetry"):
                args = launch.call_args.args[0]
                self.assertEqual("-L" not in args, reuse)
                self.assertEqual(launch.call_args.kwargs["stdout"] == subprocess.PIPE, reuse)
                self.assertIn(f"--port {port} --telemetry-only --stop-on-stdin-close --board-status", args[-1])

    def test_status_reuses_the_private_telemetry_socket(self):
        stopped = Event()
        stopped.set()  # No worker connections.
        dispatch = Dispatch(None, "board", ["ssh"], stopped, "~/catkin_ws")
        telemetry = desktop.Telemetry("board", 8766, 8765, stopped)
        with telemetry.running(dispatch), patch.object(subprocess, "run") as run:
            path = Path(telemetry.control_path)
            self.assertEqual(path.parent.stat().st_mode & 0o777, 0o700)
            with patch.object(subprocess, "Popen") as launch, desktop.tunnel(
                    "board", 8766, 8765, control_path=str(path)):
                args = launch.call_args.args[0]
                self.assertIn("ControlMaster=yes", args)
                self.assertIn("ControlPersist=no", args)
                self.assertIn("--board-status", args[-1])
                self.assertEqual(args[args.index("-S")+1], str(path))
            run.return_value = subprocess.CompletedProcess([], 0, json.dumps(dict(protocol=PROTOCOL)))
            dispatch.update("status", {})
            args = run.call_args.args[0]
            self.assertIn("ControlMaster=no", args)
            self.assertEqual(args[args.index("-S")+1], str(path))
        self.assertFalse(path.parent.exists())
        self.assertEqual(dispatch.status_ssh, dispatch.ssh)

    def test_camera_bootstrap_on_split_and_merged_workspaces(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            for directory in ('devel', 'scripts', 'tools/warehouse_monitor'):
                (root / directory).mkdir(parents=True)
            (root / 'setup-noetic.bash').write_text('export CAMERA_TEST_ENV=noetic\n')
            (root / 'devel/setup.bash').write_text('export CAMERA_TEST_ENV+=-workspace\n')
            (root / 'tools/warehouse_monitor/camera_sender.py').write_text(
                'import os\nprint(os.environ["CAMERA_TEST_ENV"])\n')
            command = REMOTE.replace('/opt/ros/noetic/setup.bash', './setup-noetic.bash')
            helper = root / 'scripts/ros_net.sh'
            for script, expected, code in ((None, 'noetic-workspace', 0),
                                           ('export CAMERA_TEST_ENV+=-network', 'noetic-workspace-network', 0),
                                           ('return 1', '', 1)):
                with self.subTest(script=script):
                    if script is not None:
                        helper.write_text(script + '\n')
                    result = subprocess.run(['bash', '-c', command], cwd=root,
                                            capture_output=True, text=True)
                    self.assertEqual(result.returncode, code, result.stderr)
                    self.assertEqual(result.stdout.strip(), expected)

    def test_settings_precedence(self):
        with tempfile.TemporaryDirectory() as tmp, patch.dict(os.environ, {}, clear=True):
            env = Path(tmp) / '.env'
            self.assertEqual(board_connection.settings(env),
                             {'ORANGE_SSH_HOST': 'orange', 'ORANGE_REMOTE_ROOT': '~/orange'})
            env.write_text('ORANGE_SSH_HOST=lab\nORANGE_REMOTE_ROOT="Lab checkout"\n')
            os.environ['ORANGE_SSH_HOST'] = 'field'
            self.assertEqual(board_connection.settings(env),
                             {'ORANGE_SSH_HOST': 'field', 'ORANGE_REMOTE_ROOT': 'Lab checkout'})

    def test_explicit_host_overrides_environment(self):
        with patch.dict(os.environ, ORANGE_SSH_HOST='configured-board'), \
                patch('sys.argv', ['warehouse-monitor', '--host', 'selected-board', '--sync', 'sample']), \
                patch.object(desktop, 'sync_map') as sync:
            desktop.main()
            self.assertEqual(sync.call_args.args[1:], ('selected-board', 'sample'))

    def test_both_desktops_use_board_tunnel(self):
        for platform, board_port, flags in (("linux", 8765, []), ("linux", 8765, ["--board-status"]),
                                            ("darwin", 8767, [])):
            with self.subTest(platform=platform, flags=flags):
                self.check_tunnel(platform, board_port, flags)

    def check_tunnel(self, platform, board_port, flags):
        # Exercise actual CLI defaults but stop before starting any service.
        class Configured(Exception):
            pass
        with tempfile.TemporaryDirectory() as tmp, patch('sys.argv', ['warehouse-monitor', '--cache', tmp, *flags]), \
                patch.object(desktop, 'sys', platform=platform), patch.object(desktop.signal, 'signal'), \
                patch.object(desktop, 'TetherConfig') as config, patch.object(desktop, 'serve', side_effect=Configured) as serve, \
                patch.object(subprocess, 'Popen') as proc:
            with self.assertRaises(Configured):
                desktop.main()
            port, cache, upstream, telemetry, dispatch, camera, scans, tether = serve.call_args.args
            self.assertEqual((port, upstream), (8765, 'http://127.0.0.1:8766'))
            self.assertEqual(telemetry.board_port, board_port)
            self.assertIsNone(config.call_args.kwargs['ugv_web_port'])
            self.assertEqual(config.call_args.kwargs['board_host'], telemetry.host)
            self.assertTrue(all((dispatch, camera, scans, tether, serve.call_args.kwargs['stack'])))
            proc.assert_not_called()

    def test_checkout_and_map_paths_on_remote_host(self):
        with tempfile.TemporaryDirectory() as tmp:
            home = Path(tmp) / 'board home'
            workspace = home / "Pilot's checkout"
            tools = workspace / 'tools/warehouse_monitor'
            tools.mkdir(parents=True)
            fake_ssh = Path(tmp) / 'ssh'
            fake_ssh.write_text('#!/bin/bash\n[[ "${@: -2:1}" == orange ]] || exit 2\nexec /bin/sh -c "${!#}"\n')
            fake_ssh.chmod(0o755)
            ssh = [str(fake_ssh)]
            (tools / 'console_rpc.py').write_text(
                'import sys,json\nprint(json.dumps(dict(protocol="%s",request=[sys.argv[1], json.loads(sys.argv[2])])))\n' % PROTOCOL)
            serve = tools / 'serve.sh'
            serve.write_text('#!/bin/sh\nprintf "%s\\n" "$@" > called\n')
            serve.chmod(0o755)
            pcd = home / 'test_data/mapping/example/map_world.pcd'
            pcd.parent.mkdir(parents=True)
            pcd.write_bytes(b'synthetic map')
            cache = Path(tmp) / 'cache'
            with patch.dict(os.environ, HOME=str(home)), patch.object(desktop, 'SSH', ssh), \
                    patch.object(desktop, 'display_map', return_value=({'counts': {}}, b'')):
                desktop.sync_map(cache, 'orange', 'example')
                cached = cache / 'maps/example/map_world.pcd'
                self.assertEqual(cached.read_bytes(), pcd.read_bytes())
                identity = desktop.read_identity('orange', 'example')
                with patch.object(desktop, 'read_identity', return_value=identity), \
                        patch.object(subprocess, 'run') as transfer:
                    desktop.sync_map(cache, 'orange', 'example')
                    transfer.assert_not_called()
                    cached.write_bytes(b'local mismatch')
                    with self.assertRaisesRegex(ValueError, '同步时板端地图发生变化'):
                        desktop.sync_map(cache, 'orange', 'example')
                    self.assertEqual(cached.read_bytes(), b'local mismatch')
                desktop.sync_map(cache, 'orange', 'example')
                self.assertEqual(cached.read_bytes(), pcd.read_bytes())
                for root in ('~/' + workspace.name, workspace.name, str(workspace)):
                    with self.subTest(root=root):
                        dispatch = Dispatch(cache, 'orange', ssh, Event(), root)
                        body = {'map': "Shelf A's"}
                        self.assertEqual(dispatch.update('status', body)['request'], ['status', body])
                        with desktop.tunnel('orange', 8766, 8767, remote_root=root) as process:
                            self.assertEqual(process.wait(timeout=4), 0)
                        self.assertIn('--board-status', (workspace / 'called').read_text().splitlines())
                        # Replace just the ROS payload; exercise Camera's real SSH argv and remote cd.
                        with patch('camera_view.REMOTE', 'pwd -P'):
                            command = Camera(ssh, 'orange', Event(), root).command
                            result = subprocess.check_output(command, text=True)
                        self.assertEqual(result.strip(), str(workspace.resolve()))
