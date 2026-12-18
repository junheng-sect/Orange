"""在临时目录和模拟 systemctl 下检查旧单元迁移、失败回滚和卸载。"""
import os
from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest


class Installation(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)
        self.units = self.root/'system'
        self.units.mkdir()
        self.scripts = self.root/'scripts/resident'
        shutil.copytree(Path(__file__).parent, self.scripts)
        self.entry = self.scripts/'install.sh'
        self.current = ['roscore.service','mavros.service','ugv_bridge.service']
        self.old = ['mid360s-roscore.service','mid360s-mavros.service']
        for unit in self.old:
            name = unit.split('-')[1].split('.')[0]
            (self.units/unit).write_text('ExecStart=/bin/bash ./scripts/resident/run_'+name+'.sh\n')
        # 只在复制件中重定向文件目录和所有特权、ROS 操作。
        script = self.entry.read_text().replace('UNIT_DIR=/etc/systemd/system', 'UNIT_DIR="$HOME/system"')
        script = script[:script.index('  set +u')] + script[script.index('fi\nsudo -v'):]
        self.entry.write_text("""#!/bin/bash
sudo() {
  [[ $1 != -v ]] || return 0
  case $1 in
    systemctl) systemctl "${@:2}";;
    install|rm) command "$@";;
    *) exit 3;;
  esac
}
systemctl() {
  echo "$*" >> "$HOME/actions"
  if [[ $1 == restart && ${FAIL:-} == yes ]]; then return 1; fi
  return 0
}
timeout() { printf '/mavros\\n/ugv_bridge\\n'; }
""" + script)

    def run_install(self, *args, fail=False):
        return subprocess.run(['bash', str(self.entry), *args], env=dict(os.environ, HOME=str(self.root),
                              FAIL='yes' if fail else 'no'), capture_output=True, text=True)

    def test_migration_and_uninstall(self):
        result = self.run_install()
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertCountEqual([p.name for p in self.units.iterdir()], self.current)
        for unit in self.current[1:]:
            text = (self.units/unit).read_text()
            for key in ('Requires','After','PartOf'):
                self.assertIn(key+'=roscore.service', text)
        actions = (self.root/'actions').read_text()
        self.assertLess(actions.index('disable --now mid360s-roscore'), actions.index('restart roscore'))
        self.assertEqual(self.run_install().returncode, 0)
        self.assertEqual(self.run_install('--uninstall').returncode, 0)
        self.assertFalse(list(self.units.iterdir()))

    def test_roll_back_and_collision(self):
        old = {p.name:p.read_text() for p in self.units.iterdir()}
        self.assertNotEqual(self.run_install(fail=True).returncode, 0)
        self.assertEqual({p.name:p.read_text() for p in self.units.iterdir()}, old)
        actions = (self.root/'actions').read_text()
        self.assertIn('start '+' '.join(self.old), actions)
        other = self.units/'roscore.service'
        other.write_text('ExecStart=external')
        self.assertNotEqual(self.run_install().returncode, 0)
        self.assertEqual(other.read_text(), 'ExecStart=external')

    def test_render_only(self):
        out = self.root/'render'
        self.assertEqual(self.run_install('--render', str(out)).returncode, 0)
        self.assertCountEqual([p.name for p in out.iterdir()], self.current)
        self.assertFalse((self.root/'actions').exists())

    def test_bridge_address(self):
        runner = self.scripts/'run_ugv_bridge.sh'
        # 临时副本不读取真实 ROS 环境，也不启动节点。
        runner.write_text(runner.read_text().replace('source /opt/ros/noetic/setup.bash', ':')
                          .replace('exec roslaunch', 'echo'))
        (self.root/'scripts/ros_net.sh').touch()
        (self.root/'devel').mkdir()
        (self.root/'devel/setup.bash').touch()
        def resolve(**env):
            out = subprocess.check_output(['bash', str(runner)], text=True,
                                          env=dict(HOME=str(self.root), PATH=os.environ['PATH'], **env))
            return out.strip().split('ugv_host:=')[-1]
        config = self.root/'.env'
        config.write_text('UGV_HOST=live\n  # UGV_HOST=old\n# export UGV_ROSBRIDGE_URL=old\n'
                          'echo UGV_HOST=bad\nUGV_HOST=bad extra\n')
        self.assertEqual(resolve(), 'live')
        self.assertEqual(resolve(UGV_ROSBRIDGE_URL='ws://env'), 'ws://env')
        config.write_text(' # export UGV_ROSBRIDGE_URL=disabled\n')
        self.assertEqual(resolve(), 'spirit.local:9090')
        legacy = self.root/'.local/share/ugv/env.sh'
        legacy.parent.mkdir(parents=True)
        legacy.write_text(' export UGV_ROSBRIDGE_URL="ws://vehicle:9000" # 当前地址\n# UGV_HOST=old\n')
        self.assertEqual(resolve(), 'ws://vehicle:9000')
        config.write_text("UGV_HOST = 'workspace' # 当前地址\nUGV_ROSBRIDGE_URL=ws://other\n")
        self.assertEqual(resolve(), 'workspace')
        urls = 'ws://vehicle-a.local:9090,ws://vehicle-b.local:9090'
        config.write_text('UGV_HOST=single\nUGV_ROSBRIDGE_URLS="' + urls + '" # 双网\n')
        self.assertEqual(resolve(), urls)
        self.assertEqual(resolve(UGV_HOST='override'), 'override')
        self.assertEqual(resolve(UGV_ROSBRIDGE_URLS=urls, UGV_HOST='override'), urls)
