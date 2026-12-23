"""在 --network none 的 Noetic Docker 内运行，使用独立 Master、模拟驱动和真实 ROS bag。"""
import fcntl
import json
import os
from pathlib import Path
import pty
import select
import shutil
import signal
import subprocess
import tempfile
import termios
import time

SOURCE = Path(__file__).resolve().parents[1]
ENTRY = 'scripts/mid360s_imu_calib.sh'
FAKE_DRIVER = """#!/usr/bin/env python3
import time
from pathlib import Path
import rospy
from sensor_msgs.msg import Imu
rospy.init_node('livox_lidar_publisher2')
pub = rospy.Publisher('/livox/imu', Imu, queue_size=64)
mode = Path.home() / 'mode'
while not rospy.is_shutdown():
    action = mode.read_text().strip()
    if action == 'exit':
        break
    if action != 'silent':
        msg = Imu()
        msg.header.stamp = rospy.Time(1) if action == 'backwards' else rospy.Time.now()
        msg.header.frame_id = 'livox_frame'
        msg.angular_velocity.x = .003
        msg.linear_acceleration.z = float('nan') if action == 'nan' else 1.
        pub.publish(msg)
    time.sleep(.02 if action == 'slow' else .005)
"""


def fixture(root):
    # 只复制被测文件。不能把开发机已有的 .env、私有雷达配置或驱动带入测试。
    for name in [ENTRY, 'scripts/mid360s_imu_calib.py', 'scripts/flight_profile.py',
                 'scripts/ros_net.sh', 'config/thresholds.yaml',
                 'src/drivers/livox_ros_driver2/package.xml',
                 'src/drivers/livox_ros_driver2/launch_ROS1/msg_MID360s.launch']:
        (root / name).parent.mkdir(parents=True, exist_ok=True)
        shutil.copy(SOURCE / name, root / name)
    for folder in ['scripts/rc_record', 'src/navigation/orange_gates', 'src/localization/uav_mapping']:
        (root / folder).parent.mkdir(parents=True, exist_ok=True)
        (root / folder).symlink_to(SOURCE / folder)
    pkg = root / 'src/drivers/livox_ros_driver2'
    (pkg / 'config').mkdir()
    shutil.copy(SOURCE / 'src/drivers/livox_ros_driver2/config/MID360s_config.json',
                pkg / 'config/MID360s_config.local.json')
    fake = pkg / 'livox_ros_driver2_node'
    fake.write_text(FAKE_DRIVER)
    fake.chmod(0o755)
    lib = root / 'devel/lib/livox_ros_driver2'
    lib.mkdir(parents=True)
    (lib / fake.name).symlink_to(fake)
    (root / 'devel/setup.bash').write_text("""
export ROS_PACKAGE_PATH="$PWD/src/drivers:$ROS_PACKAGE_PATH"
export PYTHONPATH="$PWD/src/localization/uav_mapping/src:$PYTHONPATH"
export PATH="$HOME/bin:$PATH"
export ORANGE_ROS_MASTER_IP=127.0.0.1
""")
    (root / 'bin').mkdir()
    for name, body in {
        'ip': 'echo " inet 127.0.0.1/8 inet 192.0.2.5/24"',
        'ping': 'exit 0',
        'systemctl': 'test -e "$HOME/chrony"',
        'sudo': 'case "$3" in stop) unlink "$HOME/chrony";; start) touch "$HOME/chrony";; *) exit 2;; esac',
    }.items():
        exe = root / 'bin' / name
        exe.write_text('#!/bin/sh\n' + body + '\n')
        exe.chmod(0o755)
    (root / 'chrony').touch()


def start_terminal(root):
    master, slave = pty.openpty()

    def terminal():
        os.setsid()
        fcntl.ioctl(0, termios.TIOCSCTTY, 0)

    process = subprocess.Popen(['bash', ENTRY], cwd=root, stdin=slave, stdout=slave,
                               stderr=slave, preexec_fn=terminal)
    os.close(slave)
    return process, master


def read_until(fd, marker):
    buf = b''
    end = time.monotonic() + 18
    while time.monotonic() < end:
        if select.select([fd], [], [], .25)[0]:
            try:
                buf += os.read(fd, 8192)
            except OSError:
                break
            if marker.encode() in buf:
                return buf.decode(errors='replace')
    raise AssertionError(buf.decode(errors='replace'))


def run_case(root, scenario):
    import rosbag
    import rosgraph
    mode = root / 'mode'
    mode.write_text('silent' if scenario == 'cancel' else 'slow' if scenario == 'slow' else 'normal')
    output = root / 'test_data/imu_calib'
    before = set(output.glob('*'))
    proc, fd = start_terminal(root)
    try:
        read_until(fd, '已停 chronyd' if scenario == 'cancel' else '已开始录包')
        folder, = set(output.iterdir()) - before
        if scenario == 'cancel':
            os.write(fd, b'\x03')
            assert proc.wait(18) != 0 and (root / 'chrony').exists()
            assert not list(folder.glob('*.bag*'))
            assert json.loads((folder / 'recording_quality.json').read_text())['state'] == 'bad'
            print('PASS cancel before first frame', flush=True)
            return
        assert (folder / 'mid360s_imu_calib.bag.active').exists()
        assert not (root / 'chrony').exists()
        if scenario == 'normal':
            other = subprocess.run(['bash', ENTRY], cwd=root, text=True, capture_output=True, timeout=10)
            assert other.returncode and '已有任务占用' in other.stdout, other
            assert proc.poll() is None
        if scenario in ('normal', 'slow'):
            os.write(fd, b'\x03')
            read_until(fd, '采集已关闭')
        elif scenario == 'disconnect':
            os.close(fd)  # 实际挂断 PTY，未向进程手动注入 SIGHUP。
            fd = None
        else:
            mode.write_text(scenario)
        rc = proc.wait(18)
        assert (root / 'chrony').exists()
        data = json.loads((folder / 'recording_quality.json').read_text())
        assert (rc == 0) == (scenario in ('normal', 'slow')), (rc, data)
        if scenario == 'slow':
            assert data['state'] == 'warn', data
        elif scenario != 'normal':
            assert data['state'] == 'bad' and data['stop_reason'], data
            assert {'silent': '断流', 'disconnect': '终端断开', 'exit': '提前退出',
                    'nan': '非有限', 'backwards': '时间戳'}[scenario] in data['stop_reason'], data
        assert not list(folder.glob('*.active'))
        bag_path, = folder.glob('*.bag')
        with rosbag.Bag(str(bag_path)) as bag:
            assert list(bag.get_type_and_topic_info().topics) == ['/livox/imu']
            frames = list(bag.read_messages())
            assert len(frames) == data['written'] == data['message_count'] > 0
            assert all(m._type == 'sensor_msgs/Imu' and m.linear_acceleration.z == 1.
                       and m.angular_velocity.x == .003 for _, m, _ in frames)
            assert all(a.message.header.stamp <= b.message.header.stamp
                       for a, b in zip(frames, frames[1:]))
        assert '/livox/imu' not in dict(rosgraph.Master('/test').getSystemState()[0])
        print('PASS', scenario, data['state'], len(frames), data['stop_reason'], flush=True)
    finally:
        if fd is not None:
            os.close(fd)
        if proc.poll() is None:
            proc.terminate()
            proc.wait(20)


def main():
    if not Path('/.dockerenv').exists() or os.listdir('/sys/class/net') != ['lo']:
        raise SystemExit('仅允许在 --network none 的独立 Noetic Docker 内运行')
    import rosgraph
    with tempfile.TemporaryDirectory() as tmp:
        root = Path(tmp)
        os.environ.update(HOME=tmp, ROS_IP='127.0.0.1', ROS_MASTER_URI='http://127.0.0.1:11311',
                          ROS_HOME=tmp + '/.ros')
        os.environ.pop('ROS_HOSTNAME', None)
        os.environ.pop('MID360S_LIVOX_CONFIG', None)
        fixture(root)
        core = subprocess.Popen(['roscore'], start_new_session=True, stdout=subprocess.DEVNULL)
        try:
            end = time.monotonic() + 15
            while not rosgraph.is_master_online():
                assert time.monotonic() < end and core.poll() is None
                time.sleep(.1)
            subprocess.run(['bash', ENTRY, '--check'], cwd=root, timeout=10, check=True)
            peer = rosgraph.Master('/other_livox')
            peer.registerPublisher('/livox/imu', 'sensor_msgs/Imu', 'http://127.0.0.1:9876/')
            other = subprocess.run(['bash', ENTRY], cwd=root, capture_output=True, text=True, timeout=10)
            assert other.returncode and '/other_livox' in other.stdout, other
            assert '/other_livox' in dict(peer.getSystemState()[0])['/livox/imu']
            peer.unregisterPublisher('/livox/imu', 'http://127.0.0.1:9876/')
            assert (root / 'chrony').exists() and not (root / 'test_data').exists()
            print('PASS --check and other publisher untouched', flush=True)
            for case in ['normal', 'slow', 'silent', 'exit', 'disconnect', 'nan', 'backwards', 'cancel']:
                run_case(root, case)
        except Exception:
            for log in (root / 'test_data/imu_calib').glob('*/driver.log'):
                print(log, log.read_text()[-1400:])
            raise
        finally:
            core.send_signal(signal.SIGINT)
            core.wait(15)


if __name__ == '__main__':
    main()
