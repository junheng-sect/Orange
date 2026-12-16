"""Loopback fixed-anchor winch, the production auxiliary launch and a simulated RC switch."""
import os
from pathlib import Path
import shutil
import signal
import subprocess
import sys
import threading
from unittest.mock import patch

import rosbag
import rosgraph
import rospy
from mavros_msgs.msg import RCIn
from nav_msgs.msg import Odometry
from std_msgs.msg import String

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / 'src/drivers/tether_winch_control/test'))
from test_transport import Server


def require_loopback():
    assert os.environ['ROS_MASTER_URI'] == 'http://127.0.0.1:11452'
    assert os.environ['ROS_IP'] == '127.0.0.1'


class TetherFixture:
    def __init__(self, directory, scenario):
        require_loopback()
        self.out, self.scenario = directory, scenario
        self.server = Server()
        self.rc = rospy.Publisher('/mavros/rc/in', RCIn, queue_size=1)
        self.odom = rospy.Publisher('/fastlio/odom_world', Odometry, queue_size=1)
        self.z = 0.
        self.injected = False
        self.record = True
        self.closed_bag = threading.Event()
        self.events = rospy.Subscriber('/rc_record/bag_path', String, self.bag_event)
        self.proc = subprocess.Popen(
            [sys.executable, '-B', __file__, str(directory), scenario],
            env=dict(os.environ, WINCH_HOST='127.0.0.1', WINCH_PORT=str(self.server.port),
                     ROS_PACKAGE_PATH=str(ROOT/'scripts') + ':' + os.environ['ROS_PACKAGE_PATH']),
            start_new_session=True)

    def bag_event(self, message):
        if message.data.startswith('CLOSED '):
            self.closed_bag.set()

    def publish(self, phase, height):
        if self.scenario == 'tether_manual' and phase == 'HOVER' and not self.injected:
            from tether_winch_control.ownership import Authority
            gate = Authority()
            assert gate.directory == self.out/'authority'
            gate.command('take', 'e'*64, gate.read()['revision'])
            self.injected = True
        if self.scenario == 'tether_tcp_loss' and phase == 'TAKEOFF' and height > .1 and not self.injected:
            self.server.close()
            self.injected = True
        if self.scenario == 'tether_silent' and phase == 'LANDING' and not self.injected:
            # Only the winch node on this private master is stopped.
            threading.Thread(target=subprocess.run, args=(['rosnode', 'kill', '/tether_winch_control'],),
                             kwargs={'check': True}, daemon=True).start()
            self.injected = True
        rc = RCIn()
        rc.header.stamp = rospy.Time.now()
        rc.channels = [1500] * 8
        rc.channels[5] = 2000 if self.record and phase not in (None, 'STARTUP', 'PREFLIGHT') else 1000
        self.rc.publish(rc)
        if self.scenario == 'tether_before_takeoff' and phase == 'COUNTDOWN':
            return  # Trip the real controller's odometry watchdog.
        msg = Odometry()
        msg.header.stamp, msg.header.frame_id = rc.header.stamp, 'drone_odom'
        msg.child_frame_id = 'drone_base'
        msg.pose.pose.orientation.w = 1.
        self.z += max(-.005, min(.005, height - self.z))
        msg.pose.pose.position.z = self.z
        self.odom.publish(msg)

    def verify(self):
        nodes = rosgraph.Master('/tether_fixture').getSystemState()
        pubs, subs = map(dict, nodes[:2])
        assert pubs['/fastlio/odom_world'] == [rospy.get_name()]
        assert subs['/mavros/rc/in'] == ['/rc_bag_recorder']
        assert not any(topic == '/cmd_vel' or topic.endswith('/cmd_vel') for topic in pubs)
        if self.scenario != 'tether_silent':
            assert pubs['/tether_winch_control/status'] == ['/tether_winch_control']
        self.record = False
        assert self.closed_bag.wait(12), 'RC bag did not close'
        bags = list(self.out.glob('*.bag'))
        assert len(bags) == 1, bags
        with rosbag.Bag(str(bags[0])) as bag:
            counts = bag.get_type_and_topic_info().topics
            for topic in ('/tether_winch_control/status', '/mavros/state', '/fastlio/odom_world'):
                assert counts[topic].message_count > 0, topic
        writes = [m for m in self.server.messages if m]
        zero = writes.index(b'DUTY=0#')
        if self.scenario == 'tether_before_takeoff':
            assert zero == 0 and b'DUTY=220#' not in writes, writes
        else:
            assert zero > 0 and set(writes[:zero]) == {b'DUTY=220#'}, writes
        if self.scenario == 'tether_normal':
            assert b'DUTY=130#' in writes[zero:], writes

    def close(self):
        if self.proc.poll() is None:
            self.proc.send_signal(signal.SIGINT)
            self.proc.wait(timeout=18)
        self.server.close()
        self.events.unregister()
        self.rc.unregister()
        self.odom.unregister()


def launch_aux(directory, scenario):
    require_loopback()
    assert os.environ['WINCH_HOST'] == '127.0.0.1'
    sys.path.insert(0, str(ROOT/'scripts'))
    import tether_fixed_console as console
    lock = console.startup_lock
    execve = os.execve

    def auxiliary(fusion, argv, env):
        assert Path(fusion) == ROOT/'scripts/legacy/fusion.sh'
        assert argv == [fusion, '--winch', '--bag-dir', str(directory), '--bag-prefix', 'test_indoor_takeoff_land']
        assert env['ORANGE_FUSION_INHERITED_LOCK'] == '1'
        assert os.path.samefile('/proc/self/fd/200', directory/'fusion.lock')
        assert env['ORANGE_FIXED_WINCH_HOST'] == '127.0.0.1'
        assert env['ORANGE_FIXED_WINCH_PORT'] == os.environ['WINCH_PORT']
        roslaunch = shutil.which('roslaunch')
        execve(roslaunch, [roslaunch, str(ROOT/'scripts/legacy/fusion_aux.launch'), 'anchor_mode:=fixed',
                           'bag_dir:=' + str(directory), 'bag_prefix:=' + argv[-1]], env)

    # Exercise the shared prewind and exec handoff, substituting the isolated
    # master and actual auxiliary launch for hardware-specific systemd/FAST-LIO.
    with patch.object(console, 'startup_lock', lambda _: lock(directory/'fusion.lock')), \
         patch.object(os, 'execve', auxiliary):
        console.prepare_fixed(None, scenario == 'tether_before_takeoff',
                              ['--bag-dir', str(directory), '--bag-prefix', 'test_indoor_takeoff_land'])


if __name__ == '__main__':
    launch_aux(Path(sys.argv[1]), sys.argv[2])
