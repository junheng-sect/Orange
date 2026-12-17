#!/usr/bin/env python3
"""Short-lived, read-only ROS probes for the board startup supervisors."""
import argparse
from contextlib import contextmanager
import json
import math
import os
from pathlib import Path
import re
import signal
import sys
import threading
import time

import yaml


class Deadline(BaseException):
    """Interrupt blocking ROS XML-RPC/TCP calls, including calls inside rospy."""


@contextmanager
def bounded(seconds):
    def expire(*_):
        raise Deadline()
    previous = signal.signal(signal.SIGALRM, expire)
    signal.setitimer(signal.ITIMER_REAL, seconds)
    try:
        yield
    finally:
        signal.setitimer(signal.ITIMER_REAL, 0)
        signal.signal(signal.SIGALRM, previous)


def report(message):
    print('[%s] %s' % (time.strftime('%H:%M:%S'), message), file=sys.stderr, flush=True)


def system_state():
    import rosgraph
    master = rosgraph.Master('/orange_startup_probe')
    try:
        with bounded(5):
            pubs, subs, services = master.getSystemState()
    except (Deadline, rosgraph.MasterException, OSError) as exc:
        raise ValueError('常驻 roscore 不可达（systemctl status mid360s-roscore）') from exc
    nodes = {name for _, owners in pubs + subs + services for name in owners}
    return master, nodes, {topic for topic, _ in pubs + subs}


def param(master, name):
    import rosgraph
    try:
        with bounded(5):
            return master.getParam(name)
    except (Deadline, OSError, rosgraph.MasterException):
        return None


def fcu_connected():
    import rospy
    from mavros_msgs.msg import State
    try:
        with bounded(5):
            rospy.init_node('orange_startup_probe', anonymous=True, disable_signals=True, disable_rostime=True)
            return rospy.wait_for_message('/mavros/state', State, timeout=5).connected
    except (Deadline, rospy.ROSException, OSError):
        return False


def fcu_identity(master):
    import rosgraph
    try:
        with bounded(1):
            return dict(master=master.getPid(), mavros=master.lookupNode('/mavros'))
    except (Deadline, rosgraph.MasterException, OSError):
        return None


def recent_fcu(path, master, mode):
    if not path:
        return False
    try:
        receipt = json.loads(path.read_text())['fcu']
        if receipt['mode'] != mode or not 0 <= time.monotonic() - receipt['seen'] <= 3.:
            return False
        identity = fcu_identity(master)
        return identity is not None and all(identity[k] == receipt[k] for k in identity)
    except (OSError, ValueError, KeyError, TypeError):
        return False


def fusion(a):
    import rospkg
    packages = rospkg.RosPack()
    for name in ('mavros', 'livox_ros_driver2', 'fast_lio', 'fastlio_gravity_bridge', 'rc_record'):
        try:
            packages.get_path(name)
        except rospkg.ResourceNotFound:
            raise ValueError('rospack 找不到包 ' + name)
    report('[ OK ] ROS Noetic 与所选功能包齐备')
    try:
        if not a.roscore_active:
            raise ValueError()
        master, nodes, _ = system_state()
    except ValueError:
        raise ValueError('常驻 roscore 不可达：systemctl status %s（没装过就跑 %s/resident/install.sh）' %
                         (a.roscore_unit, Path(__file__).resolve().parent))
    report('[ OK ] 常驻 roscore 可达（master 走 127.0.0.1:11311）')
    if param(master, '/use_sim_time') in (True, 'true'):
        raise ValueError('常驻 master 上 /use_sim_time=true（多半是回放留下的）：rosparam set /use_sim_time false 后再启动')
    if getattr(a, 'no_mavros', False):
        report('[ OK ] 调试模式（--no-mavros）：不检查常驻 MAVROS，不向飞控发送外部定位')
    elif not a.mavros_pid:
        report('[WARN] 常驻 MAVROS 不在运行（systemctl status %s）：核心照常起，飞控收不到外部定位' % a.mavros_unit)
    else:
        if recent_fcu(a.receipt, master, a.ev_mode) or fcu_connected():
            report('[ OK ] 常驻 MAVROS 已连上飞控（mavros_node pid %s）' % a.mavros_pid)
        else:
            report('[WARN] 常驻 MAVROS 在跑但没连上飞控（飞控没上电？）：核心照常起，飞控收不到外部定位')
        if a.ev_mode == 'odom':
            protocol = param(master, '/mavros/fcu_protocol')
            if protocol != 'v2.0':
                raise ValueError('--ev-mode odom 要 MAVROS 用 MAVLink2，常驻 MAVROS 是 fcu_protocol=%s\n改 scripts/launch/mavros.launch 的 fcu_protocol 后 sudo systemctl restart %s，或改用 --ev-mode pose' %
                                 (protocol or '读不到', a.mavros_unit))
            report('[ OK ] 常驻 MAVROS 用 MAVLink2（odom 方式可用）')
    busy = [node for node in a.nodes if node in nodes and node != '/mavros']
    if busy:
        raise ValueError('ROS Master 上已挂着本链路节点：%s\n先停掉旧实例再启动' % ' '.join(busy))
    report('[ OK ] ROS Master 上没有本链路节点')


def check_ev_ctrl(a):
    import rospy
    from mavros_msgs.srv import ParamGet
    try:
        with bounded(a.timeout):
            rospy.init_node('nav_test_ev_ctrl', anonymous=True, disable_signals=True, disable_rostime=True)
            get = rospy.ServiceProxy('/mavros/param/get', ParamGet)
            while not rospy.is_shutdown():
                try:
                    response = get(param_id='EKF2_EV_CTRL')
                    if response.success:
                        value = response.value.integer
                        print(value, flush=True)
                        return 0 if value & 4 else 2
                except rospy.ServiceException:
                    pass
                time.sleep(2)
    except (Deadline, rospy.ROSException, OSError):
        pass
    print("unavailable", flush=True)
    return 1


def wait_odom(a):
    import rospy
    from nav_msgs.msg import Odometry
    pid, start = a.pidfile.read_text().split()
    stat = Path('/proc', pid, 'stat')
    received = threading.Event()
    try:
        with bounded(a.timeout):
            rospy.init_node('nav_test_wait_odom', anonymous=True, disable_signals=True, disable_rostime=True)
            rospy.Subscriber('/fastlio/odom_world', Odometry, lambda _: received.set(), queue_size=1)
            while not rospy.is_shutdown():
                arrived = received.wait(.2)
                try:
                    fields = stat.read_text().rsplit(')', 1)[1].split()
                    if fields[0] == 'Z' or fields[19] != start:
                        return 1
                except FileNotFoundError:
                    return 1
                if arrived:
                    return 0
    except Deadline:
        return 2
    return 1


def main():
    parser = argparse.ArgumentParser()
    sub = parser.add_subparsers(dest='command', required=True)
    f = sub.add_parser('fusion')
    f.add_argument('--ev-mode', required=True)
    f.add_argument('--roscore-unit', required=True)
    f.add_argument('--mavros-unit', required=True)
    f.add_argument('--mavros-pid', required=True)
    f.add_argument('--roscore-active', action='store_true')
    f.add_argument('--no-mavros', action='store_true')
    f.add_argument('--receipt', type=Path)
    f.add_argument('nodes', nargs='+')
    f.set_defaults(run=fusion)
    ev = sub.add_parser('check-ev-ctrl')
    ev.add_argument('--timeout', type=float, default=45.)
    ev.set_defaults(run=check_ev_ctrl)
    od = sub.add_parser('wait-odom')
    od.add_argument('pidfile', type=Path)
    od.add_argument('--timeout', type=float, default=180.)
    od.set_defaults(run=wait_odom)
    a = parser.parse_args()
    try:
        return a.run(a)
    except (ValueError, TypeError, KeyError, OSError, yaml.YAMLError) as exc:
        report('[FAIL] ' + str(exc))
        return 3 if a.command == 'check-ev-ctrl' else 1


if __name__ == '__main__':
    sys.exit(main())
