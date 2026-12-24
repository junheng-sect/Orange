"""Run only in a networkless Noetic container with a private loopback master."""
from pathlib import Path
import os
import math
import signal
import socketserver
import subprocess
import sys
import threading
import time

if (__name__ != '__main__' or not Path('/.dockerenv').exists()
        or set(os.listdir('/sys/class/net')) != {'lo'}
        or os.environ.get('ROS_MASTER_URI') != 'http://127.0.0.1:11431'):
    raise SystemExit('仅断网 Docker 私有 Master 可用')

sys.path.insert(0, 'tools/warehouse_monitor')
import console_session
from console_hardware import Hardware
from winch_custody import WinchCustody, describe_winch
from base_inputs import Inputs
from orange_gates import DIGEST, LIMITS
import rospy
from map_manager.msg import FrameStatus
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path as CarPath
from std_msgs.msg import String, Int32
from mavros_msgs.msg import State, ExtendedState
from unittest.mock import patch


packets = []


class Device(socketserver.BaseRequestHandler):
    def handle(self):
        packets.append(self.request.makefile('rb').read().decode())


def scenario():
    assert not any(t.startswith(('/ugv/', '/winch/', '/mavros/')) for t, _ in rospy.get_published_topics())
    topic = lambda name, kind: rospy.Publisher(name, kind, queue_size=5)
    frame = topic('/map/frame_status', FrameStatus)
    car = topic('/ugv/pose_map', PoseStamped)
    drone = topic('/uav/pose_map', PoseStamped)
    fcu = topic('/mavros/state', State)
    ext = topic('/mavros/extended_state', ExtendedState)
    hw = Hardware.__new__(Hardware)
    hw.inputs = Inputs(Path('simulation'))
    hw.mode = topic('/winch/mode', String)
    hw.manual = topic('/winch/manual_duty', Int32)
    hw.home_goal = (0.,0.,0.)
    hw.parked = lambda: True
    hw.stop_motion = lambda: None
    anchor = PoseStamped()
    anchor.header.frame_id = 'map'
    anchor.pose.orientation.w = 1.
    uav = PoseStamped()
    uav.header.frame_id = 'map'
    uav.pose.orientation.w = 1.
    uav.pose.position.z = 2.5
    status = FrameStatus(configured=True, ugv_pose_valid=True, uav_pose_valid=True,
                         session_id='mock', site_signature='mock',connection_gen=1)
    state = State(connected=True, mode='POSCTL')
    landed = ExtendedState(landed_state=1)
    hw.inputs.localized = lambda:True
    line = CarPath(poses=[anchor,anchor])
    line.header.stamp = rospy.Time.now()
    line.header.frame_id = 'ugv_map'
    token = line.header.stamp.to_nsec()
    hw.inputs.latest['/ugv/mn_roof_path'] = time.monotonic(),line
    guard = WinchCustody(hw,'mock','test',dict(id='mn',revision='test'))
    def command(name,token=None):
        guard.request(dict(guard.binding,action=name,token=token))

    def feed(seconds, *, move=False, loss=False):
        end = time.monotonic()+seconds
        while time.monotonic() < end:
            assert process.poll() is None
            now = rospy.Time.now()
            for k,v in (('/map/status',status),('/ugv/state',String('ARRIVED')),
                        ('/ugv/mn_roof_state',String(f"mn1 {token} ARRIVED {LIMITS['ugv']['mn_obstacle_frames']} {DIGEST} 0 0 123"))):
                hw.inputs.latest[k] = time.monotonic(),v
                hw.inputs.ttl[k] = 1.
            state.header.stamp = landed.header.stamp = now
            fcu.publish(state)
            ext.publish(landed)
            status.header.stamp = now
            frame.publish(status)
            if not loss:
                anchor.header.stamp = uav.header.stamp = now
                if move:
                    uav.pose.position.z -= .015
                car.publish(anchor)
                drone.publish(uav)
            guard.tick()
            rospy.sleep(.05)

    feed(2.)
    sent = hw.switch('OFF')
    feed(.4)
    assert hw.confirmed('OFF',sent)
    command('prewind')
    feed(3.8)
    print('预紧后',guard.phase,describe_winch(hw),packets,flush=True)
    assert guard.phase=='home' and 'DUTY=220#' in packets and packets[-1]=='DUTY=0#'
    command('auto',token)
    feed(.5)
    state.armed, state.mode, landed.landed_state = True,'OFFBOARD',2
    feed(.9,move=True)
    assert hw.winch()[:2]==('HIGH',140),hw.winch()
    guard.interrupt()
    state.mode='POSCTL'
    feed(.4,move=True)
    print('任务中止后',describe_winch(hw),flush=True)
    assert hw.winch()[:2]==('HIGH',140)
    feed(.9,loss=True)
    print('丢定位',describe_winch(hw),flush=True)
    assert hw.winch()[:2]==('LOW',0) and math.isnan(hw.winch()[2]) and packets[-1]=='DUTY=0#'
    feed(.1,move=True)
    assert hw.winch()[:2]==('LOW',0)
    feed(.9,move=True)
    print('定位恢复',describe_winch(hw),flush=True)
    assert hw.winch()[:2]==('HIGH',140)
    state.armed, landed.landed_state = False,1
    feed(.3)
    assert hw.ground()
    sent = hw.switch('OFF')
    feed(.9,move=True)
    assert hw.confirmed('OFF',sent) and packets[-1]=='DUTY=0#'
    print('落地上锁后',describe_winch(hw),flush=True)
    assert '/mavros/setpoint_raw/local' not in dict(rospy.get_published_topics())


rospy.init_node('winch_private_test')
with socketserver.TCPServer(('127.0.0.1',0),Device) as server:
    threading.Thread(target=server.serve_forever, daemon=True).start()
    process = subprocess.Popen([sys.executable,'-B','tools/winch/node.py','--mode','ugv',
                                '--session','mock','--host','127.0.0.1','--port',str(server.server_address[1])])
    try:
        with patch('console_hardware.base.map_valid',return_value=True):
            scenario()
    finally:
        process.send_signal(signal.SIGINT)
        process.wait(timeout=8)
        server.shutdown()
