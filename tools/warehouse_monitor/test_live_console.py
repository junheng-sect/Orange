"""Run only on a private Noetic Master with a loopback TCP sink."""
import json
import os
from pathlib import Path
import socketserver
import subprocess
import sys
import tempfile
import threading
import time
import unittest


@unittest.skipUnless(os.getenv("ORANGE_CONSOLE_LOOPBACK") == "1", "仅断网 Noetic")
class Loopback(unittest.TestCase):
    def test_private_topics(self):
        self.assertEqual(os.environ.get("ROS_MASTER_URI"), "http://127.0.0.1:11431")
        import rospy
        from geometry_msgs.msg import PoseStamped, TransformStamped
        from nav_msgs.msg import Odometry
        from std_msgs.msg import String, Bool, Int32
        from tf2_msgs.msg import TFMessage
        from monitor import Monitor
        from map_manager.msg import MapStatus, FrameStatus
        from console_protocol import ROOT

        frames = []

        class Sink(socketserver.StreamRequestHandler):
            def handle(self):
                frames.append(self.rfile.read().decode())

        sink = socketserver.TCPServer(("127.0.0.1", 0), Sink)
        threading.Thread(target=sink.serve_forever,daemon=True).start()
        self.addCleanup(sink.server_close)
        self.addCleanup(sink.shutdown)
        rospy.init_node("console_test")
        self.assertNotIn("/mavros/setpoint_raw/local", dict(rospy.get_published_topics()))
        work = tempfile.TemporaryDirectory()
        self.addCleanup(work.cleanup)
        folder = Path(work.name)/"indoor"
        folder.mkdir()
        (folder/"map_world.pcd").touch()
        monitor = Monitor(folder.parent)
        monitor.subscribe()
        rospy.set_param('/warehouse_base/anchor_mode','ugv')
        proc = subprocess.Popen([sys.executable, str(ROOT/'tools/winch/node.py'), '--host', '127.0.0.1',
                                 '--port',str(sink.server_address[1]),'--mode','ugv'])
        def finish():
            proc.terminate()
            proc.wait(timeout=5)
        self.addCleanup(finish)

        def pose(frame, z):
            m = PoseStamped()
            m.header.frame_id, m.pose.orientation.w, m.pose.position.z = frame,1.,z
            return m

        def edge(parent, child):
            m = TransformStamped()
            m.header.frame_id, m.child_frame_id = parent,child
            m.transform.rotation.w = 1.
            return m

        def odom(child):
            m = Odometry()
            m.header.frame_id, m.child_frame_id = 'uav_odom',child
            m.pose.pose.orientation.w = 1.
            return m

        src = {'/ugv/pose_map':pose('map',.2), '/uav_reloc/pose':pose('uav_map',1.4),
               '/map/status':MapStatus(actual_ugv_map_id='1',expected_ugv_map_id='1',ugv_ready=True,
                                        uav_ready=True,ready=True,expected_uav_map='indoor'),
               '/map/frame_status':FrameStatus(configured=True,ugv_pose_valid=True,uav_pose_valid=True),
               '/ugv/state':String('IDLE'), '/uav/pose_map':pose('map',1.4),
               '/uav/state':String('FOLLOWING'), '/uav/ready':Bool(True),
               '/uav/odom':odom('uav_control'), '/fastlio/odom_world':odom('uav_base'),
               '/uav_reloc/status':String(json.dumps(dict(valid=True,state='LOCALIZED',map='indoor',stamp=rospy.get_time()))),
               '/uav/follow_pose':pose('map',1.4),
               '/tf':TFMessage([edge('uav_map','uav_odom')])}
        static = TFMessage([edge('map','uav_map'),edge('map','ugv_map')])
        solution = String(json.dumps(dict(ok=True,confirmed=True,stamp=rospy.get_time(),map=str(folder),
                         transform=dict(q_xyzw=[0.,0.,0.,1.],translation=[0.,0.,0.]))))
        pubs = {name:rospy.Publisher(name,type(m),queue_size=1) for name,m in src.items()}
        tf = rospy.Publisher('/tf_static',TFMessage,queue_size=1,latch=True)
        result = rospy.Publisher('/uav_reloc/result', String,queue_size=1,latch=True)
        mode = rospy.Publisher('/winch/mode', String,queue_size=1)
        hold = rospy.Publisher('/winch/manual_duty', Int32,queue_size=1)
        tf.publish(static)
        result.publish(solution)
        def until(fn):
            end = time.monotonic()+8
            while time.monotonic() < end:
                self.assertIsNone(proc.poll())
                for name,msg in src.items():
                    if hasattr(msg,'header'):
                        msg.header.stamp = rospy.Time.now()
                    pubs[name].publish(msg)
                time.sleep(.05)
                view = monitor.snapshot({})
                json.dumps(view,allow_nan=False)
                if fn(view):
                    return view
            self.fail(str((view.get('poseSource'),view.get('winch'),view.get('target'),frames[-4:])))

        view = until(lambda v: v.get('target') and v['tetherEndpoints'] and v['winch']
                     and v['poseSource']=='uav' and mode.get_num_connections() and hold.get_num_connections())
        self.assertEqual(view['target']['xyz'],[0.,0.,1.4])
        self.assertAlmostEqual(view['winch']['distanceM'],1.)
        self.assertTrue(view['uav']['ready'])
        self.assertEqual(view['ugvState'],'IDLE')
        src['/uav/follow_pose'] = pose('map', 1.6)
        until(lambda v: (v.get('target') or {}).get('xyz') == [0.,0.,1.6])
        del src['/uav/follow_pose']
        until(lambda v: not v.get('target'))
        src['/uav/state'] = String('MOVING')
        until(lambda v: not v.get('target') and v['uav']['state'] == 'MOVING')
        for key, z in [('/uav/goal',.8),('/uav/align_goal',1.35)]:
            src[key] = pose('uav_odom', z)
            pubs[key] = rospy.Publisher(key,PoseStamped,queue_size=1)
            until(lambda v: (v.get('target') or {}).get('xyz') == [0.,0.,z])
            del src[key]
        stale = pose('uav_map', .1)
        stale.header.stamp = rospy.Time.now()-rospy.Duration(1.)
        pubs['/uav/goal'].publish(stale)
        src['/uav/state'] = String('HOVER')
        until(lambda v: v['uav']['state'] == 'HOVER' and (v.get('target') or {}).get('xyz') == [0.,0.,1.35])
        src['/uav/state'] = String('LANDING')
        until(lambda v: not v.get('target') and v['uav']['state'] == 'LANDING')
        mode.publish('OFF')
        until(lambda v: v['winch'] and v['winch']['mode']=='OFF' and v['winch']['lastSentDuty']==0)
        hold.publish(120)
        until(lambda v: v['winch'] and v['winch']['lastSentDuty']==120)
        until(lambda v: v['winch'] and v['winch']['mode']=='OFF' and v['winch']['lastSentDuty']==0)
        self.assertIn('DUTY=120#',frames)
        self.assertEqual(frames[-1],'DUTY=0#')
        for name in list(src):
            if name.startswith('/uav/') or name == '/ugv/pose_map':
                del src[name]
        view = until(lambda v: v['poseSource']=='fastlio' and not v['tetherEndpoints'])
        self.assertIsNone(view['uav']['state'])
        self.assertNotIn('target',view)


if __name__ == '__main__':
    unittest.main()
