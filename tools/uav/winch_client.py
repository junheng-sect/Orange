"""手动档由 manual_duty 的短时续发触发。"""
import time
from pathlib import Path
import yaml
import rospy
from std_msgs.msg import Int32, String


class WinchClient:
    def __init__(self):
        self.state = None
        self.mode_pub = rospy.Publisher('/winch/mode', String, queue_size=1)
        self.duty = rospy.Publisher('/winch/manual_duty', Int32, queue_size=1)
        rospy.Subscriber('/winch/state', String, lambda m: setattr(self, 'state', m.data), queue_size=1)

    def mode(self, name, duty=0):
        if name not in ('AUTO', 'OFF', 'MANUAL') or not 0 <= duty <= 500:
            raise ValueError('绕线器模式或占空比错误')
        pub = self.duty if name == 'MANUAL' else self.mode_pub
        end = time.monotonic()+2
        while not pub.get_num_connections():
            if rospy.is_shutdown() or time.monotonic() >= end:
                raise RuntimeError('绕线器未连接')
            time.sleep(.02)
        pub.publish(duty if name == 'MANUAL' else name)
        time.sleep(.05)

    def prewind(self, *, check_cancel=lambda: None):
        c = yaml.safe_load((Path(__file__).resolve().parents[1]/'winch/winch.yaml').read_text())['prewind']
        self.mode('OFF')
        end = time.monotonic()+c['duration_s']
        try:
            while not rospy.is_shutdown() and time.monotonic() < end:
                check_cancel()
                self.mode('MANUAL', c['duty'])
                time.sleep(min(c['interval_s'], max(0., end-time.monotonic())))
        finally:
            self.duty.publish(0)
            time.sleep(c['settle_s'])
