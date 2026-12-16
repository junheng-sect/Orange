"""test6 每趟在 P 点绑定车顶偏置。普通跟随和 test5 不发送该请求。"""
import time
import uuid

OFFSET = '/uav/_test6/roof_offset'
READY = '/uav/_test6/roof_ready'
TRIP = 'roof_trip'


def trip_id(msg):
    # TCPROS 连接头随每帧到达，旧连接的在途指令不会被认成本趟指令。
    return (getattr(msg, '_connection_header', None) or {}).get(TRIP, '')


class RoofTrip:
    def __init__(self):
        import rospy
        from geometry_msgs.msg import Vector3Stamped
        from std_msgs.msg import String
        self.id = uuid.uuid4().hex
        self.headers = {TRIP: self.id}
        self.last = ('', 0.)
        self.sub = rospy.Subscriber(READY, String, self._reply, queue_size=1)
        self.pub = rospy.Publisher(OFFSET, Vector3Stamped, headers=self.headers,
                                   latch=True, queue_size=1, tcp_nodelay=True)

    def _reply(self, msg):
        self.last = msg.data, time.monotonic()

    def confirmed(self, state, timeout):
        value, at = self.last
        return value == self.id + '/' + state and time.monotonic()-at <= timeout

    def bind(self, offset):
        import rospy
        from geometry_msgs.msg import Vector3, Vector3Stamped
        from std_msgs.msg import Header
        self.pub.publish(Vector3Stamped(Header(stamp=rospy.Time.now(), frame_id='car_base'),
                                       Vector3(*offset)))
