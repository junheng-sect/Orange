"""Build drone_odom paths for the EGO clearance services."""
import rospy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path


def path_of(points):
    p = Path()
    p.header.stamp = rospy.Time.now()
    p.header.frame_id = 'drone_odom'
    for x in points:
        q = PoseStamped()
        q.header = p.header
        q.pose.position.x, q.pose.position.y, q.pose.position.z = map(float, x)
        q.pose.orientation.w = 1.0
        p.poses.append(q)
    return p
