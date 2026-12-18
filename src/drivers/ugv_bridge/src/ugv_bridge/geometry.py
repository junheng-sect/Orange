import math


def pose_xyyaw(msg):
    """x, y, yaw of a rosbridge geometry_msgs/PoseStamped dict."""
    p,q=msg['pose']['position'],msg['pose']['orientation']
    xyz = [float(p[k]) for k in ('x','y','z')]
    values = [float(q[k]) for k in ('x','y','z','w')]
    norm = math.hypot(*values)
    if not all(map(math.isfinite,xyz)) or not math.isfinite(norm) or norm < 1e-9:
        raise ValueError('invalid raw ugv pose')
    x,y,z,w = (v/norm for v in values)
    return xyz[0],xyz[1],math.atan2(2*(w*z+x*y),1-2*(y*y+z*z))
