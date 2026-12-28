"""只读显示，从当前底座已订阅的状态取样，不访问控制服务或实时点云。"""
import math


def pose(msg, frame, transform=None):
    if msg.header.frame_id != frame:
        return None
    p, q = msg.pose.position, msg.pose.orientation
    norm = math.hypot(q.x, q.y, q.z, q.w)
    if not norm or not all(map(math.isfinite, (p.x, p.y, p.z, norm))):
        return None
    yaw = math.degrees(math.atan2(2*(q.w*q.z+q.x*q.y), norm*norm-2*(q.y*q.y+q.z*q.z)))
    x, y, z = p.x, p.y, p.z
    if transform:
        a = math.radians(transform['yaw_deg'])
        c, s = math.cos(a), math.sin(a)
        x, y = c*x-s*y+transform['x'], s*x+c*y+transform['y']
        z += transform['z']
        yaw += transform['yaw_deg']
    return dict(x=x, y=y, z=z, yaw_deg=(yaw+180.) % 360.-180.)


def sample(hw, transform):
    fields = {'uav': None, 'ugv': None, 'modules': {}}
    inputs = getattr(hw, 'inputs', None)
    if inputs is None:
        return fields
    for key, topic, frame in [('uav', '/uav/pose', 'uav_map'), ('ugv', '/ugv/pose_map', 'map')]:
        try:
            if key == 'uav' and not inputs.localized():
                continue
            fields[key] = pose(inputs.get(topic), frame, transform if key == 'uav' else None)
        except (AttributeError, KeyError, RuntimeError, ValueError, TypeError, OverflowError):
            pass
    for label, name in [('飞控','/mavros/state'), ('绞盘','/winch/state'),
                        ('小车','/ugv/state'), ('录包','/rc_record/status')]:
        try:
            msg = inputs.get(name)
            if label == '飞控':
                value = (msg.mode + (' · 已解锁' if msg.armed else ' · 已上锁')) if msg.connected else '未连接'
            else:
                value = msg.data
            fields['modules'][label] = str(value)
        except (AttributeError, RuntimeError, KeyError):
            fields['modules'][label] = '未收到有效反馈'
    return fields
