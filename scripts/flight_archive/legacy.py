"""只用于离线文件读取。对旧 ROS 消息先用 bag 内嵌类型解码，再按来源规范化。"""
from types import SimpleNamespace

FRAMES = {'car_map':'ugv_map', 'car_base':'ugv_base', 'drone_map':'uav_map',
          'drone_odom':'uav_odom', 'drone_base':'uav_base', 'drone_base_frd':'uav_base_frd'}
TOPICS = {'/car/pose':'/ugv/pose_map', '/car/status':'/map/status',
          '/car/twist':'/ugv/twist_map', '/car/odom':'/ugv/twist_map', '/car/loc_score':'/ugv/loc_score'}


def topic(name):
    return TOPICS.get(name, name.replace('/drone_reloc/', '/uav_reloc/').replace(
        '/drone_nav/', '/uav_nav/').replace('/car_motion/', '/ugv_motion/'))


def sources(connections):
    names = {c.topic for c in connections if c.msgcount}
    # 整包选源。新契约数据有缺口时禁止用旧桥回填。
    new = bool(names.intersection(('/map/site_config','/map/frame_status','/ugv/pose_map','/uav/pose_map')))
    result = {}
    for name in names:
        dest = topic(name)
        if name != dest and (new or dest in names):
            continue
        if name == '/car/odom' and '/car/twist' in names:
            continue
        result[name] = dest
    return result


def normalize(name, msg, warn):
    for item in getattr(msg,'transforms',[msg]):
        header = getattr(item,'header',None)
        if header is None:
            continue
        parent = header.frame_id.lstrip('/')
        child = getattr(item,'child_frame_id','').lstrip('/')
        if child == 'uav_base':
            if name == '/uav/odom' and parent == 'drone_odom':
                item.child_frame_id = 'uav_control'
            elif (name == '/uav/odom' or parent not in ('body','uav_odom','px4_map','px4_odom')):
                warn('参考点版本不明，未转换 uav_base')
                if name == '/uav/odom':
                    return None
        elif child in FRAMES:
            item.child_frame_id = FRAMES[child]
        if parent in FRAMES:
            header.frame_id = FRAMES[parent]
    if name == '/car/odom':
        return SimpleNamespace(header=msg.header,twist=msg.twist.twist)
    return msg


def manifest(data):
    if 'car_pairing' in data and 'ugv_pairing' not in data:
        pair = dict(data['car_pairing'] or {})
        if 'board_minus_car_offset_s' in pair:
            pair['board_minus_ugv_offset_s'] = pair['board_minus_car_offset_s']
        data = dict(data,ugv_pairing=pair)
    return data
