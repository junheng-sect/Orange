"""在线只接受当前帧名，旧包名称只在 BagSession 解码。"""
ODOM, BASE = 'uav_odom', 'uav_base'
ODOM_EDGE, MOUNT_EDGE = (ODOM, 'camera_init'), ('body', BASE)
LEGACY = {('world','camera_init'):ODOM_EDGE, ('body','base_link'):MOUNT_EDGE,
          ('drone_odom','camera_init'):ODOM_EDGE, ('body','drone_base'):MOUNT_EDGE}


def init_edge(parent, child, *, offline=False):
    key = parent.strip('/'), child.strip('/')
    if offline:
        key = LEGACY.get(key, key)
    return key if key in (ODOM_EDGE, MOUNT_EDGE) else None
