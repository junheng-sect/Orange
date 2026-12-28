"""板端联网预览和双廊终端启动调用。原 ID 不能区分原 mnpq 和 B-clear，须核实车上的文件内容。"""
import shlex

from map_manager.site import REPLACEMENT_SHA, ROOT
from tools.ugv.robot_ssh import RobotSshClient, UgvBagError
from .registration import PREFIX


def verify_replacement():
    from tether_config import resolve_ugv_ws_urls

    # 固定只读命令，不接受任务或绑定文件传入路径。无响应或内容变化均拒绝预览。
    paths = [PREFIX+'.'+ext for ext in REPLACEMENT_SHA]
    command = 'sha256sum -- ' + ' '.join(shlex.quote(p) for p in paths)
    for endpoint in resolve_ugv_ws_urls(None, ROOT):
        try:
            client = RobotSshClient(endpoint)
            status, data = client.run(command)
        except UgvBagError:
            continue
        expected = [sha+'  '+path for sha, path in zip(REPLACEMENT_SHA.values(), paths)]
        if status or data.splitlines() != expected:
            raise ValueError('双走廊车图三件套与 B-clear 指纹不符，请重新核验地图')
        return client
    raise ValueError('无法读取 M65 双走廊地图，请检查连接后重新预览')


def check_grid(msg):
    """原厂 B-clear 全图 736092 格的行序、分类和几何，不能用任务裁片代替。"""
    import hashlib
    import struct

    info = msg['info']
    origin = info['origin']
    data = msg['data']
    if (msg['header']['frame_id'] not in ('', 'map', '/map')
            or (info['width'], info['height']) != (966, 762)
            or info['resolution'] != struct.unpack('f', struct.pack('f', .05))[0]
            or origin['position'] != dict(x=-17.9715606689, y=-5.5163482666, z=0.)
            or origin['orientation'] != dict(x=0., y=0., z=0., w=1.)
            or len(data) != 966*762 or any(type(x) is not int or x not in (-1, 0, 100) for x in data)
            or hashlib.sha256(bytes(x & 255 for x in data)).hexdigest() !=
            '20ea4f8d4587e90f2504a75984471c023845dbe378e8281b0db3eba6233bc35d'):
        raise ValueError('M65 正在发布的栅格与双走廊 B-clear 不符')


def check_localizer(command):
    rows = command.splitlines()
    if len(rows) == 1:
        parts = shlex.split(rows[0])
        if (parts.count('-load_state_filename') == 1 and
                parts[parts.index('-load_state_filename')+1:][:1] == [PREFIX+'.pbstream']
                and 'spirit_localization.lua' in parts):
            return
    raise ValueError('车端定位进程未加载双走廊 B-clear 定位图')


def verify_active():
    """同一端点只读核对磁盘、运行进程、当前楼层、定位和发布栅格。绝不调用切图。"""
    import time
    from orange_gates import LIMITS
    from map_manager.site import MN_FLOOR, MNPQ_MAP
    from ugv_bridge.telemetry import Bridge, location_ok

    client = verify_replacement()
    status, command = client.run('ps -C cartographer_node -o args=')
    if status:
        raise ValueError('无法读取车端定位进程')
    check_localizer(command)
    topics = ('/current_floormap', '/androidmsg_locationstatus', '/location_status', '/map')
    bridge = Bridge(client.url, topics=tuple((topic, 0) for topic in topics))
    bridge.start()
    try:
        end = time.monotonic()+LIMITS['readiness']['connect_s']
        while time.monotonic() < end:
            pair, android, loc, grid = (bridge.get(t) for t in topics)
            if pair and (str(pair.get('mapId')), str(pair.get('floorId'))) != (MNPQ_MAP, MN_FLOOR):
                raise ValueError('请先在 M65 切到 MN走廊的双走廊图')
            if pair and grid and location_ok(loc, android):
                check_grid(grid)
                if bridge.get('/map') is None or bridge.get('/current_floormap') != pair:
                    raise ValueError('车图复核期间连接或地图发生变化')
                return
            time.sleep(.05)
        raise ValueError('未收到同一车端的双走廊地图和正常定位反馈')
    finally:
        bridge.stop.set()
