"""Foreground child of the board's base. No shell arguments from the browser."""
import json
import os
from pathlib import Path
import sys

from console_protocol import ROOT, TASKS, ROOF, FOUR_TASKS, ROUNDTRIP, catalog
from map_manager.four_stations import LEVEL_ONLY_TASKS
from map_manager.site import BCLEAR, MONITOR_SITES
from tools.uav.mn_pace import Pace, current

sys.path[:0] = [str(ROOT/"tools/uav/missions"), str(ROOT/"tools/uav"), str(ROOT)]


def check_flight(task):
    """启动 ROS 和任务动作前复核底座写入的本趟模式、版本和身份。"""
    env = os.environ
    path = Path(env['ORANGE_TRIP_FOLDER']) / ('flight_' + task + '.json')
    flight = json.loads(path.read_text(encoding='utf-8'))
    pace = current()
    capture = flight.get('parameters', {}).get('capturePhotos')
    photos = pace.d05s2c3t and capture is True
    fd = env.get('ORANGE_PHOTO_FD')
    if photos:
        if not fd or not fd.isascii() or not fd.isdecimal() or int(fd) < 3:
            raise ValueError('本趟拍照通道未正确绑定')
    elif fd is not None:
        raise ValueError('本趟未启用终端拍照，拒绝额外拍照通道')
    if pace != (Pace.parse(flight['pace']) if 'pace' in flight else Pace()):
        raise ValueError('任务提速模式或档位与底座不符')
    if pace.mode != 'standard':
        pace.check_scope(task, env['ORANGE_SITE'], flight.get('level_ev'), capture,
                         import_digest=env.get('ORANGE_IMPORT_DIGEST'))
    imported = env.get('ORANGE_IMPORT_DIGEST', '')
    if imported != flight.get('import_digest', ''):
        raise ValueError('导入巡检与本趟快照不符')
    if env['ORANGE_SITE'] == BCLEAR and not imported:
        raise ValueError('双走廊巡检须绑定签名任务')
    if not imported and task not in LEVEL_ONLY_TASKS and not flight.get('level_ev') and env.get('ORANGE_LEVEL_EV') == '0':
        return
    if (env.get('ORANGE_LEVEL_EV') != '1' or flight.get('level_ev') is not True
            or flight.get('test') != task or flight.get('end') != 'RUNNING'
            or env['ORANGE_SITE'] not in MONITOR_SITES or flight.get('site_id') != env['ORANGE_SITE']
            or not env['ORANGE_BASE_SESSION'] or flight.get('session_id') != env['ORANGE_BASE_SESSION']
            or not env['ORANGE_TRIP_ID'] or flight.get('request_id') != env['ORANGE_TRIP_ID']
            or env.get('ORANGE_CAPTURE_PHOTOS') != ('1' if photos else '0')
            or (capture is not None and capture is not photos)):
        raise ValueError('调平巡检会话、趟次或定位模式不符')
    route_loader = None
    if imported:
        from import_route import build, loader
        snapshot = json.loads((path.parent/'import_task.json').read_text(encoding='utf-8'))
        _, selected = build(snapshot, photos=photos)
        if (selected['importDigest'] != imported or selected['id'] != task
                or selected['siteId'] != env['ORANGE_SITE'] or selected['siteSignature'] != flight['site_signature']
                or selected.get('pace') != flight.get('pace')):
            raise ValueError('导入任务摘要、控制配置或档位已变化')
        route_loader = loader(snapshot, selected)
    else:
        data = catalog(site_id=env['ORANGE_SITE'], include_terminal=True, level_ev=True, level_task=task, pace=pace)
        selected = next(t for t in data['tasks'] if t['id'] == task)
    if 'pace' in flight and (flight['pace'] != selected.get('pace')
            or flight['parameters'].get('dwell') != selected['dwell']
            or flight['parameters'].get('hover') != selected['hover']):
        raise ValueError('提速任务或悬停时间回读不符')
    if (selected.get('blocked') or flight['revision'] != selected['revision']
            or selected['revision'] != env['ORANGE_TASK_REVISION']
            or flight['route_revision'] != selected['routeRevision']
            or selected['routeRevision'] != env['ORANGE_ROUTE_REVISION']):
        raise ValueError('调平巡检任务或路线版本不符')
    return route_loader


def main(task):
    if task in FOUR_TASKS:
        route_loader = check_flight(task)
        from mission_mn_four import main as run
    elif task == ROUNDTRIP:
        from mission_mn_roundtrip import main as run
    elif task == ROOF:
        from mission_mn_follow import main as run
    elif task == "uav_test7":
        from mission_test7 import main as run
    else:
        raise ValueError("未知自动任务")
    sys.argv = [TASKS[task][-1]]
    if task in FOUR_TASKS:
        run(task, route_loader=route_loader)
    else:
        run()


if __name__ == "__main__":
    main(sys.argv[1])
