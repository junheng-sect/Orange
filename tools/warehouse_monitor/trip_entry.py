"""Foreground child of the board's base. No shell arguments from the browser."""
import json
import os
from pathlib import Path
import sys

from console_protocol import ROOT, TASKS, ROOF, FOUR_TASKS, ROUNDTRIP, catalog
from map_manager.four_stations import LEVEL_ONLY_TASKS
from tools.uav.mn_pace import Pace, current

sys.path[:0] = [str(ROOT/"tools/uav/missions"), str(ROOT/"tools/uav"), str(ROOT)]


def check_flight(task):
    """启动 ROS 和任务动作前复核底座写入的本趟模式、版本和身份。"""
    env = os.environ
    path = Path(env['ORANGE_TRIP_FOLDER']) / ('flight_' + task + '.json')
    flight = json.loads(path.read_text(encoding='utf-8'))
    pace = current()
    if pace != (Pace.parse(flight['pace']) if 'pace' in flight else Pace()):
        raise ValueError('任务提速模式或档位与底座不符')
    if pace.mode != 'standard':
        pace.check_scope(task, env['ORANGE_SITE'], flight.get('level_ev'),
                         flight.get('parameters', {}).get('capturePhotos'))
    if task not in LEVEL_ONLY_TASKS and not flight.get('level_ev') and env.get('ORANGE_LEVEL_EV') == '0':
        return
    if (env.get('ORANGE_LEVEL_EV') != '1' or flight.get('level_ev') is not True
            or flight.get('test') != task or flight.get('end') != 'RUNNING'
            or env['ORANGE_SITE'] != 'mn_four_level' or flight.get('site_id') != env['ORANGE_SITE']
            or not env['ORANGE_BASE_SESSION'] or flight.get('session_id') != env['ORANGE_BASE_SESSION']
            or not env['ORANGE_TRIP_ID'] or flight.get('request_id') != env['ORANGE_TRIP_ID']
            or env['ORANGE_CAPTURE_PHOTOS'] != '0'):
        raise ValueError('调平巡检会话、趟次或定位模式不符')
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


def main(task):
    if task in FOUR_TASKS:
        check_flight(task)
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
        run(task)
    else:
        run()


if __name__ == "__main__":
    main(sys.argv[1])
