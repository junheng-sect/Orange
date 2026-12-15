"""Parameters shared by the indoor vertical test, its CLI and the web dispatcher."""
# CLI dry runs and the desktop monitor intentionally do not source catkin.
from pathlib import Path
import sys
sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'src/navigation/orange_gates/src'))
from orange_gates import LIMITS, DIGEST
from orange_gates.policy import policy_matches
LAND, TK = LIMITS['landing'], LIMITS['takeoff']
import argparse

TASK = 'test_indoor_takeoff_land'
TETHER_TASK = 'tether_test1'
TETHER_FOLLOW = 'tether_test2'
TETHER_FOUR_POINT = 'tether_test3'
TETHER_SCAN = 'tether_test4'
TETHER_SYNC = 'tether_test5'
TETHER_TRACK = 'tether_test6'
TETHER_SCAN_SYNC = 'tether_test7'
TETHER_SYNC_MODES = ('path', 'goal')
TETHER_FOLLOW_PROFILES = ('legacy-pva', 'legacy-pv', 'shaped-pva')
DEFAULT_FOLLOW_PROFILE = 'shaped-pva'
TETHER_SYNC_VALUES = dict(height=.70, hover=3., delay=TK['delay_s'], land_vel=LAND['default_velocity_mps'], distance=1.)
TETHER_TRACK_VALUES = dict(height=.70, hover=3., delay=TK['delay_s'], land_vel=LAND['default_velocity_mps'])
TETHER_SCAN_SYNC_VALUES = dict(TETHER_TRACK_VALUES, low_z=.95, hold=3.)
VERTICAL_TASKS = (TASK, TETHER_TASK, TETHER_FOLLOW, TETHER_FOUR_POINT, TETHER_SCAN, TETHER_SYNC, TETHER_TRACK,
                  TETHER_SCAN_SYNC)
MAP = '20261114_101654_indoor_fly_raw_000001'
MAX_MAP_Z = LIMITS['navigation']['indoor_max_map_z_m']
PARAMETERS = {
    'height': dict(default=.50, min=TK['min_height_m'], max=TK['max_height_m'], label='起飞高度', unit='m'),
    'hover': dict(default=3., min=0., max=30., label='额外悬停', unit='s'),
    'delay': dict(default=TK['delay_s'], min=TK['min_delay_s'], max=TK['max_delay_s'], label='解锁倒计时', unit='s'),
    'land_vel': dict(default=LAND['default_velocity_mps'], min=LAND['min_velocity_mps'], max=LAND['max_velocity_mps'], label='降落速度', unit='m/s'),
}
TETHER_PARAMETERS = {'height': dict(PARAMETERS['height'], default=.70), 'land_vel': PARAMETERS['land_vel']}
FOLLOW_PARAMETERS = {
    'height': dict(TETHER_PARAMETERS['height'], label='相对车顶起飞高度'),
    # The M65 arrival feedback already accepts poses within 0.18 m of its goal.
    'distance': dict(default=1., min=LIMITS['car']['min_distance_m'], label='车机共用前进距离', unit='m'),
    'land_vel': TETHER_PARAMETERS['land_vel'],
}
FOUR_POINT_PARAMETERS = {
    'height': dict(PARAMETERS['height'], max=1., label='相对车顶起飞高度'),
    'low_z': dict(default=.95, min=.75, max=1.20, label='左下/右下地图高度', unit='m'),
    'hold': dict(default=3., min=0., max=15., label='单点悬停时长', unit='s'),
    'land_vel': TETHER_PARAMETERS['land_vel'],
}
SCAN_PARAMETERS = dict(FOUR_POINT_PARAMETERS, hold=dict(FOUR_POINT_PARAMETERS['hold'], min=3., label='观察点停留时长'))
SCAN_SAVE_FRAMES_VALUES = ('off', 'failed', 'all')


def pnc_supports(pnc, track_id):
    if not isinstance(pnc, dict) or not track_id:
        return False
    # Older test6 adapters advertise a single route, including while idle.
    bound = pnc.get('track_id')
    routes = pnc.get('supported_track_ids', [bound])
    return bound in ('', track_id) and isinstance(routes, list) and track_id in routes


def flight_pnc_ready(pnc, track_id, expected_mode=None):
    """A supervised flight and an unloaded test share a binary flag, not a ground authorization."""
    if not isinstance(pnc, dict):
        return False
    mode = pnc.get('mode')
    return (mode in ('lower', 'laser') and (expected_mode is None or mode == expected_mode)
            and pnc.get('laser_only') is (mode == 'laser') and pnc_supports(pnc, track_id)
            and pnc.get('owned') is True and pnc.get('ready') is True)


def roof_landing_description():
    r = LIMITS['roof_landing']
    return ('对准 %g mm / %g s · 慢降偏离 %g mm 时满足恢复条件最多重试 %d 次' %
            (1000 * r['alignment_xy_m'], r['alignment_duration_s'],
             1000 * r['descent_xy_m'], r['max_retries']))


def validate_car_mode(value):
    if value not in TETHER_SYNC_MODES:
        raise ValueError('系流test5 的车端模式须为 path 或 goal')
    return value


def validate_scan_save_frames(value):
    if value not in SCAN_SAVE_FRAMES_VALUES:
        raise ValueError('存图模式须为 off、failed 或 all')
    return value


def validate_web(task, values):
    if task == TETHER_SCAN_SYNC:
        if values is not None and values != TETHER_SCAN_SYNC_VALUES:
            raise ValueError('系留 test7 使用固定双车位、扫码和起降参数')
        return dict(TETHER_SCAN_SYNC_VALUES)
    if task == TETHER_TRACK:
        if values is not None and values != TETHER_TRACK_VALUES:
            raise ValueError('系留 test6 使用固定跑道与起降参数')
        return dict(TETHER_TRACK_VALUES)
    if task == TETHER_SYNC:
        if values is not None and values != TETHER_SYNC_VALUES:
            raise ValueError('系流test5 使用固定起降和距离参数')
        return dict(TETHER_SYNC_VALUES)
    if task == TETHER_FOLLOW and isinstance(values, dict):
        # Older requests and board receipts used a fixed one-metre route.
        values = {'distance': FOLLOW_PARAMETERS['distance']['default'], **values}
    if task in (TETHER_TASK, TETHER_FOLLOW, TETHER_FOUR_POINT, TETHER_SCAN):
        specs = {TETHER_TASK: TETHER_PARAMETERS, TETHER_FOLLOW: FOLLOW_PARAMETERS,
                 TETHER_FOUR_POINT: FOUR_POINT_PARAMETERS, TETHER_SCAN: SCAN_PARAMETERS}[task]
        if not isinstance(values, dict) or values.keys() != specs.keys():
            label = task.replace('tether_', '系流')
            raise ValueError(label + ' 需要' + '、'.join(spec['label'] for spec in specs.values()))
        return {key: validate_value(key, values[key], specs) for key in specs}
    return validate(values)


def validate_value(key, value, specs=PARAMETERS):
    spec = specs[key]
    if type(value) not in (float, int) or not spec['min'] <= value <= spec.get('max', sys.float_info.max):
        if 'max' not in spec:
            raise ValueError('%s 须为不小于 %g %s 的有限数值' % (spec['label'], spec['min'], spec['unit']))
        raise ValueError('%s 应在 %g–%g %s 范围内' %
                         (spec['label'], spec['min'], spec['max'], spec['unit']))
    return value


def validate(values):
    if isinstance(values, dict):
        # Records and requests made before land_vel was exposed used 0.10 m/s.
        values = {'land_vel': PARAMETERS['land_vel']['default'], **values}
    if not isinstance(values, dict) or values.keys() != PARAMETERS.keys():
        raise ValueError('原地起降任务参数缺失或含未知字段')
    return {key: validate_value(key, values[key]) for key in PARAMETERS}


def arguments(parser, specs=PARAMETERS):
    for key, spec in specs.items():
        parser.add_argument('--' + key.replace('_', '-'), type=float, default=spec['default'], help=spec['label'])


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    arguments(parser)
    try:
        values = validate(vars(parser.parse_args()))
    except ValueError as error:
        parser.error(str(error))
    print(*(values[k] for k in PARAMETERS))
