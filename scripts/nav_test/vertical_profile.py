"""Parameters shared by the indoor vertical test, its CLI and the web dispatcher."""
import argparse
import sys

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
TETHER_SYNC_VALUES = dict(height=.70, hover=3., delay=3., land_vel=.10, distance=1.)
TETHER_TRACK_VALUES = dict(height=.70, hover=3., delay=3., land_vel=.10)
TETHER_SCAN_SYNC_VALUES = dict(TETHER_TRACK_VALUES, low_z=.95, hold=3.)
VERTICAL_TASKS = (TASK, TETHER_TASK, TETHER_FOLLOW, TETHER_FOUR_POINT, TETHER_SCAN, TETHER_SYNC, TETHER_TRACK,
                  TETHER_SCAN_SYNC)
MAP = '20261114_101654_indoor_fly_raw_000001'
MAX_MAP_Z = 1.70
PARAMETERS = {
    'height': dict(default=.50, min=.30, max=2.50, label='起飞高度', unit='m'),
    'hover': dict(default=3., min=0., max=30., label='额外悬停', unit='s'),
    'delay': dict(default=3., min=1., max=4., label='解锁倒计时', unit='s'),
    'land_vel': dict(default=.10, min=.10, max=.20, label='降落速度', unit='m/s'),
}
TETHER_PARAMETERS = {'height': dict(PARAMETERS['height'], default=.70), 'land_vel': PARAMETERS['land_vel']}
FOLLOW_PARAMETERS = {
    'height': dict(TETHER_PARAMETERS['height'], label='相对车顶起飞高度'),
    # The M65 arrival feedback already accepts poses within 0.18 m of its goal.
    'distance': dict(default=1., min=.20, label='车机共用前进距离', unit='m'),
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
