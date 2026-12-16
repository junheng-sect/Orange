"""Shared flight parameters for offline previews, preflight and the M65 missions."""
from pathlib import Path
import sys

# CLI dry runs and the desktop monitor intentionally do not source catkin.
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'src/navigation/orange_gates/src'))
from orange_gates import LIMITS

LAND, TK = LIMITS['landing'], LIMITS['takeoff']
TASK = 'test_indoor_takeoff_land'
TETHER_FOLLOW = 'tether_test2'
TETHER_SYNC_VALUES = dict(height=.70, hover=3., delay=TK['delay_s'], land_vel=LAND['default_velocity_mps'], distance=1.)
MAP = '20261114_101654_indoor_fly_raw_000001'
PARAMETERS = {
    'height': dict(default=.50, min=TK['min_height_m'], max=TK['max_height_m'], label='起飞高度', unit='m'),
    'hover': dict(default=3., min=0., max=30., label='额外悬停', unit='s'),
    'delay': dict(default=TK['delay_s'], min=TK['min_delay_s'], max=TK['max_delay_s'], label='解锁倒计时', unit='s'),
    'land_vel': dict(default=LAND['default_velocity_mps'], min=LAND['min_velocity_mps'], max=LAND['max_velocity_mps'], label='降落速度', unit='m/s'),
}


def validate_value(key, value, specs=PARAMETERS):
    spec = specs[key]
    if type(value) not in (float, int) or not spec['min'] <= value <= spec.get('max', sys.float_info.max):
        if 'max' not in spec:
            raise ValueError('%s 须为不小于 %g %s 的有限数值' % (spec['label'], spec['min'], spec['unit']))
        raise ValueError('%s 应在 %g–%g %s 范围内' %
                         (spec['label'], spec['min'], spec['max'], spec['unit']))
    return value
