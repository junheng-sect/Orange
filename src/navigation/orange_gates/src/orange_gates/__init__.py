"""Process-local immutable thresholds, also usable by CLI and web tools without ROS."""
import hashlib
import json
import math
from pathlib import Path
from types import MappingProxyType

import yaml


def _source():
    for parent in Path(__file__).resolve().parents:
        if (parent / 'src/navigation/orange_gates/package.xml').is_file():
            return parent / 'config/thresholds.yaml'
        installed = parent / 'share/orange_gates/config/thresholds.yaml'
        if installed.is_file():
            return installed
    raise FileNotFoundError('config/thresholds.yaml')


class _Loader(yaml.SafeLoader):
    def construct_mapping(self, node, deep=False):
        result = super().construct_mapping(node, deep)
        if len(result) != len(node.value):
            raise ValueError('门限配置存在重复键，行 %d' % (node.start_mark.line + 1))
        return result


def load(path):
    data = yaml.load(Path(path).read_text(encoding='utf-8'), Loader=_Loader)
    if not isinstance(data, dict):
        raise ValueError('门限配置必须是字典')
    count_keys = {'pending_state_count', 'pending_cloud_count', 'alignment_pairs', 'max_waypoints',
                  'max_path_goals', 'entry_frames', 'max_path_points', 'prepare_attempts', 'mode_attempts',
                  'auto_mode_attempts', 'max_retries', 'path_points', 'scan_min_points', 'max_tags',
                  'min_frames', 'min_samples', 'max_samples', 'confirmations', 'tries'}
    for section, values in data.items():
        if not isinstance(values, dict) or not values:
            raise ValueError('门限分组缺失或为空 ' + str(section))
        for key, value in values.items():
            if (type(value) not in (int, float) or not math.isfinite(value)
                    or (key in count_keys and type(value) is not int)
                    or (value < 0 and not (section == 'winch_fixed' and key in {
                        'enter_speed_mps', 'exit_speed_mps', 'high_enter_speed_mps', 'high_exit_speed_mps'}))
                    or (value == 0 and key != 'max_retries')):
                raise ValueError('无效门限 %s.%s' % (section, key))
    roof = data['roof_landing']
    if (type(roof['max_retries']) is not int or
            not roof['alignment_xy_m'] <= roof['descent_xy_m'] <= roof['approach_xy_m']
            or roof['alignment_xy_m'] > roof['anchor_request_m']
            or roof['anchor_request_m'] > roof['anchor_limit_m']
            or roof['retry_settle_speed_mps'] > roof['alignment_speed_mps']):
        raise ValueError('车顶降落门限关系错误')
    if not data['landing']['min_velocity_mps'] <= data['landing']['default_velocity_mps'] <= data['landing']['max_velocity_mps']:
        raise ValueError('慢降速度超出配置范围')
    if not data['follow']['check_period_s'] < data['navigation']['clearance_lease_s']:
        raise ValueError('净空轮询周期须小于有效期')
    follow = data['follow']
    if 'ground_speed_mps' not in follow or 'arrival_target_m' not in data['car']:
        raise ValueError('缺少地面速度或厂家到达回报门限')
    if follow['dispatch_settle_s'] > follow['dispatch_timeout_s'] or follow['initial_yaw_deg'] > 180:
        raise ValueError('发车前对准时长或机车初始航向差门限错误')
    tk, nav, car = data['takeoff'], data['navigation'], data['car']
    if (not tk['min_delay_s'] <= tk['delay_s'] <= tk['max_delay_s']
            or tk['min_height_m'] > tk['max_height_m']
            or nav['spline_min_s'] >= nav['spline_max_s']
            or nav['max_path_points'] < 2 or nav['max_path_goals'] < 2
            or car['heartbeat_period_s'] >= car['heartbeat_timeout_s']
            or not car['station_xy_m'] <= car['correction_limit_m'] <= car['arrival_distance_m']):
        raise ValueError('起飞、导航或小车门限关系错误')
    return data


SOURCE = _source()
_raw = load(SOURCE)
_serialized = json.dumps(_raw, sort_keys=True, separators=(',', ':'), allow_nan=False)
DIGEST = hashlib.sha256(_serialized.encode()).hexdigest()
LIMITS = MappingProxyType({name: MappingProxyType(items) for name, items in _raw.items()})


def snapshot():
    return dict(sha256=DIGEST, values=json.loads(_serialized))


def verify_digest(other):
    if other != DIGEST:
        raise ValueError('门限配置与底座不一致，请在地面重新加载相关模块')
