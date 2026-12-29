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


REQUIRED = {
    'localization': 'odom_timeout_s reloc_status_s future_s'.split(),
    'navigation': 'fcu_timeout_s spline_min_s spline_max_s'.split(),
    'prior_fusion': 'high_ray_range_m window_s min_pass_windows return_margin_m min_reference_seconds'.split(),
    'follow': 'pose_age_s pose_twist_skew_s head_skew_s head_skew_duration_s handoff_timeout_s'.split(),
    'takeoff': 'min_height_m max_height_m delay_s min_delay_s max_delay_s'.split(),
    'landing': 'default_velocity_mps min_velocity_mps max_velocity_mps feedback_age_s'.split(),
    'roof_landing': 'alignment_xy_m alignment_yaw_deg alignment_speed_mps alignment_duration_s'.split(),
    'ugv': 'stopped_s scan_station_xy_m station_exceed_frames mn_obstacle_frames yaw_deg corridor_pad_m corridor_y_m rest_speed_mps rest_yaw_rate_radps max_grid_resolution_m scan_min_points clearance_m'.split(),
    'winch': 'status_s'.split(),
    'readiness': 'track_age_s connect_s service_wait_s startup_s'.split(),
    'bridge': 'stale_s probe_timeout_s max_roundtrip_s refresh_s max_hold_s step_s'.split(),
    'inspection': 'max_tags min_frames sample_variation_m'.split(),
    'photos': ['min_free_bytes'],
    'warnings': 'print_interval_s'.split(),
    'relocalization': 'score_ok inlier_ok fit_ok rmse_ok degen_ok amb_max candidate_ratio max_tilt_deg window confirmations consensus_m consensus_deg still_m still_deg freshness timeout tries fit_v_ok'.split(),
}


def load(path):
    data = yaml.load(Path(path).read_text(encoding='utf-8'), Loader=_Loader)
    if not isinstance(data, dict):
        raise ValueError('门限配置必须是字典')
    count_keys = {'scan_min_points', 'station_exceed_frames', 'mn_obstacle_frames', 'max_tags', 'min_frames', 'confirmations', 'tries',
                  'min_pass_windows', 'min_reference_seconds', 'min_free_bytes'}
    for section, values in data.items():
        if not isinstance(values, dict) or not values:
            raise ValueError('门限分组缺失或为空 ' + str(section))
        for key, value in values.items():
            if (type(value) not in (int, float) or not math.isfinite(value)
                    or (key in count_keys and type(value) is not int)
                    or value <= 0):
                raise ValueError('无效门限 %s.%s' % (section, key))
    if {k: set(v) for k, v in data.items()} != {k: set(v) for k, v in REQUIRED.items()}:
        raise ValueError('门限键缺失或存在未注册的键')
    if data['ugv']['mn_obstacle_frames'] > 2**31-1:
        raise ValueError('车端激光确认帧数超出 ROS 整数范围')
    if not data['landing']['min_velocity_mps'] <= data['landing']['default_velocity_mps'] <= data['landing']['max_velocity_mps']:
        raise ValueError('慢降速度超出配置范围')
    tk, nav = data['takeoff'], data['navigation']
    if (not tk['min_delay_s'] <= tk['delay_s'] <= tk['max_delay_s']
            or tk['min_height_m'] > tk['max_height_m']
            or nav['spline_min_s'] >= nav['spline_max_s']):
        raise ValueError('起飞或导航门限关系错误')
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
