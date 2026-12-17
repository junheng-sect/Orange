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
    'localization': (
        'odom_timeout_s reloc_status_s future_s'
    ).split(),
    'navigation': (
        'clearance_lease_s fcu_timeout_s spline_min_s spline_max_s path_timeout_s'
    ).split(),
    'follow': (
        'ground_speed_mps initial_yaw_deg dispatch_settle_s xy_error_m yaw_error_deg pose_age_s '
        'pose_twist_skew_s head_skew_s head_skew_duration_s check_period_s handoff_timeout_s '
        'departure_m departure_deg'
    ).split(),
    'takeoff': (
        'stable_position_m min_height_m max_height_m delay_s min_delay_s max_delay_s'
    ).split(),
    'landing': (
        'default_velocity_mps min_velocity_mps max_velocity_mps feedback_age_s'
    ).split(),
    'roof_landing': (
        'alignment_xy_m descent_xy_m alignment_yaw_deg alignment_speed_mps alignment_duration_s'
    ).split(),
    'car': (
        'feedback_gap_s stopped_s yaw_deg corridor_pad_m corridor_y_m scan_timeout_s stop_wait_s '
        'arrival_distance_m rest_pose_m rest_yaw_deg rest_speed_mps rest_yaw_rate_radps '
        'max_grid_resolution_m scan_min_points activation_timeout_s clearance_m'
    ).split(),
    'winch': (
        'status_s'
    ).split(),
    'readiness': (
        'track_age_s connect_s service_wait_s grid_warmup_s grid_response_s ground_motion_m startup_s'
    ).split(),
    'bridge': (
        'stale_s pose_age_s probe_timeout_s max_roundtrip_s refresh_s max_hold_s step_s'
    ).split(),
    'inspection': (
        'max_tags min_frames sample_variation_m'
    ).split(),
    'warnings': (
        'print_interval_s'
    ).split(),
    'relocalization': (
        'score_ok inlier_ok fit_ok rmse_ok degen_ok amb_max candidate_ratio max_tilt_deg window '
        'confirmations consensus_m consensus_deg still_m still_deg freshness timeout tries fit_v_ok'
    ).split(),
}


def load(path):
    data = yaml.load(Path(path).read_text(encoding='utf-8'), Loader=_Loader)
    if not isinstance(data, dict):
        raise ValueError('门限配置必须是字典')
    count_keys = {'scan_min_points', 'max_tags', 'min_frames', 'confirmations', 'tries'}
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
    roof = data['roof_landing']
    if roof['alignment_xy_m'] > roof['descent_xy_m']:
        raise ValueError('车顶降落门限关系错误')
    if not data['landing']['min_velocity_mps'] <= data['landing']['default_velocity_mps'] <= data['landing']['max_velocity_mps']:
        raise ValueError('慢降速度超出配置范围')
    if not data['follow']['check_period_s'] < data['navigation']['clearance_lease_s']:
        raise ValueError('净空轮询周期须小于有效期')
    if data['follow']['initial_yaw_deg'] > 180:
        raise ValueError('机车初始航向差门限错误')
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
