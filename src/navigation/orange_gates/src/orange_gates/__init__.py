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
        'odom_timeout_s odom_warn_s cloud_timeout_s odom_jump_m odom_jump_speed_mps pending_state_count '
        'pending_cloud_count pairing_s alignment_position_m alignment_yaw_deg alignment_pairs '
        'alignment_span_s alignment_scatter_m alignment_scatter_deg reloc_status_s reloc_pose_s '
        'map_translation_m map_rotation_norm future_s tf_wait_s'
    ).split(),
    'navigation': (
        'indoor_max_map_z_m clearance_lease_s command_timeout_s command_warn_s fcu_warn_s fcu_odom_s '
        'estimator_s boundary_warn_m status_timeout_s clock_timeout_s owner_timeout_s fcu_timeout_s '
        'permit_timeout_s rpc_timeout_s leg_timeout_s max_waypoints max_path_goals spline_min_s '
        'spline_max_s candidate_timeout_s heading_timeout_s waypoint_timeout_s path_timeout_s '
        'guide_radius_m waypoint_xy_m waypoint_speed_mps short_leg_m short_xy_m short_speed_mps '
        'roof_short_speed_mps settle_s settle_yaw_deg start_drift_m course_speed_mps trajectory_jump_m '
        'trajectory_speed_ratio command_limit_ratio planner_heartbeat_s trajectory_valid_s '
        'collision_period_s collision_step_s emergency_time_s entry_length_m entry_frames planner_odom_s max_path_points alignment_timeout_s '
        'segment_timeout_s'
    ).split(),
    'follow': (
        'ground_speed_mps initial_yaw_deg dispatch_settle_s dispatch_timeout_s carry_xy_m carry_z_m '
        'carry_yaw_deg bridge_timeout_s xy_error_m yaw_error_deg yaw_rate_dps pose_age_s '
        'pose_twist_skew_s head_skew_s head_skew_duration_s check_period_s max_velocity_mps '
        'max_acceleration_mps2 command_age_s park_speed_mps park_error_m park_timeout_s '
        'handoff_timeout_s departure_m departure_deg'
    ).split(),
    'takeoff': (
        'timeout_s stable_position_m stable_speed_mps stable_duration_s hover_xy_m min_height_m '
        'max_height_m delay_s min_delay_s max_delay_s prepare_attempts prepare_retry_s prepare_timeout_s '
        'mode_attempts mode_retry_s liftoff_timeout_s ground_drop_m'
    ).split(),
    'landing': (
        'default_velocity_mps min_velocity_mps max_velocity_mps timeout_s ground_press_m '
        'max_touchdown_speed_mps confirm_grace_s candidate_hold_s press_velocity_mps '
        'test_press_velocity_mps press_timeout_s disarm_interval_s disarm_timeout_s feedback_age_s '
        'low_height_m low_xy_speed_mps low_vz_mps test_low_vz_mps fast_height_m fast_vz_mps fast_gap_s '
        'fast_hold_s posctl_timeout_s auto_disarm_wait_s auto_mode_attempts auto_mode_retry_s'
    ).split(),
    'roof_landing': (
        'approach_xy_m alignment_xy_m descent_xy_m alignment_yaw_deg alignment_speed_mps '
        'alignment_duration_s max_retries retry_min_height_m retry_settle_speed_mps '
        'retry_settle_duration_s retry_settle_timeout_s pause_ack_s pause_age_s anchor_request_m '
        'anchor_limit_m anchor_yaw_deg'
    ).split(),
    'car': (
        'feedback_gap_s stopped_s yaw_deg corridor_pad_m corridor_y_m plan_lateral_m plan_reverse_m '
        'plan_length_ratio plan_length_slack_m plan_chord_m min_distance_m lap_timeout_s lap_cross_m '
        'lap_yaw_deg correction_timeout_s status_age_s heartbeat_period_s heartbeat_timeout_s '
        'lower_min_height_m lower_max_height_m lower_range_m lower_half_angle_deg lower_min_bin_points '
        'lower_sparse_timeout_s loop_warn_s scan_timeout_s obstacle_hold_s obstacle_gap_m stop_wait_s action_sync_s path_points '
        'path_endpoint_m arrival_distance_m arrival_target_m station_xy_m station_yaw_deg '
        'correction_limit_m scan_status_age_s rest_pose_m rest_yaw_deg rest_speed_mps '
        'rest_yaw_rate_radps max_grid_resolution_m scan_min_points move_timeout_s activation_timeout_s '
        'stop_timeout_s clearance_m'
    ).split(),
    'winch': (
        'prewind_fcu_s prewind_landed_s prewind_car_s prewind_duration_s prewind_settle_s tcp_timeout_s '
        'max_status_hz status_s prewind_timeout_s'
    ).split(),
    'readiness': (
        'dispatch_ttl_s nav_age_s track_age_s reloc_age_s connect_s service_wait_s configure_wait_s '
        'short_start_s carry_wait_s grid_warmup_s grid_poll_s grid_response_s ground_motion_m '
        'ground_yaw_deg startup_s stable_s map_timeout_s map_retry_s coverage_timeout_s'
    ).split(),
    'bridge': (
        'stale_s pose_age_s probe_timeout_s max_roundtrip_s refresh_s max_hold_s step_s'
    ).split(),
    'inspection': (
        'max_tags min_roof_height_m route_timeout_s recovery_s hold_speed_mps min_frames '
        'sample_variation_m settle_s decode_timeout_s camera_ready_s min_disk_gib min_window_s '
        'frame_slack_s'
    ).split(),
    'recording': (
        'switch_timeout_s'
    ).split(),
    'warnings': (
        'print_interval_s'
    ).split(),
    'winch_fixed': (
        'window_sec min_samples enter_speed_mps exit_speed_mps enter_hold_sec high_enter_speed_mps '
        'high_exit_speed_mps high_enter_hold_sec timeout_sec future_tolerance_sec near_anchor_m '
        'max_position_speed_mps position_jump_slack_m max_samples slack_enter_m slack_retract_sec '
        'slack_abort_depart_speed_mps'
    ).split(),
    'winch_car': (
        'car_timeout_sec status_timeout_sec pair_gap_sec car_max_position_speed_mps '
        'car_position_jump_slack_m window_sec min_samples'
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
    count_keys = {'pending_state_count', 'pending_cloud_count', 'alignment_pairs', 'max_waypoints',
                  'max_path_goals', 'entry_frames', 'max_path_points', 'prepare_attempts', 'mode_attempts',
                  'auto_mode_attempts', 'max_retries', 'path_points', 'scan_min_points', 'lower_min_bin_points', 'max_tags',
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
    if (not car['lower_min_height_m'] < car['lower_max_height_m']
            or car['lower_half_angle_deg'] >= 90
            or car['lower_min_bin_points'] > 640 * 480
            or not car['scan_timeout_s'] < car['lower_sparse_timeout_s'] <= data['localization']['odom_timeout_s']):
        raise ValueError('下路深度投影高度、视角、稀疏宽限或角格点数错误')
    loc = data['localization']
    if not (loc['odom_warn_s'] < loc['odom_timeout_s']
            and nav['fcu_warn_s'] < nav['fcu_timeout_s']
            and nav['collision_step_s'] <= nav['collision_period_s'] < nav['emergency_time_s']
            and max(nav['command_warn_s'], car['loop_warn_s']) < nav['command_timeout_s']
            and follow['command_age_s'] <= nav['command_timeout_s']
            and car['heartbeat_timeout_s'] == nav['permit_timeout_s'] == nav['command_timeout_s']
            and car['rest_pose_m'] < car['station_xy_m']
            and car['rest_yaw_deg'] < car['station_yaw_deg']
            and car['clearance_m'] <= car['obstacle_gap_m']):
        raise ValueError('预警、断流、停车或制动门限关系错误')
    if {k: set(v) for k, v in data.items()} != {k: set(v) for k, v in REQUIRED.items()}:
        raise ValueError('门限键缺失或存在未注册的键')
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
