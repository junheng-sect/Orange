"""Render the car controller constants from the same validated snapshot as ROS."""
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'src/navigation/orange_gates/src'))
from orange_gates import DIGEST, LIMITS


def header():
    car, loc = LIMITS['car'], LIMITS['localization']
    constants = dict(command_timeout=LIMITS['navigation']['command_timeout_s'],
                     scan_min_points=car['scan_min_points'],
                     loop_warn=car['loop_warn_s'], scan_timeout=car['scan_timeout_s'],
                     lower_sparse_timeout=car['lower_sparse_timeout_s'],
                     lower_min_height=car['lower_min_height_m'], lower_max_height=car['lower_max_height_m'],
                     lower_range=car['lower_range_m'], lower_half_angle=car['lower_half_angle_deg'],
                     lower_min_bin_points=car['lower_min_bin_points'],
                     pose_timeout=loc['odom_timeout_s'], pose_warn=loc['odom_warn_s'],
                     rest_pose_m=car['rest_pose_m'], rest_yaw_deg=car['rest_yaw_deg'],
                     rest_speed=car['rest_speed_mps'], rest_rate=car['rest_yaw_rate_radps'],
                     stopped_s=car['stopped_s'], obstacle_gap=car['obstacle_gap_m'],
                     obstacle_hold=car['obstacle_hold_s'], first_ack=car['action_sync_s'],
                     station_xy=car['station_xy_m'], station_yaw_deg=car['station_yaw_deg'],
                     corridor_m=car['lap_cross_m'], corridor_deg=car['lap_yaw_deg'],
                     settle_timeout=LIMITS['follow']['park_timeout_s'],
                     motion_timeout=car['move_timeout_s'], margin=car['clearance_m'])
    lines = ['#pragma once', 'namespace pnc {', 'constexpr const char* thresholds_sha256 = "' + DIGEST + '";']
    lines.extend('constexpr double %s = %s;' % pair for pair in constants.items())
    return '\n'.join(lines + ['}', ''])


if __name__ == '__main__':
    Path(sys.argv[1]).write_text(header())
