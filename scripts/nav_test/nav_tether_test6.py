#!/usr/bin/env python3
"""固定 P 点，载机归位，人工解锁后车机分段随动一圈并落回车顶。"""
import argparse
from pathlib import Path

from vertical_profile import roof_landing_description
from vertical_profile import LIMITS, MAP, TETHER_TRACK, TETHER_TRACK_VALUES


def main(argv=None):
    root = Path(__file__).resolve().parents[2]
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    parser.set_defaults(**TETHER_TRACK_VALUES, attach_base=True, skip_prewind=False, no_recorder_session=False)
    parser.add_argument('--map', default=str(Path.home() / 'test_data/mapping' / MAP))
    parser.add_argument('--frames', default=str(root / 'src/localization/car_bridge/config/map_frame_indoor_fly.yaml'))
    parser.add_argument('--reloc-config', default=str(root / 'src/localization/drone_relocalization/config/indoor.yaml'))
    parser.add_argument('--out', default='')
    parser.add_argument('--dry-run', action='store_true', help='离线打印路线，不连接 ROS')
    parser.add_argument('--car-only', action='store_true', help='实车空载归位后行驶一圈，先移开无人机和系留线')
    parser.add_argument('--pnc-mode', choices=('lower', 'laser'), help='核对已准备的载机模式，不切换控制器')
    args = parser.parse_args(argv)
    if args.car_only and args.pnc_mode:
        parser.error('空车仅使用已准备的 car_lower 或 car 模式')
    if Path(args.map).expanduser().resolve().name != MAP:
        parser.error('系留 test6 需要地图 ' + MAP)
    if args.dry_run:
        import json
        import math
        data = json.loads((root / 'src/navigation/car_motion/config/tether_test6.json').read_text())
        print(TETHER_TRACK, 'DRY RUN', data['track_id'], 'M65', data['map_id'],
              '固定起点 P，逆时针一圈 %.3f m，%d 点' % (data['length_m'], len(data['points'])))
        for name, index in zip(data['labels'], data['breaks']):
            x, y, yaw = data['points'][index]
            print('%s  (%.3f, %.3f) m  %.1f°' % (name, x, y, math.degrees(yaw) % 360))
        car, follow = LIMITS['car'], LIMITS['follow']
        print('原厂归位到 P。在底座区准备 OrangePNC，禁止自动切换厂家补位。')
        print('空车默认激光和下深度，可选监护纯激光' if args.car_only else
              '载机默认激光和下深度，也可在地面明确选择载机监护纯激光。空车会话不能联飞，不自动降级。')
        print('P → B → C → Q 停稳，Q → D → A → P 停稳。每站复核 %g cm / %g° / %g s。' %
              (100 * car['station_xy_m'], car['station_yaw_deg'], car['stopped_s']))
        print('厂家归位报到复核：距目标和剩余路径 ≤%g cm，单目标回报偏差 ≤%g cm。' %
              (100 * car['arrival_distance_m'], 100 * car['arrival_target_m']))
        if not args.car_only:
            print('地面速度 ≤%g m/s，机车初始航向差 ≤%g°，发车前连续对准 %g s，等待 %g s 未对准则提醒。' %
                  (follow['ground_speed_mps'], follow['initial_yaw_deg'],
                   follow['dispatch_settle_s'], follow['dispatch_timeout_s']))
        print('空车归位 P → 分段行驶一圈 → 停车' if args.car_only else
              '上锁随车归位 → 预检 → POSCTL 人工解锁 → %g s 后起飞 %.2f m → 悬停 %g s → '
              '随车转向一圈 → P 点停稳对准 → %.2f m/s 慢降 · %s' %
              (args.delay, args.height, args.hover, args.land_vel, roof_landing_description()))
        return 0

    import rospy
    from mission_sdk import MissionAbort, say
    from mission_sdk.entry import run_example
    from mission_sdk.tether_track import TetherTrackMission, run_car_only
    try:
        if args.car_only:
            return run_car_only(args)
        return run_example(args, TETHER_TRACK, TetherTrackMission, prepared_motion=True, pnc_mode=args.pnc_mode)
    except (MissionAbort, OSError, RuntimeError, ValueError, rospy.ROSException) as error:
        say(f'{TETHER_TRACK} 地面终止：{error}')
        return 1


if __name__ == '__main__':
    raise SystemExit(main())
