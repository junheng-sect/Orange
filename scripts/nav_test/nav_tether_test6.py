#!/usr/bin/env python3
"""固定 P 点，载机归位，人工解锁后车机分段随动一圈并落回车顶。"""
import argparse
from pathlib import Path

from vertical_profile import roof_landing_description
from vertical_profile import MAP, TETHER_TRACK, TETHER_TRACK_VALUES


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
    args = parser.parse_args(argv)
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
        print('P → B → C → Q 停稳，Q → D → A → P 停稳。每站按需补位或对向一次，复核 5 cm / 5° / 2 s。')
        print('空车归位 P → 分段行驶一圈 → 停车' if args.car_only else
              '上锁随车归位 → 预检 → POSCTL 人工解锁 → 3 s 后起飞 0.70 m → 悬停 3 s → '
              '随车转向一圈 → P 点停稳对准 → %.2f m/s 慢降 · %s' % (args.land_vel, roof_landing_description()))
        return 0

    import rospy
    from mission_sdk import MissionAbort, say
    from mission_sdk.entry import run_example
    from mission_sdk.tether_track import TetherTrackMission, run_car_only
    try:
        if args.car_only:
            return run_car_only(args)
        return run_example(args, TETHER_TRACK, TetherTrackMission, prepared_motion=True)
    except (MissionAbort, OSError, RuntimeError, ValueError, rospy.ROSException) as error:
        say(f'{TETHER_TRACK} 地面终止：{error}')
        return 1


if __name__ == '__main__':
    raise SystemExit(main())
