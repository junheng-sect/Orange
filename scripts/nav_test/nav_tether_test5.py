#!/usr/bin/env python3
"""车顶起飞，M65 与无人机同步前进 1 m，停稳对准后慢降。"""
import argparse
from pathlib import Path

from vertical_profile import roof_landing_description
from vertical_profile import (DEFAULT_FOLLOW_PROFILE, MAP, TETHER_FOLLOW_PROFILES, TETHER_SYNC,
                              TETHER_SYNC_MODES, TETHER_SYNC_VALUES)


def main(argv=None):
    root = Path(__file__).resolve().parents[2]
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    parser.set_defaults(**TETHER_SYNC_VALUES, attach_base=True, skip_prewind=False, no_recorder_session=False)
    parser.add_argument('--car-mode', choices=TETHER_SYNC_MODES, default='path')
    parser.add_argument('--follow-profile', choices=TETHER_FOLLOW_PROFILES, default=DEFAULT_FOLLOW_PROFILE,
                        help='默认 shaped-pva 平滑随动；legacy-pva 复现旧版，legacy-pv 仅关闭加速度前馈')
    parser.add_argument('--map', default=str(Path.home() / 'test_data/mapping' / MAP))
    parser.add_argument('--frames', default=str(root / 'src/localization/car_bridge/config/map_frame_indoor_fly.yaml'))
    parser.add_argument('--reloc-config', default=str(root / 'src/localization/drone_relocalization/config/indoor.yaml'))
    parser.add_argument('--out', default='')
    parser.add_argument('--dry-run', action='store_true')
    args = parser.parse_args(argv)
    if Path(args.map).expanduser().resolve().name != MAP:
        parser.error('系流test5 需要地图 ' + MAP)
    if args.dry_run:
        mode = '/custom_path，31 点，0.15 m/s' if args.car_mode == 'path' else '/move_base_simple/goal，厂家自动速度'
        print(f'{TETHER_SYNC} DRY RUN · tether_test2_base · {args.car_mode}（{mode}） · {args.follow_profile}'
              ' · 车顶上方 0.70 m 悬停 3 s → 同步直行 1 m → %.2f m/s 慢降 · %s' % (args.land_vel, roof_landing_description()))
        return 0

    from mission_sdk.entry import run_example
    from mission_sdk.tether_sync import TetherSyncMission
    from mission_sdk import MissionAbort, say
    import rospy

    try:
        return run_example(args, TETHER_SYNC, TetherSyncMission,
                           prepared_motion=True, car_mode=args.car_mode, follow_profile=args.follow_profile)
    except (MissionAbort, OSError, RuntimeError, ValueError, rospy.ROSException) as error:
        say(f'{TETHER_SYNC} 地面终止：{error}')
        return 1


if __name__ == '__main__':
    raise SystemExit(main())
