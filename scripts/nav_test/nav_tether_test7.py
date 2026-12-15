#!/usr/bin/env python3
"""双车位系留扫码。载机归位，左站精扫，同步转场，右站精扫并落回车顶。"""
import argparse
import math
from pathlib import Path
import sys

from nav_indoor3 import load_route, verify_map
from nav_tether_test3 import SHELF_YAW_DEG, UPPER_Z, load_tether_four_point_route
from vertical_profile import roof_landing_description
from vertical_profile import MAP, SCAN_SAVE_FRAMES_VALUES, TETHER_SCAN_SYNC, TETHER_SCAN_SYNC_VALUES


def main(argv=None):
    root = Path(__file__).resolve().parents[2]
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    parser.set_defaults(**TETHER_SCAN_SYNC_VALUES, attach_base=True, skip_prewind=False, no_recorder_session=False)
    parser.add_argument('--map', default=str(Path.home() / 'test_data/mapping' / MAP))
    parser.add_argument('--frames', default=str(root / 'src/localization/car_bridge/config/map_frame_indoor_fly.yaml'))
    parser.add_argument('--reloc-config', default=str(root / 'src/localization/drone_relocalization/config/indoor.yaml'))
    parser.add_argument('--out', default='')
    parser.add_argument('--scan-save-frames', choices=SCAN_SAVE_FRAMES_VALUES, default='off')
    parser.add_argument('--dry-run', action='store_true', help='仅离线核对路线与标定，不连接 ROS')
    parser.add_argument('--car-only', action='store_true', help='实车空载验证 P1 → P2，须移开飞机和系留线')
    parser.add_argument('--pnc-mode', choices=('lower', 'laser'), help='核对已准备的载机模式，不切换控制器')
    args = parser.parse_args(argv)
    if args.car_only and args.pnc_mode:
        parser.error('空车仅使用已准备的 car_lower 或 car 模式')
    if args.dry_run:
        # Only the offline path needs source imports. Keep catkin-generated
        # car_motion.msg and car_motion.srv visible in a live process.
        sys.path[:0] = [str(root / 'src/navigation/car_motion/src'), str(root / 'src/localization/car_bridge/src')]
    from car_motion import scan_track as route
    from car_bridge.calib import load, signature

    try:
        if Path(args.map).expanduser().resolve().name != MAP:
            raise ValueError('系留 test7 需要地图 ' + MAP)
        if signature(load(args.frames)) != route.TRACK['calibration_sha256']:
            raise ValueError('车机标定与固定双车位不匹配')
        observed = load_route()
        if observed['map_sha256'] != route.TRACK['drone_map_sha256']:
            raise ValueError('观察点地图指纹与扫码路线不符')
        points = load_tether_four_point_route(args.low_z)
        if not (args.dry_run or args.car_only):
            verify_map(Path(args.map).expanduser(), observed)
    except (KeyError, ValueError, OSError) as exc:
        parser.error(str(exc))

    if args.dry_run:
        print(TETHER_SCAN_SYNC, 'DRY RUN', route.TRACK_ID, 'M65', route.MAP_ID)
        for label, (x, y, yaw) in zip(('P1', 'P2'), (route.START, route.END)):
            print('%s  (%.4f, %.4f) m  %.2f°' % (label, x, y, math.degrees(yaw)))
        print('车中心距货架前沿名义 1.00 m，直行 %.3f m，%d 点，速度字段 0.15 m/s、0.40 rad/s'
              % (route.LENGTH, len(route.POINTS)))
        print('原厂归位 P1，OrangePNC 单段转场至 P2，不自动补位。地面单独准备，遇障清除且停稳后可自动续跑。两站有效报到且停稳后仅记录精度。')
        if args.car_only:
            print('空车模式 car_lower 或 car · 空车归位 P1 → 停稳 → 直行 P2 → 停车复核')
        else:
            print('载机模式', args.pnc_mode or '按已准备的 lower 或监护纯激光 laser 核对', '· 归位前须扫码就绪，之后断流只记录，录包可选')
            print('tether_scan_base · 同向上锁随车归位 P1 → POSCTL 人工解锁 → 3 s 后起飞 0.70 m → 悬停 3 s')
            print(' → '.join('%s Z=%.2f' % (name, xyz[2]) for name, xyz in points[:2]))
            print('回车顶上方 → Z=%.2f m 航向 %.1f° 朝货架同步移至 P2 → 停稳' % (UPPER_Z, SHELF_YAW_DEG))
            print(' → '.join('%s Z=%.2f' % (name, xyz[2]) for name, xyz in points[2:]))
            print('观察 3 s/点，整趟去重，普通漏码补扫一次，存图=' + args.scan_save_frames)
            print('回 P2 车顶恢复相对航向 → %.2f m/s 慢降 · %s' % (args.land_vel, roof_landing_description()))
        return 0

    import rospy
    from mission_sdk import MissionAbort, say
    from mission_sdk.entry import run_example
    from mission_sdk.tether_scan_sync import TetherScanSyncMission, run_car_only

    try:
        if args.car_only:
            return run_car_only(args)
        return run_example(args, TETHER_SCAN_SYNC, TetherScanSyncMission, prepared_motion=True,
                           prepare_mission=TetherScanSyncMission.activate_scanner,
                           low_z=args.low_z, hold_s=args.hold, save_frames=args.scan_save_frames, pnc_mode=args.pnc_mode)
    except (ImportError, KeyError, MissionAbort, OSError, RuntimeError, ValueError, rospy.ROSException) as error:
        say(f'{TETHER_SCAN_SYNC} 地面终止：{error}')
        return 1


if __name__ == '__main__':
    raise SystemExit(main())
