#!/usr/bin/env python3
"""静止 M65 车顶四点系留到点扫码，等高返航并对准慢降。"""
import argparse
from pathlib import Path


from nav_indoor3 import load_route, verify_map
from nav_tether_test3 import (DELAY_S, HOVER_S, ROOF_SETTLE_S, ROOF_XY_TOL, ROUTE_MIN_ABOVE_ROOF, SHELF_YAW_DEG,
                              TetherFourPointMission, load_tether_four_point_route)
from vertical_profile import roof_landing_description
from vertical_profile import (MAP, MAX_MAP_Z, SCAN_PARAMETERS, SCAN_SAVE_FRAMES_VALUES,
                              TETHER_SCAN, arguments, validate_scan_save_frames, validate_web)


class TetherScanMission(TetherFourPointMission):
    task_name = TETHER_SCAN
    task_label = '系流test4'

    def __init__(self, *, save_frames='off', scanner=None, **kwargs):
        from mission_sdk import ShelfScannerSkill

        super().__init__(**kwargs)
        self.save_frames = validate_scan_save_frames(save_frames)
        self.scanner = scanner if scanner is not None else ShelfScannerSkill(
            self.drone, clock=self._clock, say_fn=self._say,
        )
        self.ctx.add_abort_hook(self.scanner.cancel_active_decode)
        self.ctx.add_cleanup_hook(self.scanner.close)

    def activate_scanner(self, setup):
        setup.callback(self.scanner.close)
        self.scanner.activate_session(self.out_dir, self.save_frames)

    def _create_records(self):
        super()._create_records()
        self.journal.record.update(self.scanner.record_setup(SHELF_YAW_DEG, MAX_MAP_Z))
        self.journal.record.update(
            fixed_route=dict(yaw_deg=SHELF_YAW_DEG, map_id=self.drone.cfg['map_id'],
                             points=[dict(name=name, xyz=list(xyz)) for name, xyz in self.route]),
            map_sha256=load_route()['map_sha256'],
        )
        self.journal.flight.update(goal_record=Path(self.journal.record_path).name,
                                   scan_save_frames=self.save_frames, barcode_session_dir=self.scanner.session_dir)
        self.journal.save()

    def _preflight(self):
        result = super()._preflight()
        self.scanner.verify_ground_ready(self.ctx.guard, self.out_dir)
        return result

    def _guard(self):
        super()._guard()
        self._check_scan_stream()

    def _check_scan_stream(self):
        from mission_sdk import MissionAbort

        problem = self.scanner.preflight_stream_problem(self.drone.s.phase)
        if problem:
            raise MissionAbort(problem)

    def fly_route_waypoints(self):
        for index, (name, xyz) in enumerate(self.route):
            if index:
                self.drone.reprepare(guard=self.ctx.guard)
            self.drone.fly_to_map(xyz, SHELF_YAW_DEG, name=name, guard=self.ctx.guard,
                                  hold_s=0., max_map_z=MAX_MAP_Z)
            last = index == len(self.route) - 1
            finish = xyz if last else self.route[index + 1][1]
            moved = self.scanner.scan_waypoint(
                index, name, xyz, finish, hold_s=self.params['hold'],
                min_map_z=self.home_map[2] + ROUTE_MIN_ABOVE_ROOF, max_map_z=MAX_MAP_Z,
                ctx=self.ctx, journal=self.journal,
            )
            if last and moved:
                self.drone.reprepare(guard=self.ctx.guard)
                self.drone.fly_to_map(xyz, SHELF_YAW_DEG, name='返回右下观察点', guard=self.ctx.guard,
                                      max_map_z=MAX_MAP_Z)


def main(argv=None):
    root = Path(__file__).resolve().parents[2]
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    arguments(parser, SCAN_PARAMETERS)
    parser.add_argument('--scan-save-frames', choices=SCAN_SAVE_FRAMES_VALUES, default='off')
    parser.add_argument('--attach-base', action='store_true', default=True, help='附着 tether_scan_base（默认）')
    parser.add_argument('--map', default=str(Path.home() / 'test_data/mapping' / MAP))
    parser.add_argument('--frames', default=str(root / 'src/localization/car_bridge/config/map_frame_indoor_fly.yaml'))
    parser.add_argument('--reloc-config', default=str(root / 'src/localization/drone_relocalization/config/indoor.yaml'))
    parser.add_argument('--out', default='')
    parser.add_argument('--skip-prewind', action='store_true')
    parser.add_argument('--no-recorder-session', action='store_true')
    parser.add_argument('--dry-run', action='store_true')
    args = parser.parse_args(argv)
    try:
        validate_web(TETHER_SCAN, {key: getattr(args, key) for key in SCAN_PARAMETERS})
        route = load_tether_four_point_route(args.low_z)
        if Path(args.map).expanduser().resolve().name != MAP:
            raise ValueError('四点扫码需要地图 ' + MAP)
    except ValueError as error:
        parser.error(str(error))

    if args.dry_run:
        print('系流test4 DRY RUN · tether_scan_base · 车顶起飞 %.2f m · 观察 %.1f s/点 · 存图=%s · 慢降 %.2f m/s'
              % (args.height, args.hold, args.scan_save_frames, args.land_vel))
        print(' → '.join('%s %.3f m' % (name, xyz[2]) for name, xyz in route)
              + ' → 车顶等高返航 %.3f m · %s' % (args.low_z, roof_landing_description()))
        return 0

    import rospy
    from mission_sdk import MissionAbort, say
    from mission_sdk.entry import run_example

    args.hover, args.delay = HOVER_S, DELAY_S
    try:
        verify_map(Path(args.map).expanduser(), load_route())
        return run_example(args, TETHER_SCAN, TetherScanMission, prepare_mission=TetherScanMission.activate_scanner,
                           low_z=args.low_z, hold_s=args.hold, save_frames=args.scan_save_frames)
    except (ImportError, KeyError, MissionAbort, OSError, RuntimeError, ValueError, rospy.ROSException) as error:
        say(TETHER_SCAN + ' 地面终止：' + str(error))
        return 1


if __name__ == '__main__':
    raise SystemExit(main())
