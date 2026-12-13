"""Board-side CLI support for prewind, the common car connection and single-car acceptance."""
import argparse
import json
import os
import signal
import sys
import time
from pathlib import Path

SCRIPTS = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(SCRIPTS))
from tether_car_session import resolve_car_endpoint
from tether_fixed_console import (ROOT, WEB_DIR, WinchClient, prewind, prewind_guard,
                                  probe_fixed_winch, resolve_winch_config, startup_lock)
from vertical_profile import LIMITS, FOLLOW_PARAMETERS, MAP, TETHER_FOLLOW, arguments, validate_web


def open_trip(frames):
    from car_bridge import calib
    from tether_m65 import CarTrip
    site = calib.load(frames)
    if site['drone_map'] != MAP or site['map_car'] is None:
        raise ValueError('车机地图标定不匹配')
    return CarTrip('ws://' + resolve_car_endpoint(), site['car_map_id']), site


def wait_parked(trip, distance=FOLLOW_PARAMETERS['distance']['default']):
    from tether_m65 import TripError
    deadline = time.monotonic()+10.
    while True:
        try:
            return trip.capture(distance)
        except TripError:
            if trip.link_error or trip.error or time.monotonic() >= deadline:
                raise
            time.sleep(.05)


def interrupt_task(*unused):
    raise KeyboardInterrupt


def car_only(frames, out, distance, car_bag=False):
    bag_recorder = None
    bag_state = None
    ts_ns = time.time_ns()
    if car_bag:
        from car_bag_recorder import CarBagRecorder
        out.mkdir(parents=True, exist_ok=True)
        bag_name = 'car_m65_%gm_%d.bag' % (distance, ts_ns)
        bag_state = out / ('.car_bag_%d.state.json' % ts_ns)
        bag_recorder = CarBagRecorder(resolve_car_endpoint(), bag_name=bag_name)
        try:
            st = bag_recorder.start(bag_state, out_dir=out)
            print('小车录包已启动（M65 %s，pid %d）' % (st['car_host'], st['pid']), flush=True)
        except Exception as exc:
            print('[WARN] 小车录包未启动（继续单车验收）：%s' % exc, flush=True)
            bag_recorder = None
            bag_state.unlink(missing_ok=True)
    trip, _ = open_trip(frames)
    try:
        wait_parked(trip, distance)
        trip.navigate(lambda: None)
        print('单车停稳，峰速 %.3f m/s，起步到停稳 %.2f s，停车误差 %.3f m' %
              tuple(trip.report[k] for k in ('peak_mps', 'motion_to_rest_s', 'stop_error_m')))
    except BaseException as exc:
        trip.report['error'] = str(exc)
        if trip.start is not None:
            trip.report['stop'] = trip.stop_and_verify()
            print(trip.report['stop'], flush=True)
        raise
    finally:
        trip.close()
        if bag_recorder is not None and bag_state is not None and bag_state.is_file():
            try:
                meta = bag_recorder.stop(bag_state, out_dir=out)
                trip.report['car_bag'] = meta
                print('小车录包已回传：%s（%.2f MB）' % (meta['local_bag'], meta['size_bytes'] / (1024 * 1024)), flush=True)
            except Exception as exc:
                trip.report['car_bag_error'] = str(exc)
                print('[WARN] 小车录包收尾失败：%s' % exc, flush=True)
        out.mkdir(parents=True, exist_ok=True)
        record = out / ('m65_%gm_%d.json' % (distance, ts_ns))
        record.write_text(json.dumps(trip.report, ensure_ascii=False, indent=1, allow_nan=False))
        print('单车记录', record)


def start_fusion(frames, args):
    import yaml
    from tether_winch_control.car_controller import CarConfig
    settings = yaml.safe_load((ROOT / 'src/drivers/tether_winch_control/config/winch_car.yaml').read_text())
    cfg = CarConfig(**settings['controller'])
    if settings['transport'] != 'tcp' or cfg.fallback_duty != 0:
        raise ValueError('移动锚点要求 TCP 绞盘和 DUTY=0 回落')
    host, port = resolve_winch_config(None, None, WEB_DIR, legacy_defaults=False)
    if not host:
        raise ValueError('缺少移动锚点绞盘地址')
    with startup_lock('/tmp/mid360s_fusion.lock') as lock:
        timeout = LIMITS['winch']['tcp_timeout_s']
        probe_fixed_winch(host, port or 8080, timeout)
        car, _ = open_trip(frames)
        try:
            wait_parked(car)
            with prewind_guard() as check_fcu:
                def check():
                    check_fcu()
                    car.check()
                prewind(WinchClient(host, port or 8080, timeout), 220, check)
        finally:
            car.close()
        os.dup2(lock.fileno(), 200, inheritable=True)
        env = dict(os.environ, ORANGE_FUSION_INHERITED_LOCK='1', WINCH_HOST=host, WINCH_PORT=str(port or 8080))
        fusion = str(SCRIPTS / 'fusion.sh')
        os.execve(fusion, [fusion, '--winch-car', *args], env)


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    sub = parser.add_subparsers(dest='mode', required=True)
    check = sub.add_parser('values')
    arguments(check, FOLLOW_PARAMETERS)
    sub.add_parser('endpoint')
    car = sub.add_parser('car')
    car.add_argument('frames', type=Path)
    car.add_argument('out', type=Path)
    car.add_argument('--car-bag', action='store_true')
    arguments(car, {'distance': FOLLOW_PARAMETERS['distance']})
    try:
        if sys.argv[1:2] == ['fusion']:
            start_fusion(sys.argv[2], sys.argv[3:])
        else:
            a = parser.parse_args()
            if a.mode == 'values':
                values = validate_web(TETHER_FOLLOW, {key: getattr(a, key) for key in FOLLOW_PARAMETERS})
                print(values['height'], values['distance'], values['land_vel'])
            elif a.mode == 'endpoint':
                print(resolve_car_endpoint())
            else:
                signal.signal(signal.SIGTERM, interrupt_task)
                signal.signal(signal.SIGHUP, interrupt_task)
                with startup_lock('/tmp/mid360s-nav-test-%d.lock' % os.getuid()):
                    car_only(a.frames, a.out, a.distance, car_bag=a.car_bag)
    except Exception as exc:
        print('[FAIL] 系流test2 中止：' + str(exc), file=sys.stderr)
        sys.exit(1)
