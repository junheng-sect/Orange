"""点 1 空车直行验证。仅使用车桥和独立录包器，不启动任何飞行或绞盘节点。"""
import argparse
from contextlib import contextmanager
from pathlib import Path
import math
import signal
import subprocess
import time
import uuid

from map_manager.four_stations import FOUR_TASKS, load_four
from map_manager.roof import check_pose, load_roof, require_clear, segment
from map_manager.site import load_site
from orange_gates import LIMITS
from tools.uav.missions.four_route import StationCar, arrive_s29, check_ground_route
from tools.uav.missions.roof_route import config, confirmed_endpoint, require_stationary
from tools.uav.skills import drive_leg
from tools.uav.trip_progress import standalone_lease
from ugv_bridge.ros_client import UGVRosClient

TOPICS = ('status', 'pose', 'odom', 'state', 'roof_state', 'roof_path', 'stop', 'goal', 'path', 'loc_score')


class EmptyCar(UGVRosClient):
    recorder_node = '/mn_empty_record'


class EmptyFour(StationCar):
    recorder_node = EmptyCar.recorder_node


@contextmanager
def recorder(folder):
    bag = folder/'mn_empty.bag'
    with (folder/'recorder.log').open('w') as log:
        proc = subprocess.Popen(['rosrun','rosbag','record','__name:='+EmptyCar.recorder_node[1:],
                                 '-O',str(bag), *('/ugv/'+name for name in TOPICS)],
                                stdin=subprocess.DEVNULL, stdout=log, stderr=subprocess.STDOUT,
                                start_new_session=True)
        try:
            yield proc
        finally:
            if proc.poll() is None:
                proc.send_signal(signal.SIGINT)
            proc.wait(timeout=LIMITS['readiness']['connect_s'])
            print('录包已保存' if bag.is_file() else '未确认封包，请检查 recorder.log',bag)


def path_for(car):
    points = segment(require_stationary(car),car.route['length_m'])
    require_clear(car.route,points,car.pnc)
    return points


def run(car, guard, confirm=input):
    start, goal = path_for(car)
    print(f'地图 2，车位 ({start[0]:.3f}, {start[1]:.3f}) m，车头 {math.degrees(start[2]):.1f}°')
    print(f'沿车头前进 {car.route["length_m"]:.2f} m，预计终点 ({goal[0]:.3f}, {goal[1]:.3f}) m，不返回。')
    if confirm('确认空车、系留线已脱开、道路净空且急停有人监护，输入 YES 发车，其他输入取消：').strip() != 'YES':
        print('取消，未发车')
        return
    since = time.monotonic()
    while time.monotonic()-since < LIMITS['ugv']['stopped_s']:
        guard()
        require_stationary(car)
        time.sleep(1/15)
    points = path_for(car)
    check_pose(points[0], start, car.pnc, '确认后车位')
    guard()
    last = None
    def receipt():
        nonlocal last
        state = car.check_ride()
        if state and state != last:
            print('车端回执',state,flush=True)
            last = state
    print('发车。Ctrl+C 请求停车，遇障取消，不自动续走。',flush=True)
    drive_leg(car,points,check_cancel=guard,check_ride=receipt,keep_following=lambda: None,pause_s=0.)
    actual = confirmed_endpoint(car,points[-1])
    print(f'已到站并停稳，车图定位位移 {math.dist(actual[:2],points[0][:2]):.3f} m，'
          f'终点误差 {math.dist(actual[:2],points[-1][:2]):.3f} m')


def run_four(car, guard, confirm=input):
    start = require_stationary(car)
    check_ground_route(car.route, start, car.pnc)
    distance = math.dist(start[:2], car.route['points'][1][:2])
    print(f'实测起点 ({start[0]:.3f}, {start[1]:.3f}) m，车头 {math.degrees(start[2]):.1f}°。'
          f'原地转向后驶向 S29（约 {distance:.2f} m），转正后依次停靠 S28、S27、S26。不会自动返回。')
    if confirm('确认已移走无人机并脱开系留，转向和通道净空，有人监护急停，输入 YES 发车 > ').strip() != 'YES':
        print('已取消，未发车')
        return

    def report(_, message, **fields):
        print(message, fields, flush=True)

    since = time.monotonic()
    while time.monotonic()-since < LIMITS['ugv']['stopped_s']:
        guard()
        check_pose(require_stationary(car), start, car.pnc, '确认后车位')
        time.sleep(1/15)
    car.before_dispatch = guard
    current = arrive_s29(car, guard, report)
    for label, goal in zip(car.route['labels'][2:], car.route['points'][2:]):
        drive_leg(car, [current, goal], check_cancel=guard, check_ride=car.check_ride,
                  keep_following=lambda: None, pause_s=0.)
        current = confirmed_endpoint(car, goal)
        report('ARRIVED', label+' 已停稳', roof_token=car.roof_token, actual=current, goal=goal)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--run',action='store_true',help='占用空闲车桥，确认后执行选定的空车路线')
    parser.add_argument('--four',action='store_true',help='从实测车位归位 S29 并测试四站，默认仅离线检查')
    args = parser.parse_args()
    site = load_site('mn_four' if args.four else 'mn_follow')
    _, track, _ = (load_four if args.four else load_roof)(site)
    pnc = config('tools/ugv/pnc.yaml')
    if args.four:
        check_ground_route(track, track['points'][0], pnc)
        print(f"离线参考：点 1 → S29 约 {track['approach_m']:.2f} m，再依次停靠 S28、S27、S26")
    else:
        require_clear(track,track['points'],pnc)
    if not args.run:
        print(f'空车路线离线检查通过，{track["length_m"]:.2f} m，未启动设备。')
        return
    import rospy, rosnode
    from tools.uav.missions import base_session as base
    def interrupt(*_):
        raise KeyboardInterrupt
    with standalone_lease():
        signal.signal(signal.SIGHUP, interrupt)
        signal.signal(signal.SIGTERM, interrupt)
        rospy.init_node('mn_empty',disable_signals=True)
        busy = set(rosnode.get_node_names()) & {'/warehouse_base','/winch','/uav','/mission_mn_follow',
                                               '/mission_test7',*('/mission_'+key[4:] for key in FOUR_TASKS),
                                               '/rc_bag_recorder',EmptyCar.recorder_node}
        if busy:
            raise RuntimeError('请先结束底座或其他任务：'+', '.join(sorted(busy)))
        base.site = site
        folder = Path.home()/'test_data/nav_test'/(time.strftime('%Y%m%d_%H%M%S_')+('mn_four_empty_' if args.four else 'mn_empty_')+uuid.uuid4().hex[:8])
        folder.mkdir(parents=True)
        print('空车实验目录',folder,flush=True)
        try:
            if not base.check_ugv():
                base.start_ugv()
                base.check_ugv(require_alive=True)
            client = EmptyFour if args.four else EmptyCar
            with recorder(folder) as proc, client(track,pnc) as car:
                def guard():
                    if rospy.is_shutdown() or proc.poll() is not None:
                        raise RuntimeError('ROS 或空车录包器已退出')
                (run_four if args.four else run)(car,guard)
        finally:
            if base.own_ugv:
                base.manage_ugv('stop')


if __name__ == '__main__':
    try:
        main()
    except (KeyboardInterrupt,EOFError,RuntimeError,TimeoutError,ValueError) as exc:
        raise SystemExit(f'本次测试中止，请现场确认停车。{exc}')
