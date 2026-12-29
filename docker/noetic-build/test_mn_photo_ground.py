#!/usr/bin/env python3
"""板端地面检查。默认只验签和检查点列，--camera 才开启真实相机。

在仓库根目录先 source devel/setup.bash 和 scripts/ros_net.sh，然后运行
python3 -Bu docker/noetic-build/test_mn_photo_ground.py --camera

单独 Master 内运行关闭输出的控制器、EGO、真实相机和预览录包。
飞控、里程计、点云均由 Loopback 模拟，只在合成空间悬停，不启动实车和真机控制。
"""
import argparse
from contextlib import ExitStack
import json
import multiprocessing
import os
from pathlib import Path
import signal
import socket
import statistics
import subprocess
import sys
import tempfile
import time

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT/p) for p in ('', 'tools/uav', 'src/navigation/orange_gates/src',
                                       'src/localization/map_manager/src')]
from orange_gates import LIMITS
from tools.uav.photo_trigger import PhotoTrigger
from tools.warehouse_monitor.photo_stream import HEIGHT, WIDTH, PhotoStream

PERIOD = 4.3  # 压测节拍，单位秒。悬停窗口从签名任务逐点读取。
PREVIEW = '/uav/setpoint_preview'
INFO = '/ov13855_full/camera_info'


def require(ok, reason):
    if not ok:
        raise RuntimeError(reason)


def schedule():
    from tools.orange_task.aisle import read_release
    task = read_release('D05S2C3T')
    points = [dict(name=t['id'], seconds=t['hover_s'], target=t['xyz'], yaw_deg=t['yaw_deg'])
              for station in task['stations'] for t in station['targets']]
    require(task['version'] == '1.2.9' and len({p['name'] for p in points}) == 56 and
            [p['seconds'] for p in points] == [1., .5, .5, .5, .5, .5, 1.] * 8,
            '需要 D05S2C3T 1.2.9 签名任务和完整 56 点时序')
    return points


def watch_board(heartbeat, stopping):
    # 此进程始终只读常驻 Master 的遥测。主进程随后独立切换至环回 Master。
    import rospy

    rospy.init_node('photo_ground_guard', disable_signals=True, disable_rosout=True)
    try:
        monitor(heartbeat, stopping)
    finally:
        rospy.signal_shutdown('地面验证结束，注销只读监护节点')


def monitor(heartbeat, stopping):
    import rosnode
    import rospy
    from tools.uav.missions.base_inputs import Inputs
    from ugv_bridge.msg import UGVStatus

    inputs = Inputs(None)
    inputs.ttl['/ugv/status'] = LIMITS['bridge']['stale_s']
    inputs.subs.append(rospy.Subscriber('/ugv/status', UGVStatus, inputs.save, '/ugv/status', queue_size=1))
    until = time.monotonic() + LIMITS['readiness']['connect_s']
    while not stopping.is_set() and not rospy.is_shutdown():
        busy = set(rosnode.get_node_names()) - {'/rosout', '/mavros', '/ugv_bridge', rospy.get_name()}
        require(not busy, f'常驻 Master 存在其他节点 {sorted(busy)}')
        if not heartbeat.value and time.monotonic() < until and not all(
                k in inputs.latest for k in ('/mavros/state', '/mavros/extended_state', '/ugv/status')):
            time.sleep(.1)
            continue
        if not inputs.grounded(0.):
            stamp, fcu = inputs.latest['/mavros/state']
            ext_stamp, ext = inputs.latest['/mavros/extended_state']
            now = time.monotonic()
            raise RuntimeError(
                f'真实飞控地面监护中断，连接 {fcu.connected}，解锁 {fcu.armed}，着地状态 {ext.landed_state}，'
                f'心跳帧龄 {now-stamp:.3f}/{inputs.ttl["/mavros/state"]:g} s，'
                f'着地帧龄 {now-ext_stamp:.3f}/{inputs.ttl["/mavros/extended_state"]:g} s')
        bridge = inputs.get('/ugv/status')
        require(bridge.ws_connected and not bridge.ugv_alive, '车桥断开或车端运动节点仍在运行')
        heartbeat.value = time.monotonic()
        time.sleep(.2)


def stop(proc):
    if proc and proc.poll() is None:
        proc.send_signal(signal.SIGINT)
        try:
            proc.wait(timeout=20)
        except subprocess.TimeoutExpired:
            proc.kill()
            proc.wait(timeout=5)


def isolated():
    import rosgraph
    pub, _, services = rosgraph.Master('/photo_ground_check').getSystemState()
    require({'/uav', '/uav_ego'} <= {node for _, nodes in pub for node in nodes}, '预览或 EGO 未运行')
    for name, nodes in pub:
        if name.startswith('/mavros/'):
            require(name in ('/mavros/state', '/mavros/extended_state', '/mavros/local_position/odom')
                    and nodes == ['/uav_loopback'], f'非模拟飞控话题 {name} {nodes}')
        require(not name.startswith(('/ugv/', '/winch/', '/cmd_vel')), f'隔离环境出现控制话题 {name}')
    require(not any(name.startswith(('/mavros/', '/ugv/', '/winch/')) for name, _ in services),
            '隔离环境出现实机服务')


def system_cpu():
    # 全机 CPU，前八个字段已包含 guest 时间，不能重复计入。
    ticks = [int(n) for n in Path('/proc/stat').read_text().splitlines()[0].split()[1:9]]
    return sum(ticks), ticks[3]+ticks[4]


def available_mib():
    return int(next(s for s in Path('/proc/meminfo').read_text().splitlines()
                    if s.startswith('MemAvailable:')).split()[1])/1024


def exercise(folder, stops, guard):
    from tools.uav.mn_pace import TIMED
    with socket.socket() as probe:
        probe.bind(('127.0.0.1', 0))
        port = probe.getsockname()[1]
    require(port != 11311, '无法与常驻 Master 隔离')
    os.environ.update(ROS_MASTER_URI=f'http://127.0.0.1:{port}', ROS_IP='127.0.0.1',
                      ROS_HOME=str(folder/'ros'), ROS_PACKAGE_PATH=str(ROOT/'tools/uav')+':'+os.environ['ROS_PACKAGE_PATH'],
                      ORANGE_MN_PACE=json.dumps(TIMED.as_dict()), OPENBLAS_NUM_THREADS='1', OMP_NUM_THREADS='1')
    for name in ('ROS_HOSTNAME', 'ROS_LOG_DIR', 'ROS_NAMESPACE', 'UAV_LEVEL_LOOPBACK'):
        os.environ.pop(name, None)
    import rosnode
    import yaml
    from test_uav import C, Loopback
    config = folder/'preview.yaml'
    config.write_text(yaml.safe_dump(TIMED.follow_config(vars(C))))
    with ExitStack() as stack:
        log = stack.enter_context((folder/'modules.log').open('ab'))
        jobs = []

        def start(*args):
            proc = subprocess.Popen(args, stdin=subprocess.DEVNULL, stdout=log, stderr=subprocess.STDOUT,
                                    start_new_session=True)
            stack.callback(stop, proc)
            jobs.append(proc)

        def check():
            guard()
            require(all(p.poll() is None for p in jobs), '隔离进程退出，检查 modules.log')

        guard()
        start('roscore', '-p', str(port))
        end = time.monotonic() + LIMITS['readiness']['startup_s']
        while True:
            check()
            require(time.monotonic() < end, '隔离 Master 启动超时')
            try:
                nodes = rosnode.get_node_names()
                if nodes:
                    require(nodes == ['/rosout'], f'独立 Master 非空闲 {nodes}')
                    break
            except rosnode.ROSNodeIOException:
                pass
            time.sleep(.1)
        photos = PhotoStream(folder, stops)
        try:
            # 现场底座已连接 rospy 话题，_connect_topic 会改变进程默认超时。
            # 隔离测试的真实状态订阅在另一个进程，需在这里复现这一副作用。
            previous = socket.getdefaulttimeout()
            try:
                socket.setdefaulttimeout(60.)
                photos.start(log)
            finally:
                socket.setdefaulttimeout(previous)
            while not photos.prepared:
                check()
                require(not photos.error and time.monotonic() < end, photos.error or '相机预热超时')
                time.sleep(.05)
            photos.ready()
            start('roslaunch', '--wait', 'tools/uav/uav.launch', 'enable_output:=false',
                  f'config:={config}', 'mn_pace:=d05s2c3t', 'uav_speed_level:=2')
            start('rosbag', 'record', '-O', str(folder/'preview.bag'), PREVIEW, INFO, '/uav/state',
                  '/uav/odom', '/fastlio/odom_world', '/mavros/local_position/odom')
            while not ((folder/'preview.bag.active').exists() and
                       {'/uav', '/uav_ego'} <= set(rosnode.get_node_names())):
                check()
                require(time.monotonic() < end, '预览或录包启动超时')
                time.sleep(.05)
            trigger = PhotoTrigger(os.dup(photos.fileno()))
            stack.callback(trigger.close)
            trigger.probe(check, min(p['seconds'] for p in stops))
            isolated()
            windows = {}

            def hover(pub, goal, state, until, trace):
                def pump(end):
                    def done():
                        check()
                        windows['peak_slots'] = max(windows['peak_slots'], photos.progress()['used'])
                        return time.monotonic() >= end
                    until(done)

                windows.update(peak_slots=0, baseline_ns=time.time_ns(), min_available_mib=available_mib())
                pump(time.monotonic()+10)
                total, idle = system_cpu()
                windows['photos_ns'] = time.time_ns()
                for i, point in enumerate(stops, 1):
                    isolated()
                    start_mono, start_ns = time.monotonic(), time.time_ns()
                    error = trigger.point(i, point['name'], start_ns, start_mono+point['seconds'])
                    event = dict(index=i, point=point['name'], target=point['target'], yaw_deg=point['yaw_deg'])
                    if error:
                        event['photo_error'] = error
                    photos.observe(dict(event, phase='POINT'))
                    pump(start_mono+point['seconds'])
                    photos.observe(dict(event, phase='POINT_DONE', hold_s=time.monotonic()-start_mono))
                    pump(start_mono+PERIOD)
                    windows['min_available_mib'] = min(windows['min_available_mib'], available_mib())
                    print(i, point['name'], photos.progress(), flush=True)
                windows['end_ns'] = time.time_ns()
                final_total, final_idle = system_cpu()
                windows['system_cpu_pct'] = 100*(1-(final_idle-idle)/(final_total-total))
                isolated()

            Loopback('test_preview').preview(hover, master_port=port)
            while photos.finish() is None:
                check()
                time.sleep(.05)
            summary = photos.finish()
            require(not summary.get('error'), summary)
            return windows
        finally:
            photos.close()
            stop(photos.driver)


def stats(values):
    return dict(n=len(values), median=statistics.median(values),
                p99=statistics.quantiles(values, n=100, method='inclusive')[98], maximum=max(values))


def verify(folder, stops, windows):
    import cv2
    import rosbag
    photos = folder/'photos'
    manifest = json.loads((photos/'manifest.json').read_text())
    report = dict(windows, summary=manifest['summary'], period_s=PERIOD, version='1.2.9',
                  workload='OV13855 主路 ROS 接口，合成里程计、点云与飞控，预览悬停和独立录包')
    delays, size = [], 0
    for i, (row, p) in enumerate(zip(manifest['points'], stops), 1):
        require((row['index'], row['point']) == (i, p['name']), row)
        if row['status'] != 'saved':
            continue
        require(row['file'] == f"{i:03d}_{p['name']}.png" and
                row['start_ns'] <= row['stamp_ns'] <= row['received_ns'] <
                row['start_ns'] + int(p['seconds']*1e9), row)
        path = photos/row['file']
        image = cv2.imread(str(path), cv2.IMREAD_UNCHANGED)
        require(image is not None and image.shape == (HEIGHT, WIDTH) and image.dtype.name == 'uint8', path)
        size += path.stat().st_size
        delays.append((row['received_ns'] - row['start_ns'])/1e6)
    report.update(rx_ms=stats(delays) if len(delays)>1 else delays, png_bytes=size)
    with rosbag.Bag(str(folder/'preview.bag')) as bag:
        samples = [m.header.stamp.to_nsec() for _, m, _ in bag.read_messages(topics=[PREVIEW])]
        require(bag.get_message_count([INFO]), '录包缺相机信息')
        states = {m.data for _, m, t in bag.read_messages(topics=['/uav/state'])
                  if windows['photos_ns'] <= t.to_nsec() < windows['end_ns']}
        require(states == {'HOVER'}, f'预览未持续悬停 {states}')
        for key, begin, end in [('baseline', 'baseline_ns', 'photos_ns'), ('capture', 'photos_ns', 'end_ns')]:
            stamps = [t for t in samples if windows[begin] <= t < windows[end]]
            gaps = [(b-a)/1e6 for a, b in zip(stamps, stamps[1:])]
            require(len(gaps)>1 and min(gaps)>0, '预览消息缺失或时间戳回退')
            report[key] = dict(hz=len(stamps)*1e9/(windows[end]-windows[begin]), gap_ms=stats(gaps))
    print(json.dumps(report, ensure_ascii=False, indent=2))
    (folder/'results.json').write_text(json.dumps(report, ensure_ascii=False, indent=2))
    require(len(delays) == len(manifest['points']) == len(list(photos.glob('*.png'))) ==
            manifest['summary']['saved'] == 56, '未完成 56/56 张，检查清单')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--camera', action='store_true', help='仅在板端地面开启相机进行 56 点检查')
    args = parser.parse_args()
    os.chdir(ROOT)
    stops = schedule()
    print('D05S2C3T 1.2.9 验签通过，40 个半秒窗口和 16 个一秒窗口')
    if not args.camera:
        return
    from trip_progress import standalone_lease
    require(os.environ.get('ROS_MASTER_URI', '').rstrip('/') == 'http://127.0.0.1:11311',
            '请先加载板端 scripts/ros_net.sh')
    with standalone_lease():
        require(Path('/dev/video11').is_char_device(), '主路设备缺失')
        user = subprocess.run(['fuser', '/dev/video11'], capture_output=True, timeout=5)
        require(user.returncode == 1 and not user.stdout and not user.stderr, '无法确认主路相机空闲')
        ctx = multiprocessing.get_context('spawn')
        heartbeat = ctx.Value('d', 0., lock=False)
        stopping = ctx.Event()
        watcher = ctx.Process(target=watch_board, args=(heartbeat, stopping), daemon=True)
        watcher.start()

        def guard():
            require(watcher.is_alive() and time.monotonic()-heartbeat.value <= LIMITS['navigation']['fcu_timeout_s'],
                    '真实设备地面监护已中断')

        try:
            end = time.monotonic()+LIMITS['readiness']['startup_s']
            while watcher.is_alive() and not heartbeat.value and time.monotonic()<end:
                time.sleep(.05)
            guard()
            base = Path.home()/'.cache/orange-validation'
            base.mkdir(parents=True, exist_ok=True)
            folder = Path(tempfile.mkdtemp(prefix='d05-photo-ground.', dir=base))
            print('预览悬停使用模拟飞控、里程计、点云，真实相机与独立录包目录', folder, flush=True)
            windows = exercise(folder, stops, guard)
            guard()
        finally:
            stopping.set()
            watcher.join(timeout=5)
            if watcher.is_alive():
                watcher.terminate()
                watcher.join(timeout=5)
    verify(folder, stops, windows)


if __name__ == '__main__':
    main()
