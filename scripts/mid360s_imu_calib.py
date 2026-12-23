"""MID-360S 台架采集。由 mid360s_imu_calib.sh 加载板端环境，保留设备原始单位。"""
import argparse
from contextlib import ExitStack, contextmanager
import fcntl
import json
import math
import os
from pathlib import Path
import shutil
import signal
import subprocess
import threading
import time

import rosbag
import rosgraph
import roslaunch
import rospy
from sensor_msgs.msg import Imu
from uav_mapping import build
from uav_mapping.lidar_config import network_addresses

from flight_profile import LIMITS
from rc_record.recording_health import Health
from rc_record.recording_quality import inspect_bag, rules_for

ROOT = Path(__file__).resolve().parents[1]
OUTPUT = Path.home() / 'test_data/imu_calib'
PREFIX = 'mid360s_imu_calib'
TOPIC = '/livox/imu'
DRIVER = ROOT / 'src/drivers/livox_ros_driver2/launch_ROS1/msg_MID360s.launch'
LOCKS = ('/tmp/orange-uav-base-%d.lock' % os.getuid(), '/tmp/mid360s_fusion.lock',
         '/tmp/mid360s_fastlio.lock', build.LOCK_FILE)
say = build.say


def acquire(stack, check):
    # 实际采集全程持锁。预检只探测已有锁，不创建目录或锁文件。
    for path in LOCKS + ((build.CLOCK_FREEZE_LOCK,) if check else ()):
        if check and not Path(path).exists():
            continue
        stream = stack.enter_context(open(path, 'r' if check else 'a'))
        try:
            fcntl.flock(stream, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            raise RuntimeError('已有任务占用 %s，请先结束原任务' % path) from None


def preflight():
    master = rosgraph.Master('/imu_calib_check')
    try:
        state = master.getSystemState()
        simulated = master.hasParam('/use_sim_time') and master.getParam('/use_sim_time')
    except Exception as exc:
        raise RuntimeError('无法读取板端常驻 ROS Master，请检查 roscore.service') from exc
    if simulated:
        raise RuntimeError('ROS Master 正在使用仿真时间')
    nodes = {node for group in state for _, owners in group for node in owners}
    conflicts = nodes.intersection([build.DRIVER_NODE, *build.NODES])
    conflicts.update(dict(state[0]).get(TOPIC, []))
    for name in build.CONFLICT_PROCS:
        status = subprocess.run(['pgrep', '-f', name], stdout=subprocess.DEVNULL).returncode
        if status == 0:
            conflicts.add(name)
        elif status != 1:
            raise RuntimeError('无法核对雷达进程占用情况')
    if conflicts:
        raise RuntimeError('已有雷达或定位进程，未接管：' + '、'.join(sorted(conflicts)))
    if not shutil.which('roslaunch') or not os.access(
            ROOT / 'devel/lib/livox_ros_driver2/livox_ros_driver2_node', os.X_OK):
        raise RuntimeError('缺少 roslaunch 或当前工作空间的 Livox 驱动程序')
    config = roslaunch.config.load_config_default([str(DRIVER)], None)
    if [(n.package, n.type, n.name) for n in config.nodes] != [
            ('livox_ros_driver2', 'livox_ros_driver2_node', build.DRIVER_NODE.lstrip('/'))]:
        raise RuntimeError('请检查 MID-360S launch，应仅启动 Livox 驱动')
    if config.params['/multi_topic'].value != 0:
        raise RuntimeError('驱动需使用单一 /livox/imu 话题，请检查 multi_topic')
    if not os.access(Path(build.CLOCK_FREEZE_LOCK).parent, os.W_OK | os.X_OK):
        raise RuntimeError('板端时钟保护目录不可用，请检查常驻服务安装')
    parent = OUTPUT
    while not parent.exists():
        parent = parent.parent
    free = shutil.disk_usage(parent).free
    if not parent.is_dir() or not os.access(parent, os.W_OK | os.X_OK) or not free:
        raise RuntimeError('录包目录不可写或磁盘已满：%s' % parent)
    say('录包目录 %s，可用空间 %.2f GiB' % (OUTPUT, free / 2**30))
    host, sensor = network_addresses(ROOT)
    if 'inet %s/' % host not in subprocess.check_output(['ip', '-4', 'addr'], text=True):
        raise RuntimeError('板端未配置雷达网口地址，请核对私有配置和网线')
    if subprocess.run(['ping', '-c', '1', '-W', '2', sensor], stdout=subprocess.DEVNULL).returncode:
        raise RuntimeError('雷达未响应，请确认供电和网线')
    say('预检通过，驱动、网络、ROS Master 和任务占用检查正常')


@contextmanager
def driver(folder):
    # 沿用建图的时钟锁、子进程标记和孤儿回收。roslaunch 只连接常驻 master。
    clock = build.clock_freeze()
    if clock is None:
        raise RuntimeError('无法获得时钟保护，未启动驱动')
    try:
        with (folder / 'driver.log').open('w') as log:
            proc = subprocess.Popen(['roslaunch', '--wait', str(DRIVER)],
                                    env=build.tagged_env(), pass_fds=(clock.fileno(),),
                                    stdin=subprocess.DEVNULL, start_new_session=True,
                                    stdout=log, stderr=subprocess.STDOUT)
            try:
                yield proc
            finally:
                build.stop_proc(proc, '本次 MID-360S 驱动', build.STOP_TIMEOUT)
    finally:
        build.clock_release(clock)
        if build.tagged_pids() or not build.chrony_active():
            raise RuntimeError('未确认驱动退出或 chrony 恢复，请检查本次进程及对时服务')


class Capture:
    """在同一把锁内写入、计数和关包，避免最后一个回调与 Ctrl+C 竞争。"""
    def __init__(self, folder):
        self.path = folder / (PREFIX + '.bag')
        self.active = self.path.with_suffix('.bag.active')
        self.lock = threading.Lock()
        self.health = Health([TOPIC])
        self.bag = None
        self.closed = False
        self.error = ''
        self.count = 0
        self.first = self.norm = self.last_ns = None
        self.duplicates = 0
        self.max_gap_ns = 0
        self.ready = False

    def receive(self, msg):
        now, stamp = time.monotonic(), rospy.Time.now()
        with self.lock:
            if self.closed or self.error:
                return
            try:
                if msg._connection_header.get('callerid') != build.DRIVER_NODE:
                    raise ValueError('检测到非本次雷达节点发布 IMU')
                a, w = msg.linear_acceleration, msg.angular_velocity
                if not all(math.isfinite(x) for x in (a.x, a.y, a.z, w.x, w.y, w.z)):
                    raise ValueError('IMU 加速度或角速度非有限')
                ns = msg.header.stamp.to_nsec()
                if not ns or (self.last_ns is not None and ns < self.last_ns):
                    raise ValueError('IMU 消息时间戳为零或倒退')
                if self.last_ns is not None:
                    self.duplicates += int(ns == self.last_ns)
                    self.max_gap_ns = max(self.max_gap_ns, ns - self.last_ns)
                if self.bag is None:
                    self.bag = rosbag.Bag(str(self.active), 'w')
                    self.first = now
                self.bag.write(TOPIC, msg, t=stamp)
                self.count += 1
                self.last_ns = ns
                self.norm = math.hypot(a.x, a.y, a.z)
                self.health.receive(TOPIC, msg, now)
            except Exception as exc:
                self.error = '采集失败：%s' % exc

    def watch(self, proc, stop, sub):
        start = time.monotonic()
        next_display = start
        last_warn = None
        while not stop:
            if proc.poll() is not None:
                raise RuntimeError('雷达驱动提前退出，请查看 driver.log')
            if rospy.is_shutdown():
                raise RuntimeError('ROS 节点异常关闭')
            now = time.monotonic()
            with self.lock:
                if self.error:
                    raise RuntimeError(self.error)
                if not self.count:
                    if now - start >= LIMITS['readiness']['startup_s']:
                        raise RuntimeError('等待 /livox/imu 首帧超时，请检查雷达配置')
                elif now >= next_display:
                    snapshot = self.health.snapshot('', PREFIX, {TOPIC: sub.get_num_connections()}, now)
                    row = next(r for r in snapshot['topics'] if r['topic'] == TOPIC)
                    if row['state'] == 'bad':
                        raise RuntimeError('IMU 断流：' + row['detail'])
                    hz = row['hz']
                    if row['state'] == 'warn' and (
                            last_warn is None or now - last_warn >= LIMITS['warnings']['print_interval_s']):
                        say('[WARN] IMU %.1f Hz，低于诊断值 %.1f Hz，继续录制' % (hz, row['expected_hz']))
                        last_warn = now
                    if hz is not None and row['state'] in ('ok', 'warn') and not self.ready:
                        self.bag.flush()
                        say('已开始录包，请按任务单摆放。换姿不停录，结束按一次 Ctrl+C。')
                        self.ready = True
                    if hz is None:
                        say('等待连续 IMU 数据，已写入 %d 帧' % self.count)
                    else:
                        elapsed = int(now - self.first)
                        say('录制 %02d:%02d  |  %.1f Hz  |  |a| %.4f g  |  已写入 %d 帧' %
                            (elapsed // 60, elapsed % 60, hz, self.norm, self.count))
                    next_display = now + 1
            time.sleep(0.1)

    def close(self):
        with self.lock:
            self.closed = True
            if self.bag is not None:
                self.bag.close()
                self.active.rename(self.path)

    def audit(self, reason):
        if not self.ready and not reason:
            reason = '尚未确认连续录制就已结束，请重新采集'
        if self.path.exists():
            result = inspect_bag(self.path, PREFIX, counts={TOPIC: self.count},
                                 rules={TOPIC: rules_for(PREFIX)[TOPIC]})
            if result['topic_count'] != 1:
                reason = reason or '封包中话题数量异常'
        else:
            result = dict(state='bad', detail='无已封口的 bag')
        result.update(stop_reason=reason, written=self.count, header_duplicates=self.duplicates,
                      header_max_gap_s=self.max_gap_ns / 1e9 if self.count > 1 else None)
        if self.duplicates and result['state'] == 'ok':
            result.update(state='warn', detail='存在 IMU 消息时间戳重复')
        if reason:
            result['state'] = 'bad'
        report = self.path.parent / 'recording_quality.json'
        report.write_text(json.dumps(result, ensure_ascii=False, indent=2) + '\n', encoding='utf-8')
        if self.path.exists():
            say('保存路径：%s' % self.path)
        elif self.active.exists():
            say('未完成封包，保留待恢复文件：%s' % self.active)
        say('封包检查：%s，详见 %s' % (result['detail'], report))
        if result['state'] == 'bad':
            raise RuntimeError(reason or result['detail'])
        if result['state'] == 'warn':
            say('[WARN] 请复核采集质量：%s，IMU 重复时间戳 %d 次' %
                (result['topics'][0]['detail'], self.duplicates))
        say('采集已关闭，标定结果待离线解算。')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--check', action='store_true', help='只读预检，不启动驱动，不录包')
    args = parser.parse_args()
    interrupted = []

    def request_stop(sig, _frame):
        if not interrupted:
            interrupted.append(sig)

    for sig in (signal.SIGINT, signal.SIGHUP, signal.SIGTERM):
        signal.signal(sig, request_stop)
    with ExitStack() as stack:
        acquire(stack, args.check)
        preflight()
        if args.check or interrupted:
            return
        rospy.init_node('mid360s_imu_calib', anonymous=True, disable_signals=True)
        if interrupted:
            return
        folder = OUTPUT / time.strftime('%Y%m%d_%H%M%S')
        folder.mkdir(parents=True, exist_ok=False)
        say('请确认已拆桨、保持上锁、通电热机 10–15 分钟。数据目录：%s' % folder)
        capture = Capture(folder)
        reason = ''
        try:
            with driver(folder) as proc:
                sub = rospy.Subscriber(TOPIC, Imu, capture.receive, tcp_nodelay=True)
                try:
                    capture.watch(proc, interrupted, sub)
                finally:
                    say('正在封包并关闭本次驱动，请勿断电…')
                    try:
                        capture.close()
                    finally:
                        sub.unregister()
        except Exception as exc:
            reason = str(exc)
        if interrupted and interrupted[0] != signal.SIGINT:
            reason = reason or '终端断开或收到终止信号，采集可能不完整'
        capture.audit(reason or capture.error)


if __name__ == '__main__':
    try:
        main()
    except Exception as error:
        say('[ERROR] %s' % error)
        raise SystemExit(1)
