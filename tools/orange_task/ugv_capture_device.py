"""M65 06 原始建图采集。只在独立预检/录包进程中访问车端。"""
import math
import os
import shlex
import shutil
import subprocess
import time

from . import plan  # noqa: F401  初始化 Orange 本机模块路径。
from scripts.rc_record.ugv_bag_recorder import (
    DEFAULT_META_NAME, MIN_FREE_MB, UgvBagRecorder, _parse_kv,
    resolve_ugv_endpoint, write_json_atomic,
)
from orange_gates import LIMITS
from ugv_bridge.telemetry import Bridge, RAW_ODOM
import console_rpc as board

TOPICS = ('/scan', '/imu/data', RAW_ODOM, '/tf', '/tf_static')
EXPECTED = ('sensor_msgs/LaserScan', 'sensor_msgs/Imu', 'nav_msgs/Odometry')
REMOTE = '/var/tmp/m65_mapping'
BAG = 'newmap.bag'
# 沿用 06 在 M65 的 Melodic 环境检查源时间和 TF，不把原始激光推到电脑。
PROBE = r"""
from __future__ import print_function
import math, time, rospy
from sensor_msgs.msg import LaserScan, Imu
from nav_msgs.msg import Odometry
from tf2_msgs.msg import TFMessage
rospy.init_node('m65_record_check', anonymous=True, disable_signals=True)
seen = {}
ok = set()
def sample(msg, topic):
    if topic == 'lidar' and not any(msg.range_min <= x <= msg.range_max and not math.isinf(x) for x in msg.ranges):
        return
    stamp = msg.header.stamp.to_nsec()
    if stamp > seen.get(topic,0):
        if seen.get(topic,0):
            ok.add(topic)
        seen[topic] = stamp
def tf(msg):
    for t in msg.transforms:
        if t.header.frame_id.strip('/') == 'base_footprint':
            ok.add('tf/'+t.child_frame_id.strip('/'))
subs = [rospy.Subscriber(t,c,sample,callback_args=k) for t,c,k in [
    ('/scan',LaserScan,'lidar'),('/imu/data',Imu,'imu'),('/raw_odom',Odometry,'odom')]]
subs += [rospy.Subscriber(t,TFMessage,tf) for t in ('/tf','/tf_static')]
want = set(['lidar','imu','odom','tf/scan','tf/imu_link'])
until = time.time()+6
while time.time()<until and not want.issubset(ok):
    time.sleep(.1)
print('M65_INPUTS='+' '.join(sorted(want.intersection(ok))))
"""


class MappingRecorder(UgvBagRecorder):
    def __init__(self, endpoint, **kw):
        super().__init__(endpoint, topics=TOPICS, remote_base=REMOTE, bag_name=BAG, **kw)
        self.on_pull = None

    def cleanup_stale(self):
        return 0  # 每次录制使用独立目录，不触碰其他进程或既有录包。

    def _start_remote_http(self, state, token):
        if self.on_pull:
            self.on_pull()
        return super()._start_remote_http(state, token)

    def inspect(self, state):
        """只读核验原始 PID、进程出生时间、输出路径和封包状态。"""
        script = r"""
bag=%s
pf=%s
if [ -s "$bag" ] && [ ! -e "$bag.active" ]; then
    echo M65_SEALED=1
    echo M65_SIZE=$(stat -c %%s "$bag")
    echo M65_SHA=$(sha256sum "$bag" | awk '{print $1}')
elif [ -s "$pf" ]; then
    read -r pid st < "$pf"
    case "$pid" in ''|*[!0-9]*) exit 1;; esac
    s=$(cat "/proc/$pid/stat" 2>/dev/null) || { echo M65_EXITED=1; exit 0; }
    s=${s##*) }; set -- $s
    if [ "${20:-}" != "$st" ]; then echo M65_EXITED=1; exit 0; fi
    tr '\0' '\n' < "/proc/$pid/cmdline" | grep -Fxq -- "$bag" || exit 1
    size=$(stat -c %%s "$bag.active") || exit 1
    echo M65_PID=$pid
    echo M65_ST=$st
    echo M65_SIZE=$size
elif [ ! -e "$bag.active" ]; then echo M65_ABSENT=1; fi
""" % (shlex.quote(state['remote_bag']), shlex.quote(state['remote_dir']+'/rosbag.pid'))
        _, text = self.ssh.run(script, timeout=12)
        fields = _parse_kv(text)
        if fields.get('M65_SEALED') == '1':
            size = int(fields['M65_SIZE'])
            sha = fields['M65_SHA']
            if size <= 0 or len(sha) != 64:
                raise ValueError('车端封包摘要无效')
            return 'sealed', dict(size_bytes=size, sha256=sha, end_board_wall_s=time.time(),
                                  end_board_time_source='board_receipt')
        if fields.get('M65_EXITED') or fields.get('M65_ABSENT'):
            return 'missing', {}
        pid = int(fields.get('M65_PID', '0'))
        st = fields.get('M65_ST', '')
        if (pid <= 1 or not st.isdigit() or
                ('pid' in state and (pid, st) != (state['pid'], state['starttime']))):
            raise ValueError('车端原录包进程未核实')
        return 'active', dict(pid=pid, starttime=st, size_bytes=int(fields['M65_SIZE']))


def endpoints():
    try:
        hosts = subprocess.check_output(['rosparam', 'get', '/ugv_bridge/ugv_host'],
                                        stderr=subprocess.DEVNULL, text=True, timeout=5).strip()
    except (OSError, subprocess.SubprocessError):
        hosts = ''
    hosts = hosts or os.getenv('UGV_ROSBRIDGE_URLS') or resolve_ugv_endpoint()
    return [resolve_ugv_endpoint(v.strip()) for v in hosts.split(',') if v.strip()]


def probe(mapping):
    path = mapping
    while not path.exists():
        path = path.parent
    free = shutil.disk_usage(path).free
    result = dict(available=False, vehicle=False, lidar=False, imu=False, odom=False, tf=False,
                  storage=False, freeBytes=free, message='无法访问小车录包服务，请检查 M65 连接')
    for endpoint in endpoints():
        rec = MappingRecorder(endpoint)
        try:
            _, out = rec.ssh.run("command -v rosbag >/dev/null && df -Pm /var/tmp | "
                                 "awk 'NR==2{print \"M65_FREE=\" $4}'", timeout=5)
            vehicle_mb = int(_parse_kv(out)['M65_FREE'])
        except (OSError, KeyError, RuntimeError, ValueError):
            continue
        result['vehicle'] = True
        result['storage'] = min(vehicle_mb, free//(1024**2)) >= MIN_FREE_MB
        try:
            _, text = rec.ssh.run('timeout 12 python -c '+shlex.quote(PROBE)+' 2>&1', timeout=16)
            ok = set(_parse_kv(text).get('M65_INPUTS', '').split())
        except (OSError, RuntimeError, ValueError):
            ok = set()
        result.update(lidar='lidar' in ok, imu='imu' in ok, odom='odom' in ok,
                      tf={'tf/imu_link', 'tf/scan'}.issubset(ok))
        if not result['storage']:
            result['message'] = '小车或板端空间不足，各需至少 %d MiB' % MIN_FREE_MB
        elif not all(result[k] for k in ('lidar', 'odom', 'imu', 'tf')):
            result['message'] = '请核对雷达、IMU、轮速里程计和底盘外参'
        else:
            result.update(available=True, message='采集环境已就绪，开始后保持静止，等待文件持续写入')
            return result, rec
        break
    return result, None


class Distance:
    """原生里程计平面估算。失联、重置或异常数据不沿用上次有效读数。"""
    def __init__(self):
        self.first = self.last = self.stamp = None
        self.length = 0.
        self.invalid = False

    def sample(self, msg):
        if not msg or self.invalid:
            if self.last is not None:
                self.invalid = True
            return None, None
        try:
            t = msg['header']['stamp']
            stamp = t['secs']*10**9+t['nsecs']
            pose = msg['pose']['pose']['position']
            p = (float(pose['x']), float(pose['y']))
            if not all(map(math.isfinite, p)) or stamp <= 0 or (self.stamp and stamp < self.stamp):
                raise ValueError
        except (KeyError, TypeError, ValueError, OverflowError):
            self.invalid = True
            return None, None
        if self.first is None:
            self.first = p
        if self.last is not None:
            self.length += math.dist(self.last, p)
        self.last, self.stamp = p, stamp
        return self.length, math.dist(self.first, p)


def audit(path, problem=''):
    """只读最终索引。对可读但缺少话题或 TF 的原包保留下载能力。"""
    import rosbag
    with rosbag.Bag(str(path), 'r') as bag:
        entries = bag.get_type_and_topic_info().topics
        counts = [entries[t].message_count if t in entries else 0 for t in TOPICS]
        for t, typ, n in zip(TOPICS, EXPECTED, counts):
            if not n or entries[t].msg_type != typ:
                problem = problem or '原包缺少有效 '+t
        missing = {'scan', 'imu_link'}
        if sum(counts[3:]):
            for _, message, _ in bag.read_messages(topics=list(TOPICS[3:])):
                for tf in message.transforms:
                    if tf.header.frame_id.strip('/') == 'base_footprint':
                        missing.discard(tf.child_frame_id.strip('/'))
                if not missing:
                    break
        if missing:
            problem = problem or '原包缺少底盘至 '+', '.join(sorted(missing))+' 外参'
        duration = bag.get_end_time()-bag.get_start_time()
    return ('partial' if problem else 'saved',
            problem+'，保留可读原包供复核' if problem else '封包与回传校验通过，车端原包保留。未执行建图',
            dict(elapsedS=duration, lidarCount=counts[0], imuCount=counts[1], odomCount=counts[2]))


def _recover(out, path):
    state = board.read(path)
    rec = MappingRecorder(state['endpoint'])
    if (state.get('session_id') != out.name or state.get('remote_dir') != REMOTE+'/'+out.name
            or state.get('remote_bag') != REMOTE+'/'+out.name+'/'+BAG
            or state.get('bag_name') != BAG or state.get('ugv_host') != rec.host):
        raise ValueError('待回传的车端会话或路径不一致')
    return rec, state


def _monitor(rec, state, update, stopping, resumed):
    odom = Bridge('ws://'+rec.endpoint, topics=((RAW_ODOM, 0),))
    meters = Distance()
    meters.invalid = resumed
    odom.start()
    try:
        status, observed = rec.inspect(state)
        size = observed.get('size_bytes')
        shown = False
        arrived = time.monotonic()
        start = arrived-max(0., time.time()-state.get('requested_at', state['start_board_wall_s']))
        while status == 'active':
            now = time.monotonic()
            elapsed = now-start
            if stopping() or (not resumed and elapsed >= rec.duration_s):
                return 'stop', {}, '' if shown else '未确认持续写入即已结束'
            if now-arrived >= 5:
                status, observed = rec.inspect(state)
                if status != 'active':
                    break
                if observed['size_bytes'] <= size:
                    if resumed or shown:
                        raise ValueError('车端录包文件未继续增长，无法确认录制状态')
                    return 'stop', {}, '文件未持续写入'
                shown = True
                size = observed['size_bytes']
                arrived = now
            route, distance = meters.sample(odom.get(RAW_ODOM, LIMITS['localization']['odom_timeout_s']))
            update('recording' if shown else 'initializing',
                   '已确认原包持续写入，请手动驾驶。完成后先停车，再结束录包。' if shown else
                   '正在确认车端文件持续写入，请保持静止', elapsedS=elapsed, bytes=size,
                   pathM=route, distanceM=distance)
            time.sleep(.25)
        return status, observed, '车端录制自行结束，请核对时长和传感器记录'
    finally:
        odom.stop.set()
        odom.join(timeout=1)


def collect(out, update, stopping, recovering):
    path = out/'state.json'
    if recovering:
        if path.is_symlink():
            raise ValueError('录包状态文件路径异常')
        if not path.exists() and (out/DEFAULT_META_NAME).exists():
            return audit(out/BAG, '上次回传在最终校验时退出')
        rec, state = _recover(out, path)
        if 'completed_stop' not in state:
            status, observed = rec.inspect(state)
            if status == 'active':
                state.update(pid=observed['pid'], starttime=observed['starttime'])
            elif status == 'sealed':
                state.update(completed_stop=observed, problem='重连后取得已封口包，请复核完整性')
            else:
                path.rename(out/'unconfirmed.json')
                return 'failed', '车端原进程已退出或未找到，未取得已封口包，请人工核对', {}
            write_json_atomic(path, state)
    else:
        check, rec = probe(out.parent)
        if not rec or stopping():
            return 'failed', '开录前已取消' if stopping() else check['message'], {}
        # 先保存会话和目标路径。即使开录回执丢失也只允许核实本次录制。
        remote = rec.remote_base+'/'+out.name
        then = time.time()
        intent = dict(session_id=out.name, endpoint=rec.endpoint, ugv_host=rec.host,
                      remote_dir=remote, remote_bag=remote+'/'+BAG, bag_name=BAG, topics=TOPICS,
                      requested_at=then, start_board_wall_s=then, start_board_time_source='board_request')
        write_json_atomic(path, intent)
        update('initializing', '正在启动 M65 原生录包，请保持静止')
        state = rec.start(path, out_dir=out, session_id=out.name)
        state['requested_at'] = then
        write_json_atomic(path, state)
    problem = state.get('problem', '')
    if 'completed_stop' not in state:
        status, observed, problem = _monitor(rec, state, update, stopping, recovering)
        if status == 'missing':
            path.rename(out/'unconfirmed.json')
            return 'failed', '未取得已封口文件，请检查车端原录包', {}
        if status == 'sealed':
            state['completed_stop'] = observed
        if problem:
            state['problem'] = problem
            write_json_atomic(path, state)
    update('stopping', '正在结束原录包，请保持供电')
    rec.on_pull = lambda: update('pulling', '正在回传原包至板端，等待字节数和 SHA-256 校验')
    meta = rec.stop(path, out_dir=out, keep_remote=True)
    meta['remote_bag_preserved'] = state['remote_bag']
    write_json_atomic(out/DEFAULT_META_NAME, meta)
    update('pulling', '原包已回传，正在复核话题和安装外参')
    return audit(out/BAG, problem)
