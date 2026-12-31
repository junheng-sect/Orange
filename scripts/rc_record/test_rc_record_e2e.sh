#!/usr/bin/env bash
# 端到端验证「RC 通道电平 -> 开包/关包」（隔离 Master + 假 RC/位姿发布器，不需要真遥控器与飞控）
#   ./test_rc_record_e2e.sh [master 端口，默认 11377]
# 期望：脚本自动翻转通道 6 两次触发位，最终在临时目录里得到 2 个有效 bag。
set -u
DIR="$(cd "$(dirname -- "$(realpath -e -- "${BASH_SOURCE[0]}")")" && pwd)"
PORT="${1:-11377}"
export ROS_MASTER_URI="http://127.0.0.1:${PORT}"
export ROS_IP="127.0.0.1"
export ROS_HOSTNAME="127.0.0.1"
set +u
source /opt/ros/noetic/setup.bash
workspace="$(cd -- "$(dirname -- "$(realpath -e -- "${BASH_SOURCE[0]}")")/../.." && pwd -P)"
source "$workspace/devel/setup.bash"
set -u
[[ "$ROS_MASTER_URI" == "http://127.0.0.1:${PORT}" && "$PORT" != 11311 ]] || exit 2
python3 - "$PORT" <<'PORT_CHECK' || exit 2
import socket, sys
with socket.socket() as s:
    s.bind(('127.0.0.1', int(sys.argv[1])))
PORT_CHECK

BAGDIR="$(mktemp -d /tmp/rc_record_e2e.XXXXXX)"
CORE_PID=""; NODE_PID=""; PUB_PID=""
cleanup() {
  [ -n "$PUB_PID" ] && kill -INT "$PUB_PID" 2>/dev/null
  [ -n "$NODE_PID" ] && kill -INT "$NODE_PID" 2>/dev/null
  sleep 2
  [ -n "$CORE_PID" ] && kill -INT "$CORE_PID" 2>/dev/null
  sleep 2
  for p in $PUB_PID $NODE_PID $CORE_PID; do kill -9 "$p" 2>/dev/null; done
  rm -f /tmp/rc_record_e2e_state.$$ 2>/dev/null
}
trap cleanup EXIT

echo "== 隔离 Master 127.0.0.1:$PORT，bag 目录 $BAGDIR =="
roscore -p "$PORT" >"$BAGDIR/roscore.log" 2>&1 &
CORE_PID=$!
sleep 4
kill -0 "$CORE_PID" 2>/dev/null || { echo "[FAIL] 隔离 Master 未启动"; exit 1; }

sed "s|__BAGDIR__|$BAGDIR|" >"$BAGDIR/config.yaml" <<'YAML'
rc_bag_recorder:
  bag_directory: __BAGDIR__
  bag_prefix: uav_mn_four_e2e
  rc_topic: /test/rc_in
  rc_channel: 6
  rc_threshold: 1650
  active_high: true
  confirm_samples: 2
  release_tail_s: 1.0
  topics: [/mavros/local_position/pose, /winch/duty, /front_marker_control/control_mode, /winch/state, /uav/_ego/status]
  latched_topics: [/front_marker_control/control_mode]
YAML
rosparam load "$BAGDIR/config.yaml" || { echo "[FAIL] rosparam load 失败"; exit 1; }
rosparam set /uav/_ego/config/takeoff_height 0.81
rosparam set /uav/pace_profile '{mode: fast, level: 2, ugv_level: 3, velocity_only: false}'
rosparam set /uav/loaded_config '{press_policy: standard, path: /tmp/fixture.yaml}'
rosparam set /uav_ego/row_profile '{enabled: true, level: 2, max_vel_z: 0.43}'
rosparam set /uav_ego/grid_map/nav_radius 0.5
rosparam set /uav_ego/grid_map/incremental_active true
rosparam set /uav_ego/grid_map/rolling_active false
walls_sha="$(printf 'a%.0s' {1..64})"
rosparam set /map_manager/virtual_walls_active_sha256 "$walls_sha"
rosparam set /uav_ego/grid_map/virtual_walls_active_sha256 "$walls_sha"
rosparam set /uav_ego/grid_map/prior_map_sha256 fixture
rosparam set /mavros/param/MPC_XY_P 0.93

RC_RECORD_CONFIG="$BAGDIR/config.yaml" bash "$DIR/start_rc_record.sh" __name:=rc_bag_recorder >"$BAGDIR/node.log" 2>&1 &
NODE_PID=$!
sleep 3
if ! pgrep -f "bag_recorder_node.p[y]" >/dev/null 2>&1; then
  echo "[FAIL] 节点未启动，日志："; tail -20 "$BAGDIR/node.log"; exit 1
fi

python3 - "$BAGDIR" <<'PYEOF' >"$BAGDIR/publisher.log" 2>&1 &
import sys, time, rospy
from geometry_msgs.msg import PoseStamped
from mavros_msgs.msg import RCIn
from std_msgs.msg import String
from std_msgs.msg import Int32

rospy.init_node('fake_rc_and_pose', anonymous=True, disable_signals=True)
bagdir = sys.argv[1]
def save_health(msg):
    with open(bagdir + '/health.jsonl', 'a') as f:
        f.write(msg.data + '\n')
health_sub = rospy.Subscriber('/rc_record/health', String, save_health)
statuses = {'/winch/state': 'LOW', '/uav/_ego/status': '1'}
status_pubs = {k: rospy.Publisher(k, String, queue_size=10) for k in statuses}
pose_pub = rospy.Publisher('/mavros/local_position/pose', PoseStamped, queue_size=10)
rc_pub = rospy.Publisher('/test/rc_in', RCIn, queue_size=10)
winch_pub = rospy.Publisher('/winch/duty', Int32, queue_size=10)
# latch 话题只在变化时发：两次都在开包前发，靠录制器缓存补写进包。
mode_pub = rospy.Publisher('/front_marker_control/control_mode', String, queue_size=1, latch=True)
time.sleep(1.0)   # 等订阅者连上
mode_pub.publish(String(data='ALIGN'))

script = [(1000, 2.0), (2000, 3.0), (1000, 2.5), (2000, 2.0), (1000, 1.5)]
start = time.monotonic()
pose_count = 0
mode_changed = False
for index, (pwm, duration) in enumerate(script):
    begin = time.monotonic()
    end = begin + duration
    while time.monotonic() < end and not rospy.is_shutdown():
        if index == 2 and not mode_changed and time.monotonic() - begin >= 1.8:
            # 两个包之间变化一次：包 1 的 1 s 尾巴已关、包 2 还没开（第 2.5 s 才拨高）。
            mode_pub.publish(String(data='POS_HOLD'))
            rospy.set_param('/uav_ego/row_profile/max_vel_z', 0.41)
            mode_changed = True
        msg = RCIn()
        channels = [1500] * 8
        channels[5] = pwm        # 通道 6
        msg.channels = channels
        msg.rssi = 200
        rc_pub.publish(msg)
        pose = PoseStamped()
        pose.header.stamp = rospy.Time.now()
        pose.header.frame_id = 'map'
        pose.pose.position.z = 0.63
        pose_pub.publish(pose)
        for topic, pub in status_pubs.items():
            pub.publish(String(data=statuses[topic]))
        winch_pub.publish(Int32(data=220 if pwm == 2000 else 10))
        pose_count += 1
        print('t=%.2f ch6=%d pose_msgs=%d' % (time.monotonic() - start, pwm, pose_count), flush=True)
        time.sleep(0.05)         # 20 Hz
print('publisher done, pose_msgs=%d' % pose_count, flush=True)
PYEOF
PUB_PID=$!

WAIT=0
while kill -0 "$PUB_PID" 2>/dev/null && [ "$WAIT" -lt 30 ]; do sleep 1; WAIT=$((WAIT+1)); done
echo "== 发布器结束，等待尾巴关包 =="
sleep 3

LATEST=$(timeout 5 rostopic echo -n1 /rc_record/bag_path 2>/dev/null | sed -n 's/^data: "//p' | tr -d '"')
echo "== /rc_record/bag_path（latched，节点仍在运行）= ${LATEST:-无}"

# 先让节点正常退出（顺带验证 SIGINT 收尾），再读它无缓冲的日志
if [ -n "${NODE_PID:-}" ]; then kill -INT "$NODE_PID" 2>/dev/null; sleep 2; fi
echo "== 节点日志（关键行）=="
grep -aE "就绪|开始录包|已收尾|WARN|ERROR|FAIL|触发" "$BAGDIR/node.log" | tail -18

echo "== bag 结果 =="
ls -1 "$BAGDIR"/uav_mn_four_e2e_*.bag 2>/dev/null || echo "（没有生成任何 bag）"
ACTIVE=$(ls -1 "$BAGDIR"/uav_mn_four_e2e_*.bag.active 2>/dev/null | wc -l)
BAGS=$(ls -1 "$BAGDIR"/uav_mn_four_e2e_*.bag 2>/dev/null | wc -l)
FAILED=0
[ "$BAGS" -eq 2 ] || { echo "[FAIL] 期望 2 个 bag，实际 $BAGS"; FAILED=1; }
[ "$ACTIVE" -eq 0 ] || { echo "[FAIL] 还有未收尾的 .bag.active"; FAILED=1; }
for b in "$BAGDIR"/uav_mn_four_e2e_*.bag; do
  [ -e "$b" ] || continue
  echo "--- $(basename "$b")"
  rosbag info "$b" | sed -n '/topics:/,$p'
  n=$(rosbag info "$b" | awk '{for (i = 1; i < NF; i++) if ($i == "/mavros/local_position/pose") print $(i + 1)}')
  [ "${n:-0}" -gt 10 ] || { echo "[FAIL] $b 里 pose 消息太少（$n）"; FAILED=1; }
done
RC_RECORD_TEST_DIR="$DIR" PYTHONPATH="$DIR:${PYTHONPATH:-}" python3 - "$BAGDIR" <<'CHECK_WINCH' || FAILED=1
import glob, os, sys
import rosbag, yaml
from bag_recorder_node import DEFAULT_TOPICS, topic_type_registry
expected = '/winch/duty'
assert topic_type_registry()[expected]._type == 'std_msgs/Int32'
for path in glob.glob(os.path.join(sys.argv[1], 'uav_mn_four_e2e_*.bag')):
    with rosbag.Bag(path) as bag:
        rows = list(bag.read_messages(topics=[expected]))
    assert len(rows) > 10, (path, len(rows))
    for _, msg, stamp in rows:
        assert msg._type == 'std_msgs/Int32'
        assert msg.data in (10, 220)
        assert stamp.to_sec() > 0
    print('[PASS] winch duty bag readback:', path, len(rows), 'messages')
CHECK_WINCH
RC_RECORD_TEST_DIR="$DIR" PYTHONPATH="$DIR:${PYTHONPATH:-}" python3 - "$BAGDIR" <<'CHECK_LATCHED' || FAILED=1
import glob, os, sys
import rosbag, yaml
from bag_recorder_node import DEFAULT_LATCHED_TOPICS, DEFAULT_TOPICS, topic_type_registry
topic = '/front_marker_control/control_mode'
registry = topic_type_registry()
for name in ('/front_marker_control/control_mode', '/front_marker_control/status',
             '/front_marker_control/position_error', '/mavros/setpoint_raw/local'):
    assert name in DEFAULT_TOPICS and name in registry, name
assert topic in DEFAULT_LATCHED_TOPICS
with open(os.path.join(os.environ['RC_RECORD_TEST_DIR'], 'rc_record.yaml')) as stream:
    config = yaml.safe_load(stream)['rc_bag_recorder']
# A profile may add lightweight subscriptions without changing the legacy YAML.
assert set(config['topics']) <= set(DEFAULT_TOPICS)
assert set(config['topics']) <= set(registry)
assert '/cloud_registered' not in config['topics']
assert config['record_registered_cloud'] is False
assert set(config['latched_topics']) <= set(DEFAULT_LATCHED_TOPICS)
assert set(config['latched_topics']) <= set(config['topics'])
# 两次变化都发生在开包前：每个包里只有开包时补写的那一条，内容是开包时刻的当前值。
expected = ['ALIGN', 'POS_HOLD']
paths = sorted(glob.glob(os.path.join(sys.argv[1], 'uav_mn_four_e2e_*.bag')))
assert len(paths) == len(expected), paths
for path, want in zip(paths, expected):
    with rosbag.Bag(path) as bag:
        rows = [msg.data for _, msg, _ in bag.read_messages(topics=[topic])]
        for status, value in [('/winch/state', 'LOW'), ('/uav/_ego/status', '1')]:
            values = [msg.data for _, msg, _ in bag.read_messages(topics=[status])]
            assert len(values) > 10 and set(values) == {value}, (path, status, len(values))
    assert rows == [want], (path, rows)
    print('[PASS] latched control_mode replayed at open:', path, rows)
CHECK_LATCHED
python3 - "$BAGDIR" <<'CHECK_AUDIT' || FAILED=1
from pathlib import Path
import json, hashlib, sys
folder = Path(sys.argv[1])
health = [json.loads(s) for s in (folder / 'health.jsonl').read_text().splitlines()]
pose = '/mavros/local_position/pose'
for index, path in enumerate(sorted(folder.glob('uav_mn_four_e2e_*.bag'))):
    live = [h for h in health if h['recording'] and h['bag_path'] == str(path)]
    assert any(row['topic'] == pose and row['written'] > 0 and row['connected']
               for h in live for row in h['topics']), live
    a = json.loads(path.with_suffix('.recording_quality.json').read_text())
    cfg = json.loads(path.with_suffix('.experiment_config.json').read_text())
    assert a['bag_sha256'] == cfg['bag_sha256'] == hashlib.sha256(path.read_bytes()).hexdigest()
    assert a['bag_size'] == cfg['bag_size'] == path.stat().st_size
    assert a['backend'] == 'rosbag' and a['message_count'] == sum(a['write_counts'].values()), a
    assert a['selection'] == cfg['recorder']['selection'] == 'topics'
    assert a['registry_sha256'] == cfg['recorder']['registry_sha256'] == cfg['registry_sha256']
    assert len(a['registry_sha256']) == 64
    assert set(cfg['recorder']['topics']) == {pose, '/winch/duty', '/front_marker_control/control_mode',
                                           '/winch/state', '/uav/_ego/status'}
    # Intentional omissions in this fixture must be flagged despite a valid index.
    assert a['state'] == 'bad' and any(row['topic'] == '/livox/imu' and row['state'] == 'bad'
                                      for row in a['topics'])
    assert cfg['parameters']['/uav/pace_profile']['ugv_level'] == 3
    assert cfg['parameters']['/uav/loaded_config'] == {'press_policy': 'standard'}
    assert cfg['parameters']['/uav_ego/row_profile']['max_vel_z'] == (0.43, 0.41)[index]
    assert cfg['parameters']['/uav_ego/grid_map']['nav_radius'] == 0.5
    grid = cfg['parameters']['/uav_ego/grid_map']
    assert grid['incremental_active'] is True and grid['rolling_active'] is False
    assert grid['virtual_walls_active_sha256'] == cfg['parameters']['/map_manager/virtual_walls_active_sha256'] == 'a'*64
    assert cfg['parameters']['/uav/_ego/config']['takeoff_height'] == 0.81
    assert cfg['parameters']['/uav_ego/grid_map/prior_map_sha256'] == 'fixture'
    assert cfg['parameters']['/mavros/param']['MPC_XY_P'] == 0.93
    print('[PASS] receipt, write counts, configuration, missing data and hash', path.name)
CHECK_AUDIT
echo
if [ "$FAILED" -eq 0 ]; then echo "=== E2E 通过 ==="; else echo "=== E2E 失败 ==="; fi
echo "（bag 留在 $BAGDIR，便于人工检查）"
exit "$FAILED"
