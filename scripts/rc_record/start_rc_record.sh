#!/usr/bin/env bash
# 启动 RC 开关触发录包节点（单独使用；一键脚本 start_handheld_test.sh 也会调用它）
# 路径: ./scripts/rc_record/start_rc_record.sh
# 用法: ./start_rc_record.sh [额外 ROS 参数，例如 __name:=rc_bag_recorder]
# 配置: rc_record.yaml（可用 RC_RECORD_CONFIG 指定别的文件）
# RC_RECORD_SECTIONS=position,velocity 只录指定专题和公共时间轴。自定义 YAML 显式 topics 优先。
# 可被环境变量覆盖：RC_BAG_PREFIX / RC_BAG_DIR / RC_RECORD_RAW_CLOUD / RC_RECORD_REGISTERED_CLOUD / RC_RECORD_NAV_CLOUD
set -o pipefail
DIR="$(cd "$(dirname -- "$(realpath -e -- "${BASH_SOURCE[0]}")")" && pwd)"
CONFIG="${RC_RECORD_CONFIG:-$DIR/rc_record.yaml}"
WS="$(cd "$DIR/../.." && pwd)"

set +u
source /opt/ros/noetic/setup.bash && source "$WS/devel/setup.bash" || exit 1
set -u

command -v rosparam >/dev/null 2>&1 || { echo "[FAIL] 找不到 rosparam（ROS 环境未就绪）" >&2; exit 1; }
[ -f "$CONFIG" ] || { echo "[FAIL] 配置文件不存在：$CONFIG" >&2; exit 1; }
KNOWN_PARAMS=$(timeout 5 rosparam list) || { echo "[FAIL] 连不上 ROS Master，请先启动 MAVROS" >&2; exit 1; }

# rosparam load merges dictionaries on a resident master. Do not inherit cloud
# switches, topic lists or a section filter omitted by an older custom YAML.
for key in topics latched_topics record_sections record_raw_cloud record_registered_cloud record_nav_cloud; do
  if grep -Fxq "/rc_bag_recorder/$key" <<<"$KNOWN_PARAMS"; then
    rosparam delete "/rc_bag_recorder/$key" || exit 1
  fi
done
rosparam load "$CONFIG" || exit 1
[ -n "${RC_BAG_PREFIX:-}" ] && rosparam set /rc_bag_recorder/bag_prefix "$RC_BAG_PREFIX"
[ -n "${RC_BAG_DIR:-}" ]    && rosparam set /rc_bag_recorder/bag_directory "$RC_BAG_DIR"
[ -n "${RC_RECORD_RAW_CLOUD:-}" ] && rosparam set /rc_bag_recorder/record_raw_cloud "$RC_RECORD_RAW_CLOUD"
[ -n "${RC_RECORD_REGISTERED_CLOUD:-}" ] && rosparam set /rc_bag_recorder/record_registered_cloud "$RC_RECORD_REGISTERED_CLOUD"
[ -n "${RC_RECORD_NAV_CLOUD:-}" ] && rosparam set /rc_bag_recorder/record_nav_cloud "$RC_RECORD_NAV_CLOUD"
echo "[INFO] 已加载 $CONFIG（prefix=${RC_BAG_PREFIX:-来自yaml}，dir=${RC_BAG_DIR:-来自yaml}），启动 rc_bag_recorder"
exec python3 -u "$DIR/bag_recorder_node.py" "$@"
