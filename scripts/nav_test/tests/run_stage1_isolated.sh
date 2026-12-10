#!/usr/bin/env bash
# Isolated Stage-1 modular stack & fault-injection acceptance runner (loopback ROS master 11461).
set -eo pipefail
DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)"
WS="$(cd -- "$DIR/../../.." && pwd -P)"
OUT="${1:-$(mktemp -d /tmp/stage1_modular.XXXXXX)}"
mkdir -p "$OUT"

source /opt/ros/noetic/setup.bash
source "$WS/devel/setup.bash"
export ROS_IP=127.0.0.1
export ROS_MASTER_URI=http://127.0.0.1:11461
unset ROS_HOSTNAME
export ROS_PACKAGE_PATH="$WS/scripts${ROS_PACKAGE_PATH:+:$ROS_PACKAGE_PATH}"
export PYTHONDONTWRITEBYTECODE=1
export ROS_LOG_DIR="$OUT/ros_logs"

roscore -p 11461 >"$OUT/roscore.log" 2>&1 &
MASTER_PID=$!
cleanup() {
  if kill -0 "$MASTER_PID" 2>/dev/null; then
    kill -INT "$MASTER_PID" 2>/dev/null || true
    wait "$MASTER_PID" 2>/dev/null || true
  fi
}
trap cleanup EXIT

for _ in $(seq 1 50); do
  if rostopic list >/dev/null 2>&1; then
    break
  fi
  sleep 0.1
done

timeout 240s python3 -uB "$DIR/integration_stage1_modular.py" "$OUT" 2>&1 | tee "$OUT/stage1.log"
