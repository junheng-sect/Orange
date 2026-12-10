#!/usr/bin/env bash
# Run Stage-2 isolated multi-profile acceptance suite on a dedicated CLEAN loopback ROS master (port 11462, NO EGO).
set -eo pipefail
ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../../.." && pwd -P)"
cd "$ROOT"
source /opt/ros/noetic/setup.bash
source "$ROOT/devel/setup.bash"
set -u
export ROS_IP=127.0.0.1
export ROS_MASTER_URI=http://127.0.0.1:11462
export ROS_PACKAGE_PATH="$ROOT/scripts:${ROS_PACKAGE_PATH:-}"
export PYTHONDONTWRITEBYTECODE=1
unset ROS_HOSTNAME

if (( $# )); then
  OUT=$1
  mkdir -p -- "$(dirname -- "$OUT")"
  mkdir -- "$OUT" || { echo "验收需要新的输出目录，已有内容不会清理：$OUT" >&2; exit 1; }
else
  OUT=$(mktemp -d /tmp/orange_stage2_acceptance.XXXXXX)
fi
echo "阶段二验收输出：$OUT"

roscore -p 11462 >"$OUT/roscore.log" 2>&1 &
MASTER_PID=$!
cleanup() {
  kill -INT "$MASTER_PID" 2>/dev/null || true
  wait "$MASTER_PID" 2>/dev/null || true
}
trap cleanup EXIT

for _ in $(seq 1 40); do
  if rosparam list >/dev/null 2>&1; then
    break
  fi
  sleep 0.25
done
rosparam list >/dev/null 2>&1 || { echo "roscore 11462 failed to start" >&2; exit 1; }

python3 -uB "$ROOT/scripts/nav_test/tests/integration_stage2_profiles.py" "$OUT"
