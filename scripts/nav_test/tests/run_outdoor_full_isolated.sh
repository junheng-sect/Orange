#!/usr/bin/env bash
# Fresh loopback-only master + mocked FCU/navigation. No resident services or hardware.
set -eo pipefail
source /opt/ros/noetic/setup.bash
workspace="$(cd -- "$(dirname -- "$(realpath -e -- "${BASH_SOURCE[0]}")")/../../.." && pwd -P)"
source "$workspace/devel/setup.bash"
port=11443
if [[ ${1:-} == --vertical ]]; then port=11452; shift; fi
if [[ ${1:-} == --indoor6 ]]; then port=11448; shift; fi
if [[ ${1:-} == --inspection ]]; then port=11450; shift; fi
if [[ ${1:-} == --inspection-modes ]]; then port=11451; shift; fi
export ROS_MASTER_URI=http://127.0.0.1:$port ROS_IP=127.0.0.1 PYTHONDONTWRITEBYTECODE=1
unset ROS_HOSTNAME
DIR="$(cd "$(dirname -- "$(realpath -e -- "${BASH_SOURCE[0]}")")" && pwd)"
OUT="${1:-$HOME/test_data/nav10_validation/$(date +%Y%m%d_%H%M%S)}"
python3 - "$port" <<'PY'
import socket, sys
with socket.socket() as s:
    if s.connect_ex(('127.0.0.1',int(sys.argv[1]))) == 0:
        raise SystemExit('隔离端口已占用，拒绝连接已有Master')
PY
mkdir -p "$OUT"
export ROS_LOG_DIR="$OUT/roslogs"
PID=''
START=''
owned() { [ -n "$PID" ] && [ -r "/proc/$PID/stat" ] && [ "$(awk '{print $22}' "/proc/$PID/stat")" = "$START" ]; }
cleanup() {
  if owned; then
    kill -INT -- "-$PID" 2>/dev/null || true
    for _ in $(seq 50); do owned || break; sleep .1; done
    if owned; then kill -TERM -- "-$PID" 2>/dev/null || true; fi
    wait "$PID" 2>/dev/null || true
  fi
  echo "隔离验证记录：$OUT"
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
setsid roscore -p "$port" >"$OUT/master.log" 2>&1 & PID=$!
sleep .1
START="$(awk '{print $22}' "/proc/$PID/stat")"
ready=0
for _ in $(seq 50); do
  if rosparam list >/dev/null 2>&1; then ready=1; break; fi
  owned || { echo '隔离Master退出' >&2; exit 1; }
  sleep .2
done
[ "$ready" -eq 1 ] || { echo '隔离Master未就绪' >&2; exit 1; }
if [[ $port == 11452 ]]; then
  rosparam load "$DIR/../indoor_fly_nav.yaml" /drone_nav
  shift || true
  cases=(normal platform_030 platform_050 zero early_arm map_unknown map_occupied height_limit speed_mismatch drift takeover stale_landing landing_drift tether_normal tether_manual tether_before_takeoff tether_tcp_loss tether_silent)
  if (( $# )); then cases=("$@"); fi
  for scenario in "${cases[@]}"; do
    python3 -B -u "$DIR/integration_vertical.py" "$OUT/$scenario" "$scenario" 2>&1 | tee -a "$OUT/integration.log"
  done
  exit 0
fi
if [[ $port == 11451 ]]; then
  rosparam load "$DIR/../indoor_fly_nav.yaml" /drone_nav
  shift || true
  cases=(path_preview plain_pass manual_hover multi_yaw planner_loss)
  if (( $# )); then cases=("$@"); fi
  for scenario in "${cases[@]}"; do
    python3 -B -u "$DIR/integration_inspection_modes.py" "$OUT/$scenario" "$scenario" 2>&1 | tee -a "$OUT/integration.log"
  done
  exit 0
fi
if [[ $port == 11448 || $port == 11450 ]]; then
  rosparam load "$DIR/../indoor_fly_nav.yaml" /drone_nav
  shift || true
  cases=(normal countdown_disarm done_low clearance_low clearance_recovers startup_armed miss_qr empty_final return_blocked return_takeover return_z_excursion land_no_disarm)
  if [[ $port == 11450 ]]; then cases+=(auto_hold warm_startup); fi
  if (( $# )); then cases=("$@"); fi
  for scenario in "${cases[@]}"; do
    python3 -B -u "$DIR/integration_indoor6.py" "$OUT/$scenario" "$scenario" "$port" 2>&1 | tee -a "$OUT/integration.log"
  done
  exit 0
fi
rosparam load "$DIR/../outdoor_nav_yaw45.yaml" /drone_nav
# Only mocks are started, no roslaunch navigation/fusion/MAVROS or arming service.
python3 -B -u "$DIR/integration_outdoor_full.py" --out "$OUT" 2>&1 | tee "$OUT/integration.log"
