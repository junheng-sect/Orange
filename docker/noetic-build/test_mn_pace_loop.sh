#!/usr/bin/env bash
# 仅供断网容器。每个配置均独立 master，模拟飞控反馈，飞控输出关闭。
set -eo pipefail
[[ -f /.dockerenv && "$(ls /sys/class/net)" == lo && $# == 1 ]] || exit 2
source /opt/ros/noetic/setup.bash
source devel/setup.bash
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 UAV_LOOPBACK=1 PYTHONDONTWRITEBYTECODE=1
export ROS_IP=127.0.0.1 ROS_PACKAGE_PATH="$PWD/tools/uav:$ROS_PACKAGE_PATH"
export PYTHONPATH="$PWD:$PWD/tools/uav:$PWD/tools/uav/missions:$PYTHONPATH"
unset ROS_HOSTNAME ORANGE_MN_PACE UAV_LEVEL_LOOPBACK
mkdir -p "$1"
output="$(realpath "$1")"
run_probe() (
    export HOME="$(mktemp -d)" ROS_MASTER_URI="http://127.0.0.1:$1"
    dir="$output/$2"
    mkdir -p "$dir"
    python3 -B - <<'PY'
import yaml
from pathlib import Path
c = yaml.safe_load(Path('tools/uav/uav.yaml').read_text())
# 仅合成场景顶面抬高，以容纳从 0.5 m 起的 1.52 m 升降。
c['max_map_z'] = 2.45
(Path.home()/'probe.yaml').write_text(yaml.safe_dump(c))
PY
    roslaunch -p "$1" tools/uav/uav.launch enable_output:=false "config:=$HOME/probe.yaml" \
        "mn_pace:=$3" "uav_speed_level:=$4" "velocity_only:=$5" >"$dir/launch.log" 2>&1 &
    launcher=$!
    trap 'kill -INT "$launcher" 2>/dev/null || true; wait "$launcher" || true' EXIT
    until rosparam list >/dev/null 2>&1; do kill -0 "$launcher"; sleep .2; done
    timeout 70 python3 -Bu docker/noetic-build/test_mn_pace_loop.py "$dir/trace.json" "$1" "$3" "$4" "$5" >"$dir/loop.log" 2>&1
)
run_probe 11431 standard standard 0 false & a=$!
run_probe 11432 shadow shadow 0 false & b=$!
run_probe 11433 s0 fast 0 false & c=$!
run_probe 11434 s4 fast 4 false & d=$!
wait "$a"; wait "$b"; wait "$c"; wait "$d"
run_probe 11431 s1 fast 1 false & a=$!
run_probe 11432 s2 fast 2 false & b=$!
run_probe 11433 s3 fast 3 false & c=$!
run_probe 11434 velocity fast 4 true & d=$!
wait "$a"; wait "$b"; wait "$c"; wait "$d"
