#!/usr/bin/env bash
# 仅限断网 Noetic 容器，/input-map 只读，/out 内预置 tf6625b594.json。
set -eo pipefail
[[ -f /.dockerenv && "$(ls /sys/class/net)" == lo && -r /out/tf6625b594.json ]] || exit 2
cd "$(dirname "$(realpath "${BASH_SOURCE[0]}")")/../.."
source /opt/ros/noetic/setup.bash
source devel/setup.bash
export HOME="$(mktemp -d)" ROS_MASTER_URI=http://127.0.0.1:11431 ROS_IP=127.0.0.1
unset ROS_HOSTNAME ORANGE_MN_PACE
export PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
export ROS_PACKAGE_PATH="$PWD/tools/uav:$ROS_PACKAGE_PATH"
export PYTHONPATH="$PWD:$PWD/tools/uav:$PWD/tools/uav/missions:$PWD/src/localization/uav_mapping/src:$PYTHONPATH"
mkdir -p "$HOME/test_data/mapping"
ln -s /input-map "$HOME/test_data/mapping/1224_MN_single_aisle_leveled"
python3 -B -c 'import socket; socket.socket().bind(("127.0.0.1",11431))'
roscore -p 11431 > "$HOME/master.log" 2>&1 &
master=$!
trap 'kill -INT "$master" 2>/dev/null || true; wait "$master" || true' EXIT
for i in {1..50}; do if rosparam list >/dev/null 2>&1; then break; fi; sleep .1; done
if (( ! $# )); then set -- 15 56 42; fi
for n in "$@"; do
    [[ "$n" = 15 || "$n" = 56 || "$n" = 42 ]] || exit 2
    for mode in standard fast; do
        timeout 100 python3 -Bu docker/noetic-build/test_mn_pace_map.py "$n" "$mode"
    done
done
