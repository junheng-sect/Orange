#!/usr/bin/env bash
# 仅断网容器。参数依次为只读调平图目录、静止包、新输出目录。
set -eo pipefail
[[ -f /.dockerenv && "$(ls /sys/class/net)" == lo && $# == 3 && ! -e "$3" ]] || exit 2
source /opt/ros/noetic/setup.bash
source devel/setup.bash
export HOME="$(mktemp -d)" PYTHONDONTWRITEBYTECODE=1
export ROS_MASTER_URI=http://127.0.0.1:11431 ROS_IP=127.0.0.1
unset ROS_HOSTNAME
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
export PYTHONPATH="$PWD:$PWD/src/localization/uav_mapping/src:$PYTHONPATH"
export RC_RECORD_CONFIG="$PWD/tools/uav/rc_record_simple.yaml" ORANGE_LEVEL_EV=1
export TEST_SESSION="$(python3 -c 'import uuid; print(uuid.uuid4().hex)')"
mkdir -p "$HOME/test_data/mapping"
ln -s "$(realpath -e "$1")" "$HOME/test_data/mapping/1224_MN_single_aisle_leveled"
python3 - <<'PY'
import socket
with socket.socket() as probe:
    probe.bind(('127.0.0.1',11431))
PY
roscore -p 11431 > "$HOME/roscore.log" 2>&1 &
master=$!
trap 'kill -INT $rec $bridge $master 2>/dev/null || true' EXIT
for i in $(seq 1 50); do if rosparam list >/dev/null 2>&1; then break; fi; sleep .1; done
rosparam list >/dev/null
roslaunch --wait fastlio_gravity_bridge gravity_bridge.launch ev_mode:=level_pose \
    level_session:="$TEST_SESSION" send_to_mavros:=true &
bridge=$!
bash scripts/rc_record/start_rc_record.sh __name:=rc_bag_recorder &
rec=$!
timeout -k 5 125 python3 -Bu docker/noetic-build/test_mn_level_ev.py "$2" "$3"
