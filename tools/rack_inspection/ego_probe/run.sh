#!/bin/bash
set -eo pipefail
test -f /.dockerenv && test "$(ls /sys/class/net)" = lo || exit 3
cd /ws
source /opt/ros/noetic/setup.bash
source devel/setup.bash
export HOME="$(mktemp -d)" ROS_MASTER_URI=http://127.0.0.1:11431 ROS_IP=127.0.0.1
unset ROS_HOSTNAME ORANGE_MN_PACE
export ROS_PACKAGE_PATH="$PWD/tools/uav:$ROS_PACKAGE_PATH" PYTHONPATH="$PWD:$PWD/tools/uav:$PWD/tools/uav/missions:$PWD/src/localization/uav_mapping/src:$PYTHONPATH" PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1
mkdir -p "$HOME/test_data"
ln -s /maps "$HOME/test_data/mapping"
sed '/<param name="grid_map\/map_size_x"/i\    <param name="grid_map/show_occ_time" type="bool" value="true"/>' tools/uav/uav.launch > /tmp/ego_probe.launch
roscore -p 11431 > "$HOME/master.log" 2>&1 &
core=$!
trap 'kill -INT "$core" 2>/dev/null || true; wait "$core" || true' EXIT
for i in $(seq 1 40); do if rosnode list >/dev/null 2>&1; then break; fi; sleep .15; done
if [[ ${EGO_SCENARIOS:-0} == 1 ]]; then
  test "$1" = S && test "${VIRTUAL_WALLS:-0}" = 1 || exit 4
  timeout -k 10 150 python3 -Bu /suite/probe.py S b3c8854f
  exit
fi
for code in "$@"; do
 mkdir -p "/out/$code"
 for run in $(cat /out/history.txt); do
    echo "$code $run"
    timeout -k 10 100 python3 -Bu /suite/probe.py "$code" "$run" 2>&1 |tee "/out/$code/$run.log"
 done
 python3 -B /suite/merge.py /out "$code"
done
