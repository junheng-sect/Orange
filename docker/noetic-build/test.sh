#!/usr/bin/env bash
# Run inside the built Noetic workspace. Synthetic ROS tests only use loopback.
set -eo pipefail
workspace="$(cd -- "$(dirname -- "$(realpath -e -- "${BASH_SOURCE[0]}")")/../.." && pwd -P)"
cd "$workspace"
source /opt/ros/noetic/setup.bash
source "$workspace/devel/setup.bash"
export ROS_IP=127.0.0.1 ROS_MASTER_URI=http://127.0.0.1:11311
unset ROS_HOSTNAME
export PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1

status=0
check() {
    printf '\n>>> %s\n' "$*"
    if ! "$@"; then
        printf 'FAILED: %s\n' "$*" >&2
        status=1
    fi
}

# Keep timing-sensitive rostests independent of other packages' compilations.
check catkin test --continue-on-failure -p1 --no-status --make-args -j1
check catkin_test_results build

# These existing suites are not registered in their package's CMakeLists.txt.
for package in map_manager uav_mapping uav_relocalization fastlio_dll; do
    check python3 -m unittest discover -s "src/localization/$package/test" -p 'test_*.py'
done
check python3 -m unittest discover -s scripts/resident -p test_install.py
check python3 scripts/rc_record/test_rc_record_policy.py
check python3 -m unittest discover -s scripts/rc_record -p test_recorder_topics.py
check python3 -m unittest discover -s scripts/rc_record -p test_recorder_session.py
check python3 -m unittest discover -s scripts/rc_record -p test_ugv_bag_recorder.py
check python3 -m unittest discover -s scripts/rc_record -p 'test_recording_*.py'
check bash scripts/rc_record/test_rc_record_e2e.sh
check python3 -m unittest discover -s tools/warehouse_monitor -p test_recording_status.py
check python3 scripts/rc_record/test_raw_bag_recorder_e2e.py
check python3 -m unittest discover -s tools/uav -p 'test_*.py'
check cmake -S tools/ugv -B /tmp/ugv-tests -DM65_ROS=ON
check cmake --build /tmp/ugv-tests
check /tmp/ugv-tests/test_control
check timeout -k 10 45 python3 -Bu docker/noetic-build/test_mn_obstacles.py /tmp/ugv-tests/devel/lib/ugv/ugv
check python3 -B -m unittest discover -s tools/warehouse_monitor -p test_winch_custody.py
check bash docker/noetic-build/test_uav_independent.sh
check timeout -k 12 130 python3 -uB docker/noetic-build/test_ugv_bridge.py
check python3 -m unittest discover -s tools/winch -p 'test_*.py'
for suite in test_dll_drift.py test_tether_telemetry.py test_scan_records.py; do
    check python3 -m unittest discover -s tools/warehouse_monitor -p "$suite"
done
check python3 -m unittest discover -s tools/ugv_web -p 'test_*.py'
exit "$status"
