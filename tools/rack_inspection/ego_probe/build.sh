#!/bin/bash
# 仅构建 EGO 与离线复核需要的 Noetic 包，输出目录须为空。
set -euo pipefail
work=$(realpath "$1")
test -d "$work" && test -z "$(ls -A "$work")" || { echo '需传入空的临时目录' >&2; exit 2; }
tar --exclude=node_modules --exclude=.env --exclude=.git --exclude='*.local.*' --exclude=__pycache__ \
  --exclude='*.pyc' --exclude='*.key' --exclude='*.pem' --exclude='*.bag' \
  -cf - src scripts docker config tools/{orange_task,uav,ugv,winch,warehouse_monitor,warehouse_common,ugv_web} \
  | tar -xf - -C "$work"
docker run --rm --pull=never --network none --cap-drop=ALL --security-opt=no-new-privileges \
  --user "$(id -u):$(id -g)" --memory=10g -e HOME=/tmp -e ROS_IP=127.0.0.1 \
  --mount "type=bind,src=$work,dst=/ws" -w /ws --entrypoint /bin/bash orange/noetic-build:noetic -ec '
    export HOME="$(mktemp -d)"
    unset ROS_HOSTNAME
    source /opt/ros/noetic/setup.bash
    catkin build --no-status --no-deps -j4 -p3 fastlio_gravity_bridge orange_gates quadrotor_msgs recorder_msgs \
      traj_utils uav_msgs ugv_bridge uav_mapping map_manager uav_relocalization tf_bridge plan_env \
      path_searching bspline_opt ego_planner
    source devel/setup.bash
    catkin test plan_env --no-status
    catkin_test_results build/plan_env
  '
