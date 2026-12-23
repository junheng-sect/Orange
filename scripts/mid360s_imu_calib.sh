#!/usr/bin/env bash
# 板端独立采集。SSH 使用 -t，Ctrl+C 前台封包；不启动飞行底座。
set -eo pipefail
cd "$(dirname -- "$(realpath -e -- "${BASH_SOURCE[0]}")")/.."
case "$*" in
  -h|--help) echo '用法: bash scripts/mid360s_imu_calib.sh [--check]  （只预检或连续录制 /livox/imu）'; exit 0 ;;
  ''|--check) ;;
  *) echo '只支持 --check 或不带参数启动采集' >&2; exit 2 ;;
esac
if [[ ! -r /opt/ros/noetic/setup.bash || ! -r devel/setup.bash ]]; then
  echo '请在已构建的板端 Noetic 工作空间运行。' >&2
  exit 1
fi
source /opt/ros/noetic/setup.bash
source devel/setup.bash
source scripts/ros_net.sh
exec python3 -uB scripts/mid360s_imu_calib.py "$@"
