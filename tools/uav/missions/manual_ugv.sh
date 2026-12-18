#!/usr/bin/env bash
# 从开发机仓库根目录执行 ssh -t orange "$(cat tools/uav/missions/manual_ugv.sh)"
# 地面检查通过后自动切换绕线器至 AUTO。再次执行只接回同名会话。
session=hand_ugv
for option in "$@"; do [[ $option != --uav-only ]] || session=uav_only; done
# shellcheck disable=SC2016  # 在 tmux 内部的 bash 展开参数。
exec tmux new-session -A -s "$session" bash -c '
cd ~/catkin_ws || exit 1
ugv_env=~/.local/share/ugv/env.sh
[[ -f "$ugv_env" ]] || ugv_env=~/.local/share/ugv_pnc/env.sh
source /opt/ros/noetic/setup.bash && source devel/setup.bash &&
source scripts/ros_net.sh || exit 1
if [[ -f "$ugv_env" ]]; then source "$ugv_env" || exit 1; fi
export RC_RECORD_CONFIG="$PWD/tools/uav/rc_record_simple.yaml"
exec python3 -u -m tools.uav.missions.base_session "$0" "$@"
' "$session" "$@"
