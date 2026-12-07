#!/usr/bin/env bash
# 板端协同绞盘入口，帮助可在未加载 ROS 的终端查看。
set -eo pipefail
root=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
case " $* " in *" --help "*|*" -h "*) exec python3 "$root/scripts/tether_car_session.py" --help ;; esac
if [[ -t 0 && -z ${TMUX:-} ]] && command -v tmux >/dev/null; then
  if tmux has-session -t '=tether_car' 2>/dev/null; then
    echo 'tether_car 会话已存在，使用 tmux attach -t tether_car 查看' >&2
    exit 1
  fi
  exec tmux new-session -s tether_car "TETHER_CAR_OWN_TMUX=1 $(printf '%q ' "$root/scripts/tether_car_test.sh" "$@")"
fi
source /opt/ros/noetic/setup.bash
source "$root/devel/setup.bash"
source "$root/scripts/ros_net.sh"
exec python3 -uB "$root/scripts/tether_car_session.py" "$@"
