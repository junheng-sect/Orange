#!/usr/bin/env bash
# 以本次 FAST-LIO 起点为固定锚点的手飞收放线验证。
set -euo pipefail

usage() {
  echo "用法: ${0##*/} --flight [--no-prewind] [--high-duty DUTY]"
  echo "      ${0##*/} --attach-base [--no-prewind] [--out DIR] [--bag-prefix NAME] [--no-recorder-session]"
  echo "将飞机静置在起飞点后启动。使用 winch.yaml 的固定锚点与档位，遥控器通道 6 录包。"
  echo "默认上锁后以 DUTY 220 预收 2.5 秒，--no-prewind 可跳过。飞行中放线 0、慢收 130、中收 140。"
  echo "--high-duty DUTY 保留旧命令的单收线档用法。"
  echo "--attach-base 附着到常驻 handfly_winch_base 底座，触发串行预收并监视状态，Ctrl+C 退出不关底座。"
  echo "绞盘启动时会发送回落 DUTY。降落上锁后用 Ctrl+C 结束。"
}

if [[ $# -eq 1 && ( $1 == --help || $1 == -h ) ]]; then
  usage
  exit 0
fi
if [[ ${1:-} == --attach-base ]]; then
  shift
  script=$(realpath -e -- "${BASH_SOURCE[0]}")
  out_dir=""
  bag_prefix="tether_fixed"
  skip_prewind=0
  no_rec_session=0
  while (( $# )); do
    case "$1" in
      --no-prewind) skip_prewind=1; shift ;;
      --no-recorder-session) no_rec_session=1; shift ;;
      --out)
        (( $# >= 2 )) || { usage >&2; exit 2; }
        out_dir="$2"; shift 2 ;;
      --bag-prefix)
        (( $# >= 2 )) || { usage >&2; exit 2; }
        bag_prefix="$2"; shift 2 ;;
      *) usage >&2; exit 2 ;;
    esac
  done
  set +u
  source /opt/ros/noetic/setup.bash
  source "${script%/*}/../devel/setup.bash"
  source "${script%/*}/ros_net.sh"
  set -u
  pw_args=(--prefix "$bag_prefix" --watch)
  [[ -n $out_dir ]] && pw_args+=(--out "$out_dir")
  (( skip_prewind )) && pw_args+=(--skip-prewind)
  (( no_rec_session )) && pw_args+=(--no-recorder-session)
  exec python3 -uB "${script%/*}/nav_test/tether_base_client.py" prewind "${pw_args[@]}"
fi
if [[ ${1:-} != --flight ]]; then
  usage >&2
  exit 2
fi
shift

script=$(realpath -e -- "${BASH_SOURCE[0]}")
args=("$@")
tmux_args=(-A -s tether_fixed)
while (( $# )); do
  tmux_args=(-s tether_fixed)
  case "$1" in
    --no-prewind) shift ;;
    --high-duty)
      if [[ ! ${2:-} =~ ^[0-9]{1,3}$ ]] || (( 10#$2 < 1 || 10#$2 > 500 )); then
        usage >&2; exit 2
      fi
      shift 2 ;;
    *) usage >&2; exit 2 ;;
  esac
done
if [[ -t 0 && -t 1 && -z ${TMUX:-} ]] && command -v tmux >/dev/null; then
  exec tmux new-session "${tmux_args[@]}" env TETHER_FIXED_OWN_TMUX=1 "$script" --flight "${args[@]}"
fi
set +u
source /opt/ros/noetic/setup.bash
source "${script%/*}/../devel/setup.bash"
source "${script%/*}/ros_net.sh"
exec python3 -uB "${script%/*}/tether_fixed_console.py" "${args[@]}"
