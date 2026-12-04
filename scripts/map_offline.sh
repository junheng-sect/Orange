#!/usr/bin/env bash
# 仅有局域网时，在板端采集或离线重建。建图与录包仍由原入口负责。
set -eo pipefail
DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)"
WS="$(dirname -- "$DIR")"
BUILD_MAP="${ORANGE_BUILD_MAP_BIN:-$WS/src/localization/drone_mapping/scripts/build_map}"
FLIGHT="${ORANGE_MAP_FLIGHT_BIN:-$DIR/map_flight.sh}"
MUX="${ORANGE_TMUX_BIN:-tmux}"
OUT_ROOT="${ORANGE_MAP_OUT_ROOT:-$HOME/test_data/mapping}"
SESSION=orange_map_offline

managed=0
if [[ "${ORANGE_MAP_OFFLINE_IN_TMUX:-}" == 1 && -n "${TMUX_PANE:-}" ]]; then
  managed=1
  "$MUX" set-option -w -t "$TMUX_PANE" remain-on-exit on
  # tmux 3.0a 偶尔缺少快速退出进程的 pane_dead_status，连参数检查失败也要保留退出码。
  finish_pane() {
    local rc=$?
    "$MUX" set-option -w -t "$TMUX_PANE" @orange_map_rc "$rc"
    printf '\n任务已结束（退出码 %d）。按 Ctrl+B，松开后按 D 返回终端。\n' "$rc"
  }
  trap finish_pane EXIT
  # 捕获而非忽略 INT，让前台采集进程收到 Ctrl+C 并完成收尾。
  trap ':' INT
fi

handheld_hint='手持：标记起点，雷达离地高于 0.12 m。等「初始化完成」再慢走，闭环回起点静止 3–5 s 后按 Ctrl+C。'
flight_hint='手飞：CH6 先关闭，等融合链路就绪后开启 CH6，在地面静止录 5–10 s 再起飞。落地上锁后先关 CH6，等录包收尾再按 Ctrl+C。'

usage() {
  cat <<EOF
在板端仓库根目录运行
  ./scripts/map_offline.sh handheld [--name NAME] [--no-build] [会话选项] [-- build_map 参数…]
  ./scripts/map_offline.sh flight [--name NAME | --prefix NAME] [--no-build] [--no-winch] [--no-camera] [会话选项]
  ./scripts/map_offline.sh rebuild RAW.bag [--name NAME] [会话选项] [-- build_map 参数…]
  ./scripts/map_offline.sh status|attach [--session NAME]

会话选项：--session NAME（默认 orange_map_offline），--no-tmux（当前终端前台运行）。
实机采集只检查一次对时状态。--no-build 只录原始包，之后用 rebuild 重建。
名称只用英文字母、数字、_ 或 -。额外参数示例：-- --voxel 0.05 --carve 0
$handheld_hint
$flight_hint
断网后重新 SSH 到板端，先 status 查看进度，再 attach 接回。要暂离按 Ctrl+B，再按 D。
EOF
}

bad_arg() { echo "$*（-h 查看用法）" >&2; exit 2; }
check_name() {
  [[ "$2" =~ ^[A-Za-z0-9_-]+$ ]] || bad_arg "$1 需要名称，只能用字母、数字、_ 或 -"
}

original_args=("$@")
mode="${1:-}"
case "$mode" in
  -h|--help) usage; exit 0 ;;
  handheld) bin="$BUILD_MAP"; args=(--allow-unsynced-clock); title=手持采集 ;;
  flight) bin="$FLIGHT"; args=(--allow-unsynced-clock); title=手飞采集 ;;
  rebuild) bin="$BUILD_MAP"; args=(); title=离线重建 ;;
  status|attach) ;;
  *) usage >&2; exit 2 ;;
esac
shift
if [[ "${1:-}" == --help || "${1:-}" == -h ]]; then usage; exit 0; fi
if [[ "$mode" == rebuild ]]; then
  [[ -f "${1:-}" && -r "$1" ]] || bad_arg "原始包不存在或不可读：${1:-未指定}"
  bag="$(realpath -- "$1")"
  args+=(--bag "$bag")
  shift
fi
use_tmux=1
while (( $# )); do
  case "$mode:$1" in
    *:--session) check_name "$1" "${2:-}"; SESSION="$2"; shift ;;
    *:--help|*:-h) usage; exit 0 ;;
    handheld:--name|rebuild:--name|flight:--name|flight:--prefix)
      check_name "$1" "${2:-}"
      if [[ "$mode" == flight ]]; then args+=(--prefix "$2")
      elif [[ "$2" == -* ]]; then args+=("--name=$2")
      else args+=(--name "$2"); fi
      shift ;;
    handheld:--no-tmux|flight:--no-tmux|rebuild:--no-tmux) use_tmux=0 ;;
    handheld:--no-build|flight:--no-build|flight:--no-winch|flight:--no-camera) args+=("$1") ;;
    handheld:--|rebuild:--) shift; args+=("$@"); break ;;
    *) bad_arg "$mode 不支持参数 $1" ;;
  esac
  shift
done

target="=$SESSION"
reconnect="./scripts/map_offline.sh attach --session $SESSION"
if [[ "$mode" == status || "$mode" == attach ]]; then
  command -v "$MUX" >/dev/null || { echo '板端缺少 tmux，无法查询会话' >&2; exit 1; }
  "$MUX" has-session -t "$target" 2>/dev/null || { echo "$SESSION: not found" >&2; exit 1; }
  if [[ "$mode" == attach ]]; then
    if [[ -n "${TMUX:-}" ]]; then exec "$MUX" switch-client -t "$target"; fi
    exec "$MUX" attach -t "$target"
  fi
  state="$("$MUX" display-message -p -t "$target:" '#{pane_dead} #{@orange_map_rc} #{pane_dead_status}')"
  read -r dead rc _ <<<"$state"
  if [[ "$dead" == 1 ]]; then echo "$SESSION: exited (rc=${rc:-未知})"; else echo "$SESSION: running"; fi
  "$MUX" capture-pane -p -J -t "$target:" -S -20 | awk '{sub(/[[:space:]]+$/, "")} NF' | tail -n 20
  exit 0
fi

if (( managed )); then
  echo "tmux 会话 ${SESSION}，重新 SSH 后运行 $reconnect"
elif [[ -n "${TMUX:-}" ]]; then
  current="$("$MUX" display-message -p -t "$TMUX_PANE" '#{session_name}')"
  printf '使用当前 tmux 会话，断线后运行 tmux attach -t %q\n' "=$current"
elif (( use_tmux )); then
  command -v "$MUX" >/dev/null || {
    echo '板端缺少 tmux。请在有网时预装；要在当前终端采集或重建，请显式加 --no-tmux（SSH 断开可能中断任务）。' >&2
    exit 1
  }
  start=()
  if panes="$("$MUX" list-panes -s -t "$target:" -F '#{session_id} #{pane_dead}' 2>/dev/null)"; then
    if [[ "$panes" == *' 0'* ]]; then
      echo "会话 $SESSION 仍在运行，请执行 $reconnect" >&2
      exit 1
    fi
    # 按查询到的会话 ID 回收，避免并发启动时误删刚创建的同名会话。
    start=(kill-session -t "${panes%% *}" ';')
  fi
  env_args=(ORANGE_MAP_OFFLINE_IN_TMUX=1 "ORANGE_BUILD_MAP_BIN=$BUILD_MAP" "ORANGE_MAP_FLIGHT_BIN=$FLIGHT"
            "ORANGE_TMUX_BIN=$MUX" "ORANGE_MAP_OUT_ROOT=$OUT_ROOT")
  for key in MID360S_LIVOX_CONFIG ORANGE_ROS_MASTER_IP; do
    if [[ -n "${!key}" ]]; then env_args+=("$key=${!key}"); fi
  done
  # 由 bash 解析 %q 的结果，保留空格、引号等；传给 tmux 的命令只有一个参数串。
  printf -v pane_cmd '%q ' env "${env_args[@]}" "$DIR/map_offline.sh" "${original_args[@]}"
  "$MUX" "${start[@]}" new-session -d -s "$SESSION" -c "$PWD" bash -c "exec $pane_cmd"
  echo "已启动 tmux 会话 ${SESSION}。重新 SSH 后运行 $reconnect"
  if [[ -t 0 && -t 1 ]]; then exec "$MUX" attach -t "$target"; fi
  exit 0
else
  echo '正在前台运行，SSH 断开可能中断任务。'
fi

echo "$title · 板端系统时间 $(date '+%F %T %Z')"
# 输出目录首次运行时可能尚未创建，从最近的已有父目录查询文件系统。
disk_path="$OUT_ROOT"
while [[ ! -d "$disk_path" ]]; do disk_path="$(dirname -- "$disk_path")"; done
space="$(df -Ph "$disk_path" | awk 'END {print $4}')"
echo "$OUT_ROOT 所在磁盘可用空间 $space"
if [[ "$mode" != rebuild ]]; then
  echo '无外网时板端绝对时间可能不准。采集链路会暂停 chronyd，收尾后恢复对时。'
fi
case "$mode" in
  handheld) echo "$handheld_hint" ;;
  flight) echo "$flight_hint" ;;
esac
if (( managed )); then
  "$bin" "${args[@]}"
else
  exec "$bin" "${args[@]}"
fi
