# shellcheck shell=bash
# ==============================================================================
# 导航实飞测试的公共部分：由 scripts/nav_testN.sh source，不单独运行。
# 每个测试脚本定义 TEST_NAME、test_desc（一行说明）、test_arg（自己的选项）、run_test（测试动作），再调 nav_test_main "$@"。
#
# 公共选项：
#   --preview          只预览：导航不发飞控；旧测试膨胀 0.2 / 0.15 m，indoor1 保持实飞 0.4 / 0.3 m
#   --map DIR          无人机地图（各测试指定默认值；旧测试默认室外图）
#   --reloc-config F   重定位配置（各测试指定默认值；旧测试默认 outdoor.yaml）
#   --map-frame F      world map 标定（各测试指定默认值；旧测试默认 map_frame_outdoor.yaml）
#   --nav-config F     导航配置（各测试指定默认值；旧测试默认 outdoor_nav.yaml）
#   --show-dll-config   只显示本次任务的旁路与录包配置，随后退出
#   --no-dll            本次跳过 DLL 旁路对照
#   --record-raw-lidar  本次额外录原始 /livox/lidar，供重新回放和静止 ICP
#   --record-nav-cloud  本次额外录 /drone_nav/cloud，供避障复盘和 EGO 重放
#   --ev-mode MODE     转给 fusion.sh：外部定位送飞控的方式，pose（默认，只发位姿）/ odom（位姿 + 速度，
#                      要 MAVROS 用 MAVLink2、飞控 EKF2_EV_CTRL 带速度位 bit2）。只能开机时选，测试中途不能换
#   --live-grid-only   跳过先验栅格，仅用当前测试的实时观测
#   --allow-unsynced-clock  转给 fusion.sh：不等对时（没外网时用）
#   -h|--help          帮助
#
# 流程：检查 → 载入地图缓存 → fusion.sh（雷达 + FAST-LIO + 重力桥送飞控 + RC 通道 6 录包）
#   → 重定位 + car_bridge（world map）→ 导航（EGO + 网关）→ run_test（各测试自己定义）→ 等 Ctrl+C 收尾。
# 从起 fusion 到「已定位」飞机放在起飞点别动；之后才解锁起飞。
# 飞机还在解锁状态时 Ctrl+C 不收尾（停链路会断飞控的外部定位），降落上锁后再 Ctrl+C。
# 不在 tmux 里会自己开 tmux 会话 nav：ssh 断了也接着跑，回来 tmux attach -t nav。
# 每次的日志、RC 包（bag 和飞控 ulog 都由通道 6 触发）、目标记录在 ~/test_data/nav_test/<时间>_<测试名>/。
# ==============================================================================
set -o pipefail
NT_PIPELINE=0

NT_DIR="$(cd "$(dirname -- "$(realpath -e -- "${BASH_SOURCE[0]}")")" && pwd)"
DIR="$(cd "$NT_DIR/.." && pwd)"
WS="$(cd "$DIR/.." && pwd)"
NT_FUSION_COMMAND=("$DIR/fusion.sh" --no-winch)
ROS_SETUP="/opt/ros/noetic/setup.bash"
WS_SETUP="$WS/devel/setup.bash"
MAP_ROOT="$HOME/test_data/mapping"

nt_help() {
  awk 'NR>2 && /^# =+$/{exit} NR>2{sub(/^# ?/, ""); print}' "$NT_SCRIPT"
  echo
  awk 'NR>2 && /^# =+$/{exit} NR>2{sub(/^# ?/, ""); print}' "${BASH_SOURCE[0]}"
}

log()  { printf '[%s] %s\n' "$(date +%H:%M:%S)" "$*" | tee -a "$LOG"; }
ok()   { printf '[%s] [ OK ] %s\n' "$(date +%H:%M:%S)" "$*" | tee -a "$LOG"; }
warn() { printf '[%s] [WARN] %s\n' "$(date +%H:%M:%S)" "$*" | tee -a "$LOG"; }
err()  { NT_LAST_ERROR="$*"; printf '[%s] [FAIL] %s\n' "$(date +%H:%M:%S)" "$*" | tee -a "$LOG" >&2; }
hr()   { printf '%s\n' "----------------------------------------------------------------" | tee -a "$LOG"; }

# The task owns both sets of logs. A nested fusion writes here and the parent archives
# once all writers have stopped. The separate PID directory is never archived.
nt_open_logs() {
  ORANGE_NAV_LOG_ROOT=$(mktemp -d /dev/shm/nav_test_logs.XXXXXX) || return 1
  NT_LOG_DIR="$ORANGE_NAV_LOG_ROOT/task"
  export ORANGE_NAV_LOG_ROOT ROS_LOG_DIR="$NT_LOG_DIR/ros_log"
  mkdir -p -- "$ROS_LOG_DIR" || return 1
  if [ "${NT_TMP_TASK_LOG:-0}" = 1 ]; then LOG="$NT_LOG_DIR/nav_test.log"; fi
  log "实时子进程日志：$NT_LOG_DIR（收尾归档至 $OUT）"
}

nt_archive_logs() {
  python3 -B "$DIR/archive_runtime_logs.py" "$ORANGE_NAV_LOG_ROOT" --task "$OUT" --fusion "$WS/logs/fusion"
}

# ---------------------------------------------------------------- 子进程 ----
# 同 reloc_test.sh：子进程各开一个会话（终端的 Ctrl+C 绕不到它们，由本脚本统一转发），
# pid 文件里记「PID + 启动时刻」，收尾时核对身份，PID 被复用也不会误停别的进程。
STARTED=" "
proc_starttime() {
  local _s; _s="$(cat "/proc/$1/stat" 2>/dev/null)" || return 1
  _s="${_s##*)}"
  # shellcheck disable=SC2086
  set -- $_s; [ "$#" -ge 20 ] || return 1; printf '%s\n' "${20}"
}
child_pid() { # child_pid <pidfile>：核得上身份才输出 PID
  case "$STARTED" in *" $1 "*) ;; *) return 1 ;; esac
  local _pid _st; read -r _pid _st <"$1" 2>/dev/null || return 1
  [ -n "$_pid" ] && kill -0 "$_pid" 2>/dev/null || return 1
  [ "$(proc_starttime "$_pid")" = "$_st" ] || return 1
  printf '%s\n' "$_pid"
}
start_child() { # start_child <pidfile> <logfile> <命令...>
  local _pf="$1" _lf="$2"; shift 2
  STARTED="$STARTED$_pf "
  setsid --wait bash -c '
    _pf="$1"; shift; _cmd=("$@")
    _s="$(cat /proc/$$/stat 2>/dev/null)"; _s="${_s##*)}"; set -- $_s
    printf "%s %s\n" "$$" "${20:-}" >"$_pf"
    exec "${_cmd[@]}"
  ' _ "$_pf" "$@" 199>&- </dev/null >"$_lf" 2>&1 &
  NT_CHILD_JOB=$!
  local _i=0
  while [ "$_i" -lt 50 ] && [ ! -s "$_pf" ]; do sleep 0.1; _i=$((_i + 1)); done
}
# 后台子进程继承的 SIGINT 是「忽略」：fusion.sh 发 TERM（它对 TERM 装了收尾 trap，会把 bag 收尾、恢复对时）；
# roslaunch / rospy 节点自己注册了 SIGINT，发 INT。
stop_child() { # stop_child <pidfile> <名字> <INT|TERM> <最多等几秒>：每 5 s 补发一次；超时只提示，不强杀
  local _pid _i=0
  _pid="$(child_pid "$1")" || return 0
  log "停止$2（pid $_pid）"; kill -"$3" "$_pid" 2>/dev/null
  while child_pid "$1" >/dev/null; do
    sleep 0.5; _i=$((_i + 1))
    [ $((_i % 10)) -eq 0 ] && kill -"$3" "$_pid" 2>/dev/null
    if [ "$_i" -ge $(($4 * 2)) ]; then warn "$2 ${4} s 内没退出（pid $_pid），请手动处理"; return 1; fi
  done
}

fc_armed() { timeout 3 rostopic echo -n1 /mavros/state 2>/dev/null | grep -q '^armed: True'; }

nt_ground_stop() { timeout 8 python3 -B "$NT_DIR/test12_state.py" ground-stop; }

nt_confirm_cleanup_ground() {
  nt_ground_stop && return 0
  warn "收尾被拒：等待飞控确认已着地并上锁，保留正在运行的链路"
  [[ $1 == force ]] || return 1
  # A failed bringup must neither tear down the airborne stack nor resume startup.
  until nt_ground_stop; do sleep 2; done
}

# ---------------------------------------------------------------- 收尾 ------
SHUTTING_DOWN=0
finish() { # finish <退出码> [force]：信号触发时飞机还解锁着就不收尾；启动失败、链路掉了用 force
  local _code="$1" _ground_guard=0
  [ "$SHUTTING_DOWN" -eq 1 ] && return
  SHUTTING_DOWN=1
  if [ "${2:-}" != force ] && { [ -n "${WAREHOUSE_TASK_ID:-}" ] || [ "${NT_GROUND_CLEANUP:-0}" = 1 ]; }; then
    _ground_guard=1
  elif [[ ${NT_GROUND_CLEANUP:-0} == 1 && ${2:-} == force ]] && {
    child_pid "$PF_FUSION" >/dev/null || child_pid "$PF_RELOC" >/dev/null ||
    child_pid "$PF_CAR" >/dev/null || child_pid "$PF_NAV" >/dev/null; }; then
    _ground_guard=1
  elif [ "${2:-}" != force ] && fc_armed; then
    echo; warn "飞机还在解锁状态，不收尾（停链路会断飞控的外部定位）。降落上锁后再 Ctrl+C"
    SHUTTING_DOWN=0
    return
  fi
  if (( _ground_guard )) && ! nt_confirm_cleanup_ground "${2:-}"; then
    SHUTTING_DOWN=0
    return
  fi
  if [ -n "${WAREHOUSE_RUNNER_PID:-}" ]; then
    kill -INT -- "-$WAREHOUSE_RUNNER_PID" 2>/dev/null || true
    local _waited=0
    while kill -0 -- "-$WAREHOUSE_RUNNER_PID" 2>/dev/null && [ "$_waited" -lt 30 ]; do
      sleep 0.2
      _waited=$((_waited + 1))
    done
    if kill -0 -- "-$WAREHOUSE_RUNNER_PID" 2>/dev/null; then
      kill -TERM -- "-$WAREHOUSE_RUNNER_PID" 2>/dev/null || true
    fi
  fi
  hr; log "收尾（只停本次启动的进程，常驻 roscore / MAVROS 不动）"
  local _cleanup_ok=1
  if [[ -n ${PF_EV_CHECK:-} ]]; then stop_child "$PF_EV_CHECK" "EV 参数探针" TERM 5 || _cleanup_ok=0; fi
  if [[ -n ${PF_WAIT_ODOM:-} ]]; then stop_child "$PF_WAIT_ODOM" "里程计探针" TERM 5 || _cleanup_ok=0; fi
  if [[ -n ${EV_JOB:-} ]] && ! child_pid "$PF_EV_CHECK" >/dev/null; then wait "$EV_JOB" 2>/dev/null || true; fi
  if [[ -n ${ODOM_JOB:-} ]] && ! child_pid "$PF_WAIT_ODOM" >/dev/null; then wait "$ODOM_JOB" 2>/dev/null || true; fi
  if declare -F test_cleanup >/dev/null; then
    test_cleanup || _cleanup_ok=0
  fi
  # Camera/runner cleanup can take seconds. Recheck before releasing the flight chain.
  if (( _ground_guard )) && ! nt_confirm_cleanup_ground "${2:-}"; then
    SHUTTING_DOWN=0
    return
  fi
  if [[ -n ${PF_GATEWAY:-} ]]; then stop_child "$PF_GATEWAY" "网关" INT 10 || _cleanup_ok=0; fi
  if [[ -n ${PF_STAGE:-} ]]; then stop_child "$PF_STAGE" "启动探针" TERM 5 || _cleanup_ok=0; fi
  stop_child "$PF_NAV" "导航" INT 20 || _cleanup_ok=0
  stop_child "$PF_CAR" "car_bridge" INT 10 || _cleanup_ok=0
  if (( NT_DLL )); then stop_child "$PF_DLL" "DLL 旁路" INT 15 || _cleanup_ok=0; fi
  stop_child "$PF_RELOC" "重定位节点" INT 10 || _cleanup_ok=0
  stop_child "$PF_FUSION" "定位链路 fusion.sh（录包收尾、恢复对时）" TERM 60 || _cleanup_ok=0
  if (( _cleanup_ok )) && nt_archive_logs; then
    if [ "${NT_TMP_TASK_LOG:-0}" = 1 ]; then LOG="$OUT/nav_test.log"; fi
    rm -rf "$RUN_DIR"
  else
    warn "日志暂未归档：$ORANGE_NAV_LOG_ROOT（进程身份文件：$RUN_DIR）"
    _cleanup_ok=0
    _code=1
  fi
  # 测完常直接断电：包的索引还在页缓存里就会丢
  log "写盘（sync）……"; sync
  hr
  local _b; for _b in "$OUT"/*.bag; do [ -f "$_b" ] && log "包：$_b（$(du -h "$_b" | cut -f1)）"; done
  for _b in "$OUT"/goal_*.json; do [ -f "$_b" ] && log "目标记录：$_b"; done
  log "全部记录：$OUT"
  if declare -F test_after_cleanup >/dev/null; then
    if [ "$_cleanup_ok" -eq 1 ]; then
      test_after_cleanup || { echo "归档索引失败，原始文件在 $OUT" >&2; _code=1; }
      # The indexed logs are immutable from here on.
      if [ -n "${WAREHOUSE_TASK_ID:-}" ] && [ "$_code" -eq 130 ]; then echo "[ OK ] 网页任务已收尾"; fi
    else
      echo "子进程或日志尚未收尾，暂不索引 $OUT" >&2
      _code=1
    fi
  elif [ -n "${WAREHOUSE_TASK_ID:-}" ] && [ "$_cleanup_ok" -eq 1 ] && [ "$_code" -eq 130 ]; then
    ok "网页任务已收尾"
  fi
  if [ "${NAV_TEST_IN_TMUX:-0}" = 1 ]; then read -r -p "按回车关闭这个 tmux 会话 " _ </dev/tty; fi
  exit "$_code"
}

# Read the EGO launch limits; task overrides may only tighten the navigation hard limits.
nt_ego_limits() { python3 -B "$NT_DIR/preflight_probe.py" ego-limits "$@"; }

nt_write_nav_config() { python3 -B "$NT_DIR/preflight_probe.py" write-config "$@"; }

# wait can be interrupted by a signal whose ground-cleanup guard declines to stop.
nt_wait_job() {
  local job=$1 rc
  while :; do
    wait "$job"; rc=$?
    if (( rc <= 128 )) || ! kill -0 "$job" 2>/dev/null; then return "$rc"; fi
  done
}

nt_gate_ev() {
  [[ -n ${EV_JOB:-} ]] || return 0
  local rc value
  nt_wait_job "$EV_JOB"; rc=$?
  EV_JOB=""
  value=$(tail -n 1 "$NT_LOG_DIR/ev_ctrl.log")
  case $rc in
    0|2)
      if ! [[ $value =~ ^-?[0-9]+$ ]]; then err "EKF2_EV_CTRL 探针返回无效结果"; return 1; fi
      if (( rc == 2 )); then
        err "飞控 EKF2_EV_CTRL=$value 没有速度位（bit2），odom 方式发的速度不会被融合；改成带 bit2（如 15）或用 --ev-mode pose"
        return 1
      fi
      ok "飞控 EKF2_EV_CTRL=$value，融合外部速度" ;;
    1|124)
      if [[ $rc == 1 && $value != unavailable ]]; then err "EKF2_EV_CTRL 探针异常退出，看 $NT_LOG_DIR/ev_ctrl.log"; return 1; fi
      if [[ -n ${WAREHOUSE_TASK_ID:-} ]]; then
        err "读不到飞控 EKF2_EV_CTRL，无法确认外部速度融合，未启动导航"; return 1
      fi
      warn "读不到飞控 EKF2_EV_CTRL，没法确认飞控会融合外部速度" ;;
    *) err "EKF2_EV_CTRL 探针异常退出（$rc），看 $NT_LOG_DIR/ev_ctrl.log"; return 1 ;;
  esac
}

nt_check_chain() { # 每次发目标前确认链路还在
  child_pid "$PF_FUSION" >/dev/null || { err "定位链路 fusion.sh 已退出，看 $NT_LOG_DIR/fusion.log"; return 1; }
  child_pid "$PF_RELOC" >/dev/null || { err "重定位节点已退出，看 $NT_LOG_DIR/reloc.log"; return 1; }
  if [[ -n ${PF_GATEWAY:-} ]]; then
    child_pid "$PF_GATEWAY" >/dev/null || { err "网关已退出，看 $NT_LOG_DIR/gateway.log"; return 1; }
  fi
  child_pid "$PF_NAV" >/dev/null || { err "导航已退出，看 $NT_LOG_DIR/nav.log"; return 1; }
}

# These deployed task IDs keep their original recording and process footprint.
# New map-based tasks using nav_test_main inherit the optional DLL observer.
nt_default_dll() {
  case "$1" in
    test[1-9]|test10|test11|test_indoor[1-4]) return 1 ;;
    *) return 0 ;;
  esac
}

nav_test_main() {
  NT_SCRIPT="$(realpath -e -- "$0")"
  MAP="${DEFAULT_MAP:-$MAP_ROOT/20261105_114605_outdoor}"
  RELOC_CONFIG="${DEFAULT_RELOC_CONFIG:-$WS/src/localization/drone_relocalization/config/outdoor.yaml}"
  MAP_FRAME="${DEFAULT_MAP_FRAME:-$WS/src/localization/car_bridge/config/map_frame_outdoor.yaml}"
  NAV_CONFIG="${DEFAULT_NAV_CONFIG:-$NT_DIR/outdoor_nav.yaml}"
  PREVIEW_RADIUS="${DEFAULT_PREVIEW_RADIUS:-0.2}"
  PREVIEW_HALF_HEIGHT="${DEFAULT_PREVIEW_HALF_HEIGHT:-0.15}"
  PREVIEW=0; LIVE_GRID_ONLY=0; EV_MODE="${DEFAULT_EV_MODE:-pose}"; FUSION_ARGS=()
  NT_DLL=0; NT_RAW_LIDAR=0
  if nt_default_dll "$TEST_NAME"; then NT_DLL=1; fi
  local _show_dll=0
  local _orig=("$@")
  while [ $# -gt 0 ]; do
    SHIFT=1
    case "$1" in
      --preview) PREVIEW=1 ;;
      --no-dll) NT_DLL=0 ;;
      --show-dll-config) _show_dll=1 ;;
      --record-nav-cloud) export RC_RECORD_NAV_CLOUD=true ;;
      --record-raw-lidar) NT_RAW_LIDAR=1 ;;
      --live-grid-only) LIVE_GRID_ONLY=1 ;;
      --map) MAP="${2:-}"; SHIFT=2 ;;
      --reloc-config) RELOC_CONFIG="${2:-}"; SHIFT=2 ;;
      --map-frame) MAP_FRAME="${2:-}"; SHIFT=2 ;;
      --nav-config) NAV_CONFIG="${2:-}"; SHIFT=2 ;;
      --ev-mode) EV_MODE="${2:-}"; SHIFT=2 ;;
      --allow-unsynced-clock) FUSION_ARGS+=(--allow-unsynced-clock) ;;
      -h|--help) nt_help; exit 0 ;;
      *) if ! test_arg "$@"; then echo "未知参数: $1（-h 看用法）" >&2; exit 2; fi ;;
    esac
    [ "$#" -ge "$SHIFT" ] || { echo "$1 后面缺参数值" >&2; exit 2; }
    shift "$SHIFT"
  done
  case "$EV_MODE" in pose|odom) ;; *) echo "--ev-mode 只能是 pose 或 odom" >&2; exit 2 ;; esac

  if (( _show_dll )); then
    local _dll_text=关闭 _raw_text="沿用录包配置（默认关闭）"
    if (( NT_DLL )); then _dll_text="开启（只作对照）"; fi
    if (( NT_RAW_LIDAR )); then _raw_text="开启"; fi
    printf '%s\n' "任务：$TEST_NAME" "主定位先验图：$MAP" "DLL 旁路：$_dll_text" "原始雷达：$_raw_text" "导航点云录包：${RC_RECORD_NAV_CLOUD:-沿用录包配置（默认关闭）}"
    return 0
  fi

  # ssh 断开不能把测试停在半路（飞机可能还在天上）：不在 tmux 里就开一个会话再跑自己
  if [ -z "${TMUX:-}" ] && [ -t 0 ] && command -v tmux >/dev/null 2>&1; then
    if tmux has-session -t nav 2>/dev/null; then
      echo "已有 tmux 会话 nav（上一次的测试），接回去；要重新开始先在里面 Ctrl+C、按回车关掉它"
      exec tmux attach -t nav
    fi
    exec tmux new-session -s nav "NAV_TEST_IN_TMUX=1 $(printf '%q ' "$NT_SCRIPT" "${_orig[@]}")"
  fi

  MAP="$(cd "$MAP" 2>/dev/null && pwd)" || { echo "地图目录不存在" >&2; exit 2; }
  if declare -F test_preflight >/dev/null; then
    test_preflight || exit 2
  fi
  exec 199>"/tmp/mid360s-nav-test-$(id -u).lock"
  flock -n 199 || { echo "已有导航测试运行，请先收尾" >&2; exit 1; }
  OUT="$HOME/test_data/nav_test/$(date +%Y%m%d_%H%M%S)_$TEST_NAME"
  if [ -n "${WAREHOUSE_TASK_ID:-}" ]; then OUT="$OUT-${WAREHOUSE_TASK_ID:0:8}"; fi
  if [ -n "${NT_RUN_SUFFIX:-}" ]; then OUT="$OUT-$NT_RUN_SUFFIX"; fi
  mkdir -p "$OUT"
  LOG="$OUT/nav_test.log"
  nt_open_logs || exit 1
  RUN_DIR="$(mktemp -d /tmp/nav_test.XXXXXX)"
  PF_FUSION="$RUN_DIR/fusion.pid"; PF_RELOC="$RUN_DIR/reloc.pid"; PF_CAR="$RUN_DIR/car.pid"; PF_NAV="$RUN_DIR/nav.pid"
  PF_DLL="$RUN_DIR/dll.pid"
  PF_EV_CHECK="$RUN_DIR/ev.pid"; PF_WAIT_ODOM="$RUN_DIR/wait_odom.pid"
  EV_JOB=""; ODOM_JOB=""
  trap 'finish 130' INT
  if [ -n "${WAREHOUSE_TASK_ID:-}" ]; then
    trap 'finish 130' TERM
  else
    trap 'finish 143' TERM
  fi
  trap 'finish 129' HUP

  if declare -F test_setup_runtime >/dev/null; then test_setup_runtime || { finish 1 force; }; fi
  nt_bringup
  if (( NT_DLL )); then
    log "定位已就绪，异步启动 DLL 旁路（日志 $NT_LOG_DIR/dll.log）"
    start_child "$PF_DLL" "$NT_LOG_DIR/dll.log" nice -n 10 env OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 \
      "$NT_DIR/start_dll_observer.sh" "$MAP" "$RELOC_CONFIG" "$OUT" || warn "DLL 旁路未启动"
  fi
  if [[ -n ${WARM_JOB:-} ]]; then
    nt_check_chain || finish 1 force
    touch "$RUN_DIR/release" || finish 1 force
    nt_wait_job "$WARM_JOB"
  elif [ -n "${WAREHOUSE_TASK_ID:-}" ]; then
    # The web supervisor signals only this shell. A separate job group lets
    # finish() check landed and disarmed before interrupting the flight runner.
    set -m
    (run_test) 199>&- </dev/null &
    WAREHOUSE_RUNNER_PID=$!
    set +m
    while kill -0 "$WAREHOUSE_RUNNER_PID" 2>/dev/null; do
      wait "$WAREHOUSE_RUNNER_PID"
    done
    unset WAREHOUSE_RUNNER_PID
  else
    run_test
  fi
  hr; log "测试动作结束。链路继续运行（飞控仍在收外部定位）。着地上锁后可收尾"
  local _nav_gone=0
  while :; do
    sleep 2
    child_pid "$PF_FUSION" >/dev/null || { err "定位链路 fusion.sh 已退出，看 $NT_LOG_DIR/fusion.log"; finish 1 force; }
    if [ "${NT_MANUAL_FLIGHT:-0}" = 0 ] && [ "$_nav_gone" -eq 0 ] && ! child_pid "$PF_NAV" >/dev/null; then warn "导航已退出，看 $NT_LOG_DIR/nav.log"; _nav_gone=1; fi
  done
}

# ---------------------------------------------------------------- 启动 ------
nt_launch_reloc() {
  hr; log "步骤 3/4：重定位 + world map（第一个窗口算 6～12 s，第二个窗口确认 1～3 s）。继续别动"
  local opts=() launch=(rosrun)
  if (( ${NT_PIPELINE:-0} )); then
    opts+=(--pipeline --search-workers 4)
    launch=(env OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 rosrun)
  fi
  start_child "$PF_RELOC" "$NT_LOG_DIR/reloc.log" "${launch[@]}" drone_relocalization relocalize --map "$MAP" --config "$RELOC_CONFIG" --save "$OUT" "${opts[@]}"
  local car_args=()
  if [[ -n ${NT_CAR_ENDPOINT:-} ]]; then car_args+=("car_rosbridge:=$NT_CAR_ENDPOINT"); fi
  if [ -n "$MAP_FRAME" ]; then start_child "$PF_CAR" "$NT_LOG_DIR/car_bridge.log" roslaunch car_bridge car_bridge.launch drone_map:="$MAP" frames:="$MAP_FRAME" "${car_args[@]}"; fi
}

# The resolved config, limits and prior-grid identity are local to nt_bringup.
nt_launch_navigation() {
  local _nav_args=(config:="$runtime_config" enable_output:=true max_vel:="$_max_vel" max_acc:="$_max_acc" max_vel_z:="$_max_vel_z" max_acc_z:="$_max_acc_z")
  [ "$PREVIEW" -eq 1 ] && _nav_args=(config:="$runtime_config" enable_output:=false radius:="$PREVIEW_RADIUS" half_height:="$PREVIEW_HALF_HEIGHT" max_vel:="$_max_vel" max_acc:="$_max_acc" max_vel_z:="$_max_vel_z" max_acc_z:="$_max_acc_z")
  _nav_args+=(prior_grid_file:="$_prior_file" prior_map_sha256:="$_prior_map_sha")
  [[ "$TEST_NAME" != test_indoor[456] ]] || _nav_args+=(allow_short_goals:=true)
  [ "$TEST_NAME" != test_indoor3_3 ] || _nav_args+=(allow_short_goals:=true)
  if declare -F test_navigation_args >/dev/null; then test_navigation_args; fi
  if (( ${NT_PIPELINE:-0} )); then _nav_args+=(start_gateway:=false); fi
  start_child "$PF_NAV" "$NT_LOG_DIR/nav.log" roslaunch drone_navigation navigation.launch "${_nav_args[@]}"
}

# Monitor every running stage while a short-lived probe is waiting. Consume
# each completed probe once so a later stage cannot hide its failure.
nt_watch_startup() {
  local entry reason
  for entry in "$PF_FUSION" "$PF_RELOC" "${PF_SCAN_CAMERA:-}" "${PF_WARM:-}" "${PF_GATEWAY:-}"; do
    [[ -z $entry ]] || child_pid "$entry" >/dev/null || { err "启动子进程已退出：${entry##*/}"; return 1; }
  done
  if [[ -n $MAP_FRAME ]]; then child_pid "$PF_CAR" >/dev/null || { err "car_bridge 已退出"; return 1; }; fi
  if [[ -n ${WARM_JOB:-} ]]; then child_pid "$PF_NAV" >/dev/null || { err "导航预热已退出"; return 1; }; fi
  if [[ -n ${CAM_JOB:-} ]] && ! kill -0 "$CAM_JOB" 2>/dev/null; then
    if ! nt_wait_job "$CAM_JOB"; then
      reason=$(tail -n 1 "$NT_LOG_DIR/camera_probe.log")
      err "巡检相机预检失败：$reason"; return 1
    fi
    CAM_JOB=""
  fi
  if [[ -n ${EV_JOB:-} ]] && ! kill -0 "$EV_JOB" 2>/dev/null; then nt_gate_ev || return 1; fi
}

nt_watch_job() {
  while kill -0 "$1" 2>/dev/null; do
    nt_watch_startup || finish 1 force
    sleep .1
  done
  nt_watch_startup || finish 1 force
  nt_wait_job "$1"
}

nt_bringup() {
  hr; log "导航实飞 $TEST_NAME：$(test_desc)（记录：$OUT）"
  log "地图 $MAP"; log "重定位配置 $RELOC_CONFIG"; log "world map 标定 $MAP_FRAME"; log "导航配置 $NAV_CONFIG"
  log "外部定位送飞控：$([ "$EV_MODE" = odom ] && echo 'odom（位姿 + 速度）' || echo 'pose（只发位姿）')"
  [ "$PREVIEW" -eq 1 ] && warn "只预览：导航不发飞控（enable_output=false），膨胀 ${PREVIEW_RADIUS} / ${PREVIEW_HALF_HEIGHT} m"
  local _f
  for _f in "$ROS_SETUP" "$WS_SETUP" "$MAP/map_world.pcd" "$MAP/meta.json" "$RELOC_CONFIG" ${MAP_FRAME:+"$MAP_FRAME"} "$NAV_CONFIG" \
            "$DIR/fusion.sh" "$NT_DIR/nav_forward.py"; do
    [ -f "$_f" ] || { err "缺少 $_f"; finish 1 force; }
  done
  source "$ROS_SETUP" && source "$WS_SETUP" || { err "无法加载 $WS_SETUP"; finish 1 force; }
  local _prior_file="" _prior_map_sha="" runtime_config="$OUT/navigation.resolved.yaml"
  local _max_vel _max_acc _max_vel_z _max_acc_z
  local probe="$NT_DIR/preflight_probe.py"
  local _pf_args=(--map "$MAP" --config "$NAV_CONFIG" --reloc-config "$RELOC_CONFIG"
                  --output "$runtime_config" --error-file "$RUN_DIR/preflight.error" --task "$TEST_NAME" --height "${HEIGHT:-}" --ev-mode "$EV_MODE")
  if (( LIVE_GRID_ONLY )); then _pf_args+=(--live-grid-only); else _prior_file="$MAP/prior_grid.bin"; fi
  if (( PREVIEW )); then _pf_args+=(--preview); fi
  if declare -F test_preflight_args >/dev/null; then test_preflight_args; fi
  source "$DIR/ros_net.sh" || { err "ROS 核心地址不在（nmcli con up ros-core）"; finish 1 force; }
  flock -n /tmp/mid360s_fusion.lock true || { err "fusion.sh / start_handheld_test.sh 已在运行，先停掉"; finish 1 force; }
  if ! python3 -B "$probe" preflight "${_pf_args[@]}" >"$RUN_DIR/preflight.json" 2> >(tee -a "$LOG" >&2); then
    local reason="启动预检失败，详见 $LOG"
    if [[ -s "$RUN_DIR/preflight.error" ]]; then reason=$(<"$RUN_DIR/preflight.error"); fi
    err "$reason"; finish 1 force
  fi
  if ! read -r _prior_map_sha _max_vel _max_acc _max_vel_z _max_acc_z < <(
    python3 -B -c 'import json,sys; r=json.load(open(sys.argv[1])); print(r["prior_map_sha"] or "-", *r["limits"])' "$RUN_DIR/preflight.json"
  ) || [[ -z $_max_acc_z ]]; then err "启动探针结果无效"; finish 1 force; fi
  if (( LIVE_GRID_ONLY )); then _prior_map_sha=""; fi
  if [[ $EV_MODE == odom ]]; then
    start_child "$PF_EV_CHECK" "$NT_LOG_DIR/ev_ctrl.log" timeout 45 python3 -B "$probe" check-ev-ctrl
    EV_JOB=$NT_CHILD_JOB
  fi

  if declare -F test_bringup >/dev/null && ! test_bringup; then
    err "测试设备未就绪"; finish 1 force
  fi

  hr; log "步骤 2/4：启动定位链路 fusion.sh（位姿送飞控，通道 6 录包到本次目录）。飞机放好别动"
  local _record_env=("NAV_TEST_DLL_TASK=")
  if (( NT_DLL )); then _record_env=("NAV_TEST_DLL_TASK=$TEST_NAME"); fi
  if (( NT_RAW_LIDAR )); then _record_env+=("RC_RECORD_RAW_CLOUD=true"); fi
  if (( ${NT_PIPELINE:-0} )); then _record_env+=("NT_FUSION_RECEIPT=$RUN_DIR/preflight.json"); fi
  start_child "$PF_FUSION" "$NT_LOG_DIR/fusion.log" env "${_record_env[@]}" "${NT_FUSION_COMMAND[@]}" --no-camera --bag-dir "$OUT" --bag-prefix "$TEST_NAME" --ev-mode "$EV_MODE" "${FUSION_ARGS[@]}"
  local _odom_rc
  start_child "$PF_WAIT_ODOM" "$NT_LOG_DIR/wait_odom.log" python3 -B "$probe" wait-odom "$PF_FUSION"
  ODOM_JOB=$NT_CHILD_JOB
  if (( ${NT_PIPELINE:-0} )); then
    nt_launch_reloc
    nt_watch_job "$ODOM_JOB"; _odom_rc=$?
  else
    nt_wait_job "$ODOM_JOB"; _odom_rc=$?
  fi
  ODOM_JOB=""
  case $_odom_rc in
    0) ;;
    2) err "180 s 内没有 /fastlio/odom_world，看 $NT_LOG_DIR/fusion.log"; finish 1 force ;;
    *) err "fusion.sh 或首帧探针已退出，最后几行："; tail -n 8 "$NT_LOG_DIR/fusion.log" | tee -a "$LOG"; finish 1 force ;;
  esac
  ok "FAST-LIO 和重力桥已输出（/fastlio/odom_world）"

  if (( ${NT_PIPELINE:-0} )); then
    nt_launch_navigation
    test_warm_runner
  elif declare -F test_after_fusion >/dev/null && ! test_after_fusion; then
    err "定位启动后测试设备未就绪"; finish 1 force
  fi

  if (( ! ${NT_PIPELINE:-0} )); then nt_launch_reloc; fi
  cat >"$RUN_DIR/wait_reloc.py" <<'PY'
import json, math, os, sys, time
import rospy
from std_msgs.msg import String
from geometry_msgs.msg import PoseStamped
pid, logf = int(sys.argv[1]), open(sys.argv[2], 'a')
def out(s):
    line = '[%s] %s' % (time.strftime('%H:%M:%S'), s)
    print(line, flush=True); logf.write(line + '\n'); logf.flush()
st = dict(key=None, valid=False, state=None, pose=None)
def on_status(m):
    s = json.loads(m.data); st['valid'] = bool(s.get('valid')); st['state'] = s.get('state')
    key = (s.get('state'), s.get('why'))
    if key != st['key']:
        st['key'] = key
        out('重定位 %s：%s（已搜索 %d 次，确认 %d 次）' % (s.get('state'), s.get('why'), s.get('attempts', 0), s.get('confirmations', 0)))
def on_result(m):
    r = json.loads(m.data)
    if 'drone_map' not in r:
        if 'secs' in r: out('搜索结果：拒绝｜原因：%s' % r.get('why', ''))
        return
    p = r['drone_map']
    tag = '已确认' if r.get('confirmed') else ('可信候选，等下一个窗口确认' if r.get('candidate_ok') else '拒绝')
    out('搜索结果：%s｜位置 x=%.3f y=%.3f z=%.3f m（离原点水平 %.2f m）｜内点率 %.3f 残差 %.1f cm 歧义 %.2f｜算了 %.1f s%s' % (
        tag, p[0], p[1], p[2], math.hypot(p[0], p[1]), r.get('fitness', 0), 100 * r.get('rmse', 0), r.get('amb3d', 0),
        r.get('secs', 0), '' if r.get('candidate_ok') else '｜原因：' + r.get('why', '')))
def on_pose(m):
    st['pose'] = m
rospy.init_node('nav_test_wait_reloc', anonymous=True, disable_signals=True)
rospy.Subscriber('/drone_reloc/status', String, on_status, queue_size=10)
rospy.Subscriber('/drone_reloc/result', String, on_result, queue_size=10)
rospy.Subscriber('/drone_reloc/pose', PoseStamped, on_pose, queue_size=1)
t0 = time.monotonic()
try:
    while True:
        time.sleep(0.5)
        if st['valid'] and st['state'] == 'LOCALIZED' and st['pose'] is not None:
            p, q = st['pose'].pose.position, st['pose'].pose.orientation
            yaw = math.degrees(math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))
            out('已定位：drone_map x=%.3f y=%.3f z=%.3f m，航向 %.1f°（0° = 建图时机头），离原点水平 %.2f m' % (
                p.x, p.y, p.z, yaw, math.hypot(p.x, p.y)))
            sys.exit(0)
        try:
            os.kill(pid, 0)
        except OSError:
            out('重定位节点退出了（3 次都没确认、超时或输入断流）'); sys.exit(1)
        if time.monotonic() - t0 > 150:
            out('150 s 没定位成功'); sys.exit(2)
except KeyboardInterrupt:
    sys.exit(130)
PY
  local _rpid; _rpid="$(child_pid "$PF_RELOC")" || { err "重定位节点没起来，看 $NT_LOG_DIR/reloc.log"; finish 1 force; }
  if (( ${NT_PIPELINE:-0} )); then
    PF_STAGE="$RUN_DIR/reloc_wait.pid"
    start_child "$PF_STAGE" "$NT_LOG_DIR/wait_reloc.log" python3 "$RUN_DIR/wait_reloc.py" "$_rpid" "$LOG"
    nt_watch_job "$NT_CHILD_JOB" || { err "重定位没成功，看 $NT_LOG_DIR/reloc.log"; finish 1 force; }
    while [[ -n ${CAM_JOB:-} || -n ${EV_JOB:-} ]]; do nt_watch_startup || finish 1 force; sleep .1; done
  else
    python3 "$RUN_DIR/wait_reloc.py" "$_rpid" "$LOG" || { err "重定位没成功，看 $NT_LOG_DIR/reloc.log"; finish 1 force; }
  fi
  ok "重定位完成；world map 由 car_bridge 发（看 $NT_LOG_DIR/car_bridge.log）"

  nt_gate_ev || finish 1 force
  if [[ "${NT_MANUAL_FLIGHT:-0}" == 1 ]]; then return 0; fi
  hr; log "步骤 4/4：启动导航（EGO + 执行器 + 网关，$([ "$PREVIEW" -eq 1 ] && echo 只预览 || echo 真实输出)）"
  if (( ${NT_PIPELINE:-0} )); then
    PF_GATEWAY="$RUN_DIR/gateway.pid"
    local output=true
    (( PREVIEW )) && output=false
    start_child "$PF_GATEWAY" "$NT_LOG_DIR/gateway.log" roslaunch drone_navigation gateway.launch enable_output:="$output"
    touch "$RUN_DIR/gateway_started" || finish 1 force
  else
    nt_launch_navigation
  fi
  cat >"$RUN_DIR/wait_nav.py" <<'PY'
import json, os, sys, time
import rospy
from std_msgs.msg import Bool, String
pid, preview, require_prior = int(sys.argv[1]), sys.argv[2] == '1', sys.argv[3] == '1'
st = {}
def prior_ready(message):
    st['prior_ready'] = message.data
def on(m, name):
    try:
        st[name] = json.loads(m.data)
    except ValueError:
        pass
rospy.init_node('nav_test_wait_nav', anonymous=True, disable_signals=True)
if require_prior:
    rospy.Subscriber('/drone_nav/prior_grid_ready', Bool, prior_ready, queue_size=1)
for name in ('input_status', 'gateway_status'):
    rospy.Subscriber('/drone_nav/' + name, String, on, callback_args=name, queue_size=5)
t0 = time.monotonic()
try:
    while True:
        time.sleep(0.5)
        i, g = st.get('input_status', {}), st.get('gateway_status')
        if (i.get('state') == 'READY' and g is not None
                and (not require_prior or st.get('prior_ready') is True)):
            if g.get('real_output') is not (not preview):
                print('网关 real_output=%s，和要求的%s不一致（部署检查没过？）' % (g.get('real_output'), '只预览' if preview else '真实输出'), flush=True)
                sys.exit(3)
            sys.exit(0)
        try:
            os.kill(pid, 0)
        except OSError:
            sys.exit(1)
        if time.monotonic() - t0 > 60:
            print('60 s 没就绪：输入 %s，网关 %s，先验就绪 %s' % (i or '无消息', g or '无消息', st.get('prior_ready', '无消息') if require_prior else '跳过'), flush=True)
            sys.exit(2)
except KeyboardInterrupt:
    sys.exit(130)
PY
  local _npid; _npid="$(child_pid "$PF_NAV")" || { err "导航没起来，看 $NT_LOG_DIR/nav.log"; finish 1 force; }
  if (( ${NT_PIPELINE:-0} )); then
    PF_STAGE="$RUN_DIR/nav_wait.pid"
    start_child "$PF_STAGE" "$NT_LOG_DIR/wait_nav.log" python3 "$RUN_DIR/wait_nav.py" "$_npid" "$PREVIEW" "$((1 - LIVE_GRID_ONLY))"
    nt_watch_job "$NT_CHILD_JOB" || { err "导航没就绪：$(tail -n 1 "$NT_LOG_DIR/wait_nav.log")"; finish 1 force; }
  elif ! python3 "$RUN_DIR/wait_nav.py" "$_npid" "$PREVIEW" "$((1 - LIVE_GRID_ONLY))" 2>&1 | tee -a "$LOG"; then
    err "导航没就绪，最后几行："; tail -n 8 "$NT_LOG_DIR/nav.log" | tee -a "$LOG"; finish 1 force
  fi
  ok "导航就绪（输入 READY，网关 $([ "$PREVIEW" -eq 1 ] && echo 只预览 || echo 真实输出)）"
}
