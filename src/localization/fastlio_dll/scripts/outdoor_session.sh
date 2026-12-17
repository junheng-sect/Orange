# shellcheck shell=bash
# Outdoor recording session owns only its own processes and logs.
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
# 子进程各开一个会话（终端的 Ctrl+C 绕不到它们，由本脚本统一转发），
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

nt_ground_stop() { timeout 8 python3 -B "$PROBE" ground-stop; }
