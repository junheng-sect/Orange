#!/usr/bin/env bash
# 系流 test2，车顶起飞、飞机前飞、M65 单目标跟进，停稳对准后降落。
# --height M     相对车顶升高，默认 0.70 m
# --distance M   飞机和小车各自沿初始车头前进的距离，默认 1 m
# --land-vel V   飞机下降速度，默认 0.10 m/s
# --attach-base  附着到常驻底座（stack_ctl.py）运行：核验重定位、切录包会话、地面装参、串行预收；退出不关底座
# --out DIR      --attach-base 模式下指定本趟输出目录（默认自动创建时间戳目录）
# --skip-prewind --attach-base 模式下跳过预收（仅隔离调试使用）
# --no-recorder-session --attach-base 模式下不调用 /recorder/set_session
# --no-car-bag   关闭联飞期间随通道 6 启停的 M65 小车本机录包（默认开启）
# --car-only     仅运行 M65 单车验收
# --car-bag      与 --car-only 联用时按需开启小车本机录包
# --dry-run      只显示本次配置
TEST_NAME=tether_test2
SCRIPTS=$(cd "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
source "$SCRIPTS/nav_test/common.sh"
DEFAULT_MAP="$MAP_ROOT/20261114_101654_indoor_fly_raw_000001"
DEFAULT_NAV_CONFIG="$NT_DIR/indoor_fly_nav.yaml"
DEFAULT_RELOC_CONFIG="$WS/src/localization/drone_relocalization/config/indoor.yaml"
DEFAULT_MAP_FRAME="$WS/src/localization/car_bridge/config/map_frame_indoor_fly.yaml"
DEFAULT_EV_MODE=pose
TETHER_VOXEL_SIZE=0.20
NT_GROUND_CLEANUP=1
entry="$NT_DIR/tether_test2_entry.py"
flight=()
dry=0
car_only=0
car_bag=1
car_only_bag=0
attach_base=0
attach_out=""
skip_prewind=0
no_recorder_session=0
attach_map=""
attach_frames=""
while (( $# )); do
  case "$1" in
    --height|--distance|--land-vel)
      (( $# >= 2 )) || { echo "$1 缺少数值" >&2; exit 2; }
      flight+=("$1" "$2"); shift 2 ;;
    --attach-base) attach_base=1; shift ;;
    --out)
      (( $# >= 2 )) || { echo "$1 缺少路径" >&2; exit 2; }
      attach_out="$2"; shift 2 ;;
    --map)
      (( $# >= 2 )) || { echo "$1 缺少路径" >&2; exit 2; }
      attach_map="$2"; shift 2 ;;
    --frames)
      (( $# >= 2 )) || { echo "$1 缺少路径" >&2; exit 2; }
      attach_frames="$2"; shift 2 ;;
    --skip-prewind) skip_prewind=1; shift ;;
    --no-recorder-session) no_recorder_session=1; shift ;;
    --no-car-bag) car_bag=0; shift ;;
    --car-bag) car_only_bag=1; shift ;;
    --dry-run) dry=1; shift ;;
    --car-only) car_only=1; shift ;;
    --help|-h) sed -n '2,13s/^# //p' "$0"; exit 0 ;;
    *) echo "未知参数 $1" >&2; exit 2 ;;
  esac
done
values=$(python3 -B "$entry" values "${flight[@]}") || exit 2
read -r HEIGHT DISTANCE LAND_VEL <<<"$values"
test_desc() {
  local _cb="开启（随通道 6 同步启停）"
  (( car_bag )) || _cb="关闭"
  echo "定位 $DEFAULT_EV_MODE（仅发送位姿），FAST-LIO 扫描和地图体素 $TETHER_VOXEL_SIZE m，小车本机录包 $_cb"
  echo "移动锚点，上锁预收，车顶升高 $HEIGHT m，悬停 3 s；飞机先飞 $DISTANCE m，M65 单目标跟进 $DISTANCE m，停稳对准后飞机以 $LAND_VEL m/s 慢降"
}
if (( dry )); then
  if (( car_only )); then
    echo "M65 单车原生 map 前进 $DISTANCE m，记录峰速、起步到停稳耗时、停车误差（小车录包：$( (( car_only_bag )) && echo 开启 || echo 关闭 )）"
  else
    test_desc
  fi
  exit 0
fi
if (( car_only )); then
  source "$ROS_SETUP" && source "$WS_SETUP" || exit 1
  car_args=(--distance "$DISTANCE")
  (( car_only_bag )) && car_args+=(--car-bag)
  exec python3 -uB "$entry" car "$DEFAULT_MAP_FRAME" "$HOME/test_data/nav_test/tether_test2_car" "${car_args[@]}"
fi
if (( attach_base )); then
  source "$ROS_SETUP" && source "$WS_SETUP" || exit 1
  _map="${attach_map:-$DEFAULT_MAP}"
  _frames="${attach_frames:-$DEFAULT_MAP_FRAME}"
  OUT="${attach_out:-$HOME/test_data/nav_test/$(date +%Y%m%d_%H%M%S)_$TEST_NAME}"
  prep_args=(
    --map "$_map"
    --reloc-config "$DEFAULT_RELOC_CONFIG"
    --out "$OUT"
    --prefix "$TEST_NAME"
    --height "$HEIGHT"
    --land-vel "$LAND_VEL"
  )
  (( skip_prewind )) && prep_args+=(--skip-prewind)
  (( no_recorder_session )) && prep_args+=(--no-recorder-session)
  # The helper acquires the trip lock before opening logs or changing the base,
  # then execs the flight task. Signals to this entry PID reach either stage.
  exec python3 -uB "$NT_DIR/tether_base_client.py" attach-run "${prep_args[@]}" \
    --distance "$DISTANCE" --frames "$_frames"
fi
NT_CAR_ENDPOINT=$(python3 -B "$entry" endpoint) || exit 1
NT_FUSION_COMMAND=(python3 -uB "$entry" fusion "$DEFAULT_MAP_FRAME" --voxel-size "$TETHER_VOXEL_SIZE")
test_arg() { case "$1" in --height|--distance|--land-vel) SHIFT=2 ;; *) return 1 ;; esac; }
test_preflight_args() { _pf_args+=(--land-vel "$LAND_VEL"); }
test_navigation_args() { _nav_args+=(allow_short_goals:=true); }
test_preflight() { python3 -B "$NT_DIR/nav_indoor3.py" --verify-map "$MAP"; }
test_after_fusion() {
  (( car_bag )) || return 0
  PF_CAR_BAG="$RUN_DIR/car_bag.pid"
  local _ready="$RUN_DIR/car_bag.ready" _i=0
  rm -f "$_ready"
  start_child "$PF_CAR_BAG" "$NT_LOG_DIR/car_bag.log" \
    python3 -uB "$NT_DIR/car_bag_recorder.py" watch \
      --car "$NT_CAR_ENDPOINT" --bag-dir "$OUT" --prefix "$TEST_NAME" \
      --state-dir "$RUN_DIR" --ready-file "$_ready"
  while [ "$_i" -lt 80 ] && [ ! -f "$_ready" ]; do
    child_pid "$PF_CAR_BAG" >/dev/null || break
    sleep 0.1
    _i=$((_i + 1))
  done
  if [ -f "$_ready" ]; then
    ok "小车通道 6 同步录包已待命（随 CH6 启停，配对 car_m65_NNNNNN.bag，日志 $NT_LOG_DIR/car_bag.log）"
  else
    warn "小车通道 6 同步录包未就绪（继续主任务，详情见 $NT_LOG_DIR/car_bag.log）"
  fi
  return 0
}
test_cleanup() {
  if [ -n "${PF_CAR_BAG:-}" ]; then
    stop_child "$PF_CAR_BAG" "小车通道 6 同步录包" INT 35 || warn "小车录包监听收尾超时（不影响主任务收尾）"
  fi
  return 0
}
run_test() {
  nt_check_chain || return 1
  python3 -uB "$NT_DIR/nav_tether_test2.py" --height "$HEIGHT" --distance "$DISTANCE" --land-vel "$LAND_VEL" --frames "$MAP_FRAME" --out "$OUT" \
    > >(trap '' INT; exec tee -a "$LOG") 2>&1
}
nav_test_main "${flight[@]}"
