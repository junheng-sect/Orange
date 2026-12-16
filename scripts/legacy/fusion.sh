#!/usr/bin/env bash
# 仅供旧系留 CLI 预检、预收后调用。source 保持监督 PID、定位锁和统一收尾。
case "${1:-}" in
  --winch) anchor=fixed ;;
  --winch-car) anchor=car ;;
  *) echo "旧系留入口需要指定锚点" >&2; exit 2 ;;
esac
shift
high_duty=""
if [[ ${1:-} == --winch-high-duty ]]; then
  [[ $anchor == fixed && ${2:-} =~ ^[0-9]{1,3}$ ]] || exit 2
  high_duty=$((10#$2))
  (( high_duty >= 1 && high_duty <= 500 )) || exit 2
  shift 2
fi

configure_fusion_aux() {
  AUX_LAUNCH="$DIR/legacy/fusion_aux.launch"
  AUX_NODE=/tether_winch_control
  AUX_PROCESS='tether_winch_nod[e]'
  AUX_ARGS=("anchor_mode:=$anchor" "high_duty:=$high_duty")
  echo "旧系留入口：$anchor 锚点，绕线器启动即发送备用 DUTY，定位和通信就绪后按配置自动启用。退出不自动重启。"
}
source "$(dirname "$(realpath -e -- "${BASH_SOURCE[0]}")")/../fusion.sh"
