#!/usr/bin/env bash
# 板端地面空闲时安装三个常驻单元。--render DIR 只渲染，--uninstall 只删除本项目单元。
# 更换检出目录后重装。重启 roscore 时两个桥随之重启。
set -euo pipefail
DIR="$(cd "$(dirname -- "$(realpath -e -- "${BASH_SOURCE[0]}")")" && pwd)"
UNITS=(roscore.service mavros.service ugv_bridge.service)
LEGACY=(mid360s-roscore.service mid360s-mavros.service)

render_units() {
  python3 - "$DIR" "$1" "${UNITS[@]}" <<'PYTHON'
from pathlib import Path
import sys

templates = Path(sys.argv[1])
out = Path(sys.argv[2])
workspace = str(templates.parents[1])
if any(ord(c) < 32 for c in workspace):
    sys.exit("工作空间路径不能包含控制字符")
out.mkdir(parents=True, exist_ok=True)
for unit in sys.argv[3:]:
    template = (templates / (unit + ".in")).read_text()
    (out / unit).write_text(template.replace("@WORKSPACE@", workspace.replace("%", "%%") + "/."))
PYTHON
}

if [[ $# == 2 && $1 == --render ]]; then
  render_units "$2"
  exit 0
fi
if [[ $# -gt 0 && ( $# != 1 || $1 != --uninstall ) ]]; then
  echo "用法：$0 [--uninstall | --render DIR]" >&2
  exit 2
fi
UNIT_DIR=/etc/systemd/system
existing=()
enabled=()
active=()
for u in "${LEGACY[@]}" "${UNITS[@]}"; do
  file="$UNIT_DIR/$u"
  fragment="$(systemctl show -p FragmentPath --value "$u")"
  if [[ ! -e "$file" && ! -L "$file" && -z "$fragment" ]]; then continue; fi
  name="${u#mid360s-}"
  if [[ ! -f "$file" || -L "$file" || ( -n "$fragment" && "$fragment" != "$file" ) ]] ||
     ! grep -Fxq "ExecStart=/bin/bash ./scripts/resident/run_${name%.service}.sh" "$file" ||
     [[ -n "$(systemctl show -p DropInPaths --value "$u")" ]]; then
    echo "存在同名外部服务或覆盖配置，未修改：$u" >&2
    exit 1
  fi
  existing+=("$u")
  if systemctl is-enabled --quiet "$u"; then enabled+=("$u"); fi
  if systemctl is-active --quiet "$u"; then active+=("$u"); fi
done

rendered="$(mktemp -d)"
backup="$(mktemp -d "$HOME/orange-units-backup.XXXXXXXX")"
echo "原服务备份：$backup"
printf '%s\n' "${enabled[@]}" > "$backup/enabled"
printf '%s\n' "${active[@]}" > "$backup/active"
for u in "${existing[@]}"; do cp -- "$UNIT_DIR/$u" "$backup/"; done
changed=false
installed=()
finish() {
  local rc=$?
  set +e
  if [[ "$changed" == true ]]; then
    echo "服务切换失败，正在恢复原单元：$backup" >&2
    if (( ${#installed[@]} )); then
      sudo systemctl disable --now "${installed[@]}"
      for u in "${installed[@]}"; do sudo rm -f -- "$UNIT_DIR/$u"; done
    fi
    for u in "${existing[@]}"; do sudo install -m 644 "$backup/$u" "$UNIT_DIR/$u"; done
    sudo systemctl daemon-reload
    if (( ${#enabled[@]} )); then sudo systemctl enable "${enabled[@]}"; fi
    if (( ${#active[@]} )); then sudo systemctl start "${active[@]}"; fi
    rc=1
  fi
  rm -rf -- "$rendered"
  exit "$rc"
}
trap finish EXIT
trap 'exit 1' HUP INT TERM

if [[ ${1:-} != --uninstall ]]; then
  render_units "$rendered"
  # 编译或依赖缺失时保留正在工作的旧服务。
  set +u
  source /opt/ros/noetic/setup.bash
  source "$DIR/../../devel/setup.bash"
  source "$DIR/../ros_net.sh"
  set -u
  python3 -c 'from ugv_bridge.node import Node; import websocket'
  rospack find ugv_bridge >/dev/null
fi
sudo -v
changed=true
if (( ${#existing[@]} )); then
  sudo systemctl disable --now "${existing[@]}"
  for u in "${existing[@]}"; do sudo rm -f -- "$UNIT_DIR/$u"; done
fi
if [[ ${1:-} == --uninstall ]]; then
  sudo systemctl daemon-reload
  changed=false
  echo "已卸载：${existing[*]}"
  exit 0
fi

for u in "${UNITS[@]}"; do
  sudo install -m 644 "$rendered/$u" "$UNIT_DIR/$u"
  installed+=("$u")
done
sudo systemctl daemon-reload
sudo systemctl enable "${UNITS[@]}"
sudo systemctl restart "${UNITS[@]}"
# Type=simple 的 start 成功早于节点注册，核对 ROS 实际反馈后才完成迁移。
for attempt in {1..30}; do
  nodes="$(timeout 3 rosnode list 2>/dev/null || true)"
  if grep -Fxq /mavros <<< "$nodes" && grep -Fxq /ugv_bridge <<< "$nodes" &&
     timeout 4 rostopic echo -n 1 /ugv/status >/dev/null; then break; fi
  if (( attempt == 30 )); then echo "常驻节点未就绪" >&2; exit 1; fi
  sleep 1
done
for u in "${UNITS[@]}"; do
  systemctl is-active --quiet "$u"
  systemctl is-enabled --quiet "$u"
done
changed=false
systemctl --no-pager --lines=0 status "${UNITS[@]}"
