#!/usr/bin/env bash
# 只读取地址，不执行私有配置中的其他命令。
DIR="$(cd "$(dirname -- "$(realpath -e -- "${BASH_SOURCE[0]}")")" && pwd)"
for attempt in {1..60}; do
  source "$DIR/../ros_net.sh" 2>/dev/null && break
  if (( attempt == 60 )); then
    echo '板内 ROS 地址 60 s 内未就绪（检查 ros0 或 ORANGE_ROS_MASTER_IP）' >&2
    exit 1
  fi
  sleep 1
done
source /opt/ros/noetic/setup.bash || exit 1
source "$DIR/../../devel/setup.bash" || exit 1
host="$(python3 - "$DIR/../../.env" "$HOME/.local/share/ugv/env.sh" "$HOME/.local/share/ugv_pnc/env.sh" <<'PY'
import os, re, sys
from pathlib import Path

def address(env):
    return env.get('UGV_ROSBRIDGE_URLS') or env.get('UGV_HOST') or env.get('UGV_ROSBRIDGE_URL')

host = address(os.environ)
assignment = re.compile(
    r"""\s*(?:export\s+)?(UGV_HOST|UGV_ROSBRIDGE_URLS?)\s*=\s*("[^"]*"|'[^']*'|[^\s#'"]*)\s*(?:#.*)?""")
for path in map(Path, sys.argv[1:]):
    if host or not path.is_file():
        continue
    values = {}
    for line in path.read_text().splitlines():
        match = assignment.fullmatch(line)
        if match:
            values[match[1]] = match[2].strip("'\"")
    host = address(values)
print(host or 'spirit.local:9090')
PY
)" || exit 1
exec roslaunch --wait ugv_bridge ugv_bridge.launch "ugv_host:=$host"
