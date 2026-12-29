"""仅启停已部署的 ugv。车端核验会话、PID、启动时刻与可执行文件。"""
import re
import shlex
import threading

BIN = "build/devel/lib/ugv/ugv"
SETUP = f"""set -e
umask 077
# 已安装的车辆沿用同一把锁和 pid 文件，直到迁移安装目录。
root="$HOME/.local/share/ugv"
if [[ ! -d "$root" && -d "$HOME/.local/share/ugv_pnc" ]]; then
  root="$HOME/.local/share/ugv_pnc"
fi
mkdir -p "$root"
cd -P "$root"
bin="$PWD/{BIN}"
if [[ ! -f "$bin" && -x "$PWD/build/devel/lib/ugv_pnc/ugv_pnc" ]]; then
  bin="$PWD/build/devel/lib/ugv_pnc/ugv_pnc"
fi
running() {{ test -s pid && read -r pid < pid && [[ "$pid" =~ ^[0-9]+$ ]] && test "$(readlink /proc/$pid/exe)" = "$bin"; }}
read_start_time() {{ ticks=$(cut -d " " -f22 "/proc/$pid/stat") && [[ "$ticks" =~ ^[0-9]+$ ]]; }}
"""


def node_script(operation, owner=None):
    if owner is not None and not re.fullmatch('[a-f0-9]{32}', owner):
        raise ValueError('底座会话标识无效')
    # 只接受受管会话的离散车速档，禁止拼接任意 ROS 或 shell 参数。
    fast = re.fullmatch(r'start_mn_([cv][1-4]|d06|d05c3t?)', operation)
    if fast and not owner:
        raise ValueError('车速档必须绑定本趟底座')
    if operation == 'start' or fast:
        from orange_gates import DIGEST, LIMITS
        mark = f'echo "{owner} $pid $ticks" > owner' if owner else ': > owner'
        policy = (f"_mn_obstacle_frames:={LIMITS['ugv']['mn_obstacle_frames']} "
                  f"_mn_thresholds_sha256:={DIGEST}")
        if fast:
            policy += ' --mn-' + fast[1]
        return """exec 9>node.lock
flock -n 9
if running; then exit 1; fi
source /opt/ros/melodic/setup.bash
rosparam load pnc.yaml /ugv
setsid "$bin" __name:=ugv {policy} 9>&- </dev/null >node.log 2>&1 &
pid=$!
echo "$pid" > pid
sleep 1
running && read_start_time || { tail -15 node.log; exit 1; }
{mark}
cat pid""".replace('{mark}', mark).replace('{policy}', policy)
    if operation == 'stop':
        guard = f'read_start_time && test "$(cat owner)" = "{owner} $pid $ticks" || exit 1' if owner else ':'
        return """if running; then
  {guard}
  kill -INT "$pid"
  for i in {1..40}; do running || break; sleep .1; done
  if running; then exit 1; fi
fi""".replace('{guard}', guard)
    raise ValueError('只支持 start / stop')


class Manager:
    def __init__(self, protocol):
        self.protocol = protocol
        self.lock = threading.Lock()

    def manage(self, operation, owner):
        if not owner:
            raise ValueError('缺少底座会话标识')
        script = node_script(operation, owner)
        with self.lock:
            if operation != 'stop' and self.protocol.snapshot()[0]['ugv_alive']:
                raise RuntimeError('车端已有 UGV 反馈，取消启动')
            command = SETUP + script + "\necho UGV_OK"
            instruction = "runuser -u spirit -- /bin/bash -c " + shlex.quote(command) + " 2>&1"
            values = self.protocol.call('/robot_ssh', dict(instruction=instruction), 120)
            if int(values.get('status', -1)) or 'UGV_OK' not in str(values.get('data', '')).splitlines():
                raise RuntimeError('车端启停未确认，请核对节点归属和运行状态')
