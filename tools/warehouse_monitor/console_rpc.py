#!/usr/bin/env python3
"""One local socket per boot. SSH RPC never starts a base on a status query."""
import json
from pathlib import Path
import shlex
import socket
import subprocess
import sys
import uuid

from console_protocol import ROOT, PROTOCOL, catalog, validate

BOOT = Path("/proc/sys/kernel/random/boot_id").read_text().strip().replace("-", "")
STATE = Path.home() / ".cache/warehouse-monitor/uav" / BOOT
SOCKET = str(STATE / "control")
SESSION = "warehouse-uav"


def read(path, default=None):
    try:
        return json.loads(path.read_text())
    except FileNotFoundError:
        return default


def write(path, data):
    temp = path.with_name("." + path.name + "." + uuid.uuid4().hex)
    temp.write_text(json.dumps(data, ensure_ascii=False, allow_nan=False))
    temp.replace(path)


def exchange(verb, body):
    with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as client:
        client.settimeout(3)
        client.connect(SOCKET)
        client.sendall(json.dumps([verb, body]).encode() + b"\n")
        return json.loads(client.makefile("rb").readline())


def running():
    return subprocess.run(["tmux", "has-session", "-t", "=" + SESSION], capture_output=True).returncode == 0


def idle():
    busy = running()
    return dict(protocol=PROTOCOL, session=read(STATE/"generation", BOOT), profile=None,
                state="starting" if busy else "stopped", active=None, recent=read(STATE/"recent", []),
                message="等待板端会话" if busy else read(STATE/"last", "底座未启动"))


def start(body):
    validate(catalog(), "up", body)
    STATE.mkdir(parents=True, exist_ok=True, mode=0o700)
    import fcntl
    with (STATE/"start.lock").open("a") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        if body["session"] != read(STATE/"generation", BOOT) or running():
            raise ValueError("底座已变化，请刷新")
        session = uuid.uuid4().hex
        write(STATE/"generation", session)
        write(STATE/"last", "底座启动中断，请核对终端日志")
        log = STATE/"base.log"
        env = ""
        if body["profile"] == "car":
            env = """ugv=~/.local/share/ugv/env.sh
[[ -f "$ugv" ]] || ugv=~/.local/share/ugv_pnc/env.sh
source "$ugv"
"""
        command = f"""set -e
cd {shlex.quote(str(ROOT))}
exec >{shlex.quote(str(log))} 2>&1
source /opt/ros/noetic/setup.bash
source devel/setup.bash
source scripts/ros_net.sh
{env}
export RC_RECORD_CONFIG="$PWD/tools/uav/rc_record_simple.yaml"
export ROS_PACKAGE_PATH="$PWD/tools/uav:$ROS_PACKAGE_PATH"
exec python3 -uB tools/warehouse_monitor/console_session.py {body['profile']} {session}"""
        subprocess.run(["tmux", "new-session", "-d", "-s", SESSION, "bash", "-c", command], check=True)
    return idle()


def rpc(verb, body):
    if verb == "up":
        return start(body)
    if verb not in ("status", "winch"):
        validate(catalog(), verb, body)
    try:
        return exchange(verb, body)
    except (ConnectionRefusedError, FileNotFoundError):
        if verb not in ("status", "winch"):
            raise ValueError("没有可用的受管底座")
        return idle()


if __name__ == "__main__":
    try:
        result = rpc(sys.argv[1], json.loads(sys.argv[2]))
    except (ValueError, TypeError, OSError, subprocess.SubprocessError) as exc:
        result = {"error": str(exc)}
    print(json.dumps(result))
