#!/usr/bin/env python3
"""One local socket per boot. SSH RPC never starts a base on a status query."""
import json
from pathlib import Path
import shlex
import socket
import subprocess
import sys
import time
import uuid

from console_protocol import ROOT, PROFILES, PROTOCOL, binding, start_catalog, validate
from map_manager.site import require_executable
from orange_gates import LIMITS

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
        # 底座在回复 prepare 前同步检查整条走廊。只延长该回执的等待时间。
        if verb == "prepare":
            client.settimeout(LIMITS["readiness"]["service_wait_s"])
        with client.makefile("rb") as reply:
            try:
                return json.loads(reply.readline())
            except socket.timeout as exc:
                if verb != "prepare":
                    raise
                raise TimeoutError(f"准备回执等待超过 {client.gettimeout():g} s，请核对原趟状态") from exc


def running():
    return subprocess.run(["tmux", "has-session", "-t", "=" + SESSION], capture_output=True).returncode == 0


def terminal(folder, session):
    """只读操作记录在控制套接字建立前和关闭后也可用。"""
    try:
        data = read(folder / "base.events", {})
        if (isinstance(data, dict) and data.get("session") == session and data.get("profile") in PROFILES
                and isinstance(data.get("logs"), list)
                and all(isinstance(row, dict) and isinstance(row.get("text"), str) for row in data["logs"])):
            return data
    except (OSError, TypeError, ValueError):
        pass
    return {}


def idle():
    busy = running()
    session = read(STATE/"generation", BOOT)
    view = terminal(STATE, session)
    logs = view.get("logs", [])
    # 没有控制套接字时，终端记录绝不能将底座置为 ready。
    state = "stopping" if view.get("stopping") else "starting"
    message = logs[-1]["text"] if logs else "等待板端会话"
    selected = view.get("binding")
    if not isinstance(selected, dict):
        selected = {}
    return dict(protocol=PROTOCOL, session=session, profile=view.get("profile") if busy else None,
                state=state if busy else "stopped",
                **({k:selected.get(k) for k in ("site", "siteId", "siteSignature", "siteRevision", "switchMap", "levelEv", "levelFlight")} if busy else {}),
                active=None, recent=read(STATE/"recent", []), logs=logs,
                message=message if busy else read(STATE/"last", "底座未启动"))


def start(body, *, on_session=None, import_task=None, terminal_code=None):
    if terminal_code is None:
        require_executable(body.get('siteId'))
    else:
        from tools.orange_task.aisle import check_start
        check_start(terminal_code, body, import_task)
    data = start_catalog(body, state=STATE, import_task=import_task)
    validate(data, "up", body)
    if not any(t["attachProfile"] == body["profile"] for t in data["tasks"]):
        raise ValueError("当前场地不支持所选底座")
    STATE.mkdir(parents=True, exist_ok=True, mode=0o700)
    import fcntl
    with (STATE/"start.lock").open("a") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        if body["session"] != read(STATE/"generation", BOOT) or running():
            raise ValueError("底座已变化，请刷新")
        session = uuid.uuid4().hex
        # SSH 客户端在底座启动前持久化所有权，断线后可按新会话与原趟次接回。
        if on_session:
            on_session(session)
        write(STATE/"generation", session)
        write(STATE/"last", "底座启动中断，请核对终端日志")
        selected = dict(binding(data), switchMap=body.get("switchMap", False))
        if body.get('levelEv'):
            selected['levelEv'] = True
            if 'levelFlight' in body:
                selected['levelFlight'] = body['levelFlight']
        first = dict(time=time.strftime("%H:%M:%S"), level="phase", text="开始启动" + PROFILES[body["profile"]] + "底座")
        try:
            write(STATE/"base.events", dict(session=session, profile=body["profile"], binding=selected, logs=[first]))
        except OSError:
            pass  # 展示文件不可用时仍沿用原有启动和控制流程。
        log = STATE/"base.log"
        env = ""
        if body["profile"] == "ugv":
            env = "export ORANGE_SITE=" + shlex.quote(body['siteId']) + "\nexport ORANGE_SITE_SIGNATURE=" + shlex.quote(body['siteSignature']) + "\n"
            imported = (body.get('levelFlight') or {}).get('importDigest')
            env += ('export ORANGE_IMPORT_DIGEST=' + shlex.quote(imported) + '\n' if imported
                    else 'unset ORANGE_IMPORT_DIGEST\n')
            env += """ugv=~/.local/share/ugv/env.sh
[[ -f "$ugv" ]] || ugv=~/.local/share/ugv_pnc/env.sh
if [[ -f "$ugv" ]]; then source "$ugv"; fi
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
exec python3 -uB tools/warehouse_monitor/console_session.py {body['profile']} {session} {shlex.quote(json.dumps(body))}"""
        subprocess.run(["tmux", "new-session", "-d", "-s", SESSION, "bash", "-c", command], check=True)
    return idle()


def rpc(verb, body):
    if verb == "up":
        return start(body)
    # 存活底座用冻结的目录校验请求，停止和取消不依赖磁盘配置。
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
