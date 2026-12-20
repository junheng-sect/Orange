"""Mac 通过 SSH 运行的只读遥测入口，板端无需另行安装。"""
import os
from pathlib import Path
import re
import select
import subprocess
import sys
import time


def listener(port, monitor, flags):
    rows = subprocess.check_output(
        ["ss", "-H", "-ltnp", "sport = :" + port], text=True).splitlines()
    if not rows:
        return None
    conflict = SystemExit("遥测端口 %s 已被其他服务占用，拒绝接入" % port)
    if len(rows) != 1 or rows[0].split()[3:4] != ["127.0.0.1:" + port]:
        raise conflict
    owners = re.findall(r"pid=(\d+),fd=(\d+)", rows[0])
    if len(owners) != 1:
        raise conflict
    pid, fd = owners[0]
    proc = Path("/proc") / pid
    args = (proc / "cmdline").read_bytes().rstrip(b"\0").split(b"\0")
    expected = ["python3", str(monitor), *flags]
    if proc.stat().st_uid != os.getuid() or args != list(map(os.fsencode, expected)):
        raise conflict
    return proc / "fd" / fd


def follow(fd, lease):
    # 附着会话只续租自己的通道。SSH 半断开时也能退出，不影响原监听者。
    sock = os.readlink(fd)
    expires = time.monotonic() + lease
    while time.monotonic() < expires:
        if select.select([sys.stdin], [], [], 1)[0]:
            if not os.read(0, 1024):
                return
            expires = time.monotonic() + lease
        try:
            if os.readlink(fd) != sock:
                return
        except FileNotFoundError:
            return


def main():
    lease, launcher, *flags = sys.argv[1:]
    port = flags[flags.index("--port") + 1]
    monitor = Path(launcher).resolve().with_name("monitor.py")
    fd = listener(port, monitor, flags)
    if fd is None:
        os.environ["PYTHONDONTWRITEBYTECODE"] = "1"
        os.execv(launcher, [launcher, *flags])

    print("复用只读遥测 %s，PID %s" % (port, fd.parents[1].name), file=sys.stderr)
    print("ATTACHED " + port, flush=True)
    follow(fd, float(lease))


if __name__ == "__main__":
    main()
