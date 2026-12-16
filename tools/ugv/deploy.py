#!/usr/bin/env python3
"""经 M65 管理接口安装或启停独立 ugv，install 只编译和自测。"""
import argparse
import base64
import io
import os
from pathlib import Path
import shlex
import sys
import tarfile

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[1] / "scripts/nav_test"))
from car_bag_recorder import RobotSshClient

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
running() {{ test -s pid && read -r pid < pid && test "$(readlink /proc/$pid/exe)" = "$bin"; }}
"""


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("operation", choices=["install", "start", "stop"])
    parser.add_argument("--endpoint", default=os.getenv("CAR_HOST") or os.getenv("CAR_ROSBRIDGE_URL") or "spirit.local")
    args = parser.parse_args()
    client = RobotSshClient(args.endpoint, timeout=120)

    def remote(script):
        cmd = SETUP + script + "\necho UGV_OK"
        rc, out = client.run("runuser -u spirit -- /bin/bash -c " + shlex.quote(cmd) + " 2>&1")
        if rc or "UGV_OK" not in out.splitlines():
            raise RuntimeError(out[-2000:])
        if out.strip() != "UGV_OK":
            print(out.replace("UGV_OK", "").strip())

    if args.operation == "stop":
        remote("""if running; then
  kill -INT "$pid"
  for i in {1..40}; do running || break; sleep .1; done
  if running; then exit 1; fi
fi""")
    elif args.operation == "start":
        remote("""exec 9>node.lock
flock -n 9
if running; then exit 1; fi
source /opt/ros/melodic/setup.bash
rosparam load pnc.yaml /ugv
setsid "$bin" __name:=ugv </dev/null >node.log 2>&1 &
echo $! > pid
sleep 1
running || { tail -15 node.log; exit 1; }
cat pid""")
    else:
        data = io.BytesIO()
        with tarfile.open(fileobj=data, mode="w:gz") as tar:
            for name in ("CMakeLists.txt", "package.xml", "pnc.yaml", "control.hpp", "node.cpp", "test_control.cpp"):
                tar.add(HERE / name, arcname=name)
        remote("if running; then exit 1; fi\n: > src.tar.gz")
        payload = base64.b64encode(data.getvalue()).decode()
        for i in range(0, len(payload), 6000):
            remote(f"printf %s {payload[i:i+6000]} | base64 -d >> src.tar.gz")
        remote("""exec 9>node.lock
flock -n 9
tar -xmzf src.tar.gz
source /opt/ros/melodic/setup.bash
mkdir -p build && cd build
cmake -DM65_ROS=ON -DCMAKE_BUILD_TYPE=Release ..
cmake --build . -- -j2
ctest --output-on-failure""")


if __name__ == "__main__":
    main()
