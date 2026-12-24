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
sys.path.insert(0, str(HERE.parents[1]))
from tools.ugv.robot_ssh import RobotSshClient


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("operation", choices=["install", "start", "stop"])
    parser.add_argument("--endpoint", default=os.getenv("UGV_HOST") or os.getenv("UGV_ROSBRIDGE_URL") or "spirit.local")
    args = parser.parse_args()
    sys.path.insert(0, str(HERE.parents[1]/"src/drivers/ugv_bridge/src"))
    sys.path.insert(0, str(HERE.parents[1]/"src/navigation/orange_gates/src"))
    from ugv_bridge.management import SETUP, node_script
    client = RobotSshClient(args.endpoint, timeout=120)

    def remote(script):
        cmd = SETUP + script + "\necho UGV_OK"
        rc, out = client.run("runuser -u spirit -- /bin/bash -c " + shlex.quote(cmd) + " 2>&1")
        if rc or "UGV_OK" not in out.splitlines():
            raise RuntimeError(out[-2000:])
        if out.strip() != "UGV_OK":
            print(out.replace("UGV_OK", "").strip())

    if args.operation in ("start", "stop"):
        remote(node_script(args.operation))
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
# 分块上传期间可能有人启动节点，在安装锁内复核。
if running; then exit 1; fi
tar -xmzf src.tar.gz
source /opt/ros/melodic/setup.bash
mkdir -p build && cd build
cmake -DM65_ROS=ON -DCMAKE_BUILD_TYPE=Release ..
cmake --build . -- -j2
ctest --output-on-failure""")


if __name__ == "__main__":
    main()
