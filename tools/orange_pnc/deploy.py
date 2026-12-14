"""Versioned Melodic installation via M65's management service. Never touches vendor files."""

from threshold_header import header, DIGEST
import argparse
import base64
import hashlib
import io
import json
import os
from pathlib import Path
import re
import secrets
import shlex
import subprocess
import sys
import tarfile
import textwrap

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "scripts/nav_test"))
from car_bag_recorder import RobotSshClient

HOME = '"$HOME/.local/share/orange_pnc"'
FILES = ["CMakeLists.txt", "control.hpp", "safety.hpp", "lower_depth.hpp", "lower_camera.hpp", "replay.cpp", "vehicle.cpp", "test.cpp", "test_lower_depth.cpp"]


def archive():
    cfg = json.loads((ROOT / "src/navigation/car_motion/config/tether_test6.json").read_text())
    del cfg["grid"]["data"]
    scan = json.loads((ROOT / "src/navigation/car_motion/config/tether_test7.json").read_text())
    if any(scan[k] != cfg[k] for k in ("map_id", "floor_id", "grid")):
        raise ValueError("test7 与车端地图不匹配")
    cfg["scan_transfer"] = {k: scan[k] for k in ("track_id", "points")}
    files = {f: (Path(__file__).parent / f).read_bytes() for f in FILES}
    cfg["thresholds_sha256"] = DIGEST
    files["thresholds.hpp"] = header().encode()
    files["site.json"] = json.dumps(cfg, separators=(",", ":")).encode()
    data = io.BytesIO()
    with tarfile.open(mode="w", fileobj=data) as tar:
        for name, contents in files.items():
            info = tarfile.TarInfo(name)
            info.size = len(contents)
            tar.addfile(info, io.BytesIO(contents))
    import gzip

    return gzip.compress(data.getvalue(), mtime=0)


def release_id(data):
    # Python 3.8 and 3.12 use different tar headers. Pin the actual payload,
    # including all configuration, and verify transport bytes separately.
    with tarfile.open(fileobj=io.BytesIO(data)) as bundle:
        entries = [(name, hashlib.sha256(bundle.extractfile(name).read()).hexdigest())
                   for name in sorted(bundle.getnames())]
    manifest = json.dumps(entries, separators=(",", ":")).encode()
    return hashlib.sha256(manifest).hexdigest()[:16]


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("operation", choices=["install", "shadow", "drive", "status", "stop"])
    p.add_argument("--endpoint", default=os.getenv("CAR_ROSBRIDGE_URL"))
    p.add_argument("--supervised-laser-only", action="store_true")
    p.add_argument("--key")
    p.add_argument("--pin-board", metavar="SSH_HOST", help="安装并校验后在指定 Orange Pi 登记该版本的二进制摘要")
    a = p.parse_args()
    if a.pin_board and (a.operation != "install" or not re.fullmatch(r"[A-Za-z0-9][A-Za-z0-9_.@-]*", a.pin_board)):
        p.error("--pin-board 仅用于安装，须指定有效的 SSH 主机名")
    client = RobotSshClient(a.endpoint, timeout=90)

    def remote(script):
        # The factory service runs privileged. Build and run as the unprivileged robot account.
        script = "set -e; umask 077; mkdir -p " + HOME + "; cd " + HOME + "; " + script + "; echo PNC_RC_OK"
        rc, data = client.run("runuser -u spirit -- /bin/bash -c " + shlex.quote(script) + " 2>&1")
        if rc or "PNC_RC_OK" not in data.splitlines():
            raise RuntimeError("M65 command failed: " + data[-2500:])
        print(data.replace("PNC_RC_OK", "").strip(), flush=True)
        return data

    data = archive()
    digest = hashlib.sha256(data).hexdigest()
    version = release_id(data)
    print("release", version, "bytes", len(data), flush=True)
    if a.operation == "install":
        job = "upload-" + secrets.token_hex(6)
        remote(f"test -r /opt/ros/melodic/setup.bash; mkdir {job}; id -un")
        for chunk in textwrap.wrap(base64.b64encode(data).decode(), 6000):
            remote(f"printf %s {chunk} | base64 -d >> {job}/src.tar.gz")
        remote(f'''cd {job}
echo "{digest}  src.tar.gz" | sha256sum -c -
tar -xzf src.tar.gz
source /opt/ros/melodic/setup.bash
mkdir build; cd build
(cmake -DM65_ROS=ON -DCMAKE_BUILD_TYPE=Release .. && cmake --build . -- -j2 && ctest --output-on-failure) >../build.log 2>&1 || {{ tail -35 ../build.log; exit 1; }}
tail -10 ../build.log
sha256sum orange_pnc
cd ../..
if [ ! -e {version} ]; then mv -T {job} {version}; else cmp {job}/src.tar.gz {version}/src.tar.gz; fi''')
        if a.pin_board:
            with tarfile.open(fileobj=io.BytesIO(data)) as tar:
                site = hashlib.sha256(tar.extractfile("site.json").read()).hexdigest()
            report = remote(f'''cd {version}
echo "{digest}  src.tar.gz" | sha256sum -c -
echo "{site}  site.json" | sha256sum -c -
if test -e ../{job}; then cmp build/orange_pnc ../{job}/build/orange_pnc; fi
sha256sum build/orange_pnc''')
            sha, = re.findall(r"^([a-f0-9]{64})  build/orange_pnc$", report, re.M)
            subprocess.run(["ssh", "-o", "BatchMode=yes", a.pin_board, f"""set -eu
umask 077
test ! -e "$HOME/.cache/orange/test6-owner.json"
mkdir -p "$HOME/.config/orange"
cd "$HOME/.config/orange"
tmp=$(mktemp)
echo {sha} > "$tmp"
mv -T "$tmp" pnc-{version}.sha256"""], check=True)
        return
    if a.operation == "status":
        remote(
            'if test -s active; then cat active; read pid birth key version <active; ps -p "$pid" -o pid,comm || :; tail -12 "$version/vehicle.log"; fi'
        )
        return
    if a.operation == "stop":
        if not re.fullmatch(r"[a-f0-9]{16}", a.key or ""):
            p.error("stop requires --key from start")
        remote(f'''read pid birth key ver < active
test "$key" = {a.key}
test "$(readlink /proc/$pid/exe)" = "$PWD/$ver/build/orange_pnc"
test "$(awk '{{print $22}}' /proc/$pid/stat)" = "$birth"
kill -INT "$pid"
for i in {{1..30}}; do if ! kill -0 "$pid" 2>/dev/null; then break; fi; sleep .1; done
! kill -0 "$pid" 2>/dev/null || exit 1
mv active "$ver/last-$key"''')
        return
    if a.key is not None and not re.fullmatch('[0-9a-f]{16}', a.key):
        p.error('--key 须为 16 位小写十六进制凭证')
    key = a.key if a.key is not None else secrets.token_hex(8)
    flags = " --enable-output" if a.operation == "drive" else ""
    if a.supervised_laser_only:
        flags += " --supervised-laser-only"
    remote(f"""source /opt/ros/melodic/setup.bash
if test -s active; then
  read old born unused ver < active
  if test -e /proc/$old/stat && test "$(awk '{{print $22}}' /proc/$old/stat)" = "$born"; then echo already_running; exit 1; fi
fi
test -x {version}/build/orange_pnc
setsid {version}/build/orange_pnc {version}/site.json {key}{flags} </dev/null >{version}/vehicle.log 2>&1 &
pid=$!
sleep 1
kill -0 $pid 2>/dev/null || {{ tail -15 {version}/vehicle.log; exit 1; }}
echo "$pid $(awk '{{print $22}}' /proc/$pid/stat) {key} {version}" > active
cat active""")


if __name__ == "__main__":
    main()
