"""Own one separately installed M65 release. No path or velocity publisher here."""
import json
import os
from pathlib import Path
import re
import secrets
import shlex

from .orange_path import (LEGACY_VERSION, V2_VERSION, PREVIOUS_V3_VERSION, DUAL_DEPTH_VERSION,
                          PREVIOUS_V4_VERSION, AUTO_RESUME_VERSION, CAR_MODES, MODES, VERSION, Session)

# Prior versions are accepted only to release the exact process in an existing receipt.
SCAN_SITE_SHA = '5067b2bc3e56f2346b067f5bf9bbb20aafa02a27209372a2d457d5700e54d162'


def command(key, action, version=LEGACY_VERSION, binary_sha=None):
    if version != VERSION and (action != 'release' or version not in (
            LEGACY_VERSION, V2_VERSION, PREVIOUS_V3_VERSION, DUAL_DEPTH_VERSION, PREVIOUS_V4_VERSION,
            AUTO_RESUME_VERSION)):
        raise ValueError('未知的 OrangePNC 版本')
    if action != 'release' and not re.fullmatch('[0-9a-f]{64}', binary_sha or ''):
        raise ValueError('OrangePNC 二进制摘要无效')
    site_sha = SCAN_SITE_SHA
    if not re.fullmatch('[0-9a-f]{16}', key) or action not in (*MODES, 'release'):
        raise ValueError('进程凭证或操作无效')
    # Same lock file convention and process identity checks as the upstream deploy tool.
    script = f'''set -eu
umask 077
cd "$HOME/.local/share/orange_pnc"
exec 8>test6-control.lock
flock -n 8
ver={version}
owner={key}
exe="$PWD/$ver/build/orange_pnc"
live() {{
  test -r "/proc/$pid/stat" && test "$(awk '{{print $22}}' /proc/$pid/stat)" = "$birth"
}}
'''
    if action == 'release':
        script += '''if test -s active; then
  read -r pid birth key version <active
  test "$version" = "$ver" && test "$key" = "$owner" || exit 2
  if live; then
    test "$(readlink "/proc/$pid/exe")" = "$exe"
    tr '\\0' '\\n' <"/proc/$pid/cmdline" | grep -Fxq "$owner"
    kill -INT "$pid"
    for i in {1..30}; do if ! live; then break; fi; sleep .1; done
    if live; then exit 3; fi
  fi
  mv active "$ver/last-test6"
fi
'''
    else:
        flags = ' --supervised-laser-only' if action in ('laser', 'car') else ''
        script += f'''if test -s active; then
  read -r pid birth key version <active
  if live; then exit 4; fi
fi
echo "{binary_sha}  $exe" | sha256sum -c -
echo "{site_sha}  $ver/site.json" | sha256sum -c -
set +u
source /opt/ros/melodic/setup.bash
setsid "$exe" "$ver/site.json" "$owner" --enable-output{flags} 8>&- </dev/null >"$ver/vehicle.log" 2>&1 &
pid=$!
birth=$(awk '{{print $22}}' /proc/$pid/stat)
echo "$pid $birth $owner $ver" >active.tmp
mv active.tmp active
sleep 1
live
test "$(readlink "/proc/$pid/exe")" = "$exe"
'''
    return 'runuser -u spirit -- /bin/bash -c ' + shlex.quote(script + 'echo TEST6_PNC_OK') + ' 2>&1'


class Owner:
    def __init__(self, endpoint, runner, path=None):
        self.endpoint = endpoint
        self.runner = runner
        self.path = path or Path.home() / '.cache' / 'orange' / 'test6-owner.json'

    def _remote(self, key, action, version, binary_sha=None):
        try:
            rc, output = self.runner(self.endpoint).run(command(key, action, version, binary_sha))
        except Exception:
            raise RuntimeError('OrangePNC 车端回执未确认，请复核进程') from None
        if rc or 'TEST6_PNC_OK' not in output.splitlines():
            raise RuntimeError('OrangePNC 操作未确认，请核对安装版本、进程和归属')

    def start(self, mode):
        self.path.parent.mkdir(parents=True, exist_ok=True, mode=0o700)
        key = secrets.token_hex(8)
        session = Session(key, mode)
        # The installer pins the tested Melodic binary on the board, never on the car itself.
        pin = Path.home() / '.config' / 'orange' / ('pnc-' + VERSION + '.sha256')
        try:
            binary_sha = pin.read_text().strip()
        except FileNotFoundError:
            raise RuntimeError('缺少 V3 安装摘要，禁止回退到旧控制器') from None
        if not re.fullmatch('[0-9a-f]{64}', binary_sha):
            raise RuntimeError('OrangePNC 安装摘要无效')
        # Retain the receipt even on an ambiguous start. Never adopt somebody else's process.
        with os.fdopen(os.open(str(self.path), os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600), 'w') as f:
            json.dump(dict(endpoint=self.endpoint, key=key, mode=mode, laser_only=session.laser_only,
                           version=session.version), f)
        self._remote(key, mode, session.version, binary_sha)
        return session

    def car_only(self):
        data = json.loads(self.path.read_text())
        # A legacy laser receipt was exclusively for an unloaded car.
        return data.get('mode') in CAR_MODES if 'mode' in data else data.get('laser_only') is True

    def release(self):
        data = json.loads(self.path.read_text())
        if data['endpoint'] != self.endpoint:
            raise RuntimeError('OrangePNC 车端地址已变更')
        self._remote(data['key'], 'release', data.get('version', LEGACY_VERSION))
        self.path.unlink()
