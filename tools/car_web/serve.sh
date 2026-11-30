#!/usr/bin/env bash
# 从其他目录或符号链接启动也始终使用同一份控制台。
set -eu
DIR=$(python3 -c 'from pathlib import Path; import sys; print(Path(sys.argv[1]).resolve(strict=True).parent)' "$0")
exec python3 "$DIR/server.py" "$@"
