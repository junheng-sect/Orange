#!/usr/bin/env bash
set -euo pipefail
dir="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
export RC_RECORD_CONFIG="${RC_RECORD_CONFIG:-$dir/rc_record_simple.yaml}"
command=(bash "$dir/../../scripts/fusion.sh" --bag-prefix manual)
dry=0
for arg in "$@"; do
    if [[ $arg == --dry-run ]]; then dry=1; else command+=("$arg"); fi
done
if ((dry)); then
    printf '手飞，仅启动 fusion，录包配置 %s\n' "$RC_RECORD_CONFIG"
    printf '%q ' "${command[@]}"
    echo
    exit 0
fi
exec "${command[@]}"
