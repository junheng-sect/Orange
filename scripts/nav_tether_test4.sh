#!/usr/bin/env bash
set -e
scripts="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)"
entry="$scripts/nav_test/nav_tether_test4.py"
args=("$@")
out=
offline=0
while (( $# )); do
  case "$1" in
    --dry-run|-h|--help) offline=1 ;;
    --out)
      if (( $# < 2 )); then
        echo '--out 缺少路径' >&2
        exit 2
      fi
      out=$2
      shift ;;
    --out=*) out=${1#*=} ;;
  esac
  shift
done
if (( offline )); then
  exec python3 -uB "$entry" "${args[@]}"
fi

source /opt/ros/noetic/setup.bash
source "$scripts/../devel/setup.bash"
source "$scripts/ros_net.sh"
if [[ -z $out ]]; then
  root="$HOME/test_data/nav_test"
  mkdir -p -- "$root"
  out=$(mktemp -d -- "$root/$(date +%Y%m%d_%H%M%S)_tether_test4_XXXXXX")
else
  out=$(python3 -Bc 'from pathlib import Path; import sys; print(Path(sys.argv[1]).expanduser().resolve())' "$out")
  mkdir -p -- "$out"
fi

# Keep the supervised PID on the mission. Allow tee to drain the abort log.
exec python3 -uB "$entry" --attach-base "${args[@]}" --out "$out" \
  > >(trap '' INT TERM HUP; exec tee -a -- "$out/nav_test.log") 2>&1
