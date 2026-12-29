#!/bin/bash
# 从仓库根目录运行，参数一为已在 /ws 中编译的独立 Noetic 副本。
set -euo pipefail
work=$(realpath "$1")
test -d "$work/devel"
suite=$(realpath "$(dirname "$0")")
maps=$(realpath "$3")
out=$(realpath -m "$6")
PYTHONPATH="$PWD" python3 -B "$suite/prepare.py" "$2" "$4" "$5" "$out"
run_rack_ego_probe() {
  docker run --rm --pull=never --network none --cap-drop=ALL --security-opt=no-new-privileges \
    --user "$(id -u):$(id -g)" --memory=10g -e HOME=/tmp -e EGO_SCENARIOS="${EGO_SCENARIOS:-0}" -e EGO_BACKEND="${EGO_BACKEND:-column}" -e VIRTUAL_WALLS="${VIRTUAL_WALLS:-0}" \
    --mount "type=bind,src=$work,dst=/ws,readonly" \
    --mount "type=bind,src=$suite,dst=/suite,readonly" \
    --mount "type=bind,src=$maps,dst=/maps,readonly" \
    --mount "type=bind,src=$out,dst=/out" -w /ws --entrypoint /bin/bash orange/noetic-build:noetic /suite/run.sh "$1"
}
if [[ ${EGO_SCENARIOS:-0} == 1 ]]; then
  run_rack_ego_probe S
  exit
fi
run_rack_ego_probe S &
single=$!
run_rack_ego_probe D &
double=$!
status=0
wait "$single" || status=1
wait "$double" || status=1
exit "$status"
