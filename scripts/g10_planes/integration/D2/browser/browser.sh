#!/usr/bin/env bash
set -eo pipefail
: "${D1_CASES:?D1 verified F06F preparation folder}" "${OUT:?fresh root}" "${RECORD:?R1948 recorded directory}" "${T:?T tree}"
probe=$(dirname "$(realpath "$0")")
X=$(git -C "$probe" rev-parse --show-toplevel)
mkdir "$OUT"
OUT=$(realpath "$OUT")
exec > "$OUT/run.log" 2>&1
trap 'echo status=$?; date -Is' EXIT
date -Is
nvpmodel -q
firefox --version
test "$(git -C "$T" rev-parse HEAD)" = 5e41c63fd51658bd50f7cd3829e851c46e6f57b4
test "$(cat "$D1_CASES/../../revision")" = ad06287849fcc036db15046104a8d061a53438ef
for i in {0..5}; do
    order="T X"
    if [[ $i == 2 || $i == 4 ]]; then order="X T"; fi
    for side in $order; do (
        cd "${!side}"
        test -z "$(git status --porcelain)"
        dir="$OUT/$i-$side"
        mkdir "$dir"
        echo "$(date -Is) $i $side $(git rev-parse HEAD)"
        uptime
        cat /sys/class/thermal/thermal_zone0/temp
        unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH LD_LIBRARY_PATH PYTHONPATH
        source scripts/g10_planes/four_poses/env.sh
        export PYTHONPATH="$PWD/scripts/g10_planes/four_poses:$PYTHONPATH"
        python3 -Bu "$probe/pages.py" "$RECORD" "$dir/maps" > "$dir/pages.jsonl"
        python3 -Bu "$probe/lines.py" "$D1_CASES" "$dir/lines" "$side" > "$dir/lines.jsonl"
        date -Is > "$dir/finished"
    ); done
done
python3 -B "$probe/score_browser.py" "$OUT"
