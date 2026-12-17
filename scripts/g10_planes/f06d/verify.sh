#!/usr/bin/env bash
set -eo pipefail
[[ $# == 6 && $1 == --phase && $3 == --parent && $5 == --out ]]
phase=$2 parent=$4 out=$(realpath -m "$6")
repo=$(git rev-parse --show-toplevel)
here=$repo/scripts/g10_planes/f06d
[[ $(git rev-parse HEAD^) == "$parent" && -z $(git status --porcelain) ]]
[[ ${ROS_LOCALHOST_ONLY:?} == 1 && ${ROS_DOMAIN_ID:?} == 171 ]]
tree=$repo
if [[ $phase == rollback ]]; then
    tree=${PROOT:?}
    [[ $(git -C "$tree" rev-parse HEAD) == "$parent" && -z $(git -C "$tree" status --porcelain) ]]
fi
mkdir "$out"
export OUT=$out
cd "$tree"
source scripts/setup/env.sh >/dev/null
review=$tree/deployment_ws/scripts/packing_review
export PYTHONPATH="$tree:$tree/scripts/g10_planes/f06c:$tree/src/luggage_planning/test:$tree/src/luggage_planning/scripts:$review:$PYTHONPATH"
export PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 PYTHONDONTWRITEBYTECODE=1
printf '{"phase":"%s","revision":"%s","domain":171,"localhost":true}\n' "$phase" "$(git rev-parse HEAD)" >"$out/manifest.json"
echo 'request,confirm_to_submit_ns' >"$out/timing.csv"
finish() {
    rc=$?
    trap - EXIT
    echo "$phase exit $rc" >"$out/RESULT.md"
    if [[ $phase == perf ]]; then
        echo 'not_evaluated. Requires paired T/P/C and a measured 5 Hz wall feed.' >>"$out/RESULT.md"
    fi
    printf '{"case":"capture","phase":"%s","exit":%d}\n' "$phase" "$rc" >"$out/cases.jsonl"
    (cd "$out"; find . -type f ! -name SHA256SUMS -print0 | sort -z | xargs -0 sha256sum >SHA256SUMS)
    exit "$rc"
}
trap finish EXIT
exec >"$out/verify.log" 2>&1
cat >"$out/replay.sh" <<EOF
set -eo pipefail
cd "$out"
sha256sum -c --quiet SHA256SUMS
source "$tree/scripts/setup/env.sh" >/dev/null
if [[ -f replay.py ]]; then python3 replay.py .; fi
EOF
case "$phase" in
    unit) python3 -m pytest -p no:cacheprovider -v "$here/test_capture.py" "$review/test_arrival.py" "$review/test_operator.py" ;;
    rollback) python3 -m pytest -p no:cacheprovider -v "$review/test_arrival.py" "$review/test_operator.py" ;;
    live)
        cp "$here/replay.py" "$out"
        timeout 120 python3 "$here/live.py"
        python3 "$out/replay.py" "$out" ;;
    perf)
        python3 - "$out" <<'PY'
import json,sys
from pathlib import Path
out = Path(sys.argv[1])
with (out/'timing.csv').open('a') as table:
    for line in (out.parent/'live/arrival.jsonl').read_text().splitlines():
        row = json.loads(line)
        if row['stage'] == 'confirmed':
            start = row['entered']
        if row['stage'] == 'submitted':
            print(row['request_id'], row['steady_ns'] - start, sep=',', file=table)
PY
        exit 2 ;;
    *) exit 64 ;;
esac
