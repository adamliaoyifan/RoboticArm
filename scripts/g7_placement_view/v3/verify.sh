#!/bin/bash
set -eo pipefail
[[ $# == 6 && $1 == --phase && $3 == --parent && $5 == --out ]]
phase=$2 parent=$4 out=$(realpath -m "$6")
repo=$(git rev-parse --show-toplevel)
here=$repo/scripts/g7_placement_view/v3
previous=$repo/scripts/g10_planes/f06f
[[ ${ROS_LOCALHOST_ONLY:?} == 1 && ${ROS_DOMAIN_ID:?} =~ ^(169|171)$ ]]
[[ $(git -C "${PROOT:?}" rev-parse HEAD) == "$parent" ]]
mkdir "$out"
printf '{"phase":"%s","head":"%s","parent":"%s","domain":%s}\n' "$phase" "$(git rev-parse HEAD)" "$parent" "$ROS_DOMAIN_ID" > "$out/manifest.json"
printf 'sample,case,seconds,recheck_s\n' > "$out/timing.csv"
touch "$out/cases.jsonl"
printf '#!/bin/bash\ncd "$(dirname "$0")"\nsha256sum -c --quiet SHA256SUMS\n' > "$out/replay.sh"
finish() {
    status=$?
    echo "$phase exit $status" > "$out/RESULT.md"
    (cd "$out"; find . -type f ! -name SHA256SUMS -print0 | sort -z | xargs -0 sha256sum > SHA256SUMS)
}
trap finish EXIT
unset G7_UNDERLAY
sample() (
    tree=$1 name=$2
    cd "$tree"
    source "$previous/env.sh"
    export PYTHONPATH="$here:$here/../v1:$previous:$previous/../f03b:$tree/deployment_ws/scripts:$PYTHONPATH"
    export JOINT_ENDPOINT_EVIDENCE_DIR="$out/$name"
    case "$name" in
        unit)
            python3 -m pytest -xq "$here/test_target.py" "$previous/test_solver.py" |& tee "$out/unit.log"
            python3 "$here/check_archived_fk.py" "$out/fk" | tee "$out/fk.log" ;;
        archive)
            mkdir "$out/$name"
            bash "$repo/scripts/g10_planes/f05a/prepare.sh" "$out/$name"
            cd "$out/$name"
            PYTHONNOUSERSITE=1 python3 "$here/../v1/archive_catalog.py" "$repo" --directed |& tee run.log ;;
        *)
            testfile="$here/test_directed_pair.py"
            if [[ $name == parent ]]; then testfile="$previous/test_plus.py"; fi
            python3 -m pytest -xqs "$testfile" |& tee "$out/$name.log"
            grep -Eq '^[1-9][0-9]* passed' "$out/$name.log"
            python3 "$previous/audit.py" "$out/$name" >> "$out/timing.csv"
            python3 "$here/../v1/check_winner.py" "$out/$name"
            python3 - "$out/$name" <<'PY' >> "$out/timing.csv"
from pathlib import Path
import json,sys
root = Path(sys.argv[1])
rows = list((root/'preparation/study').glob('*/requests/*/summary.json'))
assert len(rows) == (0 if root.name == 'parent' else 4)
for path in rows:
    data = json.loads(path.read_bytes())
    t = data.get('validation', {}).get('recheck_ns')
    print(root.name, data['request_id'], data['elapsed_ns']/1e9, t/1e9 if t else '', sep=',')
PY
            ;;
    esac
    printf '{"case":"%s","result":"passed"}\n' "$name" >> "$out/cases.jsonl"
)
case "$phase" in
    unit) sample "$repo" unit ;;
    live) sample "$repo" archive; sample "$repo" plus-live ;;
    perf)
        sample "$repo" warm
        for i in {1..5}; do sample "$repo" "plus-$i"; done ;;
    rollback) sample "$PROOT" parent ;;
    *) exit 2 ;;
esac
