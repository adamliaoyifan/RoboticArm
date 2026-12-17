#!/bin/bash
set -eo pipefail
[[ $# == 6 && $1 == --phase && $3 == --parent && $5 == --out ]]
phase=$2 parent=$4 out=$(realpath -m "$6")
repo=$(git rev-parse --show-toplevel)
here=$repo/scripts/g7_placement_view/v1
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
    export JOINT_ENDPOINT_EVIDENCE_DIR="$out/$name"
    if [[ $name == unit ]]; then
        python3 -m pytest -xq "$here/test_catalog.py" "$previous/test_solver.py" |& tee "$out/unit.log"
    elif [[ $name == archive* ]]; then
        mkdir "$out/$name"
        bash "$repo/scripts/g10_planes/f05a/prepare.sh" "$out/$name"
        cd "$out/$name"
        # The archive used system SciPy. A user-installed Qhull changes two P1-B ties by one ULP.
        PYTHONNOUSERSITE=1 PYTHONPATH="$previous/../f03b:$PYTHONPATH" \
            python3 "$here/archive_catalog.py" "$repo" |& tee run.log
        awk -v run="$name" '/^P[13]-/ {print run "," $1 "," $4 ","}' run.log >> "$out/timing.csv"
    else
        python3 -m pytest -xq "$previous/test_plus.py" |& tee "$out/$name.log"
        python3 "$previous/audit.py" "$out/$name" >> "$out/timing.csv"
        python3 "$here/check_winner.py" "$out/$name" "${3:-}"
    fi
    printf '{"case":"%s","result":"passed"}\n' "$name" >> "$out/cases.jsonl"
)
case "$phase" in
    unit) sample "$repo" unit ;;
    live) sample "$repo" archive; sample "$repo" plus-live ;;
    perf)
        sample "$repo" archive-warm
        for i in {1..5}; do sample "$repo" "archive-$i"; done ;;
    rollback) sample "$PROOT" plus-parent --rollback ;;
    *) exit 2 ;;
esac
