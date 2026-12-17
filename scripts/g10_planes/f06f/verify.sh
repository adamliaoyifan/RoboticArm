#!/bin/bash
set -eo pipefail
[[ $# == 6 && $1 == --phase && $3 == --parent && $5 == --out ]]
phase=$2 parent=$4 out=$(realpath -m "$6")
repo=$(git rev-parse --show-toplevel)
here=$repo/scripts/g10_planes/f06f
[[ ${ROS_LOCALHOST_ONLY:?} == 1 && ${ROS_DOMAIN_ID:?} =~ ^(169|171)$ ]]
[[ $(git rev-parse HEAD^) == "$parent" && $(git -C "${PROOT:?}" rev-parse HEAD) == "$parent" ]]
[[ $(git -C "${TROOT:?}" rev-parse HEAD) == b37fff01153fa7999a36f2cd0f5119a102d174c2 ]]
for tree in "$repo" "$TROOT" "$PROOT"; do
    test -z "$(git -C "$tree" status --porcelain)"
done
unset G7_UNDERLAY G10_READONLY_TEST
mkdir "$out"
printf '{"phase":"%s","head":"%s","parent":"%s","domain":%s}\n' "$phase" "$(git rev-parse HEAD)" "$parent" "$ROS_DOMAIN_ID" > "$out/manifest.json"
printf 'sample,box,solve_s,recheck_s\n' > "$out/timing.csv"
touch "$out/cases.jsonl"
cp "$here/audit.py" "$out"
cat > "$out/replay.sh" <<'REPLAY'
#!/bin/bash
set -eo pipefail
cd "$(dirname "$0")"
sha256sum -c --quiet SHA256SUMS
for sample in plus-*; do
    if [[ -d "$sample" ]]; then python3 -B audit.py "$sample"; fi
done
REPLAY
finish() {
    status=$?
    echo "$phase exit $status" > "$out/RESULT.md"
    if [[ $phase == perf ]]; then
        echo "Cgroup peak memory qualification requires independent process groups." >> "$out/RESULT.md"
    fi
    (cd "$out"; find . -type f ! -name SHA256SUMS -print0 | sort -z | xargs -0 sha256sum > SHA256SUMS)
}
trap finish EXIT
(cd "${G7_PLAN:?}"; sha256sum -c --quiet PLAN.sha256)
(cd "$G7_PLAN/../../.."; sha256sum -c --quiet "$G7_PLAN/INPUTS.sha256")
tests=src/luggage_planning/test
sample() (
    tree=$1 name=$2
    shift 2
    cd "$tree"
    source "$here/env.sh"
    export JOINT_ENDPOINT_EVIDENCE_DIR="$out/$name"
    uptime >> "$out/load"
    python3 -B -m pytest -xq "$@" 2>&1 | tee "$out/$name.log"
    grep -Eq '^[1-9][0-9]* passed' "$out/$name.log"
    if [[ $name == plus-* ]]; then python3 -B "$here/audit.py" "$out/$name" >> "$out/timing.csv"; fi
    printf '{"case":"%s","head":"%s","result":"passed"}\n' "$name" "$(git rev-parse HEAD)" >> "$out/cases.jsonl"
)
case "$phase" in
    unit)
        sample "$repo" unit "$here/test_solver.py" src/luggage_packing/test/test_selected_pose_{admission,diagnostics}.py \
            "$tests"/test_joint_operation_{issuance,contracts,candidates}.py "$tests"/test_preparation_{refresh,map_inputs}.py ;;
    live)
        (cd "$repo"; source "$here/env.sh"; bash "$here/archive.sh" "$out")
        sample "$repo" plus-live "$here/test_plus.py" ;;
    perf)
        workload=$tests/test_g10_readonly_stack.py
        for i in {1..5}; do sample "$TROOT" "T$i" "$workload"; done
        sample "$PROOT" warmP "$workload"
        sample "$repo" warmC "$workload"
        sample "$repo" warmStudy "$here/test_plus.py"
        for i in {1..5}; do
            if ((i % 2)); then
                sample "$PROOT" "P$i" "$workload"
                sample "$repo" "C$i" "$workload"
            else
                sample "$repo" "C$i" "$workload"
                sample "$PROOT" "P$i" "$workload"
            fi
            sample "$repo" "plus-$i" "$here/test_plus.py"
        done
        python3 - "$out" <<'PY'
from pathlib import Path
import json, sys
root = Path(sys.argv[1])
for index in (0, 1):
    peak = {}
    for label in 'TPC':
        samples = [json.loads((root/f'{label}{n}/preparation/two.json').read_text())
                   ['results'][index]['elapsed_s'] for n in range(1, 6)]
        peak[label] = max(samples)
    print(index+1, peak)
    assert peak['C'] <= 1.10 * min(peak['T'], peak['P'])
PY
        ;;
    rollback)
        prep=$tests/test_joint_operation_preparation_native.py
        sample "$PROOT" rollback "$prep::test_generated_prepare_rpc_returns_whole_certified_plan" \
            "$prep::test_invalid_prepare_inputs_return_inactive_plan" ;;
    *) exit 2 ;;
esac
