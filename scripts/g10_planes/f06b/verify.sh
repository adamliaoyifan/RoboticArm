#!/usr/bin/env bash
set -eo pipefail
[[ $# == 6 && $1 == --phase && $3 == --parent && $5 == --out ]]
phase=$2 parent=$4 out=$(realpath -m "$6")
here=$(dirname "$(realpath "$0")")
repo=$(git rev-parse --show-toplevel)
cd "$repo"
base=${PROOT:?clean parent required}
plan=${G7_PLAN:?plan directory required}
main=$(realpath "$plan/../../..")
[[ $(git -C "$base" rev-parse HEAD) == "$parent" && -z $(git -C "$base" status --porcelain) ]]
[[ $(git rev-parse HEAD^) == "$parent" && -z $(git status --porcelain) ]]
(cd "$main"; sha256sum -c --quiet "$plan/INPUTS.sha256")
(cd "$plan"; sha256sum -c --quiet PLAN.sha256)
mkdir "$out"
exec > "$out/log" 2>&1
finish() {
    status=$?
    echo "$phase exit $status" > "$out/RESULT.md"
    (cd "$out"; find . -type f ! -name SHA256SUMS -print0 | sort -z | xargs -0 sha256sum > SHA256SUMS)
}
trap finish EXIT
printf 'cd %q\nexport PROOT=%q G7_PLAN=%q\n' "$repo" "$base" "$plan" > "$out/replay.sh"
printf 'bash %q --phase %q --parent %q --out %q-"$(date +%%s)"\n' \
    "$here/verify.sh" "$phase" "$parent" "$out-replay" >> "$out/replay.sh"
run() {
    local tree=$1
    shift
    env -i HOME="$HOME" PATH=/usr/bin:/bin OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 \
        PYTHONDONTWRITEBYTECODE=1 PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 ROS_LOCALHOST_ONLY=1 \
        bash -eo pipefail -c '
            cd "$1"
            shift
            source install/setup.bash
            export PYTHONPATH=$PWD/src/luggage_mapping/test:$PWD/src/luggage_planning/test:$PYTHONPATH
            exec "$@"
        ' study "$tree" "$@"
}
run "$repo" python3 - "$out" "$phase" "$parent" "$(git rev-parse HEAD)" "$plan" <<'PY'
import hashlib, json, os, platform, sys
from pathlib import Path
from luggage_planning.joint_operation import study_scene, study_scene_map
out, phase, parent, commit, plan = sys.argv[1:]
for module in (study_scene, study_scene_map):
    file = Path(module.__file__)
    assert file.is_relative_to(Path.cwd()/'install')
    assert file.read_bytes() == (Path('src/luggage_planning/luggage_planning/joint_operation')/file.name).read_bytes()
report = dict(phase=phase, parent=parent, commit=commit, dirty=False, host=platform.platform(),
              python=sys.version, ros=os.environ['ROS_DISTRO'], module=study_scene.__file__,
              plan=hashlib.sha256(Path(plan,'PLAN.sha256').read_bytes()).hexdigest())
Path(out,'manifest.json').write_text(json.dumps(report, indent=2))
PY
sample() {
    env -i HOME="$HOME" PATH=/usr/bin:/bin bash "$here/sample.sh" "$@"
}
case "$phase" in
    unit)
        run "$repo" python3 -m pytest -q src/luggage_planning/test/test_{study_scene,private_scene_reuse,joint_operation_scenes,placement_prior_volume,placement_prior_snapshot}.py ;;
    live)
        sample "$repo" "$out/candidate" live
        for case in A B; do
            ln -s "$case/initial.cdr" "$out/candidate/$case.cdr"
            ln -s "$case/scene.json" "$out/candidate/$case.json"
        done
        run "$repo" python3 "$here/../f05b/score.py" "$out/candidate"
        run "$repo" python3 "$here/check_phases.py" "$out/candidate" ;;
    perf)
        for i in warm 1 2 3 4 5; do
            order="P C"
            if [[ $i == 2 || $i == 4 ]]; then order="C P"; fi
            for side in $order; do
                tree=$base mode=baseline
                if [[ $side == C ]]; then tree=$repo mode=study; fi
                run "$tree" taskset -c 2 python3 "$here/../f05b/small.py" > "$out/$side$i-small.json"
                sample "$tree" "$out/$side$i" "$mode"
            done
        done
        run "$repo" python3 "$here/perf.py" "$out" ;;
    rollback)
        sample "$repo" "$out/current" rollback
        sample "$base" "$out/parent" rollback
        run "$base" python3 "$here/../f05b/small.py" > "$out/default.json" ;;
    *) exit 2 ;;
esac
