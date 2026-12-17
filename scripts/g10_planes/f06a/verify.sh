#!/usr/bin/env bash
# See README.md for the isolated parent installation and archived inputs.
set -eo pipefail
[[ $# == 6 && $1 == --phase && $3 == --parent && $5 == --out ]]
phase=$2 parent=$4 out=$(realpath -m "$6")
here=$(dirname "$(realpath "$0")")
repo=$(git rev-parse --show-toplevel)
cd "$repo"
base=${PROOT:?set PROOT to the clean G6 integration worktree}
plan=${G7_PLAN:?set G7_PLAN to the plan directory}
main=$(realpath "$plan/../../..")
archive="$main/docs/status/evidence/g10-planes-g6/v3"
[[ $(git -C "$base" rev-parse HEAD) == "$parent" && -z $(git -C "$base" status --porcelain) ]]
[[ $(git rev-parse HEAD^) == "$parent" && -z $(git status --porcelain) ]]
(cd "$main"; sha256sum -c --quiet "$plan/INPUTS.sha256")
(cd "$plan"; sha256sum -c --quiet PLAN.sha256)
source scripts/setup/env.sh
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 PYTHONOPTIMIZE=0
export PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 PYTHONDONTWRITEBYTECODE=1 ROS_LOCALHOST_ONLY=1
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
python3 - "$out" "$phase" "$parent" "$(git rev-parse HEAD)" <<'PY'
import hashlib, json, os, platform, sys
from pathlib import Path
from luggage_planning.placement_prior import plane_study, plane_windows
out, phase, parent, commit = sys.argv[1:]
for module in (plane_study, plane_windows):
    file = Path(module.__file__)
    assert file.is_relative_to(Path.cwd()/'install')
    assert file.read_bytes() == (Path('src/luggage_planning/luggage_planning/placement_prior')/file.name).read_bytes()
plan = Path(os.environ['G7_PLAN'])
report = dict(phase=phase, parent=parent, commit=commit, dirty=False, host=platform.platform(),
              python=sys.version, ros=os.environ['ROS_DISTRO'], module=plane_study.__file__,
              plan=hashlib.sha256((plan/'PLAN.sha256').read_bytes()).hexdigest())
Path(out, 'manifest.json').write_text(json.dumps(report, indent=2))
PY
if [[ "$phase" == unit ]]; then
    python3 -m pytest -q "$here/test_study.py" src/luggage_mapping/test/test_plane_hypothesis.py \
        src/luggage_packing/test/{test_support_report,test_height_envelope}.py \
        src/luggage_packing/test/test_placement_query.py::test_four_directed_headings_survive_identical_footprints_and_pool_limits
    exit
fi
bash "$here/../f05a/prepare.sh" "$out"
chmod u+w "$out/input"
cp "$archive/p3-red/paired.csv" "$out/input/"
cp src/luggage_planning/config/attachment_geometry.yaml "$out/input/attachment.yaml"
chmod -R a-w "$out/input"
(cd "$out"; sha256sum input/* > inputs.sha256)
sample() {
    date --iso-8601=seconds
    uptime
    env -i HOME="$HOME" PATH=/usr/bin:/bin bash "$here/worker.sh" "$@"
}
case "$phase" in
    live)
        sample "$repo" "$out" candidate live
        python3 "$here/score.py" "$out/candidate" "$archive" ;;
    perf)
        # T=P for independent F06A. The warm-up is not scored.
        sample "$base" "$out" warmP perf
        sample "$repo" "$out" warmC perf
        sample "$repo" "$out" warmStudy study
        for n in 1 2 3 4 5; do
            if ((n % 2)); then
                sample "$base" "$out" "P$n" perf
                sample "$repo" "$out" "C$n" perf
            else
                sample "$repo" "$out" "C$n" perf
                sample "$base" "$out" "P$n" perf
            fi
            sample "$repo" "$out" "study$n" study
        done
        python3 "$here/perf.py" "$out" ;;
    rollback)
        sample "$repo" "$out" current native
        sample "$base" "$out" parent native
        for case in A B; do
            cmp <(gzip -dc "$out/current/$case.csv.gz") <(gzip -dc "$out/parent/$case.csv.gz")
        done
        python3 - "$out" <<'PY'
import json,sys
from pathlib import Path
for branch in ('current','parent'):
    rows = json.loads(Path(sys.argv[1], branch, 'peak.json').read_text())
    assert [(rows[k]['count'], rows[k]['accepted']) for k in 'AB'] == [(64488,0),(68256,0)]
PY
        ;;
    *) exit 2 ;;
esac
(cd "$out"; sha256sum --check --quiet inputs.sha256)
