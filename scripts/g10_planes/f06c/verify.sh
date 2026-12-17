#!/usr/bin/env bash
set -eo pipefail
[[ $# == 6 && $1 == --phase && $3 == --parent && $5 == --out ]]
phase=$2 parent=$4 out=$(realpath -m "$6")
repo=$(git rev-parse --show-toplevel)
here=$repo/scripts/g10_planes/f06c
plan=${G7_PLAN:?}
main=$(realpath "$plan/../../..")
base=${PROOT:?}
target=${TROOT:-$base}
head=$(git rev-parse HEAD)
[[ $(git rev-parse HEAD^) == "$parent" && -z $(git status --porcelain) ]]
for root in "$base" "$target"; do
    [[ $(git -C "$root" rev-parse HEAD) == "$parent" && -z $(git -C "$root" status --porcelain) ]]
done
[[ ${ROS_LOCALHOST_ONLY:?} == 1 && ${ROS_DOMAIN_ID:?} =~ ^(169|171)$ ]]
mkdir "$out"
cd "$out"
exec >log 2>&1
cp "$here/replay.py" .
cat >replay.sh <<'EOF'
#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")"
sha256sum --check --quiet SHA256SUMS
python3 replay.py "$@"
EOF
touch cases.jsonl transitions.jsonl
echo 'tag,sample,default_ns,select_ns,confirm_ns' >timing.csv
finish() {
    rc=$?
    trap - EXIT
    echo "$phase exit $rc" >RESULT.md
    if [[ -f metrics.json ]]; then cat metrics.json >>RESULT.md; fi
    zstd -q transitions.jsonl -o transitions.jsonl.zst
    find . -type f ! -name SHA256SUMS -print0 | sort -z | xargs -0 sha256sum >SHA256SUMS
    exit "$rc"
}
trap finish EXIT
(cd "$main"; sha256sum -c --quiet "$plan/INPUTS.sha256")
(cd "$plan"; sha256sum -c --quiet PLAN.sha256)
archive="$HOME/robotarm_bags/g10-prescan-20261215-1759"
(cd "$archive"; sha256sum -c --quiet SHA256SUMS)
function installed() {
    local tree=$1
    shift
    env -i HOME="$HOME" PATH=/usr/bin:/bin G7_PLAN="$plan" PYTHONDONTWRITEBYTECODE=1 \
        ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID="$ROS_DOMAIN_ID" RMW_IMPLEMENTATION=rmw_fastrtps_cpp \
        PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 \
        timeout 120 bash -c 'source "$1/scripts/setup/env.sh" >&2; shift; exec python3 "$@"' _ "$tree" "$@"
}
installed "$repo" - "$repo" "$phase" "$head" "$parent" <<'PY'
import hashlib, json, os, platform, sys, time
from pathlib import Path
from luggage_planning.deploy import study_session, study_evidence
import luggage_msgs.msg._study_view as view

root, phase, head, parent = sys.argv[1:]
tree = Path(root)
modules = {}
for m in (study_session, study_evidence, view):
    path = Path(m.__file__)
    assert path.is_relative_to(tree/'install')
    if m != view:
        assert path.read_bytes() == (tree/'src/luggage_planning/luggage_planning/deploy'/path.name).read_bytes()
    modules[str(path)] = hashlib.sha256(path.read_bytes()).hexdigest()
plan = Path(os.environ['G7_PLAN'])
manifest = dict(phase=phase, commit=head, parent=parent, dirty=False, start_ns=time.time_ns(),
                environment=platform.platform(), python=sys.version, modules=modules,
                domain=os.environ['ROS_DOMAIN_ID'], middleware=os.environ['RMW_IMPLEMENTATION'],
                plan=hashlib.sha256((plan/'PLAN.sha256').read_bytes()).hexdigest(),
                workload='O R1948 E2, synthetic-arrival', case_id='intent')
Path('manifest.json').write_text(json.dumps(manifest, indent=2))
PY
/usr/sbin/nvpmodel -q
head -n 1 /etc/nv_tegra_release
sha256sum "$repo"/install/luggage_msgs/lib/*typesupport*.so "$archive"/* >inputs.sha256
case "$phase" in
    unit)
        installed "$repo" -m pytest -vv --durations=0 "$here/test_session.py"
        ;;
    live)
        installed "$base" "$here/ros_probe.py" "$base" >parent.json
        installed "$repo" "$here/ros_probe.py" "$repo" >candidate.json
        cmp parent.json candidate.json
        installed "$repo" "$here/protocol.py"
        ;;
    perf)
        echo 'pid,recapture,prepare' >calls.csv
        sample() { installed "$1" "$here/bench.py" "$2"; }
        for n in 1 2 3 4 5; do sample "$target" "T$n"; done
        sample "$base" warmP
        sample "$repo" warmC
        for n in 1 2 3 4 5; do
            if ((n%2)); then sample "$base" "P$n"; sample "$repo" "C$n"
            else sample "$repo" "C$n"; sample "$base" "P$n"; fi
        done
        installed "$repo" "$here/bench.py" score
        ;;
    rollback)
        installed "$base" "$here/ros_probe.py" "$base" >rollback.json
        cmp ../live/parent.json rollback.json
        sha256sum --check --quiet ../live/inputs.sha256
        echo '{"case":"rollback","expected":"unchanged","actual":"unchanged"}' >>cases.jsonl
        ;;
    *) exit 2 ;;
esac
sha256sum --check --quiet inputs.sha256
python3 replay.py intent
