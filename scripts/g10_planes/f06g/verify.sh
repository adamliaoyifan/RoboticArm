#!/usr/bin/env bash
set -eo pipefail
[[ $# == 6 && $1 == --phase && $3 == --parent && $5 == --out ]]
phase=$2 parent=$4 out=$(realpath -m "$6")
repo=$(git rev-parse --show-toplevel)
cd "$repo"
here="$repo/scripts/g10_planes/f06g"
[[ $ROS_LOCALHOST_ONLY == 1 && $ROS_DOMAIN_ID == 169 ]]
[[ $(git rev-parse HEAD^) == "$parent" && $(git -C "${PROOT:?}" rev-parse HEAD) == "$parent" ]]
[[ $(git -C "${TROOT:?}" rev-parse HEAD) == b37fff01153fa7999a36f2cd0f5119a102d174c2 ]]
for tree in "$repo" "$PROOT" "$TROOT"; do test -z "$(git -C "$tree" status --porcelain)"; done
(cd "$G7_PLAN"; sha256sum -c --quiet PLAN.sha256)
main=$(realpath "$G7_PLAN/../../..")
(cd "$main"; sha256sum -c --quiet "$G7_PLAN/INPUTS.sha256")
unset G6_UNDERLAY G7_UNDERLAY G10_READONLY_TEST
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1 PYTEST_DISABLE_PLUGIN_AUTOLOAD=1
mkdir "$out"
exec > "$out/log" 2>&1
cp "$here/score.py" "$out"
cat > "$out/replay.sh" <<'EOF'
#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")"
sha256sum -c --quiet SHA256SUMS
for pair in plus-*; do
    if [[ -d "$pair" ]]; then python3 -B score.py "$pair"; fi
done
if [[ -d C5 ]]; then python3 -B score.py . compare; fi
EOF
printf '{"parent":"%s","commit":"%s","phase":"%s","domain":169,"seed":7,"plan":"%s","arch":"%s","dirty":false}\n' \
    "$parent" "$(git rev-parse HEAD)" "$phase" "$(sha256sum "$G7_PLAN/PLAN.sha256"|cut -d' ' -f1)" "$(uname -m)" > "$out/manifest.json"
echo 'sample,box,confirm_to_browser_s,solve_s,recheck_s' > "$out/timing.csv"
touch "$out/cases.jsonl"
finish(){
    rc=$?
    echo "$phase exit $rc" > "$out/RESULT.md"
    echo 'Field and independent cgroup peak memory not_evaluated' >> "$out/RESULT.md"
    printf '{"phase":"%s","exit":%d}\n' "$phase" "$rc" >> "$out/cases.jsonl"
    (cd "$out"; find . -type f ! -name SHA256SUMS -print0 |sort -z|xargs -0 sha256sum > SHA256SUMS)
}
trap finish EXIT
resources(){
    date --iso-8601=seconds
    uptime
    cat /sys/devices/system/cpu/cpu*/cpufreq/scaling_cur_freq /sys/class/thermal/thermal_zone*/temp 2>/dev/null || true
}
plus(){
    resources >> "$out/load"
    bash "$here/chain.sh" "$out/$1"
    python3 "$here/score.py" "$out/$1" >> "$out/timing.csv"
    printf '{"id":"%s","verified":2}\n' "$1" >> "$out/cases.jsonl"
}
legacy() (
    cd "$1"
    resources >> "$out/load"
    source scripts/setup/env.sh
    export PYTHONPATH="$PWD/src/luggage_planning/test:$PWD:$PWD/src/luggage_perception/test:$PWD/src/luggage_planning/scripts:$PYTHONPATH"
    bin="$(ros2 pkg prefix luggage_planning)/lib/luggage_planning"
    export JOINT_NATIVE_TEST_DOMAIN=169 JOINT_ENDPOINT_EVIDENCE_DIR="$out/$2"
    export JOINT_NATIVE_ENDPOINT_EXECUTABLE="$bin/grasp_local_check_node"
    export JOINT_NATIVE_CONNECTOR_EXECUTABLE="$bin/snapshot_joint_path_node"
    export JOINT_NATIVE_CERTIFIER_EXECUTABLE="$bin/validate_route_node"
    G10_READONLY_TEST=native python3 -B -m pytest -xq src/luggage_planning/test/test_g10_readonly_stack.py
    test -s "$out/$2/preparation/two.json"
)
case "$phase" in
unit)
    bash scripts/g10_planes/f05c/verify.sh --phase unit --parent "$parent" --out "$out/legacy"
    source scripts/setup/env.sh
    export PYTHONPATH="$PWD/src/luggage_planning/test:$PWD/deployment_ws/scripts:$PWD/deployment_ws/scripts/packing_review:$PWD/src/luggage_planning/scripts:$PYTHONPATH"
    python3 -B -m pytest -q "$here/test_terminals.py" "$here/test_launch.py" --basetemp="$out/tmp" ;;
live)
    bash scripts/g10_planes/f05c/verify.sh --phase live --parent "$parent" --out "$out/legacy"
    for card in f06a f06b; do
        bash "scripts/g10_planes/$card/verify.sh" --phase live --parent "$parent" --out "$out/$card"
    done
    plus plus-live ;;
perf)
    for n in {1..5}; do legacy "$TROOT" "T$n"; done
    legacy "$PROOT" warmP
    legacy "$repo" warmC
    plus plus-warm
    for n in {1..5}; do
        if ((n%2)); then
            legacy "$PROOT" "P$n"; legacy "$repo" "C$n"
        else
            legacy "$repo" "C$n"; legacy "$PROOT" "P$n"
        fi
        plus "plus-$n"
    done
    python3 "$here/score.py" "$out" compare ;;
rollback)
    legacy "$PROOT" rollback
    (cd "$PROOT"; source scripts/setup/env.sh
     deployment_ws/scripts/acceptance.sh g10 "$HOME/robotarm_bags/g10-prescan-20261215-1759" --dry-run
     export PYTHONPATH="$PWD/deployment_ws/scripts/orin_web_lite:$PWD/deployment_ws/scripts:$PYTHONPATH"
     cd deployment_ws/scripts/orin_web_lite
     python3 -B "$here/../f06e/passive.py" "$out" rollback 3) ;;
*) exit 2 ;;
esac
