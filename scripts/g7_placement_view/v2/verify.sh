#!/usr/bin/env bash
set -eo pipefail
[[ $# == 6 && $1 == --phase && $3 == --parent && $5 == --out ]]
phase=$2 parent=$4 out=$(realpath -m "$6")
repo=$(git rev-parse --show-toplevel)
here=$repo/scripts/g7_placement_view/v2
[[ $ROS_LOCALHOST_ONLY == 1 && $ROS_DOMAIN_ID =~ ^(169|171)$ ]]
[[ $(git -C "${PROOT:?}" rev-parse HEAD) == "$parent" ]]
[[ $(git -C "${VIEW_BASE:?}" rev-parse HEAD) == b446c8ed04386a67a142dbf71e907354fa0ebad0 ]]
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1 PYTEST_DISABLE_PLUGIN_AUTOLOAD=1
mkdir "$out"
exec >"$out/log" 2>&1
cp "$here/score.py" "$out"
cat >"$out/replay.sh" <<'EOF'
#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")"
sha256sum --quiet -c SHA256SUMS
/usr/bin/python3 -B score.py . "$(cat phase)" "$@"
EOF
echo "$phase" > "$out/phase"
started=$(date +%s)
finish(){
    rc=$?
    if [[ -f "$out/input.cdr" ]]; then zstd -q "$out/input.cdr"; fi
    /usr/bin/python3 "$here/record.py" "$out" "$phase" "$rc" "$started"
    (cd "$out"; find . -type f ! -name SHA256SUMS -print0 | sort -z | xargs -0 sha256sum >SHA256SUMS)
}
trap finish EXIT
run() (
    cd "$1"
    shift
    source scripts/setup/env.sh
    export PYTHONPATH="$PWD/deployment_ws/scripts/orin_web_lite:$PWD/deployment_ws/scripts:$PWD/scripts/g10_planes/f06c:$PWD/scripts/g10_planes/f06e:$PWD/scripts/g10_planes/f06f:$PYTHONPATH"
    "$@"
)
passive(){
    local root=$1 tag=$2
    local script="$root/scripts/g10_planes/f06e/passive.py"
    local memory="/sys/fs/cgroup$(cut -d: -f3 /proc/self/cgroup)/memory.peak"
    if [[ $phase == perf && -r $memory ]]; then
        run "$root" systemd-run --user --scope --quiet bash -ec '
            /usr/bin/python3 "$1" "$2" "$3" 10
            echo "$3,$(cat "/sys/fs/cgroup$(cut -d: -f3 /proc/self/cgroup)/memory.peak")" >> "$2/memory.csv"
        ' _ "$script" "$out" "$tag"
    else
        run "$root" /usr/bin/python3 "$script" "$out" "$tag" 10
    fi
}
case "$phase" in
unit)
    run "$repo" /usr/bin/python3 -m pytest -q deployment_ws/scripts/orin_web_lite scripts/g10_planes/f06e/test_web.py
    node deployment_ws/scripts/orin_web_lite/test_boxes.js
    node deployment_ws/scripts/orin_web_lite/test_prescan.js
    ;;
live|perf)
    if [[ $phase == perf ]]; then
        for i in {1..5}; do passive "$VIEW_BASE" "T$i"; done
        passive "$PROOT" Pwarm
        passive "$repo" Cwarm
        for i in {1..5}; do
            if (( i%2 )); then
                passive "$PROOT" "P$i"
                passive "$repo" "C$i"
            else
                passive "$repo" "C$i"
                passive "$PROOT" "P$i"
            fi
        done
    fi
    run "$repo" /usr/bin/python3 "$here/feedback.py" "$out" "$phase"
    /usr/bin/python3 "$out/score.py" "$out" "$phase"
    ;;
rollback)
    passive "$PROOT" rollback
    mkdir "$out/study"
    run "$PROOT" /usr/bin/python3 scripts/g10_planes/f06e/browser.py "$out/study" live A
    ;;
*) exit 2 ;;
esac
