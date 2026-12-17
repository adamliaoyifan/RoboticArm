#!/usr/bin/env bash
set -eo pipefail
[[ $# == 6 && $1 == --phase && $3 == --parent && $5 == --out ]]
phase=$2 parent=$4 out=$(realpath -m "$6")
repo=$(git rev-parse --show-toplevel)
here=$repo/scripts/g10_planes/f06e
[[ $(git rev-parse HEAD^) == "$parent" && $(git -C "$PROOT" rev-parse HEAD) == "$parent" ]]
[[ $(git -C "$TROOT" rev-parse HEAD) == b37fff01153fa7999a36f2cd0f5119a102d174c2 ]]
for root in "$repo" "$PROOT" "$TROOT"; do [[ -z $(git -C "$root" status --porcelain) ]]; done
[[ $ROS_LOCALHOST_ONLY == 1 && $ROS_DOMAIN_ID =~ ^(169|171)$ && -d $G7_PLAN ]]
mkdir "$out"
exec >"$out/log" 2>&1
cp "$here/replay.py" "$out"
cat >"$out/replay.sh" <<'EOF'
#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")"
sha256sum --quiet -c SHA256SUMS
python3 replay.py "$@"
EOF
finish(){
    result=$?
    python3 "$here/record.py" "$phase" "$out" "$result"
    (cd "$out"; find . -type f ! -name SHA256SUMS -print0 |sort -z|xargs -0 sha256sum >SHA256SUMS)
}
trap finish EXIT
run(){
    local root=$1
    shift
    (
        source /opt/ros/humble/setup.bash
        source "${F06E_OVERLAY:-$root/install}/local_setup.bash"
        export PYTHONPATH=$root/deployment_ws/scripts/orin_web_lite:$root/deployment_ws/scripts:$repo/scripts/g10_planes/f06c:$PYTHONPATH
        cd "$root/deployment_ws/scripts/orin_web_lite"
        timeout 120 "$@"
    )
}
passive(){
    run "$1" python3 "$here/passive.py" "$out" "$2" "$3"
}
case "$phase" in
unit)
    node "$here/test_grid.mjs"
    run "$repo" python3 -m unittest discover -s "$here" -p test_web.py -v
    run "$repo" python3 -m unittest test_lite test_box_layer test_live_scene
    run "$repo" node test_boxes.js
    run "$repo" node test_prescan.js
    ;;
live|perf)
    if [[ $phase == live ]]; then
        passive "$repo" passive 3
    else
        passive "$TROOT" T 50
        passive "$PROOT" Pwarm 1
        passive "$repo" Cwarm 1
        for i in {1..5}; do
            if (( i%2 )); then
                passive "$PROOT" P$i 10
                passive "$repo" C$i 10
            else
                passive "$repo" C$i 10
                passive "$PROOT" P$i 10
            fi
        done
    fi
    for sample in A B; do
        mkdir "$out/$sample"
        run "$repo" python3 "$here/browser.py" "$out/$sample" "$phase" "$sample"
    done
    python3 "$out/replay.py"
    ;;
rollback) passive "$PROOT" rollback 3 ;;
*) exit 2 ;;
esac
