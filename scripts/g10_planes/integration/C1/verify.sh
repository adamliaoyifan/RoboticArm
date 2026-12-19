#!/usr/bin/env bash
set -eo pipefail
: "${AB:?clean AB build}" "${T:?clean G7 test build}" "${OUT:?new evidence directory}"
here=$(dirname "$(realpath "$0")")
candidate=$(git -C "$here" rev-parse --show-toplevel)
frames="${FRAMES:-$HOME/RoboticArm-origin-master/docs/status/evidence/orin-g10-2012}"
mkdir "$OUT"
OUT=$(realpath "$OUT")
exec > "$OUT/run.log" 2>&1
trap 'echo status=$?; date -Is' EXIT
date -Is
uname -a
uptime
nproc
nvpmodel -q
export ROS_DOMAIN_ID=169 ROS_LOCALHOST_ONLY=1 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
export ROS_LOG_DIR="$OUT/ros"
for tree in "$AB" "$T" "$candidate"; do
    git -C "$tree" rev-parse HEAD
    test -z "$(git -C "$tree" status --porcelain)"
    test -f "$tree/install/local_setup.bash"
done
test "$(git -C "$AB" rev-parse HEAD)" = 0b17f875c3bf12850b98e0341596e4a5d1c20611
test "$(git -C "$T" rev-parse HEAD)" = 5e41c63fd51658bd50f7cd3829e851c46e6f57b4
git -C "$candidate" diff --exit-code 5e41c63f HEAD -- src/luggage_msgs
git -C "$candidate" diff --exit-code --diff-filter=DMT 0b17f875 HEAD -- src/luggage_msgs/{msg,srv,action}

overlay() (
    cd "$1" || exit 1
    shift
    unset AMENT_PREFIX_PATH COLCON_PREFIX_PATH CMAKE_PREFIX_PATH PYTHONPATH LD_LIBRARY_PATH
    source scripts/setup/env.sh || exit 1
    test "$(ros2 pkg prefix luggage_msgs)" = "$PWD/install/luggage_msgs" || exit 1
    exec "$@"
)

peer_pair() {
    local name=$1 origin=$2 remote=$3
    overlay "$remote" timeout 110 python3 -B "$here/peer.py" server "$name" "$OUT" &
    local server=$! failed=0
    overlay "$origin" timeout 110 python3 -B "$here/peer.py" client "$name" "$OUT" || failed=1
    wait "$server" || failed=1
    test "$failed" = 0
    for side in client server; do
        test "$(wc -l < "$OUT/$name/$side/trace.jsonl")" = 32
    done
}

for group in legacy study; do
    reference=$AB
    if [[ $group == study ]]; then reference=$T; fi
    base=$OUT/$group
    overlay "$reference" python3 -B "$here/cdr.py" write "$group" "$frames" "$base/from-ref"
    overlay "$candidate" python3 -B "$here/cdr.py" read "$group" "$frames" "$base/at-candidate" --source "$base/from-ref"
    overlay "$candidate" python3 -B "$here/cdr.py" write "$group" "$frames" "$base/from-candidate"
    cmp "$base/from-ref/schema.json" "$base/from-candidate/schema.json"
    overlay "$reference" python3 -B "$here/cdr.py" read "$group" "$frames" "$base/at-ref" --source "$base/from-candidate"
done
peer_pair t_to_c "$T" "$candidate"
peer_pair c_to_t "$candidate" "$T"

for group in legacy study; do
    reference=$AB
    if [[ $group == study ]]; then reference=$T; fi
    for run in {1..5}; do
        order=(reference candidate)
        if ((run%2==0)); then order=(candidate reference); fi
        for side in "${order[@]}"; do
            echo "$group $side $run $(date -Is)"
            uptime
            cat /sys/devices/system/cpu/cpu2/cpufreq/scaling_cur_freq /sys/class/thermal/thermal_zone0/temp
            overlay "${!side}" taskset -c 2 python3 -B "$here/cdr.py" time "$group" "$frames" "$OUT/$group/$side-$run"
        done
    done
done
overlay "$AB" python3 -B "$here/cdr.py" read legacy "$frames" "$OUT/rollback" --source "$OUT/legacy/from-ref"
python3 -B "$here/score.py" "$OUT"
