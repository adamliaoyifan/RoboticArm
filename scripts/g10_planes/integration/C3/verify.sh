#!/usr/bin/env bash
set -eo pipefail
: "${P:?primary workspace}" "${RR:?R1948 reference}" "${D:?C2 tree}" "${OUT:?new directory}"
here=$(dirname "$(realpath "$0")")
candidate=$(git -C "$here" rev-parse --show-toplevel)
mkdir "$OUT"
OUT=$(realpath "$OUT")
exec > "$OUT/run.log" 2>&1
trap 'echo status=$?; date -Is' EXIT
date -Is
uname -a
nvpmodel -q
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=169 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export ROS_LOG_DIR="$OUT/ros" PYTHONDONTWRITEBYTECODE=1 PYTEST_DISABLE_PLUGIN_AUTOLOAD=1
unset AMENT_PREFIX_PATH COLCON_PREFIX_PATH CMAKE_PREFIX_PATH PYTHONPATH LD_LIBRARY_PATH R1948_RESTORE_TIMING
test "$(git -C "$D" rev-parse HEAD)" = b8eafa0d4cd07ea143aa32c2e10f9146d5df8eac
test "$(git -C "$RR" rev-parse HEAD)" = 6d4947eb15b0d53024ee8e4c04ce16bee83ad8bf
git -C "$candidate" diff --check b8eafa0d HEAD
(cd "$P/docs/plans/2026-12-19_g7-integration" && sha256sum -c PLAN.sha256)
(cd "$HOME/robotarm_bags/g10-prescan-20261215-1759" && sha256sum --quiet -c SHA256SUMS)

activate() {
    cd "$1"
    source scripts/setup/env.sh
    export PYTHONPATH="$PWD:$PWD/src/luggage_perception/test:$PWD/deployment_ws/scripts:$PYTHONPATH"
}
for tree in "$D" "$RR" "$candidate"; do
    (
        activate "$tree"
        git rev-parse HEAD
        test -z "$(git status --porcelain)"
        for pkg in luggage_msgs uld_occ_observer luggage_mapping luggage_packing luggage_planning; do
            prefix=$(ros2 pkg prefix "$pkg")
            echo "$prefix"
            test "$prefix" = "$PWD/install/$pkg"
        done
        if [[ $tree != "$D" ]]; then
            test "$(ros2 pkg prefix luggage_surface_geometry)" = "$PWD/install/luggage_surface_geometry"
            python3 -B -c 'from luggage_mapping.lidar_surface import _g10_voxel; print(_g10_voxel.__file__)'
        fi
    )
done

rollback() (
    activate "$D"
    python3 -B -m pytest -q --junitxml="$OUT/$1.xml" src/luggage_packing/test/test_selected_pose_admission.py
)

rollback parent
(
    activate "$candidate"
    python3 -B -m pytest -q --junitxml="$OUT/unit.xml" \
        src/luggage_surface_geometry/test/test_geometry.py \
        src/luggage_mapping/test/test_{lidar_surface,placement_surface,plane_hypothesis,sensor_profile}.py \
        src/luggage_packing/test/test_{height_envelope,support_report,selected_pose_admission}.py \
        scripts/g10_planes/f06a/test_study.py "$here/test_compare.py" "$here/test_timing.py"
)

replay() (
    activate "$1"
    local side=$2
    bash scripts/g10_planes/replay_r1948.sh --output-root "$OUT/$side" > "$OUT/$side.log" 2>&1
    local dirs=("$OUT/$side"/r1948-*)
    test "${#dirs[@]}" = 1
    export R1948_RUN="${dirs[0]}"
    echo "$R1948_RUN" > "$OUT/$side.path"
    test "$(cat "$R1948_RUN/exit")" = 0
    test ! -s "$R1948_RUN/git-status.txt"
    bash scripts/g10_planes/test_replay_r1948.sh "$R1948_RUN" > "$OUT/$side-fixture.log" 2>&1
    python3 -B -m pytest -q --junitxml="$OUT/$side-identity.xml" "$here/test_identity.py"
    source "$candidate/scripts/g10_planes/r1948_common.bash"
    build_r1948_restore "$OUT/$side-timed-restore"
)
replay "$RR" reference
replay "$candidate" candidate
ref=$(cat "$OUT/reference.path")
test_run=$(cat "$OUT/candidate.path")
python3 -B "$here/compare.py" "$ref" "$test_run" "$OUT/compare.json"
if grep -E 'skipped="[1-9]|tests="0"' "$OUT"/*.xml >/dev/null; then exit 1; fi

for run in {0..5}; do
    order=(reference candidate)
    if ((run && run%2==0)); then order=(candidate reference); fi
    for side in "${order[@]}"; do
        tree=$RR
        if [[ $side == candidate ]]; then tree=$candidate; fi
        echo "$run $side $(date -Is)"
        uptime
        cat /sys/devices/system/cpu/cpu2/cpufreq/scaling_cur_freq /sys/class/thermal/thermal_zone0/temp
        input=$(cat "$OUT/$side.path")
        env -i HOME="$HOME" PATH=/usr/bin:/bin bash "$here/worker.sh" "$tree" "$input/input" \
            "$OUT/$side-timed-restore" "$OUT/$run-$side" > "$OUT/$run-$side.log" 2>&1
    done
done
rollback rollback
for tree in "$D" "$RR" "$candidate"; do test -z "$(git -C "$tree" status --porcelain)"; done
for dir in "$ref" "$test_run"; do (cd "$dir"; sha256sum --quiet -c inputs.sha256); done
(cd "$HOME/robotarm_bags/g10-prescan-20261215-1759" && sha256sum --quiet -c SHA256SUMS)
python3 -B "$here/timing.py" "$OUT" "$ref"
