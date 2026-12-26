#!/usr/bin/env bash
# One isolated Orin campaign. All ports are localhost test services.
set -eo pipefail
cd "$(git rev-parse --show-toplevel)"
root=scripts/g10_planes/integration/support
out=$(realpath -m "${1:?expected a fresh output directory}")
first=${2:?expected first of ten unused localhost DDS domains}
[[ "$first" =~ ^[0-9]+$ ]] && (( first > 0 && first < 223 )) || exit 2
unset G7_ENTRY_CAMPAIGN G7_ENTRY_RECOVERY
survey_module=g10_planes.integration.support.r1948
case ${3:-legacy} in
    legacy) ;;
    entry)
        export G7_ENTRY_CAMPAIGN=1 G7_ENTRY_RECOVERY=1
        survey_module=g10_planes.integration.support.entry_field ;;
    *) exit 2 ;;
esac
revision=$(git rev-parse HEAD)
test -z "$(git status --porcelain)"
grep -q '^CMAKE_BUILD_TYPE:STRING=Release$' build/luggage_planning/CMakeCache.txt
mkdir "$out"
export G7_UNDERLAY="$PWD" PYTHONDONTWRITEBYTECODE=1
unset HELD_SHARD HELD_RUN AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH PYTHONPATH LD_LIBRARY_PATH ROS_PACKAGE_PATH PKG_CONFIG_PATH
echo "$revision" > "$out/revision"
date --iso-8601=seconds
pids=()
wait_trials() {
    local pid failed=0
    for pid in "${pids[@]}"; do
        wait "$pid" || failed=1
    done
    pids=()
    test -z "$(git status --porcelain)"
    test "$(git rev-parse HEAD)" = "$revision"
    return "$failed"
}
i=0
for mode in controls raised recovery; do
    "$root/run.sh" "$mode" "$out/$mode" "$((first+i))" > "$out/$mode.log" 2>&1 &
    pids+=("$!")
    i=$((i+1))
done
wait_trials
date --iso-8601=seconds
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID="$first"
source scripts/g10_planes/f06f/env.sh
source scripts/g10_planes/r1948_common.bash
export PYTHONPATH="$out/raised/codec:$PWD/scripts:$PWD/src/luggage_description:$PWD/src/luggage_mapping:$PYTHONPATH"
export ELFIN_TEST_INSTALLED=1 PYTHONNOUSERSITE=1 MKL_NUM_THREADS=1
export HELD_OBSERVER_EXECUTABLE="$out/raised/observe_frame" HELD_VIEWS_EXECUTABLE="$out/raised/observe_windows"
export HELD_RUN=acceptance
run_world() {
    local shard=$1 path=$out/world$1
    export JOINT_ENDPOINT_EVIDENCE_DIR="$path/native" HELD_SHARD="$shard"
    export ROS_DOMAIN_ID=$((first+3+shard)) JOINT_NATIVE_TEST_DOMAIN=$((first+3+shard))
    mkdir "$path"
    echo "$revision domain=$ROS_DOMAIN_ID world=$shard" > "$path/manifest.log"
    sha256sum "$HELD_VIEWS_EXECUTABLE" "$HELD_OBSERVER_EXECUTABLE" "$out/raised/codec"/held_map_cdr*.so >> "$path/manifest.log"
    date --iso-8601=seconds
    python3 -B -m pytest -p no:cacheprovider -qs --tb=short "$root/test_acceptance_native.py" --junitxml="$path/tests.xml"
}
build_r1948_restore "$out/restore"
for shard in 6 5 1 3; do
    run_world "$shard" > "$out/world$shard.log" 2>&1 &
    pids+=("$!")
done
wait_trials
date --iso-8601=seconds
for shard in 0 2 4; do
    run_world "$shard" > "$out/world$shard.log" 2>&1 &
    pids+=("$!")
done
nice -n 15 python3 -B -m "$survey_module" "$root/CASES.csv" "$out/restore" "$out/survey" --workers 5 > "$out/survey.log" 2>&1 &
pids+=("$!")
wait_trials
date --iso-8601=seconds
