#!/usr/bin/env bash
# Local-only candidate matrix, two independently initialized pre-pick hypotheses and wire audit.
set -eo pipefail
cd "$(git rev-parse --show-toplevel)"
root=scripts/g10_planes/integration/support
out=$(realpath -m "${1:?expected a fresh campaign path}")
first=${2:?expected ten unused consecutive local DDS domains}
revision=$(git rev-parse HEAD)
"$root/run_acceptance.sh" "$out" "$first" entry
test "$revision" = "$(cat "$out/revision")"
unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH PYTHONPATH LD_LIBRARY_PATH ROS_PACKAGE_PATH PKG_CONFIG_PATH
export G7_UNDERLAY=$PWD RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_LOCALHOST_ONLY=1
export ROS_DOMAIN_ID=$first PYTHONDONTWRITEBYTECODE=1 PYTHONNOUSERSITE=1
source scripts/g10_planes/f06f/env.sh
export PYTHONPATH="$out/raised/codec:$PWD/scripts:$PWD/src/luggage_description:$PWD/src/luggage_mapping:$PYTHONPATH"
export ELFIN_TEST_INSTALLED=1 MKL_NUM_THREADS=1 HELD_RUN=entry_offset
export HELD_OBSERVER_EXECUTABLE="$out/raised/observe_frame"
for w in -20 20; do
    dir="$out/offset$w"
    mkdir "$dir"
    export JOINT_ENDPOINT_EVIDENCE_DIR="$dir/native" ENTRY_W_MM="$w"
    python3 -B -m pytest -p no:cacheprovider -qs --tb=short "$root/test_entry_offset_native.py" \
        --junitxml="$dir/tests.xml" > "$dir/run.log" 2>&1
done
unset HELD_RUN ENTRY_W_MM JOINT_ENDPOINT_EVIDENCE_DIR
python3 -B -m g10_planes.integration.support.audit_entry "$out" >"$out/report.json"
test -z "$(git status --porcelain)"
test "$revision" = "$(git rev-parse HEAD)"
date --iso-8601=seconds
