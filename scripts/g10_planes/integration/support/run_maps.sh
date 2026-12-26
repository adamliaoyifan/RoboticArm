#!/usr/bin/env bash
# Dedicated offline Release codec and read-only checkpoint reader. Starts no ROS nodes.
set -eo pipefail
cd "$(git rev-parse --show-toplevel)"
root=scripts/g10_planes/integration/support
inputs=$(realpath "${1:?S0 evidence root}")
mkdir "${2:?new output directory}"
out=$(realpath "$2")
export G7_UNDERLAY="${G7_UNDERLAY:-$PWD}"
rev=$(git rev-parse HEAD)
test -z "$(git status --porcelain)"
test -z "$(git -C "$G7_UNDERLAY" status --porcelain)"
git diff --quiet "$(git -C "$G7_UNDERLAY" rev-parse HEAD)" "$rev" -- src
grep -q '^CMAKE_BUILD_TYPE:STRING=Release$' "$G7_UNDERLAY/build/luggage_planning/CMakeCache.txt"
unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH PYTHONPATH LD_LIBRARY_PATH ROS_PACKAGE_PATH PKG_CONFIG_PATH
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp MKL_NUM_THREADS=1 PYTHONNOUSERSITE=1
source scripts/g10_planes/f06f/env.sh
source scripts/g10_planes/r1948_common.bash
export PYTHONPATH="$out/codec:$PWD/scripts:$PWD/src/luggage_description:$PWD/src/luggage_mapping:$PYTHONPATH"
profile() {
    date --iso-8601=seconds
    uptime
    for entry in /sys/devices/system/cpu/cpufreq/policy*/scaling_cur_freq /sys/class/thermal/thermal_zone*/temp; do
        echo "$entry $(cat "$entry" 2>/dev/null || echo unavailable)"
    done
}
{
    echo "$rev"
    git status --short --branch
    git -C "$G7_UNDERLAY" rev-parse HEAD
    echo "inputs=$inputs underlay=$G7_UNDERLAY rmw=$RMW_IMPLEMENTATION localhost=$ROS_LOCALHOST_ONLY"
    echo "$AMENT_PREFIX_PATH"
    uname -a
    /usr/bin/python3 --version
    if command -v nvpmodel >/dev/null; then nvpmodel -q; fi
    profile
    sha256sum "$inputs/v2/inputs.json" "$root"/{*maps.py,map_cdr/*,CASES.csv}
} >"$out/manifest.log"
{
    cmake -S "$root/map_cdr" -B "$out/codec" -DCMAKE_BUILD_TYPE=Release
    cmake --build "$out/codec" --parallel 1
    build_r1948_restore "$out/restore"
} >"$out/build.log" 2>&1
sha256sum "$out/codec"/*.so "$out/restore" >>"$out/manifest.log"
/usr/bin/python3 -B -m pytest -p no:cacheprovider --tb=short -q "$root/test_held_maps.py" \
    src/luggage_packing/test/test_height_envelope.py src/luggage_planning/test/test_placement_prior_volume.py \
    --junitxml="$out/tests.xml" 2>&1 | tee "$out/tests.log"
/usr/bin/python3 -B -m g10_planes.integration.support.audit_maps "$inputs" "$out/restore" "$out/results" \
    2>&1 | tee "$out/audit.log"
test -z "$(git status --porcelain)" && test "$(git rev-parse HEAD)" = "$rev" || exit 1
profile >>"$out/manifest.log"
