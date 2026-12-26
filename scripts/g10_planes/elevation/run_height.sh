#!/usr/bin/env bash
# Offline S1 only. Usage is documented in the local README.
set -eo pipefail
cd "$(git rev-parse --show-toplevel)"
inputs=$(realpath "${1:?S0 v2/inputs.json required}")
out=$(realpath -m "${2:?fresh output path required}")
underlay=${G7_UNDERLAY:-$PWD}
test -z "$(git status --porcelain)"
git diff --quiet "$(git -C "$underlay" rev-parse HEAD)" HEAD -- src/uld_occ_observer
mkdir "$out"
unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH PYTHONPATH LD_LIBRARY_PATH ROS_PACKAGE_PATH PKG_CONFIG_PATH
source "$underlay/scripts/setup/env.sh"
export PYTHONPATH="$PWD/scripts:$PWD/src/luggage_description:$PWD/src/luggage_packing:$PWD/src/luggage_mapping:$PWD/src/luggage_planning:$PYTHONPATH"
export ROS_LOCALHOST_ONLY=1 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 NUMEXPR_NUM_THREADS=1
export S1_OBSERVER="$out/observe_windows" S1_TEST_OUT="$out/unit"
rev=$(git rev-parse HEAD)
{
    date --iso-8601=seconds
    echo "revision=$rev dirty_count=0 underlay=$underlay"
    git -C "$underlay" rev-parse HEAD
    grep CMAKE_BUILD_TYPE: "$underlay/build/uld_occ_observer/CMakeCache.txt"
    uname -a
    /usr/bin/python3 --version
    uptime
    echo "$AMENT_PREFIX_PATH"
    for cpu in /sys/devices/system/cpu/cpufreq/policy*/scaling_cur_freq /sys/class/thermal/thermal_zone*/temp; do
        if test -r "$cpu"; then echo "$cpu $(cat "$cpu")"; fi
    done
    if command -v nvpmodel >/dev/null; then nvpmodel -q; fi
    sha256sum "$inputs" "$underlay"/install/uld_occ_observer/lib/libuld_occ_observer_{io,core}.a
} > "$out/manifest.log"
/usr/bin/python3 -B -c 'import sys; from g10_planes.elevation.held_fixture import build_observer; build_observer(sys.argv[1])' "$S1_OBSERVER"
sha256sum "$S1_OBSERVER" >> "$out/manifest.log"
/usr/bin/python3 -B -m pytest -p no:cacheprovider -q --tb=short scripts/g10_planes/elevation/test_height_evidence.py \
    --junitxml="$out/tests.xml" 2>&1 | tee "$out/unit.log"
/usr/bin/python3 -B -m g10_planes.elevation.height_trial "$inputs" "$S1_OBSERVER" "$out/matrix" 2>&1 | tee "$out/matrix.log"
test -z "$(git status --porcelain)" && test "$(git rev-parse HEAD)" = "$rev" || exit 2
date --iso-8601=seconds >> "$out/manifest.log"
