#!/usr/bin/env bash
# Run from the D2-based worktree. Confine DDS and evidence to this invocation.
set -eo pipefail
mode=${1:?expected recovery, raised, rest, smoke, controls, timing, matrix or unit}
out=${2:?expected fresh evidence directory}
domain=${3:?expected unused local ROS domain}
case "$mode" in recovery|raised|rest|smoke|controls|timing|matrix|unit) ;; *) exit 2 ;; esac
[[ "$domain" =~ ^[0-9]+$ ]] && (( domain > 0 && domain < 233 )) || exit 2
cd "$(git rev-parse --show-toplevel)"
test -z "$(git status --porcelain)" || { echo 'clean trial tree required' >&2; exit 2; }
mkdir "$out"
out=$(realpath "$out")
root=scripts/g10_planes/integration/support
unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH PYTHONPATH LD_LIBRARY_PATH ROS_PACKAGE_PATH PKG_CONFIG_PATH
export ROS_DOMAIN_ID="$domain" ROS_LOCALHOST_ONLY=1 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
source scripts/g10_planes/f06f/env.sh
export PYTHONPATH="$PWD/scripts:$PWD/src/luggage_description:$PWD/src/luggage_mapping:$PYTHONPATH"
export ELFIN_TEST_INSTALLED=1 PYTHONNOUSERSITE=1 MKL_NUM_THREADS=1
export JOINT_ENDPOINT_EVIDENCE_DIR="$out/native" HELD_OBSERVER_EXECUTABLE="$out/observe_frame"
{
    date --iso-8601=seconds
    git rev-parse HEAD
    git status --short --branch
    echo "$mode domain=$domain shard=${HELD_SHARD:-all} underlay=${G7_UNDERLAY:-$PWD}"
    uname -a
    python3 --version
    uptime
    echo "ROS_DOMAIN_ID=$ROS_DOMAIN_ID RMW_IMPLEMENTATION=$RMW_IMPLEMENTATION"
    echo "$AMENT_PREFIX_PATH"
    for cpu in /sys/devices/system/cpu/cpufreq/policy*/scaling_cur_freq /sys/class/thermal/thermal_zone*/temp; do
        if test -r "$cpu"; then echo "$cpu $(cat "$cpu")"; fi
    done
    if command -v nvpmodel >/dev/null; then nvpmodel -q; fi
    sha256sum "$root"/*.{py,csv,cpp,sh} "$JOINT_NATIVE_ENDPOINT_EXECUTABLE" \
        "$JOINT_NATIVE_CONNECTOR_EXECUTABLE" "$JOINT_NATIVE_CERTIFIER_EXECUTABLE"
} > "$out/manifest.log"
python3 -B - "$out" <<'PY_BUILD'
from pathlib import Path
import sys
from g10_planes.integration.support.held_scene import s20_model
from g10_planes.integration.support.observed_release import build_observer
root = Path(sys.argv[1])
build_observer(root/'observe_frame')
xml, srdf = s20_model()
(root/'s20.urdf').write_text(xml)
(root/'s20.srdf').write_text(srdf)
PY_BUILD
sha256sum "$HELD_OBSERVER_EXECUTABLE" >> "$out/manifest.log"
if [[ "$mode" == raised || "$mode" == recovery ]]; then
    export HELD_RUN="$mode" HELD_VIEWS_EXECUTABLE="$out/observe_windows"
    cmake -S "$root/map_cdr" -B "$out/codec" -DCMAKE_BUILD_TYPE=Release
    cmake --build "$out/codec" --parallel 2
    export PYTHONPATH="$out/codec:$PYTHONPATH"
    python3 -B -c 'import os
from g10_planes.elevation.held_fixture import build_observer
build_observer(os.environ["HELD_VIEWS_EXECUTABLE"])'
    sha256sum "$out/codec"/held_map_cdr*.so "$HELD_VIEWS_EXECUTABLE" scripts/g10_planes/elevation/{*.py,*.cpp,support/*.py} >> "$out/manifest.log"
    if [[ "$mode" == recovery ]]; then
        tests=("$root/test_recovery.py" "$root/test_recovery_native.py")
    else
        tests=("$root/test_measured_admission.py" "$root/test_raised_native.py")
    fi
elif [[ "$mode" == unit ]]; then
    unset HELD_RUN
    tests=("$root"/test_{feedback,observed_release,selection,held_inputs,rest_check}.py)
elif [[ "$mode" == rest ]]; then
    export HELD_RUN="$mode"
    tests=("$root"/test_rest_check.py)
else
    export HELD_RUN="$mode"
    tests=("$root"/test_held_native.py)
fi
python3 -B -m pytest -p no:cacheprovider -q -s --tb=short "${tests[@]}" \
    --junitxml="$out/tests.xml" 2>&1 | tee "$out/run.log"

if [[ "$mode" == rest || "$mode" == controls || "$mode" == timing || "$mode" == smoke || ( "$mode" == matrix && -z "${HELD_SHARD:-}" ) ]]; then
    python3 -B -m g10_planes.integration.support.audit_held "$mode" "$out/native" | tee "$out/audit.json"
fi
test -z "$(git status --porcelain)" && test "$(git rev-parse HEAD)" = "$(sed -n '2p' "$out/manifest.log")"
