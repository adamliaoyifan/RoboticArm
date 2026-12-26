#!/usr/bin/env bash
# Run from the D2-based worktree. Confine DDS and evidence to this invocation.
set -eo pipefail
mode=${1:?expected smoke, controls, timing, matrix or unit}
out=${2:?expected fresh evidence directory}
domain=${3:?expected unused local ROS domain}
case "$mode" in smoke|controls|timing|matrix|unit) ;; *) exit 2 ;; esac
[[ "$domain" =~ ^[0-9]+$ ]] && (( domain > 0 && domain < 233 )) || exit 2
cd "$(git rev-parse --show-toplevel)"
test -z "$(git status --porcelain)" || { echo 'clean trial tree required' >&2; exit 2; }
mkdir "$out"
out=$(realpath "$out")
root=scripts/g10_planes/integration/support
export ROS_DOMAIN_ID="$domain" ROS_LOCALHOST_ONLY=1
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
    if command -v nvpmodel >/dev/null; then nvpmodel -q; fi
    sha256sum "$root"/*.{py,csv,cpp} "$JOINT_NATIVE_ENDPOINT_EXECUTABLE" \
        "$JOINT_NATIVE_CONNECTOR_EXECUTABLE" "$JOINT_NATIVE_CERTIFIER_EXECUTABLE"
} > "$out/manifest.log"
python3 -B -c 'from g10_planes.integration.support.observed_release import build_observer; import os; build_observer(os.environ["HELD_OBSERVER_EXECUTABLE"])'
sha256sum "$HELD_OBSERVER_EXECUTABLE" >> "$out/manifest.log"
if [[ "$mode" == unit ]]; then
    unset HELD_RUN
    tests=("$root"/test_{feedback,observed_release,selection,held_inputs}.py)
else
    export HELD_RUN="$mode"
    tests=("$root"/test_held_native.py)
fi
python3 -B -m pytest -p no:cacheprovider -q -s --tb=short "${tests[@]}" \
    --junitxml="$out/tests.xml" 2>&1 | tee "$out/run.log"
