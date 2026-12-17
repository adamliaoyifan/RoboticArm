#!/usr/bin/env bash
set -eo pipefail
while (($#)); do
    case "$1" in
        --phase) phase=$2 ;;
        --parent) parent=$2 ;;
        --out) out=$(realpath -m "$2") ;;
        *) exit 2 ;;
    esac
    shift 2
done
root=$(git rev-parse --show-toplevel)
cd "$root"
scripts=$root/scripts/g10_planes/f03a
test "$(git rev-parse HEAD^)" = "${parent:?}"
test "$parent" = 1aa4956bd95c9b523ec4a37adcf24ccecda10ff8
for tree in "$G6_PARENT_ROOT" "$G6_BASE_ROOT"; do
    test "$(git -C "$tree" rev-parse HEAD)" = "$parent"
    test -z "$(git -C "$tree" status --porcelain)"
done
test -z "$(git status --porcelain)"
mkdir "${out:?}"
exec > >(tee "$out/run.log") 2>&1
git rev-parse HEAD HEAD^
date -Is
uptime
nvpmodel -q || true
cat /sys/devices/system/cpu/cpu{2,3}/cpufreq/scaling_cur_freq /sys/class/thermal/thermal_zone*/temp || true
if [[ -n "${G6_PLAN:-}" ]]; then
    (cd "$G6_PLAN" && sha256sum -c --quiet PLAN.sha256)
    (cd "$HOME" && sha256sum -c --quiet "$G6_PLAN/INPUTS.sha256")
fi
export PYTHONDONTWRITEBYTECODE=1 PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
export R=$HOME/robotarm_bags/g10-prescan-20261215-1759
archive=$HOME/RoboticArm-origin-master/docs/status/evidence/g10-r1948-p3-reconstruction-20261216
(cd "$archive" && sha256sum -c --quiet artifacts.sha256)
(cd "$R" && sha256sum -c --quiet SHA256SUMS)
if [[ "$phase" = rollback ]]; then
    root=$G6_BASE_ROOT
    cd "$root"
fi
source scripts/setup/env.sh
if [[ "$phase" != rollback ]]; then
    binary=$(python3 -c 'from luggage_mapping.lidar_surface import _g10_voxel; print(_g10_voxel.__file__)')
    [[ "$binary" == "$root"/install/* ]]
    sha256sum "$binary"
fi
case "$phase" in
    unit)
        python3 -m pytest -v src/luggage_mapping/test/test_lidar_surface.py ;;
    live)
        export L=$out/replay
        bash deployment_ws/scripts/plane_replay.sh --verify --out "$L"
        export PYTHONPATH="$root/deployment_ws/scripts/plane_replay:$PYTHONPATH"
        mkdir "$out/cold"
        cd "$out/cold"
        python3 "$archive/collect.py"
        lib=$root/install/uld_occ_observer/lib
        g++ -std=c++17 -O3 -I"$root/src/uld_occ_observer/include" -I/opt/ros/humble/include \
            "$archive/rays.cpp" "$lib/libuld_occ_observer_io.a" "$lib/libuld_occ_observer_core.a" \
            -L/opt/ros/humble/lib/aarch64-linux-gnu -loctomap -loctomath -lcrypto -lyaml-cpp -o rays
        for group in integrated all; do
            for policy in recorded bounded; do
                ./rays "$R" "$group-$policy" "$group" "$policy"
            done
        done
        python3 "$scripts/score.py" "$L" "$archive" "$out/cold" ;;
    perf)
        python3 "$scripts/perf.py" "$out" ;;
    rollback)
        bash deployment_ws/scripts/plane_replay.sh --verify --out "$out/replay"
        python3 "$scripts/score.py" "$out/replay" "$archive" ;;
    *) exit 2 ;;
esac
date -Is
