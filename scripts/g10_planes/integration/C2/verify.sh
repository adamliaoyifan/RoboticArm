#!/usr/bin/env bash
set -eo pipefail
: "${T:?reference}" "${P:?primary root}" "${C:?C1 tree}" "${OUT:?fresh output directory}"
here=$(dirname "$(realpath "$0")")
candidate=$(git -C "$here" rev-parse --show-toplevel)
F="$P/docs/status/evidence/g7-prescan/g7-plan-20261219-1027"
plan="$P/docs/plans/2026-12-19_g7-integration"
mkdir "$OUT"
OUT=$(realpath "$OUT")
exec > "$OUT/run.log" 2>&1
trap 'echo status=$?; date -Is' EXIT
date -Is
uname -a
nvpmodel -q
(cd "$plan" && sha256sum -c PLAN.sha256)
(cd "$P" && sha256sum -c "$plan/PROBES.sha256")
test "$(git -C "$C" rev-parse HEAD)" = 9585fb63362e9295dbb1dbbb2fd20f0d67b105d5
test "$(git -C "$T" rev-parse HEAD)" = 5e41c63fd51658bd50f7cd3829e851c46e6f57b4
git -C "$candidate" diff --check 9585fb63 HEAD
export ROS_DOMAIN_ID=171 ROS_LOCALHOST_ONLY=1 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export PYTHONDONTWRITEBYTECODE=1 PYTEST_DISABLE_PLUGIN_AUTOLOAD=1
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
export ROS_LOG_DIR="$OUT/ros"
unset AMENT_PREFIX_PATH COLCON_PREFIX_PATH CMAKE_PREFIX_PATH PYTHONPATH LD_LIBRARY_PATH ELFIN_TEST_DETECTOR_SCRIPT
test_dir=src/luggage_perception/test
activate() {
    cd "$1"
    source scripts/setup/env.sh
    export PYTHONPATH="$PWD:$PWD/$test_dir:$PWD/src/luggage_perception/scripts:$PWD/deployment_ws/scripts:$PYTHONPATH"
}

for tree in "$C" "$T" "$candidate"; do
    (
        activate "$tree"
        git rev-parse HEAD
        test -z "$(git status --porcelain)"
        for pkg in luggage_msgs luggage_perception luggage_description; do
            prefix=$(ros2 pkg prefix "$pkg")
            echo "$prefix"
            test "$prefix" = "$PWD/install/$pkg"
            if [[ $pkg != luggage_msgs ]]; then
                diff -qr --exclude='__pycache__' "src/$pkg/$pkg" "$prefix/local/lib/python3.10/dist-packages/$pkg"
            fi
        done
    )
done

for tree in "$C" "$candidate"; do
    (
        activate "$tree"
        name=$(basename "$tree")
        python3 -B -m pytest -q --junitxml="$OUT/$name-join.xml" "$test_dir/test_detection_frame_join.py"
    )
done
(
    activate "$candidate"
    export DETECTOR_SESSION_EVIDENCE="$OUT/detector"
    export FROZEN_SUCTION_ROS_DOMAIN_ID=171 FROZEN_SUCTION_ROS_EVIDENCE_DIR="$OUT/frozen-rpc"
    export FROZEN_SUCTION_SERVICE_EVIDENCE_DIR="$OUT/frozen-service" SUCTION_LATENCY_TEST=1
    python3 -B "$here/qos_fixture.py" --junitxml="$OUT/qos.xml" "$test_dir/test_orin_mask_qos.py"
    python3 -B -m pytest -q --junitxml="$OUT/detector.xml" \
        "$test_dir"/test_{detector_session,detector_suction_boundary,measured_foam,frozen_suction_service,directed_suction_quality,pickup_replay,orin_perception_launch,d555_backend_contract,standalone_runtime}.py
    mapfile -t extra < <(git diff --name-only 9585fb63 HEAD -- src/ | grep '/test/.*test_.*py$' | grep -Ev '/test_(detector_session|detector_suction_boundary|measured_foam|frozen_suction_service|directed_suction_quality|pickup_replay|d555_backend_contract|pickup_view_read_capture)\.py$')
    export PICKUP_CONTINUATION_EVIDENCE="$OUT/continuation"
    python3 -B -m pytest -q --junitxml="$OUT/capture.xml" "$test_dir/test_pickup_view_read_capture.py"
    export BAG="$HOME/robotarm_bags/all_topics_20261215_175024" EVID="$P/docs/status/evidence" OUT
    python3 -B -m pytest -q --junitxml="$OUT/extra.xml" "${extra[@]}" "$here/test_contract.py" "$here/test_score.py"
)
if grep -E 'skipped="[1-9]|tests="0"' "$OUT"/*.xml >/dev/null; then exit 1; fi
for run in {0..5}; do
    order=(reference candidate)
    if ((run && run%2==0)); then order=(candidate reference); fi
    for side in "${order[@]}"; do
        tree=$T
        if [[ $side == candidate ]]; then tree=$candidate; fi
        path="$OUT/$run-$side"
        mkdir -p "$path/replay"
        echo "$run $side $(date -Is)"
        uptime
        cat /sys/devices/system/cpu/cpu6/cpufreq/scaling_cur_freq /sys/class/thermal/thermal_zone0/temp
        (
            cd "$tree"
            cp "$F/buffer.py" "$path/replay/"
            F="$path/replay" taskset -c 6,7 bash "$F/buffer.sh" > "$path/replay/log" 2>&1
            activate "$tree"
            export DETECTOR_SESSION_EVIDENCE="$path/detector" ROS_LOG_DIR="$path/ros"
            taskset -c 6,7 python3 -B "$here/session_probe.py" > "$path/session.log" 2>&1
        )
    done
done
(
    activate "$C"
    python3 -B -m pytest -q --junitxml="$OUT/rollback.xml" "$test_dir/test_detection_frame_join.py"
)
for tree in "$T" "$C" "$candidate"; do
    test -z "$(git -C "$tree" status --porcelain)"
done
python3 -B "$here/score.py" "$OUT"
