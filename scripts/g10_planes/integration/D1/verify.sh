#!/usr/bin/env bash
set -eo pipefail
: "${P:?primary}" "${E:?PR-B evidence}" "${I:?AB}" "${U:?C3}" "${GG:?G}" "${T:?T}" "${OUT:?fresh path}"
here=$(dirname "$(realpath "$0")")
X=$(git -C "$here" rev-parse --show-toplevel)
mkdir "$OUT"
OUT=$(realpath "$OUT")
exec > "$OUT/run.log" 2>&1
trap 'echo status=$?; date -Is' EXIT
date -Is
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=169 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1 PYTEST_DISABLE_PLUGIN_AUTOLOAD=1
unset AMENT_PREFIX_PATH COLCON_PREFIX_PATH CMAKE_PREFIX_PATH PYTHONPATH LD_LIBRARY_PATH
export ROS_LOG_DIR="$OUT/ros"
uname -a
nvpmodel -q
(cd "$P/docs/plans/2026-12-19_g7-integration" && sha256sum -c PLAN.sha256)
test "$(git -C "$I" rev-parse HEAD)" = 0b17f875c3bf12850b98e0341596e4a5d1c20611
test "$(git -C "$U" rev-parse HEAD)" = 18455d62d1f21f640c961f0d5aabdfdeb1004e3b
test "$(git -C "$GG" rev-parse HEAD)" = 6eb1597dac1d4d308f359afbedf1a6bcab349df7
test "$(git -C "$T" rev-parse HEAD)" = 5e41c63fd51658bd50f7cd3829e851c46e6f57b4
git -C "$X" diff --check 18455d62 HEAD

for tree in "$I" "$GG" "$T" "$U" "$X"; do
    (
        cd "$tree"
        git rev-parse HEAD
        test -z "$(git status --porcelain)"
        source scripts/setup/env.sh
        for pkg in luggage_msgs luggage_planning luggage_packing luggage_description; do
            prefix=$(ros2 pkg prefix "$pkg")
            echo "$prefix"
            test "$prefix" = "$tree/install/$pkg"
        done
    )
done

rollback() (
    cd "$U"
    source scripts/setup/env.sh
    python3 -B -m pytest -q --junitxml="$OUT/$1.xml" src/luggage_packing/test/test_selected_pose_admission.py
)

rollback parent
(
    cd "$X"
    E="$OUT" bash "$E/b-suite.sh" > "$OUT/suite.log" 2>&1
    E="$OUT" bash "$E/b-native.sh" > "$OUT/native.log" 2>&1
    source "$T/scripts/g10_planes/four_poses/env.sh"
    export PYTHONPATH="$PWD:$PWD/src/luggage_mapping/test:$PWD/src/luggage_perception/test:$PWD/src/luggage_planning/scripts:$PYTHONPATH"
    python3 -c 'import scipy; print(scipy.__file__); assert scipy.__file__.startswith("/usr/lib/")'
    python3 -B -m pytest -q --tb=short --junitxml="$OUT/matrix.xml" \
        scripts/g10_planes/four_poses/test_{geometry,directed_target}.py "$here/test_matrix.py" \
        src/luggage_planning/test/test_{hardware_plan_only_launch,study_scene,private_scene_reuse}.py
)
run_sample() (
    local mode=$1 code=$2 run=$3
    local folder="$OUT/$mode-$run-$code"
    cd "${!code}"
    test -z "$(git status --porcelain)"
    echo "$(date -Is) $mode $code $run $(git rev-parse HEAD)"
    mkdir "$folder"
    export ROS_LOG_DIR="$folder/ros"
    {
        date -Is
        cat /proc/loadavg
        for path in /sys/class/thermal/thermal_zone*/temp; do echo "$path $(cat "$path")"; done
        nvpmodel -q
    } > "$folder/environment"
    case "$mode" in
        native)
            E="$folder" bash "$E/b-native.sh" > "$folder/native.log" 2>&1 ;;
        upright|four)
            source "$T/scripts/g10_planes/four_poses/env.sh"
            export PYTHONPATH="$X/scripts/g10_planes/four_poses:$X/scripts:$PYTHONPATH"
            if [[ $code == U ]]; then mode=parent; fi
            python3 -B "$here/catalog.py" "$mode" "$folder" ;;
        rpc)
            export D1_MEASURE_BASELINE=0
            if [[ $code == T ]]; then export D1_MEASURE_BASELINE=1; fi
            reference=
            if [[ $code == X ]]; then reference="$OUT/rpc-0-T/run/native/preparation/cases.jsonl"; fi
            taskset --cpu-list 4-7 bash "$here/rpc/run.sh" "$folder/run" "$T" "$reference" > "$folder/pytest.log" 2>&1 ;;
    esac
    date -Is >> "$folder/environment"
)
series() {
    local mode=$1
    shift
    local order=("$@" X)
    for run in {0..5}; do
        if ((run == 0 || run % 2)); then
            for code in "${order[@]}"; do run_sample "$mode" "$code" "$run"; done
        else
            for ((i=${#order[@]}-1; i>=0; i--)); do run_sample "$mode" "${order[i]}" "$run"; done
        fi
    done
}
series native I U
series upright GG U
series four T
series rpc T
rollback rollback
test -z "$(git -C "$X" status --porcelain)"
python3 -B "$here/score.py" "$OUT" "$E"
