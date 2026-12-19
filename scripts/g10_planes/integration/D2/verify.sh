#!/usr/bin/env bash
set -eo pipefail
: "${OUT:?new directory}" "${P:?primary}" "${Q:?prescan plan}" "${GG:?G}" "${X:?D1}" "${T:?T}" "${G10_FIVE:?five frames}" "${D1_CASES:?F06F recording}"
mkdir "$OUT"
OUT=$(realpath "$OUT")
export OUT
here=$(dirname "$(realpath "$0")")
export NODE_BIN=$(command -v node)
exec > "$OUT/run.log" 2>&1
trap 'echo status=$?; date -Is' EXIT
date -Is
git rev-parse HEAD
git diff --check ad062878 HEAD
test -z "$(git status --porcelain)"
test "$(git -C "$X" rev-parse HEAD)" = ad06287849fcc036db15046104a8d061a53438ef
(cd "$P/docs/plans/2026-12-19_g7-integration" && sha256sum -c PLAN.sha256)
nvpmodel -q
"$NODE_BIN" -v
firefox --version
unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH LD_LIBRARY_PATH PYTHONPATH
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=169 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export PYTHONDONTWRITEBYTECODE=1 PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 ROS_LOG_DIR="$OUT/ros"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1

parent() (
    cd "$X"
    source "$PWD/scripts/setup/env.sh"
    export PYTHONPATH="$PWD/scripts/g10_planes/four_poses:$PYTHONPATH"
    python3 -B -m pytest -q --junitxml="$OUT/$1.xml" scripts/g10_planes/integration/D1/test_matrix.py
)
parent parent
(
    source scripts/setup/env.sh
    for name in luggage_msgs luggage_planning luggage_perception; do
        prefix=$(ros2 pkg prefix "$name")
        echo "$prefix"
        [[ $prefix == "$PWD/install/$name" ]]
    done
    export PYTHONPATH="$PWD:$PWD/deployment_ws/scripts/orin_web_lite:$PWD/deployment_ws/scripts/packing_review:$PWD/src/luggage_perception/test:$PWD/deployment_ws/scripts:$PYTHONPATH"
    for script in deployment_ws/scripts/orin_web_lite/test_{boxes.js,prescan.js,placement.mjs} scripts/g7_placement_view/v5/test_input.mjs; do
        "$NODE_BIN" "$script"
    done
    python3 -B -m pytest -q -p no:cacheprovider --import-mode=importlib --tb=short --junitxml="$OUT/web.xml" \
        scripts/g7_placement_view/v5/test_http.py deployment_ws/scripts/orin_web_lite/test_{lite,live_scene,study_feedback,box_layer}.py \
        deployment_ws/scripts/packing_review/test_{study_catalog_page,study_response,arrival,surface_report,operator}.py
    python3 -B -m pytest -q -s --tb=short --basetemp "$OUT/launch-cases" --junitxml="$OUT/launch-tests.xml" "$here/launch/test_preview_startup.py"
    colcon --log-base "$OUT/colcon-log" build --base-paths deployment_ws/src/luggage_orin_bringup --build-base "$OUT/build" --install-base "$OUT/install" --cmake-args -DBUILD_TESTING=OFF
    source "$OUT/install/local_setup.bash"
    python3 -B -m pytest -q --tb=short --junitxml="$OUT/acceptance.xml" deployment_ws/src/luggage_orin_bringup/test/test_acceptance.py
)
G7_PLAN="$Q" OUT="$OUT/queue" bash "$here/latency/verify.sh"
legacy=0
TROOT="$GG" PROOT="$X" bash scripts/g10_planes/four_poses/verify.sh --plan "$Q" --maps original --out "$OUT/pr1" > "$OUT/legacy.path" || legacy=$?
dir=$(head -1 "$OUT/legacy.path")
echo "legacy_exit=$legacy"
test "$legacy" = 2 && test "$(cat "$dir/exit")" = 2 || exit 1
python3 -B - "$dir" <<'PY'
import json,sys
from pathlib import Path
base=Path(sys.argv[1])
result=json.loads((base/'status.json').read_bytes())
assert result['catalog_passed'] and not result['merge']
assert result['verified_manual_motion']=='not_evaluated'
rows=list(map(json.loads,(base/'browser.jsonl').read_text().splitlines()))
assert len(rows)==34 and sum(r.get('status')=='pass' for r in rows)==32
assert sum(bool(r.get('late_response_discarded')) for r in rows)==2
PY
RECORD="$dir/record" OUT="$OUT/browser" bash "$here/browser/browser.sh"
parent rollback
test -z "$(git status --porcelain)"
echo 'Offline checks complete. Operator review and paired motion are outstanding.'
exit 2
