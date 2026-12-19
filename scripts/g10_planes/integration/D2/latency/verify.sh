#!/usr/bin/env bash
# Usage: G7_PLAN="$Q" T=/path/to/T OUT=/fresh/directory bash verify.sh
set -eo pipefail
: "${G7_PLAN:?prescan plan}" "${T:?5e41c63f root}" "${OUT:?fresh path}"
here=$(dirname "$(realpath "$0")")
D2=$(git -C "$here" rev-parse --show-toplevel)
export D2
mkdir "$OUT"
OUT=$(realpath "$OUT")
export OUT
exec > "$OUT/run.log" 2>&1
trap 'status=$?; date -Is; echo "$status" > "$OUT/exit"; cd "$OUT"; find . -type f ! -name SHA256SUMS -print0 | sort -z | xargs -0 sha256sum > SHA256SUMS' EXIT
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=169 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
export PYTHONDONTWRITEBYTECODE=1 PYTEST_DISABLE_PLUGIN_AUTOLOAD=1
unset AMENT_PREFIX_PATH COLCON_PREFIX_PATH CMAKE_PREFIX_PATH PYTHONPATH LD_LIBRARY_PATH PYTHONOPTIMIZE
date -Is
printf 'G7_PLAN=%q T=%q OUT=%q bash %q\n' "$G7_PLAN" "$T" "$OUT" "$here/verify.sh"
test "$(git -C "$T" rev-parse HEAD)" = 5e41c63fd51658bd50f7cd3829e851c46e6f57b4
git -C "$D2" diff --check ad06287849fcc036db15046104a8d061a53438ef HEAD
for tree in "$T" "$D2"; do
    git -C "$tree" rev-parse HEAD
    test -z "$(git -C "$tree" status --porcelain)"
done
/usr/bin/python3 -B -m pytest -p no:cacheprovider -q --junitxml="$OUT/controls.xml" "$here/test_latency.py"
# Share one core so the Unix client and queue thread face the same scheduler placement.
taskset --cpu-list 6 /usr/bin/python3 -B "$here/queue_latency.py"
