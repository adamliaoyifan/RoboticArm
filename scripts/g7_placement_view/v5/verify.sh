#!/usr/bin/env bash
set -eo pipefail
[[ $# == 6 && $1 == --phase && $3 == --parent && $5 == --out ]]
phase=$2 parent=$4 out=$(realpath -m "$6")
[[ $ROS_LOCALHOST_ONLY == 1 && $ROS_DOMAIN_ID =~ ^(169|171)$ ]]
repo=$(git rev-parse --show-toplevel)
here="$repo/scripts/g7_placement_view/v5"
[[ $(git -C "$PROOT" rev-parse HEAD) == "$parent" ]]
mkdir "$out"
trap 'rc=$?; echo "$phase exit $rc" >"$out/RESULT.md"; (cd "$out"; find . -type f ! -name SHA256SUMS -print0 | sort -z | xargs -0 sha256sum > SHA256SUMS)' EXIT
printf '{"head":"%s","parent":"%s","phase":"%s","domain":%s}\n' "$(git rev-parse HEAD)" "$parent" "$phase" "$ROS_DOMAIN_ID" >"$out/manifest.json"
printf 'cd "$(dirname "$0")"\nsha256sum -c --quiet SHA256SUMS\n' >"$out/replay.sh"
if [[ $phase == rollback ]]; then repo=$PROOT; fi
cd "$repo"
node_bin=$(command -v node)
source scripts/setup/env.sh
export PYTHONDONTWRITEBYTECODE=1 PYTEST_DISABLE_PLUGIN_AUTOLOAD=1
export PYTHONPATH="$repo/deployment_ws/scripts/orin_web_lite:$repo/deployment_ws/scripts:$repo/scripts/g10_planes/f06e:$repo/scripts/g10_planes/f06c:$PYTHONPATH"
exec >"$out/log" 2>&1
case $phase in
unit)
  "$node_bin" "$here/test_input.mjs"
  "$node_bin" "$repo/deployment_ws/scripts/orin_web_lite/test_boxes.js"
  python3 -m pytest -q scripts/g10_planes/f06e/test_web.py "$here/test_http.py" ;;
live|perf) python3 "$here/check_browser.py" "$out" "$phase" ;;
rollback) python3 -m pytest -q scripts/g10_planes/f06e/test_web.py ;;
*) exit 2 ;;
esac
