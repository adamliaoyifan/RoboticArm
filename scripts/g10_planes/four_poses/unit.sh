#!/usr/bin/env bash
set -eo pipefail
here=$(dirname "$(realpath "$0")")
node_bin=${NODE_BIN:-$(command -v node)}
source "$here/env.sh"
export PYTHONPATH="$PWD/deployment_ws/scripts/orin_web_lite:$PWD/deployment_ws/scripts/packing_review:$PYTHONPATH"
python3 -m pytest --import-mode=importlib -q --junitxml="$1/tests.xml" \
    "$here/test_geometry.py" "$here/test_directed_target.py" \
    deployment_ws/scripts/packing_review/test_study_{catalog_page,response}.py \
    scripts/g7_placement_view/v5/test_http.py \
    scripts/g10_planes/f06g/test_terminals.py::test_service_deadline_cancels_wait
"$node_bin" scripts/g7_placement_view/v5/test_input.mjs
