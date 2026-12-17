#!/usr/bin/env bash
set -eo pipefail
[[ $ROS_LOCALHOST_ONLY == 1 && $ROS_DOMAIN_ID =~ ^(169|171)$ ]]
source scripts/g10_planes/f06f/env.sh
export PYTHONPATH="$PWD/scripts/g7_placement_view/v3:$PWD/scripts/g7_placement_view/v5:$PWD/scripts/g10_planes/f06g:$PWD/scripts/g10_planes/f06f:$PWD/scripts/g10_planes/f06e:$PWD/scripts/g10_planes/f06c:$PWD/deployment_ws/scripts:$PWD/deployment_ws/scripts/orin_web_lite:$PWD/deployment_ws/scripts/packing_review:$PYTHONPATH"
export JOINT_ENDPOINT_EVIDENCE_DIR="$(realpath -m "${1:?new run directory}")"
python3 -B -m pytest -sxq scripts/g7_placement_view/v6/test_view_pair.py
python3 -B scripts/g10_planes/f06g/score.py "$JOINT_ENDPOINT_EVIDENCE_DIR"
python3 -B scripts/g7_placement_view/v6/score_view.py "$JOINT_ENDPOINT_EVIDENCE_DIR"
