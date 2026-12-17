#!/usr/bin/env bash
set -eo pipefail
out=$(realpath -m "${1:?fresh evidence folder}")
[[ $ROS_LOCALHOST_ONLY == 1 && $ROS_DOMAIN_ID == 169 ]]
source scripts/setup/env.sh
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 PYTHONDONTWRITEBYTECODE=1
export PYTHONPATH="$PWD/scripts/g10_planes/f06f:$PWD/scripts/g10_planes/f06e:$PWD/deployment_ws/scripts:$PWD/deployment_ws/scripts/orin_web_lite:$PWD/deployment_ws/scripts/packing_review:$PWD/src/luggage_planning/test:$PWD/src/luggage_perception/test:$PWD/src/luggage_planning/scripts:$PWD:$PYTHONPATH"
bin="$(ros2 pkg prefix luggage_planning)/lib/luggage_planning"
export JOINT_NATIVE_TEST_DOMAIN=169
export JOINT_NATIVE_ENDPOINT_EXECUTABLE="$bin/grasp_local_check_node"
export JOINT_NATIVE_CONNECTOR_EXECUTABLE="$bin/snapshot_joint_path_node"
export JOINT_NATIVE_CERTIFIER_EXECUTABLE="$bin/validate_route_node"
export JOINT_ENDPOINT_EVIDENCE_DIR="$out"
python3 -B -m pytest -sxq scripts/g10_planes/f06g/test_chain.py
