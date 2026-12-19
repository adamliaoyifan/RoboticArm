#!/usr/bin/env bash
# Run from the built tree. Only the sensor fixtures come from the reference tree.
set -eo pipefail
[[ $ROS_LOCALHOST_ONLY == 1 && $ROS_DOMAIN_ID == 169 ]]
probe=$(realpath "$(dirname "$0")")
out=$(realpath -m "${1:?fresh output directory required}")
reference=$(realpath "${2:?T fixture tree required}")
source scripts/setup/env.sh
prefix=$(ros2 pkg prefix luggage_planning)
[[ $(realpath "$prefix") == "$PWD"/install/* ]]
bin="$prefix/lib/luggage_planning"
export JOINT_NATIVE_TEST_DOMAIN="$ROS_DOMAIN_ID"
export JOINT_NATIVE_ENDPOINT_EXECUTABLE="$bin/grasp_local_check_node"
export JOINT_NATIVE_CONNECTOR_EXECUTABLE="$bin/snapshot_joint_path_node"
export JOINT_NATIVE_CERTIFIER_EXECUTABLE="$bin/validate_route_node"
export JOINT_ENDPOINT_EVIDENCE_DIR="$out/native"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
export PYTHONDONTWRITEBYTECODE=1 PYTEST_DISABLE_PLUGIN_AUTOLOAD=1
export PYTHONPATH="$reference/scripts/g10_planes/f06f:$reference/scripts/g7_placement_view/v3:$PWD/src/luggage_planning/test:$PWD/src/luggage_perception/test:$PWD/src/luggage_planning/scripts:$PWD:$PYTHONPATH"
mkdir "$out"
git rev-parse HEAD > "$out/revision"
git -C "$reference" rev-parse HEAD > "$out/fixture-revision"
echo "$prefix" > "$out/prefix"
export D1_T_ROOT="$reference"
export PYTHONPATH="$probe:$PYTHONPATH"
export D1_REFERENCE_CASES="${3:-}"
python3 -B -m pytest -sxq -p no:cacheprovider --junitxml="$out/tests.xml" "$probe/test_candidates.py"
