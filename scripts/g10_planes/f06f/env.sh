source "${G7_UNDERLAY:-$PWD}/scripts/setup/env.sh"
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-169}" JOINT_NATIVE_TEST_DOMAIN="${ROS_DOMAIN_ID:-169}"
export PYTHONDONTWRITEBYTECODE=1 PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
export PYTHONPATH="$PWD/src/luggage_packing:$PWD/src/luggage_planning/test:$PWD/src/luggage_planning:$PWD:$PWD/src/luggage_perception/test:$PWD/src/luggage_planning/scripts:$PYTHONPATH"
bin="$(ros2 pkg prefix luggage_planning)/lib/luggage_planning"
export JOINT_NATIVE_ENDPOINT_EXECUTABLE="$bin/grasp_local_check_node"
export JOINT_NATIVE_CONNECTOR_EXECUTABLE="$bin/snapshot_joint_path_node"
export JOINT_NATIVE_CERTIFIER_EXECUTABLE="$bin/validate_route_node"
