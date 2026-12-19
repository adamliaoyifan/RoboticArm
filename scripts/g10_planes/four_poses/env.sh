# Source from the workspace under test. Keep user-site scipy out of the ranking path.
export PYTHONNOUSERSITE=1 PYTHONDONTWRITEBYTECODE=1 PYTEST_DISABLE_PLUGIN_AUTOLOAD=1
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=169
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
source "${G7_UNDERLAY:-$PWD}/scripts/setup/env.sh"
export PYTHONPATH="$PWD/scripts:$PWD/deployment_ws/scripts:$PWD/scripts/g10_planes/f06e:$PWD/scripts/g10_planes/four_poses:$PWD/src/luggage_planning/test:$PYTHONPATH:/usr/lib/python3/dist-packages:$(python3 -m site --user-site)"
