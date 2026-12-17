#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/../../.."
while (($#)); do
  case "$1" in
    --out) out=$2 ;;
    --phase) phase=$2 ;;
    --parent) parent=$2 ;;
    *) exit 2 ;;
  esac
  shift 2
done
: "${phase:?}" "${out:?}" "${parent:?}"
if [[ -n ${G6_UNDERLAY:-} ]]; then
  git merge-base --is-ancestor "$parent" HEAD
else
  test "$(git rev-parse HEAD^)" = "$parent"
  test -z "$(git status --porcelain)"
fi
mkdir "$out"
out=$(realpath "$out")
git rev-parse HEAD > "$out/revision"
git status --porcelain > "$out/status"
if [[ $phase == rollback ]]; then
  cd "${G6_PARENT_ROOT:?}"
  test "$(git rev-parse HEAD)" = "$parent"
  unset G6_UNDERLAY
fi
source "${G6_UNDERLAY:-$PWD}/scripts/setup/env.sh"
if [[ -n ${G6_UNDERLAY:-} ]]; then
  source install/local_setup.bash
  export PYTHONPATH="$PWD/src/luggage_planning:$PYTHONPATH"
fi
export PYTHONPATH="$PWD/src/luggage_planning/test:$PWD:$PWD/src/luggage_gazebo:$PWD/src/luggage_perception/test:$PWD/src/luggage_mapping/test:$PWD/src/luggage_planning/scripts:$PWD/deployment_ws/scripts/packing_review:$PWD/deployment_ws/scripts:$PWD/scripts/production:$PYTHONPATH"
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=171 PYTHONDONTWRITEBYTECODE=1 PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
export OBSERVER_CORE_CLI="$(ros2 pkg prefix uld_occ_observer)/lib/uld_occ_observer/observer_cli"
bin="$(ros2 pkg prefix luggage_planning)/lib/luggage_planning"
export JOINT_NATIVE_TEST_DOMAIN=171
export JOINT_NATIVE_ENDPOINT_EXECUTABLE="$bin/grasp_local_check_node"
export JOINT_NATIVE_CONNECTOR_EXECUTABLE="$bin/snapshot_joint_path_node"
export JOINT_NATIVE_CERTIFIER_EXECUTABLE="$bin/validate_route_node"
tests=src/luggage_planning/test
prepare=$tests/test_joint_operation_preparation_native.py
run_case() {
  local name=$1
  shift
  export JOINT_ENDPOINT_EVIDENCE_DIR="$out/$name"
  mkdir "$JOINT_ENDPOINT_EVIDENCE_DIR"
  python3 -B -m pytest -xq "$@" 2>&1 | tee "$out/$name.log"
  grep -Eq '^[1-9][0-9]* passed' "$out/$name.log"
  ! grep -Eq '[0-9]+ skipped' "$out/$name.log" || exit 1
}
unset G10_READONLY_TEST
case "$phase" in
 unit)
  O=deployment_ws/src/luggage_orin_bringup/test
  W=deployment_ws/scripts/packing_review
  PT=src/luggage_perception/test
  run_case integration "$O"/test_{acceptance,pickup_init,g10_preview,map_ownership}.py "$W"/test_{operator,arrival}.py src/luggage_mapping/test/test_sensor_profile.py "$PT"/test_{pickup_floor,detector_suction_boundary}.py
  ROS_DOMAIN_ID=169 run_case dds "$W"/test_{prescan,arrival_dds}.py
  PYTHONPATH="$PWD/scripts/g10_planes/f03b:$PYTHONPATH" run_case regression "$tests/test_private_scene_reuse.py" src/luggage_surface_geometry/test deployment_ws/scripts/plane_replay/test_grid_planes.py src/luggage_mapping/test deployment_ws/scripts/occ_view/test_occ_view.py "$tests"/test_{joint_operation_observer,observer_initial_source,preparation_map_inputs}.py src/luggage_packing/test/test_{height_envelope,support_report}.py scripts/g10_planes/f05a/test_replay.py "$tests"/test_placement_prior_{snapshot,volume}.py ;;
 live|perf)
  rounds=5
  if [[ $phase == live ]]; then
    rounds=1
    run_case prepare "$prepare::test_generated_prepare_rpc_returns_whole_certified_plan"
    run_case acquisition "$prepare::test_prepare_keeps_requested_acquisition_when_newer_topic_precedes_rpc"
    run_case bridge "$tests/test_pickup_prepare_bridge.py"
  fi
  for ((i=1;i<=rounds;i++)); do
    for mode in native envelope; do
      G10_READONLY_TEST=$mode run_case "$mode-$i" "$tests/test_g10_readonly_stack.py"
    done
  done
  python3 scripts/g10_planes/f05c/audit.py "$out" "$rounds"
  G10_PAIR="$out" run_case recheck scripts/g10_planes/f05c/test_recheck.py ;;
 rollback) run_case bridge "$tests/test_pickup_prepare_bridge.py" ;;
 *) exit 2 ;;
esac
