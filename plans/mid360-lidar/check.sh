#!/usr/bin/env bash
# Run from a test branch checkout. Offline only, no ROS launch or bag playback.
set -eo pipefail
cd "$(git rev-parse --show-toplevel)"
source scripts/setup/env.sh
git log -1 --format='%H %s'
export PYTHONPATH="$PWD/src/luggage_perception:$PWD/src/luggage_gazebo:$PWD/src/luggage_mapping:$PWD/src/luggage_description:${PYTHONPATH:-}"
export PYTEST_DISABLE_PLUGIN_AUTOLOAD=1
case "${1:-base}" in
  base)
    /usr/bin/python3 -m pytest -q -rs \
      src/luggage_perception/test/eval/test_bag_mcap_source.py \
      src/luggage_perception/test/test_sensor_preprocessor.py \
      src/luggage_perception/test/eval/test_lidar_camera_calib_export.py \
      src/luggage_perception/test/eval/test_table_patch_icp.py \
      src/luggage_gazebo/test/test_mid360_scan_pattern.py \
      scripts/g10_planes/lidar/fixture src/uld_occ_observer/test/test_freespace_offline.py
    ;;
  native)
    ctest --test-dir build/luggage_perception -R '^test_lidar_frontend$' --no-tests=error --output-on-failure
    ctest --test-dir build/uld_occ_observer -R '^observer_ray_evidence_checks$' --no-tests=error --output-on-failure
    OBSERVER_PROFILE_CLI="$PWD/build/uld_occ_observer/observer_profile_cli" \
      /usr/bin/python3 -m pytest -q -rs src/uld_occ_observer/test/test_fusion_benchmark.py
    ;;
  deskew)
    /usr/bin/python3 -m pytest -q -rs src/luggage_perception/scripts/lidar_deskew_eval/test_evaluate.py
    ;;
  *) echo 'Usage: bash check.sh [base|native|deskew]' >&2; exit 2 ;;
esac
