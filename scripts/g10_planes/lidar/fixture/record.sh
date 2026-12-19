#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$(realpath "$0")")"
source ../../../../scripts/setup/env.sh
[[ -z "${CONDA_PREFIX:-}" && "$ROS_DISTRO" == humble ]] || exit 2
export PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
topics=(/livox/lidar /livox/imu /joint_states /tf /tf_static /robot_description
        /luggage/observation/lidar_points /luggage/observation/lidar_status
        /luggage/observation/self_mask_status /uld_occ_observer/receipts)
command=(ros2 bag record -s mcap --qos-profile-overrides-path "$PWD/qos.yaml" -o bag "${topics[@]}")
if [[ ${1:-} != --record ]]; then
  printf 'Preview only. In a new session directory run '
  printf '%q ' "${command[@]}"
  echo
  exit 0
fi
[[ $# = 2 && "$2" =~ ^[A-Za-z0-9_-]+$ ]] || { echo 'Use --record SESSION_ID'; exit 2; }
root=${U1_OUTPUT_ROOT:-"$PWD/../../../../docs/status/evidence/PR-P0-6/u1"}
mkdir -p "$root"
dir="$root/capture-$2"
mkdir "$dir"
cp truth.csv windows.csv ptp.csv "$dir/"
cd "$dir"
printf 'Capture directory: %s\n' "$PWD"
date --iso-8601=ns >start.txt
# Humble CDR messages do not identify the publishing node. Preserve the
# original graph observations on either side of the recording.
snapshot_publishers() {
  for topic in robot_description joint_states; do
    ros2 topic info "/$topic" --verbose >"$topic.$1.txt"
  done
}
snapshot_publishers before
trap ':' INT
trap 'snapshot_publishers after' EXIT
"${command[@]}"
