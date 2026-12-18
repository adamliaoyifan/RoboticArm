#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$(realpath "$0")")"
source /opt/ros/humble/setup.bash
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
root=${U1_OUTPUT_ROOT:-"$PWD/../../../../docs/status/evidence/g7-prescan/u1"}
mkdir -p "$root"
dir="$root/capture-$2"
mkdir "$dir"
cp truth.csv windows.csv ptp.csv "$dir/"
cd "$dir"
printf 'Capture directory: %s\n' "$PWD"
date --iso-8601=ns >start.txt
exec "${command[@]}"
