#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$(realpath "$0")")"
source /opt/ros/humble/setup.bash
topics=(/livox/lidar /livox/imu /joint_states /tf /tf_static /robot_description
        /luggage/observation/lidar_points /luggage/observation/lidar_status
        /luggage/observation/self_mask_status /uld_occ_observer/receipts)
if [[ ${1:-} == --d555 ]]; then
  shift
  topics+=(/camera/d555/depth/image_rect_raw /camera/d555/depth/camera_info
           /camera/d555/aligned_depth_to_color/image_raw
           /camera/d555/aligned_depth_to_color/camera_info
           /camera/d555/depth/metadata /clock_sync/d555)
fi
command=(ros2 bag record -s mcap --qos-profile-overrides-path "$PWD/qos.yaml" -o bag "${topics[@]}")
if (( $# == 0 )); then
  printf 'Preview only. In a new session directory run '
  printf '%q ' "${command[@]}"
  echo
  exit 0
fi
if [[ $# != 2 || $1 != --record || ! $2 =~ ^[A-Za-z0-9_-]+$ ]]; then
  echo 'Use record.sh [--d555] [--record SESSION_ID]' >&2
  exit 2
fi
root=${U1_OUTPUT_ROOT:-"$PWD/../../../../docs/status/evidence/g7-prescan/u1"}
mkdir -p "$root"
dir="$root/capture-$2"
mkdir "$dir"
cp truth.csv windows.csv ptp.csv "$dir/"
cd "$dir"
printf 'Capture directory: %s\n' "$PWD"
date --iso-8601=ns >start.txt
exec "${command[@]}"
