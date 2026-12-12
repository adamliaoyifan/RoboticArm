#!/usr/bin/env bash
# 实机代码 (site / real-cell). Not part of the Gazebo simulation stack.
# One-shot site recording. Foreground: Ctrl+C stops drivers and the bag.
#
#   ./scripts/record_site.sh
#   ./scripts/record_site.sh pendant
#   ./scripts/record_site.sh real -o ~/robotarm_bags/tracking
#   ./scripts/record_site.sh pendant -o ~/robotarm_bags/2026-09-09 -n jog_box1
#   ./scripts/record_site.sh real --out /data/bags/fail_blend
#
# -o/--out  is a directory (created if missing). The bag folder is created
#           inside it and must not already exist.
# -n/--name bag folder name; default record_site_<mode>_<YYYYMMDD_HHMMSS>
# Extra ros2 launch args after --, or as key:=value:
#   ./scripts/record_site.sh pendant -- use_rviz:=true
#   ./scripts/record_site.sh real -- execution_backend:=servo_j
#   ./scripts/record_site.sh real execution_backend:=servo_j
set -euo pipefail

usage() {
  cat <<'EOF'
Usage: record_site.sh [pendant|real] [-o DIR] [-n NAME] [-- LAUNCH_ARGS...]
       record_site.sh --attach [-o DIR] [-n NAME]

  --attach  record the running Orin map and sensors in the current ROS environment
  pendant   teach pendant, CPS monitor only (default)
  real      jazzy_real FollowJointTrajectory (e-stop person required)

  -o, --out DIR    parent directory for the bag (default: ~/robotarm_bags)
  -n, --name NAME  bag folder name under DIR
  -h, --help

  Launch args (after --, or as key:=value):
    execution_backend:=waypoint   default
    execution_backend:=servo_j    opt-in ServoJ (real mode only)
    servo_j_servo_time:=0.02
    servo_j_lookahead_time:=0.1

Ctrl+C stops recording. Do not start scene.launch.py or a second CPS client.
servo_esj is rejected on this S20.
EOF
}

MODE="pendant"
ATTACH=false
OUT_DIR="${HOME}/robotarm_bags"
BAG_NAME=""
LAUNCH_EXTRA=()

while [[ $# -gt 0 ]]; do
  case "$1" in
    --attach)
      ATTACH=true
      shift
      ;;
    pendant|real)
      MODE="$1"
      shift
      ;;
    -o|--out)
      OUT_DIR="$2"
      shift 2
      ;;
    -n|--name)
      BAG_NAME="$2"
      shift 2
      ;;
    -h|--help)
      usage
      exit 0
      ;;
    execution_backend:=servo_esj|execution_backend:=ServoEsJ)
      echo "servo_esj is rejected on this S20. Use servo_j or waypoint." >&2
      exit 1
      ;;
    --)
      shift
      LAUNCH_EXTRA+=("$@")
      break
      ;;
    -*)
      echo "unknown option: $1" >&2
      usage >&2
      exit 2
      ;;
    *)
      if [[ "$1" == *:=* ]]; then
        LAUNCH_EXTRA+=("$1")
        shift
      else
        # Bare path: treat as -o for convenience
        OUT_DIR="$1"
        shift
      fi
      ;;
  esac
done

if [[ "$ATTACH" == true ]]; then
  if [[ "$MODE" == real || "${#LAUNCH_EXTRA[@]}" -ne 0 ]]; then
    echo "--attach records an existing graph and accepts no launch arguments" >&2
    exit 2
  fi
  mkdir -p "$OUT_DIR"
  exec ros2 bag record -o "${OUT_DIR}/${BAG_NAME:-record_site_orin_$(date +%Y%m%d_%H%M%S)}" \
    /livox/lidar /livox/imu /joint_states /tf /tf_static /clock_sync/master \
    /luggage/observation/lidar_points /luggage/observation/self_mask_status \
    /uld_occ_observer/receipts /uld_occ_observer/validity
fi

DEPLOY="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
REPO="$(cd "$DEPLOY/.." && pwd)"
if [[ -d "${REPO}/src/luggage_planning" ]]; then
  HUMBLE_WS="$REPO"
else
  HUMBLE_WS="${REPO}/elfin_humble_ws"
fi
SDK="${REPO}/third_party/huayan/python_sdk"

if [[ ! -f /opt/ros/jazzy/setup.bash ]]; then
  echo "need /opt/ros/jazzy" >&2
  exit 1
fi
if [[ ! -f "$DEPLOY/install/setup.bash" ]]; then
  echo "build deployment_ws first: colcon build --packages-select elfin_trajectory_executor" >&2
  exit 1
fi
if [[ ! -f "$HUMBLE_WS/install/setup.bash" ]]; then
  echo "missing ${HUMBLE_WS}/install/setup.bash" >&2
  exit 1
fi

LIVOX_ENV="${LIVOX_WS:-$DEPLOY/livox_ws}/env.sh"
if [[ ! -f "$LIVOX_ENV" ]]; then
  echo "missing Livox overlay: $LIVOX_ENV" >&2
  echo "  Mid-360 is required. From deployment_ws:" >&2
  echo "  ./scripts/setup_livox_driver.sh" >&2
  exit 1
fi

unset PYTHONPATH COLCON_PREFIX_PATH AMENT_PREFIX_PATH CMAKE_PREFIX_PATH
set +u
# shellcheck disable=SC1091
source /opt/ros/jazzy/setup.bash
# local_setup only — setup.bash chains elfin_humble_ws and shadows master.
# shellcheck disable=SC1091
source "$HUMBLE_WS/install/local_setup.bash"
# shellcheck disable=SC1091
source "$DEPLOY/livox_ws/install/local_setup.bash"
# shellcheck disable=SC1091
source "$DEPLOY/install/local_setup.bash"
set -u

export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-7}"
unset ROS_LOCALHOST_ONLY
export PYTHONPATH="${SDK}${PYTHONPATH:+:${PYTHONPATH}}"
export LD_LIBRARY_PATH="/lib/x86_64-linux-gnu${LD_LIBRARY_PATH:+:${LD_LIBRARY_PATH}}"
if [[ -d "$DEPLOY/livox_ws/sdk_prefix/lib" ]]; then
  export LD_LIBRARY_PATH="$DEPLOY/livox_ws/sdk_prefix/lib:${LD_LIBRARY_PATH}"
fi

pkill -f livox_ros_driver2_node >/dev/null 2>&1 || true
sleep 0.3

OUT_DIR="$(mkdir -p "$OUT_DIR" && cd "$OUT_DIR" && pwd)"
if [[ -z "$BAG_NAME" ]]; then
  BAG_NAME="record_site_${MODE}_$(date +%Y%m%d_%H%M%S)"
fi
BAG_PATH="${OUT_DIR}/${BAG_NAME}"
if [[ -e "$BAG_PATH" ]]; then
  echo "bag already exists: $BAG_PATH" >&2
  echo "pick another -n NAME or omit -n for a timestamp" >&2
  exit 1
fi

echo "record_mode=${MODE}"
echo "ROS_DOMAIN_ID=${ROS_DOMAIN_ID}"
echo "bag -> ${BAG_PATH}"
echo "Ctrl+C to stop"
if [[ "$MODE" == "real" ]]; then
  echo "REAL mode: executor will electrify/enable. Person on e-stop."
  echo "launch extra: ${LAUNCH_EXTRA[*]:-execution_backend:=waypoint}"
fi

exec ros2 launch elfin_trajectory_executor record_site.launch.py \
  "record_mode:=${MODE}" \
  "bag_path:=${BAG_PATH}" \
  use_rviz:=false \
  "${LAUNCH_EXTRA[@]}"
