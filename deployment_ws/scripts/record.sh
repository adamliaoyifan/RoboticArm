#!/usr/bin/env bash
# 实机代码 (site / real-cell). Not part of the Gazebo simulation stack.
# Interactive recorder. A terminal menu picks the mode, whether this
# machine publishes /joint_states, and which topics event_recorder keeps.
# The controller emergency-stop bit saves 10s before and 2s after.
#
#   ./scripts/record.sh
#   ./scripts/record.sh --mode pendant --joints n --topics motion --dry-run
set -euo pipefail

usage() {
  cat <<'EOF'
Usage: record.sh
       record.sh --mode pendant|real|attach --joints y|n --topics PRESET|LIST
                  [-o DIR] [-n NAME] [--dry-run]

No arguments opens the terminal menu.
  pendant   teach pendant. This machine does not enable the arm.
  real      this machine's executor enables and runs the arm.
  attach    record only. Do not start cameras, Livox, or CPS.

--joints y   this machine publishes /joint_states
--joints n   it does not. Pick n when Orin already publishes that topic.
--topics     motion, site, perception, or a comma-separated topic list
--dry-run    write recorder.yaml and print the launch, then exit

The emergency-stop window is 10s before and 2s after. The first 10s after
this process starts have a short pre-window.
EOF
}

DEPLOY="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
PKG_SRC="${DEPLOY}/src/elfin_trajectory_executor"
OUT_DIR="${HOME}/robotarm_bags/events"
NAME=""
DRY=0
PY_ARGS=()

while [[ $# -gt 0 ]]; do
  case "$1" in
    -o|--out) OUT_DIR="$2"; shift 2 ;;
    -n|--name) NAME="$2"; shift 2 ;;
    --dry-run) DRY=1; shift ;;
    -h|--help) usage; exit 0 ;;
    --mode|--joints|--topics)
      PY_ARGS+=("$1" "$2")
      shift 2
      ;;
    *)
      echo "未知参数: $1" >&2
      usage >&2
      exit 2
      ;;
  esac
done

export PYTHONPATH="${PKG_SRC}${PYTHONPATH:+:${PYTHONPATH}}"

if [[ ${#PY_ARGS[@]} -eq 0 ]]; then
  if [[ ! -t 0 ]]; then
    echo "没有终端。直接运行 ./scripts/record.sh，或传入 --mode --joints --topics。" >&2
    usage >&2
    exit 2
  fi
  SESSION="$(python3 -m elfin_trajectory_executor.record_profiles)"
else
  SESSION="$(python3 -m elfin_trajectory_executor.record_profiles "${PY_ARGS[@]}")"
fi

field() {
  python3 -c 'import json,sys; print(json.loads(sys.argv[1])[sys.argv[2]])' "$SESSION" "$1"
}

MODE="$(field mode)"
PRESET="$(field preset)"
JOINT_SOURCE="$(field joint_source)"
PUBLISH="$(field publish_joint_states)"

OUT_DIR="$(mkdir -p "$OUT_DIR" && cd "$OUT_DIR" && pwd)"
if [[ -z "$NAME" ]]; then
  NAME="${MODE}_${PRESET}_$(date +%Y%m%d_%H%M%S)"
fi
BAG_DIR="${OUT_DIR}/${NAME}"
mkdir -p "$BAG_DIR"
YAML="${BAG_DIR}/recorder.yaml"
printf '%s\n' "$SESSION" | python3 -m elfin_trajectory_executor.record_profiles \
  --write-yaml "$YAML" \
  --output-directory "$BAG_DIR" >/dev/null

mapfile -t LAUNCH_ARGS < <(printf '%s\n' "$SESSION" | python3 -m elfin_trajectory_executor.record_profiles --launch-args)

echo "模式 ${MODE}"
echo "本机关节发布 ${JOINT_SOURCE} (publish_joint_states=${PUBLISH})"
echo "topic 组 ${PRESET}"
echo "急停窗口 前 10 秒，后 2 秒"
echo "输出 ${BAG_DIR}"
echo "刚启动的前 10 秒，前置数据不满。"
if [[ "$JOINT_SOURCE" == "none" ]]; then
  echo "本机不占 CPS。急停分析要等正在连接控制器的那台机器发布 /elfin/robot_fault 和 /elfin/joint_motion。"
fi

if [[ "$DRY" -eq 1 ]]; then
  echo "dry-run"
  echo "yaml ${YAML}"
  if [[ ${#LAUNCH_ARGS[@]} -eq 0 ]]; then
    echo "launch none"
  else
    printf 'launch %s\n' "${LAUNCH_ARGS[@]}"
  fi
  exit 0
fi

source_site() {
  local repo humble_ws livox_env sdk
  repo="$(cd "$DEPLOY/.." && pwd)"
  if [[ -d "${repo}/src/luggage_planning" ]]; then
    humble_ws="$repo"
  else
    humble_ws="${repo}/elfin_humble_ws"
  fi
  sdk="${repo}/third_party/huayan/python_sdk"
  if [[ ! -f /opt/ros/jazzy/setup.bash ]]; then
    echo "pendant 和 real 需要 /opt/ros/jazzy" >&2
    exit 1
  fi
  if [[ ! -f "$DEPLOY/install/setup.bash" ]]; then
    echo "先 colcon build --packages-select elfin_trajectory_executor" >&2
    exit 1
  fi
  if [[ ! -f "$humble_ws/install/setup.bash" ]]; then
    echo "缺少 ${humble_ws}/install/setup.bash" >&2
    exit 1
  fi
  livox_env="${LIVOX_WS:-$DEPLOY/livox_ws}/env.sh"
  if [[ ! -f "$livox_env" ]]; then
    echo "缺少 Livox: $livox_env" >&2
    exit 1
  fi
  unset PYTHONPATH COLCON_PREFIX_PATH AMENT_PREFIX_PATH CMAKE_PREFIX_PATH
  set +u
  # shellcheck disable=SC1091
  source /opt/ros/jazzy/setup.bash
  # shellcheck disable=SC1091
  source "$humble_ws/install/local_setup.bash"
  # shellcheck disable=SC1091
  source "$DEPLOY/livox_ws/install/local_setup.bash"
  # shellcheck disable=SC1091
  source "$DEPLOY/install/local_setup.bash"
  set -u
  export PYTHONPATH="${sdk}${PYTHONPATH:+:${PYTHONPATH}}"
  export LD_LIBRARY_PATH="/lib/x86_64-linux-gnu${LD_LIBRARY_PATH:+:${LD_LIBRARY_PATH}}"
  if [[ -d "$DEPLOY/livox_ws/sdk_prefix/lib" ]]; then
    export LD_LIBRARY_PATH="$DEPLOY/livox_ws/sdk_prefix/lib:${LD_LIBRARY_PATH}"
  fi
}

source_attach() {
  set +u
  if [[ -f /opt/ros/jazzy/setup.bash ]]; then
    # shellcheck disable=SC1091
    source /opt/ros/jazzy/setup.bash
  elif [[ -f /opt/ros/humble/setup.bash ]]; then
    # shellcheck disable=SC1091
    source /opt/ros/humble/setup.bash
  else
    echo "需要 ROS Jazzy 或 Humble" >&2
    exit 1
  fi
  if [[ -f "$DEPLOY/install/setup.bash" ]]; then
    # shellcheck disable=SC1091
    source "$DEPLOY/install/setup.bash"
  fi
  set -u
}

if [[ "$MODE" == "attach" ]]; then
  source_attach
else
  source_site
  export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-7}"
  unset ROS_LOCALHOST_ONLY
fi

if ! ros2 pkg prefix event_recorder >/dev/null 2>&1; then
  echo "缺少 event_recorder。在和当前 ROS 相同的发行版里编译:" >&2
  echo "  git clone https://github.com/JINGERGER/event_recorder.git" >&2
  echo "  colcon build --packages-select event_recorder && source install/setup.bash" >&2
  exit 1
fi
if ! ros2 pkg executables elfin_trajectory_executor | grep -q '^elfin_trajectory_executor estop_event_trigger$'; then
  echo "estop_event_trigger 还没装进当前 overlay。重新 colcon build elfin_trajectory_executor。" >&2
  exit 1
fi

PIDS=()
cleanup() {
  local pid
  if [[ ${#PIDS[@]} -eq 0 ]]; then
    return
  fi
  for pid in "${PIDS[@]}"; do
    if kill -0 "$pid" 2>/dev/null; then
      kill -INT "$pid" 2>/dev/null || true
    fi
  done
  for pid in "${PIDS[@]}"; do
    wait "$pid" 2>/dev/null || true
  done
}
trap cleanup EXIT INT TERM

if [[ "$MODE" != "attach" ]]; then
  ros2 launch elfin_trajectory_executor record_site.launch.py "${LAUNCH_ARGS[@]}" &
  PIDS+=("$!")
fi

ros2 run event_recorder recorder --ros-args \
  --params-file "$YAML" \
  -r __node:=event_recorder &
PIDS+=("$!")
sleep 1

ros2 run elfin_trajectory_executor estop_event_trigger --ros-args \
  -p "profile:=selected" &
PIDS+=("$!")

echo "Ctrl+C 停止"
wait -n || true
