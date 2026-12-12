#!/usr/bin/env bash
# One front door for event windows, passive continuous capture and site launches.
set -euo pipefail

usage() {
  cat <<'EOF'
Usage: record.sh [--dry-run]     open the guided menu
       record.sh [event] [--mode pendant|real|attach --joints y|n --topics SET]
       record.sh continuous [--topics raw|native|pick|occ|motion|all|LIST]
       record.sh check BAG_DIR  (sensor counts and types, offline)
       record.sh site [pendant|real] [--joints y|n] [-- LAUNCH_ARGS...]
       record.sh site --attach [-o DIR] [-n NAME] [--topics SET]
       record.sh case -n NAME [-t SEC]

Common: [-o DIR] [-n NAME] [--storage mcap|sqlite3] [--topics SET] [--note TEXT] [--dry-run]
event      Emergency-stop window, 10 s before + 2 s after. No flags opens the event menu.
continuous Existing graph only. Default raw uses RGB, both CameraInfo, Zstd depth
           and Zstd LiDAR. native uses Image and PointCloud2. all includes hidden topics.
site       Starts the site drivers. real enables the robot. Default pendant.
           --attach only records the running graph. Default native_occ.
case       Starts the static perception graph including the executor. No pick command.
           PICKUP_MODE=event requests one observation after the recorder subscribes.
SET        motion, site, perception, native, raw, pick, occ, native_occ or comma-separated topic IDs.
           Orin raw/pick/occ require attach. For example:
  ./scripts/record.sh continuous --topics raw --storage mcap
  ./scripts/record.sh --mode attach --joints n --topics motion --storage mcap
EOF
}

fail() { echo "$*" >&2; exit 2; }
show_command() { printf '%q ' "$@"; printf '\n'; }
save_note() {
  if [[ -n $NOTE ]]; then
    (set -C; printf '%s\n' "$NOTE" > "$1") || fail "备注文件无法写入或已存在 $1"
  fi
}
profile() {
  PYTHONPATH="$PKG_SRC${PYTHONPATH:+:$PYTHONPATH}" \
    /usr/bin/python3 -m elfin_trajectory_executor.record_profiles "$@"
}

prepare_ros() {
  local repo prefix
  repo="$(dirname "$DEPLOY")"
  if [[ $1 == attach ]]; then
    set +u
    if [[ -z ${ROS_DISTRO:-} ]]; then
      if [[ -f /opt/ros/jazzy/setup.bash ]]; then
        source /opt/ros/jazzy/setup.bash
      else
        source /opt/ros/humble/setup.bash
      fi
    fi
    for prefix in "$repo/install" "$DEPLOY/install"; do
      if [[ -f "$prefix/local_setup.bash" ]]; then
        source "$prefix/local_setup.bash"
      fi
    done
    set -u
  else
    [[ -f /opt/ros/jazzy/setup.bash ]] || fail "驱动模式需要 ROS Jazzy"
    [[ -f $DEPLOY/install/local_setup.bash ]] || fail "先构建 deployment_ws"
    [[ -f $DEPLOY/livox_ws/install/local_setup.bash ]] || fail "缺少 Livox overlay"
    [[ -f $repo/install/local_setup.bash || -f $repo/elfin_humble_ws/install/local_setup.bash ]] ||
      fail "缺少主工作区 install"
    source "$DEPLOY/scripts/env_jazzy_real.sh"
  fi
  if [[ $STORAGE == mcap ]]; then
    source "$DEPLOY/scripts/recording/mcap.bash"
    /usr/bin/python3 -c 'import rosbag2_py; raise SystemExit("mcap" not in rosbag2_py.get_registered_writers())' ||
      fail "缺少 ros-${ROS_DISTRO}-rosbag2-storage-mcap，可选择 --storage sqlite3"
  fi
}

DEPLOY="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
PKG_SRC="$DEPLOY/src/elfin_trajectory_executor"
ACTION=event
MENU_ARGS=()
case ${1:-} in
  check)
    [[ $# == 2 ]] || fail "record.sh check BAG_DIR"
    export PYTHONPATH="$PKG_SRC${PYTHONPATH:+:$PYTHONPATH}"
    exec /usr/bin/python3 -m elfin_trajectory_executor.recorded_inputs "$2" ;;
  event) MENU_ARGS+=(--event-only); shift ;;
  continuous|site|case) ACTION=$1; shift ;;
esac
MENU_ARGS+=("$@")
MODE="" JOINTS="" TOPICS="" NAME="" DRY=0 NOTE="" DURATION=15
STORAGE="" OUT_DIR="$HOME/robotarm_bags"
EXTRA=()
ATTACH=0
case $ACTION in
  event) OUT_DIR+=/events ;;
  site) MODE=pendant ;;
  case) OUT_DIR+=/pickup_cases ;;
esac
while (( $# )); do
  case "$1" in
    -h|--help) usage; exit 0 ;;
    --dry-run) DRY=1 ;;
    --attach) [[ $ACTION == site ]] || fail "仅 site 支持 --attach"; ATTACH=1 ;;
    -o|--out|-n|--name|--storage|--mode|--joints|--topics|-t|--duration|--note)
      [[ $# -gt 1 && -n $2 && $2 != --attach && $2 != --dry-run ]] || fail "缺少 $1 的值"
      case "$1" in
        -o|--out) OUT_DIR=$2 ;;
        -n|--name) NAME=$2 ;;
        --storage) STORAGE=$2 ;;
        --mode) [[ $ACTION == event ]] || fail "仅 event 支持 --mode"; MODE=$2 ;;
        --joints) [[ $ACTION == event || $ACTION == site ]] || fail "仅 event 和 site 支持 --joints"; JOINTS=$2 ;;
        --topics) TOPICS=$2 ;;
        -t|--duration) [[ $ACTION == case && $2 =~ ^[0-9]+$ ]] || fail "case 需要非负整数秒"; DURATION=$2 ;;
        --note) NOTE=$2 ;;
      esac
      shift ;;
    --) [[ $ACTION == site ]] || fail "仅 site 接受启动参数"; shift; EXTRA+=("$@"); break ;;
    -*) fail "未知选项 $1" ;;
    *)
      [[ $ACTION == site ]] || fail "未知参数 $1"
      case "$1" in
        pendant|real) MODE=$1 ;;
        *:=*) EXTRA+=("$1") ;;
        *) OUT_DIR=$1 ;;
      esac ;;
  esac
  shift
done
[[ $NAME != */* && $NAME != .* ]] || fail "名称必须是单个目录名"
[[ -z $STORAGE || $STORAGE == mcap || $STORAGE == sqlite3 ]] || fail "存储格式需要 mcap 或 sqlite3"
if [[ $ACTION == event ]]; then
  if [[ -z $MODE && -z $JOINTS && -z $TOPICS ]]; then
    [[ -t 0 ]] || fail "需要交互终端，或显式传入 --mode --joints --topics"
    prepare_ros attach
    source "$DEPLOY/scripts/recording/mcap.bash"
    export PYTHONPATH="$PKG_SRC${PYTHONPATH:+:$PYTHONPATH}"
    exec /usr/bin/python3 -m elfin_trajectory_executor.record_menu \
      --script "$DEPLOY/scripts/record.sh" "${MENU_ARGS[@]}"
  fi
  STORAGE=${STORAGE:-sqlite3}
  source "$DEPLOY/scripts/recording/event.bash"
  exit
fi

STAMP=$(date +%Y%m%d_%H%M%S)
if [[ $ATTACH == 1 ]]; then
  [[ $MODE != real && ${#EXTRA[@]} == 0 && -z $JOINTS ]] ||
    fail "--attach records an existing graph and accepts no launch arguments"
  ACTION=continuous
  TOPICS=${TOPICS:-native_occ}
  NAME=${NAME:-record_site_orin_$STAMP}
fi
case $ACTION in
  case)
    [[ -n $NAME ]] || fail "case 需要 -n NAME"
    TOPICS=${TOPICS:-perception}
    PICKUP_MODE=${PICKUP_MODE:-continuous}
    case "$PICKUP_MODE" in
      continuous|request|event) ;;
      *) fail "PICKUP_MODE 需要 continuous、request 或 event" ;;
    esac ;;
  site) NAME=${NAME:-record_site_${MODE}_${STAMP}} ;;
  continuous)
    TOPICS=${TOPICS:-raw}
    if [[ $TOPICS == all ]]; then
      NAME=${NAME:-all_topics_$STAMP}
    else
      NAME=${NAME:-record_orin_$STAMP}
    fi ;;
esac
OUT_DIR="$(realpath -m "$OUT_DIR")"
BAG_NAME=$NAME
BAG_PATH="$OUT_DIR/$NAME"
[[ ! -e $BAG_PATH ]] || fail "录制目录已存在 $BAG_PATH"
if [[ $DRY == 0 ]]; then mkdir -p "$OUT_DIR"; fi

if [[ $ACTION == site ]]; then
  for arg in "${EXTRA[@]}"; do
    [[ $arg != --dry-run && $arg != --attach ]] || fail "$arg 请放在 -- 前面"
    [[ ${arg,,} != execution_backend:=servo_esj ]] || fail "servo_esj is rejected on this S20"
    [[ $arg != record_mode:=* ]] || fail "请用 site pendant 或 site real 选择模式"
  done
  cmd=(ros2 launch elfin_trajectory_executor record_site.launch.py
    "record_mode:=$MODE" "bag_path:=$BAG_PATH" use_rviz:=false "${EXTRA[@]}")
  if [[ -n $JOINTS ]]; then
    case "$JOINTS" in
      y) cmd+=(publish_joint_states:=true) ;;
      n) cmd+=(publish_joint_states:=false) ;;
      *) fail "--joints 需要 y 或 n" ;;
    esac
  fi
  if [[ -n $TOPICS ]]; then
    if [[ $TOPICS == all ]]; then
      cmd+=(bag_topics:=all)
    else
      topic_args="$(profile --site-topics "$MODE" "$TOPICS")"
      mapfile -t selected <<<"$topic_args"
      cmd+=("${selected[@]}")
    fi
  fi
  [[ -z $STORAGE ]] || cmd+=("bag_storage:=$STORAGE")
  if [[ $DRY == 1 ]]; then show_command "${cmd[@]}"; exit; fi
  prepare_ros "$MODE"
  if pgrep -f '[l]ivox_ros_driver2_node' >/dev/null; then
    fail "Livox 正在运行。请用 continuous 录制现有话题。"
  fi
  if [[ $MODE == real ]]; then echo "REAL 模式将使能机械臂，请安排人员值守急停"; fi
  save_note "$BAG_PATH.note.txt"
  exec "${cmd[@]}"
fi

cmd=(ros2 bag record -o "$BAG_PATH" --max-cache-size 67108864)
[[ -z $STORAGE ]] || cmd+=(-s "$STORAGE")
QOS="$PKG_SRC/config/bag_qos_overrides.yaml"
[[ -f $QOS ]] || QOS="$DEPLOY/install/elfin_trajectory_executor/share/elfin_trajectory_executor/config/bag_qos_overrides.yaml"
[[ ! -f $QOS ]] || cmd+=(--qos-profile-overrides-path "$QOS")
if [[ $ACTION == case ]]; then cmd+=(--disable-keyboard-controls); fi
if [[ $TOPICS == all ]]; then
  cmd+=(-a --include-hidden-topics)
else
  names="$(profile --names "$TOPICS" "$ACTION")"
  mapfile -t selected <<<"$names"
  cmd+=("${selected[@]}")
fi
if [[ $ACTION == case ]]; then
  source "$DEPLOY/scripts/recording/case.bash"
  exit
fi
if [[ $DRY == 1 ]]; then show_command "${cmd[@]}"; exit; fi
prepare_ros attach
save_note "$BAG_PATH.note.txt"
echo "ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0}  $TOPICS -> $BAG_PATH" >&2
exec "${cmd[@]}"
