#!/usr/bin/env bash
# One front door for event windows, passive continuous capture and site launches.
set -euo pipefail

usage() {
  cat <<'EOF'
Usage: record.sh [--dry-run]     open the guided menu
       record.sh all [--skip-invalid-d555] [--storage mcap|sqlite3]
       record.sh [event] [--mode pendant|real|attach --joints y|n --topics SET]
       record.sh continuous [--topics raw|native|pick|occ|motion|all|LIST]
       record.sh check BAG_DIR  (sensor counts and types, offline)
       record.sh site [pendant|real] [--joints y|n] [-- LAUNCH_ARGS...]
       record.sh site --attach [-o DIR] [-n NAME] [--topics SET]
       record.sh case -n NAME [-t SEC]

Common: [-o DIR] [-n NAME] [--storage mcap|sqlite3] [--topics SET] [--note TEXT] [--dry-run]
all        Attach to every topic including hidden ones. Defaults to MCAP.
           --skip-invalid-d555 omits five incompatible D555 image transports.
           Ctrl+C stops recording. ROS_DOMAIN_ID defaults to 7.
event      Emergency-stop window, 10 s before + 2 s after. No flags opens the event menu.
continuous Existing graph only. Default raw uses RGB, both CameraInfo, Zstd depth
           and Zstd LiDAR. native uses Image and PointCloud2. all includes hidden topics.
site       Starts the site drivers. real enables the robot. Default pendant.
           --attach only records the running graph. Default native_occ.
case       Starts the static perception graph including the executor. No pick command.
           PICKUP_MODE=event requests one observation after the recorder subscribes.
SET        motion, site, perception, native, raw, pick, occ, native_occ or comma-separated topic IDs.
           Orin raw/pick/occ require attach. For example:
  ./scripts/record.sh all
  ./scripts/record.sh continuous --topics native --storage mcap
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

DEPLOY="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
PKG_SRC="$DEPLOY/src/elfin_trajectory_executor"
source "$DEPLOY/scripts/recording/environment.bash"
ACTION=event
SKIP_INVALID_D555=0
MENU_ARGS=()
case ${1:-} in
  check)
    [[ $# == 2 ]] || fail "record.sh check BAG_DIR"
    export PYTHONPATH="$PKG_SRC${PYTHONPATH:+:$PYTHONPATH}"
    exec /usr/bin/python3 -m elfin_trajectory_executor.recorded_inputs "$2" ;;
  all) ACTION=continuous; shift; set -- --topics all "$@" ;;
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
    --skip-invalid-d555) SKIP_INVALID_D555=1 ;;
    --topics)
      [[ -z $TOPICS && $# -gt 1 && -n $2 && $2 != -* ]] || fail "请只指定一次 --topics 和话题组"
      TOPICS=$2
      shift ;;
    --attach) [[ $ACTION == site ]] || fail "仅 site 支持 --attach"; ATTACH=1 ;;
    -o|--out|-n|--name|--storage|--mode|--joints|-t|--duration|--note)
      [[ $# -gt 1 && -n $2 && $2 != --attach && $2 != --dry-run ]] || fail "缺少 $1 的值"
      case "$1" in
        -o|--out) OUT_DIR=$2 ;;
        -n|--name) NAME=$2 ;;
        --storage) STORAGE=$2 ;;
        --mode) [[ $ACTION == event ]] || fail "仅 event 支持 --mode"; MODE=$2 ;;
        --joints) [[ $ACTION == event || $ACTION == site ]] || fail "仅 event 和 site 支持 --joints"; JOINTS=$2 ;;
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
if (( SKIP_INVALID_D555 )) && [[ $TOPICS != all || ( $ACTION != continuous && $ATTACH != 1 ) ]]; then
  fail "--skip-invalid-d555 仅用于已有话题的全量录制 (record.sh all)"
fi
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
      STORAGE=${STORAGE:-mcap}
      if (( SKIP_INVALID_D555 )); then
        NAME=${NAME:-d555_filtered_$STAMP}
      else
        NAME=${NAME:-all_topics_$STAMP}
      fi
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
  source "$DEPLOY/scripts/recording/site.bash"
  exit
fi

cmd=(ros2 bag record -o "$BAG_PATH" --max-cache-size 67108864)
[[ -z $STORAGE ]] || cmd+=(-s "$STORAGE")
QOS="$PKG_SRC/config/bag_qos_overrides.yaml"
[[ -f $QOS ]] || QOS="$DEPLOY/install/elfin_trajectory_executor/share/elfin_trajectory_executor/config/bag_qos_overrides.yaml"
[[ ! -f $QOS ]] || cmd+=(--qos-profile-overrides-path "$QOS")
if [[ $ACTION == case ]]; then cmd+=(--disable-keyboard-controls); fi
if [[ $TOPICS == all ]]; then
  cmd+=(-a --include-hidden-topics)
  if (( SKIP_INVALID_D555 )); then
    # D555 remaps aligned JPEG to image_hw, but Theora stays on image_raw.
    cmd+=(-x '^/camera/d555/(color/image_raw/compressedDepth|depth/image_rect_raw/(compressed|theora)|aligned_depth_to_color/(image_hw/compressed|image_raw/theora))$')
  fi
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
if (( SKIP_INVALID_D555 )); then
  echo "已跳过 D555 的 5 路不兼容编码，保留原图和 compressedDepth 深度" >&2
fi
echo "ROS_DOMAIN_ID=$ROS_DOMAIN_ID  $TOPICS  ${STORAGE:-ROS默认格式} -> $BAG_PATH" >&2
exec "${cmd[@]}"
