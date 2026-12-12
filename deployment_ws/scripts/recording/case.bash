# Explicit static-case workflow. Never used by continuous or event attach.
D555_CMD=(ros2 launch elfin_trajectory_executor d555_rgbd.launch.py
  compress:=false publish_raw:=true color_profile:=640,360,15 depth_profile:=640,360,15)
LIVOX_CMD=(ros2 launch luggage_description mid360.launch.py
  "user_config_path:=$DEPLOY/config/MID360s_config.json" frame_id:=livox_frame xfer_format:=0)
PICK_CMD=("$DEPLOY/scripts/hardware_pick.sh" start_d555:=false start_perception:=true
  start_executor:=true start_planning:=true start_scene:=true use_rviz:=false
  use_compressed:=false publish_overlay:=false "pickup_mode:=$PICKUP_MODE" max_rate_hz:=0.0)
OBSERVE_CMD=(ros2 service call /luggage_detector/detect_luggage luggage_msgs/srv/DetectLuggage '{}')
REQUIRED=()
if [[ $PICKUP_MODE == event ]]; then
  event_names="$(profile --names pickup_window,detection_frame)"
  mapfile -t REQUIRED <<<"$event_names"
  for topic in "${REQUIRED[@]}"; do
    if [[ $TOPICS != all && " ${selected[*]} " != *" $topic "* ]]; then
      cmd+=("$topic")
    fi
  done
fi
if [[ $DRY == 1 ]]; then
  show_command "${D555_CMD[@]}"
  show_command "${LIVOX_CMD[@]}"
  show_command "${PICK_CMD[@]}"
  show_command "${cmd[@]}"
  if [[ $PICKUP_MODE == event ]]; then show_command "${OBSERVE_CMD[@]}"; fi
  exit
fi
prepare_ros case
[[ -f "$DEPLOY/config/MID360s_config.json" && -x "$DEPLOY/scripts/hardware_pick.sh" ]] ||
  fail "缺少 Mid-360 配置或 hardware_pick.sh"
if pgrep -f 'd555_rgbd.launch.py|mid360.launch.py|hardware_pick.launch.py|livox_ros_driver2_node|semantic_segmenter_node.py|ros2 bag record' >/dev/null 2>&1; then
  echo "a camera, Livox, pick graph, or bag record is already running. Stop it first." >&2
  pgrep -af 'd555_rgbd.launch.py|mid360.launch.py|hardware_pick.launch.py|livox_ros_driver2_node|semantic_segmenter_node.py|ros2 bag record' >&2 || true
  exit 1
fi

LOG_DIR="${OUT_DIR}/${BAG_NAME}_logs"
if [[ -e "$BAG_PATH" || -e "$LOG_DIR" ]]; then
  echo "already exists: $BAG_PATH or $LOG_DIR" >&2
  echo "pick another -n NAME" >&2
  exit 1
fi
mkdir -p "$LOG_DIR"

D555_PID=""
LIVOX_PID=""
PICK_PID=""
REC_PID=""

stop_pid() {
  local pid="$1"
  if [[ -n "$pid" ]] && kill -0 "$pid" 2>/dev/null; then
    kill -INT "$pid" 2>/dev/null || true
  fi
}

cleanup() {
  local pid
  stop_pid "$REC_PID"
  if [[ -n "$REC_PID" ]]; then
    wait "$REC_PID" 2>/dev/null || true
  fi
  stop_pid "$PICK_PID"
  stop_pid "$D555_PID"
  stop_pid "$LIVOX_PID"
  for pid in "$PICK_PID" "$D555_PID" "$LIVOX_PID"; do
    if [[ -n "$pid" ]]; then
      wait "$pid" 2>/dev/null || true
    fi
  done
}
trap 'exit 130' INT TERM
trap cleanup EXIT

echo "ROS_DOMAIN_ID=${ROS_DOMAIN_ID}"
echo "case=${BAG_NAME}"
echo "logs -> ${LOG_DIR}"
echo "arm stays still. e-stop person required. Ctrl+C stops the graph (no BlackOut)."

"${D555_CMD[@]}" >"${LOG_DIR}/d555.log" 2>&1 &
D555_PID=$!
"${LIVOX_CMD[@]}" >"${LOG_DIR}/livox.log" 2>&1 &
LIVOX_PID=$!
"${PICK_CMD[@]}" >"${LOG_DIR}/hardware_pick.log" 2>&1 &
PICK_PID=$!

wait_publisher() {
  local topic="$1"
  local tries="$2"
  local i
  for ((i = 1; i <= tries; i++)); do
    if ros2 topic info "$topic" 2>/dev/null | grep -q 'Publisher count: [1-9]'; then
      return 0
    fi
    if ! kill -0 "$D555_PID" 2>/dev/null || ! kill -0 "$LIVOX_PID" 2>/dev/null || ! kill -0 "$PICK_PID" 2>/dev/null; then
      echo "graph exited while waiting for $topic. See ${LOG_DIR}" >&2
      return 1
    fi
    sleep 1
  done
  echo "timed out waiting for publisher on $topic. See ${LOG_DIR}" >&2
  return 1
}

wait_selected() {
  if [[ $TOPICS == all || " ${selected[*]} " == *" $1 "* ]]; then
    wait_publisher "$1" "$2"
    REQUIRED+=("$1")
  fi
}

wait_selected /camera/d555/color/image_raw 40
wait_selected /camera/d555/color/camera_info 40
wait_selected /camera/d555/aligned_depth_to_color/image_raw 40
wait_selected /camera/d555/aligned_depth_to_color/camera_info 40
wait_selected /joint_states 30
wait_selected /livox/lidar 20
wait_selected /luggage/semantic/yolo_detections 45

echo "recording topic selection $TOPICS"
echo "bag -> ${BAG_PATH}"
if [[ "$DURATION" == "0" ]]; then
  echo "recording until Ctrl+C"
else
  echo "recording ${DURATION}s then stop"
fi

wait_recorder() {
  local deadline=$((SECONDS + 30)) topic subscriptions
  while (( SECONDS < deadline )); do
    kill -0 "$REC_PID" 2>/dev/null || fail "recorder exited before observation"
    if timeout 3 ros2 node info /rosbag2_recorder --no-daemon > "$LOG_DIR/recorder-node.log" 2>&1; then
      subscriptions=$(awk '/^  Subscribers:/{active=1; next} /^  Publishers:/{exit}
                           active {sub(/:$/, "", $1); print $1}' "$LOG_DIR/recorder-node.log")
      for topic in "${REQUIRED[@]}"; do
        if ! grep -Fxq "$topic" <<< "$subscriptions"; then
          sleep 0.2
          continue 2
        fi
      done
      return 0
    fi
    sleep 0.2
  done
  fail "recorder subscriptions missing. See $LOG_DIR/recorder-node.log"
}

if [[ "$DURATION" == "0" ]]; then
  "${cmd[@]}" &
else
  timeout --signal=INT --kill-after=8 "${DURATION}" "${cmd[@]}" &
fi
REC_PID=$!
if [[ $PICKUP_MODE == event ]]; then
  wait_recorder
  kill -0 "$REC_PID" 2>/dev/null || fail "recorder exited before observation"
  timeout 30 "${OBSERVE_CMD[@]}" > "$LOG_DIR/observation.log" 2>&1 &&
    grep -Eq 'success=True|success: true' "$LOG_DIR/observation.log" ||
    fail "observation failed. See $LOG_DIR/observation.log"
  kill -0 "$REC_PID" 2>/dev/null || fail "recording ended during observation"
fi
rec_rc=0
wait "$REC_PID" || rec_rc=$?
REC_PID=""
# timeout SIGINT -> 124; a clean Ctrl+C is 130.
if [[ "$rec_rc" -ne 0 && "$rec_rc" -ne 124 && "$rec_rc" -ne 130 ]]; then
  echo "ros2 bag record exited ${rec_rc}. See ${LOG_DIR}" >&2
  exit "$rec_rc"
fi

if [[ ! -d "$BAG_PATH" ]]; then
  echo "bag directory was not created: $BAG_PATH" >&2
  exit 1
fi

NOTE_ESC="${NOTE//\"/\\\"}"
STAMP="$(date +%Y-%m-%dT%H:%M:%S%z)"
cat > "${BAG_PATH}/notes.yaml" <<EOF
name: ${BAG_NAME}
recorded_at: ${STAMP}
ros_domain_id: ${ROS_DOMAIN_ID}
duration_s: ${DURATION}
pickup_mode: ${PICKUP_MODE}
perception: raw image_raw, use_compressed false, publish_overlay false, max_rate_hz 0
arm: hold_no_driver
comment: "${NOTE_ESC}"
replay: |
  # Never: ros2 bag play on ROS_DOMAIN_ID=7
  # bag_mcap_source reads /camera/d555/*/image_raw first.
EOF

printf '%s\t%s\t%s\t%s\t%s\n' \
  "$STAMP" "$BAG_NAME" "$BAG_PATH" "$DURATION" "${NOTE}" \
  >> "${OUT_DIR}/index.tsv"

echo "wrote ${BAG_PATH}/notes.yaml"
echo "stopping graph."
