# Triggered capture. The launcher owns only the processes it starts.
PY_ARGS=()
[[ -z "$MODE" ]] || PY_ARGS+=(--mode "$MODE")
[[ -z "$JOINTS" ]] || PY_ARGS+=(--joints "$JOINTS")
[[ -z "$TOPICS" ]] || PY_ARGS+=(--topics "$TOPICS")
if [[ ${#PY_ARGS[@]} -eq 0 ]]; then
  if [[ ! -t 0 ]]; then
    echo "没有终端。直接运行 ./scripts/record.sh，或传入 --mode --joints --topics。" >&2
    usage >&2
    exit 2
  fi
  SESSION="$(profile)"
else
  SESSION="$(profile "${PY_ARGS[@]}")"
fi

field() {
  /usr/bin/python3 -c 'import json,sys; print(json.loads(sys.argv[1])[sys.argv[2]])' "$SESSION" "$1"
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
if ! mkdir "$BAG_DIR"; then
  echo "已经存在该目录 $BAG_DIR" >&2
  exit 1
fi
YAML="${BAG_DIR}/recorder.yaml"
printf '%s\n' "$SESSION" | profile \
  --storage "$STORAGE" --write-yaml "$YAML" \
  --output-directory "$BAG_DIR" >/dev/null

launch_args="$(profile --launch-args <<<"$SESSION")"
LAUNCH_ARGS=()
if [[ -n "$launch_args" ]]; then
  mapfile -t LAUNCH_ARGS <<<"$launch_args"
fi

echo "模式 ${MODE}"
echo "本机关节发布 ${JOINT_SOURCE} (publish_joint_states=${PUBLISH})"
echo "topic 组 ${PRESET}"
echo "急停窗口 前 10 秒，后 2 秒"
echo "输出 ${BAG_DIR}"
echo "刚启动的前 10 秒，前置数据不满。"
if [[ "$JOINT_SOURCE" == "none" ]]; then
  echo "本机不占 CPS。急停分析要等正在连接控制器的那台机器发布 /elfin/robot_fault 和 /elfin/joint_motion。"
fi

echo "存储 $STORAGE"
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

prepare_ros "$MODE"
save_note "$BAG_DIR/note.txt"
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
trap cleanup EXIT
trap 'exit 130' INT TERM

if [[ "$MODE" != "attach" ]]; then
  if pgrep -f "[l]ivox_ros_driver2_node" >/dev/null; then fail "Livox 正在运行，请选 attach"; fi
  ros2 launch elfin_trajectory_executor record_site.launch.py "${LAUNCH_ARGS[@]}" &
  PIDS+=("$!")
fi

recorder="$(ros2 pkg prefix event_recorder)/lib/event_recorder/recorder"
trigger="$(ros2 pkg prefix elfin_trajectory_executor)/lib/elfin_trajectory_executor/estop_event_trigger"
"$recorder" --ros-args \
  --params-file "$YAML" \
  -r __node:=event_recorder &
PIDS+=("$!")
sleep 1
kill -0 "$!" 2>/dev/null || fail "event_recorder 启动失败"

"$trigger" --ros-args \
  -p "profile:=selected" &
PIDS+=("$!")

echo "Ctrl+C 停止"
wait -n
