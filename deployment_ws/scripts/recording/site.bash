# Driver launch is only reachable through an explicit site request.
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
