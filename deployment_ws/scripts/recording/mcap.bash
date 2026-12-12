# Optional user-local rosbag2 plugin. Source after the selected ROS distribution.
_elfin_mcap="$HOME/.local/share/elfin/ros/${ROS_DISTRO:?source ROS first}"
if [[ -d "$_elfin_mcap/share/rosbag2_storage_mcap" ]] && ! ros2 pkg prefix rosbag2_storage_mcap >/dev/null 2>&1; then
  export AMENT_PREFIX_PATH="$_elfin_mcap${AMENT_PREFIX_PATH:+:$AMENT_PREFIX_PATH}"
  export LD_LIBRARY_PATH="$_elfin_mcap/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
fi
unset _elfin_mcap
