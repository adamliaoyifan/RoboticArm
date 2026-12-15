# Optional user-local rosbag2 plugin. Source after the selected ROS distribution.
_elfin_mcap="$HOME/.local/share/elfin/ros/${ROS_DISTRO:?source ROS first}"
if [[ -d "$_elfin_mcap/share/rosbag2_storage_mcap" ]] && ! ros2 pkg prefix rosbag2_storage_mcap >/dev/null 2>&1; then
  export AMENT_PREFIX_PATH="$_elfin_mcap${AMENT_PREFIX_PATH:+:$AMENT_PREFIX_PATH}"
  export LD_LIBRARY_PATH="$_elfin_mcap/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
fi
unset _elfin_mcap

# Humble 0.15.17 skips generated action feedback schemas. Prefer our matching
# build for recording only. Do not replace the system plugin or change Jazzy.
if [[ $ROS_DISTRO == humble && ${ELFIN_SYSTEM_MCAP:-0} != 1 ]]; then
  _mcap_deploy="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
  _mcap_local="$_mcap_deploy/build/mcap-humble-0.15.17"
  if [[ -f "$_mcap_local/lib/librosbag2_storage_mcap.so" ]] &&
     grep -q '<version>0.15.17</version>' /opt/ros/humble/share/rosbag2_storage/package.xml; then
    export AMENT_PREFIX_PATH="$_mcap_local:${AMENT_PREFIX_PATH:-}"
    export LD_LIBRARY_PATH="$_mcap_local/lib:${LD_LIBRARY_PATH:-}"
  fi
  unset _mcap_deploy _mcap_local
fi
