# Sourced by record.sh. Restrict environment changes to the recorder process.
remove_overlay() {
  local prefix=$1 variable entry
  local -a paths kept
  local IFS=:
  shift
  for variable in "$@"; do
    read -ra paths <<< "${!variable:-}"
    kept=()
    for entry in "${paths[@]}"; do
      if [[ $entry != "$prefix" && $entry != "$prefix/"* ]]; then
        kept+=("$entry")
      fi
    done
    export "$variable=${kept[*]}"
  done
}

prepare_ros() {
  local repo prefix
  repo="$(dirname "$DEPLOY")"
  if [[ $1 == attach ]]; then
    export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-7}"
    set +u
    if [[ -z ${ROS_DISTRO:-} ]]; then
      if [[ -f /opt/ros/jazzy/setup.bash ]]; then
        source /opt/ros/jazzy/setup.bash
      else
        source /opt/ros/humble/setup.bash
      fi
    fi
    # Colcon leaves an already-present entry in place, even behind a stale
    # overlay. Re-source our prefixes at the front without losing DDS settings
    # or unrelated external message packages (e.g. event_recorder).
    for prefix in "$DEPLOY/livox_ws/install" "$repo/install" "$DEPLOY/install"; do
      if [[ -f "$prefix/local_setup.bash" ]]; then
        remove_overlay "$prefix" AMENT_PREFIX_PATH LD_LIBRARY_PATH PYTHONPATH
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
