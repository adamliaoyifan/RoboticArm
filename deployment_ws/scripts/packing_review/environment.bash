# Sourced by packing.sh with repo and here set. Rebuild all ROS lookup
# paths together so generated Python types and native libraries share an ABI.
unset PYTHONPATH AMENT_PREFIX_PATH COLCON_PREFIX_PATH LD_LIBRARY_PATH
source "$repo/scripts/setup/env.sh" >/dev/null
source "$here/acceptance_dds.bash"
export PYTHONPATH="$here:$here/orin_web_lite:$repo/src/luggage_planning/scripts:${PYTHONPATH:-}"
