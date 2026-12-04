#!/usr/bin/env bash
# Workspace shell environment, one entry for people and agents: ROS's own
# interpreter (/usr/bin/python3, 3.10 on Humble) ahead of anything else, then
# the ROS layer and the workspace overlay. Running it changes nothing; source it.
#
# Usage: source scripts/setup/env.sh   (ROS_DISTRO defaults to humble)
if [[ "${BASH_SOURCE[0]}" == "$0" ]]; then
  echo "source this file: source scripts/setup/env.sh" >&2
  exit 2
fi
export ROS_DISTRO="${ROS_DISTRO:-humble}"
export PATH="/usr/bin:/bin:/opt/ros/${ROS_DISTRO}/bin:$PATH"
# shellcheck disable=SC1091
source "/opt/ros/${ROS_DISTRO}/setup.bash"
_ws="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)"
if [[ -f "$_ws/install/local_setup.bash" ]]; then
  # shellcheck disable=SC1091
  source "$_ws/install/local_setup.bash"
fi
unset _ws
echo "ROS ${ROS_DISTRO}: python3 -> $(command -v python3) ($(python3 -c 'import sys; print(sys.version.split()[0])'))"
