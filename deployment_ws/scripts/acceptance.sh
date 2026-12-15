#!/usr/bin/env bash
set -eo pipefail
here="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
repo="$(cd "$here/../.." && pwd)"
if [[ ${ROS_DISTRO:-humble} != humble || -n ${CONDA_PREFIX:-} ]]; then
  echo "请在未激活 conda 的 ROS Humble 终端运行" >&2
  exit 2
fi
source "$repo/scripts/setup/env.sh" >/dev/null
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-7}"
export PYTHONPATH="$repo/deployment_ws/src/elfin_trajectory_executor:${PYTHONPATH:-}"
exec /usr/bin/python3 -B "$here/acceptance.py" "$@"
