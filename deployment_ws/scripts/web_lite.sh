#!/usr/bin/env bash
# Passive Orin dashboard. No driver or planner startup.
set -eo pipefail
here="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source /opt/ros/humble/setup.bash
source "$here/../../install/local_setup.bash"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-7}"
export OPENBLAS_NUM_THREADS=1
# Pass the default explicitly so the session registry tracks the same port.
case " $* " in
  *" --port "*|*" --port="*) ;;
  *) set -- "$@" --port 8789 ;;
esac
viewer=(/usr/bin/python3 -B "$here/orin_web_lite/server.py" "$@")
# Use the local deployment session registry where available.
if [[ -f "$here/acceptance_session.py" && -z ${ROBOTICARM_ACCEPTANCE_SESSION:-} &&
      ${1:-} != --help && ${1:-} != -h ]]; then
  exec /usr/bin/python3 -B "$here/acceptance_session.py" run web "${viewer[@]}"
fi
exec "${viewer[@]}"
