#!/usr/bin/env bash
# Passive Orin dashboard. No driver or planner startup.
set -eo pipefail
here="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
for arg in "$@"; do
  if [[ "$arg" == --plane-study ]]; then
    unset PYTHONPATH AMENT_PREFIX_PATH COLCON_PREFIX_PATH LD_LIBRARY_PATH
  fi
done
source /opt/ros/humble/setup.bash
source "$here/../../install/local_setup.bash"
source "$here/acceptance_dds.bash"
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
