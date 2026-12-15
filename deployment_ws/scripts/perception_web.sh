#!/usr/bin/env bash
# Attach only. Never start drivers, publishers or controllers.
set -eo pipefail
here="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
repo="$(cd "$here/../.." && pwd)"
if [[ -z ${ROBOTICARM_ACCEPTANCE_SESSION:-} && ${1:-} != --help && ${1:-} != -h ]]; then
  exec /usr/bin/python3 -B "$here/acceptance_session.py" run web "$here/perception_web.sh" "$@"
fi
source /opt/ros/humble/setup.bash
source "$repo/install/local_setup.bash"
source "$here/acceptance_dds.bash"
exec /usr/bin/python3 -B "$here/perception_web/monitor.py" "$@"
