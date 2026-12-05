#!/usr/bin/env bash
set -eo pipefail
source /opt/ros/humble/setup.bash
if [[ -f /home/hku_reconova/RoboticArm-master/install/local_setup.bash ]]; then
  source /home/hku_reconova/RoboticArm-master/install/local_setup.bash
fi
export ROS_DOMAIN_ID=7 OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1
here="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
exec /usr/bin/python3 "$here/d555_preview.py"
