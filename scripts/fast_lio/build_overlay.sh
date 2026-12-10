#!/usr/bin/env bash
# Build the isolated FAST-LIO2 ROS 2 overlay under third_party/fast_lio_ws.
set -euo pipefail

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
OVERLAY_WS="${REPO_ROOT}/third_party/fast_lio_ws"

if [[ ! -d "${OVERLAY_WS}/src/FAST_LIO" || ! -d "${OVERLAY_WS}/src/livox_ros_driver2" ]]; then
  echo "ERROR: expected FAST_LIO and livox_ros_driver2 under ${OVERLAY_WS}/src" >&2
  exit 1
fi

set +u
source "${REPO_ROOT}/scripts/setup/env.sh"
set -u

cd "${OVERLAY_WS}"
colcon --log-base "${OVERLAY_WS}/log" build \
  --base-paths "${OVERLAY_WS}/src" \
  --build-base "${OVERLAY_WS}/build" \
  --install-base "${OVERLAY_WS}/install" \
  --cmake-args -DCMAKE_BUILD_TYPE=Release

echo "Built FAST-LIO2 overlay at ${OVERLAY_WS}/install"
