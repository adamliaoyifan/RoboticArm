#!/usr/bin/env bash
# Start the local read-only planning graph. Reuse a running acceptance.sh orin
# (including its LiDAR map) with --plan-only.
set -euo pipefail
here="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
mode=start
args=()
for arg in "$@"; do
  case "$arg" in
    --plan-only) mode=existing ;;
    -h|--help) echo "orin_plan.sh [--plan-only] [options]  默认启动本机感知与地图，--plan-only 复用已有感知与地图" ;;
  esac
  if [[ "$arg" != --plan-only ]]; then
    args+=("$arg")
  fi
done
exec "$here/acceptance.sh" plan "${args[@]}" --local-orin "$mode"
