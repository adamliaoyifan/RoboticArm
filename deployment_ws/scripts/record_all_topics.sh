#!/usr/bin/env bash
set -euo pipefail
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-11}"
exec "$(dirname "$0")/record.sh" continuous --topics all "$@"
