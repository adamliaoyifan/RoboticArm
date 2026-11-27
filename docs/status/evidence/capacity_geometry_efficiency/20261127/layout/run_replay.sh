#!/usr/bin/env bash
set -e
source /tmp/elfin-compact-capacity-20261126/install-production/setup.bash
export PYTHONDONTWRITEBYTECODE=1
exec python3 "$(dirname "$0")/replay.py" --output "${1:?supply a new output JSON path}"
