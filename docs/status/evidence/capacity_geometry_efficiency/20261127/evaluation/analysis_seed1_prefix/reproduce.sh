#!/usr/bin/env bash
set -euo pipefail
analysis_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
exec /tmp/elfin-capacity-geometry-20261127/scripts/production/run.sh \
  env PYTHONDONTWRITEBYTECODE=1 python3 "$analysis_dir/analyze_seed1_prefix.py" \
  --output "${1:-reproduced.json}" --attempt "${2:-attempt_reproduce.json}"
