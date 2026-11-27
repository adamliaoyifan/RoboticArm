#!/usr/bin/env bash
set -euo pipefail
terminal_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
terminal_suffix="${1:-reproduced}"
terminal_runner=/tmp/elfin-capacity-geometry-20261127/scripts/production/run.sh
nice -n 10 "$terminal_runner" env PYTHONDONTWRITEBYTECODE=1 python3 \
  "$terminal_dir/analyze_terminal.py" --output "result_${terminal_suffix}.json" \
  --attempt "attempt_${terminal_suffix}.json"
nice -n 10 "$terminal_runner" env PYTHONDONTWRITEBYTECODE=1 python3 \
  "$terminal_dir/trace_detail.py" --output "trace_detail_${terminal_suffix}.json" \
  --attempt "attempt_detail_${terminal_suffix}.json"
